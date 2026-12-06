"""Offline tests for the locked YZ recheck and compact operator fault receipt."""
from datetime import datetime
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import time
import unittest
from unittest.mock import patch

from h_group.common import ROOT, StateCache, load_json
from h_group.fault_diagnostics import report_fault
from h_group.hardware import NominalMotionOwner
from h_group.runner import Signals
from sj_pretest.h_safety import ConsecutiveTCPSpeed, YZSafety
from sj_pretest.robot_joint import HardwareJointRobot, MotionRecheck, RobotError
from test_yz_revision import O, state


class FaultDiagnosticsTests(unittest.TestCase):
    def owner(self):
        signals=Signals()
        signals.cfg=load_json(ROOT/'configs/h_yz_config.json')
        owner=NominalMotionOwner(StateCache(),signals)
        owner.workspace_guard=SimpleNamespace(check=lambda _:None,pose=O)
        owner.workspace_guard_healthy=lambda:True
        owner.controller_idle=lambda:True
        owner._yz_first_displacement=None
        return owner

    def test_old_proof_is_diagnosed_then_refreshed_outside_control(self):
        owner=self.owner()
        pose=state(time.perf_counter()-3.29)
        sample=state(time.perf_counter()-.01)
        owner._rest_proof=owner._validated_start=pose
        owner.read_state=lambda **_:sample
        with self.assertRaisesRegex(MotionRecheck,'独立停稳证据过期') as rejected:
            owner.final_send_yz(O)
        evidence=rejected.exception.diagnostic
        self.assertEqual(evidence['condition_code'],'stale_rest_proof')
        self.assertGreater(evidence['proof_age_ms'],3200)
        self.assertEqual(evidence['age_limit_ms'],300)

        actions=[]
        def refresh(expected):
            self.assertEqual(expected,O)
            actions.append('independent_rest')
            owner._rest_proof=sample
            return sample
        owner.check_start=refresh
        owner._H_prepare_send=lambda path:actions.append('connection_ik')
        control=SimpleNamespace(
            isPoseWithinSafetyLimits=lambda _: actions.append('locked_cabinet_limits') or True,
            moveL=lambda *_:actions.append('send') or True)
        owner._robot=SimpleNamespace(control=control)
        path=SimpleNamespace(start=O,bound_vertices=lambda:[O])
        owner._execute_yz_path(path,[O],'synthetic_probe')
        self.assertEqual(actions,['connection_ik','independent_rest','locked_cabinet_limits','send'])

    def test_modes_stationarity_freshness_and_orientation_have_separate_reasons(self):
        owner=self.owner()
        fresh=time.perf_counter()
        scenarios=[
            ('controller_mode_mismatch',state(fresh-.01),'robot_mode=5',{'robot_mode':5}),
            ('controller_mode_mismatch',state(fresh-.01),'safety_mode=3',{'safety_mode':3}),
            ('stale_snapshot',state(fresh-.45),'帧龄',{}),
            ('not_stationary',state(fresh-.01,rate=3.),'线速/角速/关节速',{}),
            ('rotation_drift',state(fresh-.01,pose=(*O[:3],O[3]+.02,*O[4:])),'姿态偏差',{}),
        ]
        for code,sample,message,changes in scenarios:
            with self.subTest(code=code,message=message):
                for name,value in changes.items():
                    setattr(sample,name,value)
                owner._rest_proof=state(fresh-.05)
                owner._validated_start=owner._rest_proof
                owner.read_state=lambda **_:sample
                with self.assertRaisesRegex(RobotError,message):
                    owner.final_send_yz(O)
                self.assertEqual(owner.last_yz_send_diagnostic['condition_code'],code)

    def test_lock_snapshot_can_recover_after_10ms_and_reports_exhaustion(self):
        owner=self.owner()
        profile=owner._h_safety_profile
        self.assertEqual(profile.send_snapshot_retry_s,profile.snapshot_retry_s)
        self.assertEqual(profile.snapshot_retry_s,.240)
        sample=state(time.perf_counter())
        sample.robot_timestamp_s=1.016
        owner._read_state_once=lambda **_:sample
        stamps=iter([1.,1.008,1.016,1.016])
        owner._robot=SimpleNamespace(receive=SimpleNamespace(getTimestamp=lambda:next(stamps)))
        with patch('sj_pretest.robot_joint.time.perf_counter',side_effect=[0.,.013,.016]):
            self.assertIs(HardwareJointRobot.read_state(owner,coherence_budget_s=profile.send_snapshot_retry_s),sample)
        self.assertEqual(owner._H_receive_statistics['coherent_reads'],1)
        stamps=iter([1.,1.008])
        with patch('sj_pretest.robot_joint.time.perf_counter',side_effect=[0.,.243,.243]):
            with self.assertRaisesRegex(MotionRecheck,'一致快照超时') as rejected:
                HardwareJointRobot.read_state(owner,coherence_budget_s=profile.send_snapshot_retry_s)
        self.assertTrue(rejected.exception.feedback_only)
        self.assertEqual(rejected.exception.diagnostic['budget_ms'],240.)
        self.assertEqual(rejected.exception.diagnostic['last_mixed_snapshot']['after'],1.008)

    def test_stop_interrupts_mixed_send_snapshot_without_waiting_for_budget(self):
        owner=self.owner()
        stamps=iter([1.,1.008])
        owner._robot=SimpleNamespace(receive=SimpleNamespace(getTimestamp=lambda:next(stamps)))
        sample=state(time.perf_counter())
        def read_once(**_):
            owner.signals.stop.set()
            return sample
        owner._read_state_once=read_once
        with self.assertRaisesRegex(InterruptedError,'试次已请求停止'):
            HardwareJointRobot.read_state(owner,coherence_budget_s=.240)
        self.assertEqual(owner._H_receive_statistics['send_rechecks'],0)

    def test_stale_adjacent_feedback_explains_gap_without_changing_speed_rule(self):
        profile=YZSafety()
        monitor=ConsecutiveTCPSpeed(profile)
        for i in range(4):
            sample=state(1.+i*.008,rate=151.)
            self.assertEqual(monitor.add(sample,sample.host_ns),i==3)
        sample=state(1.340)
        with self.assertRaisesRegex(ValueError,'316.000 ms，超过300 ms'):
            monitor.add(sample,sample.host_ns)

    def test_fixed_json_atomically_overwrites_and_keeps_evidence_compact(self):
        with TemporaryDirectory(dir=ROOT/'validation') as folder:
            target=Path(folder)/'latest.json'
            with patch('h_group.fault_diagnostics.FAULT_PATH',target):
                self.assertTrue(report_fault('field_facts','第一次','旧错误'))
                try:
                    raise RobotError('具体失败')
                except RobotError as exc:
                    self.assertTrue(report_fault('auto_calibration','标定失败',str(exc),exc=exc,source=folder,
                        details=dict(result={'samples':list(range(10000)),'measurements':list(range(10000))},
                                     stop={'observed_stationary':True},safety={'condition_code':'stale_rest_proof'})))
            fault=load_json(target)
            self.assertIsNotNone(datetime.fromisoformat(fault['timestamp']).tzinfo)
            self.assertEqual(fault['entry'],'auto_calibration')
            self.assertEqual(fault['reason'],'具体失败')
            self.assertIn('RobotError: 具体失败',fault['traceback'])
            self.assertEqual(fault['source_result_path'],folder)
            self.assertNotIn('samples',fault['details']['result'])
            self.assertEqual(fault['details']['result']['measurements']['count'],10000)
            self.assertTrue(fault['details']['stop']['observed_stationary'])
            self.assertLess(target.stat().st_size,2000)
            self.assertEqual(list(target.parent.iterdir()),[target])


class RestReadoutNoiseTests(unittest.TestCase):
    def sample(self,index,position=0.,rotation=0.):
        return state(10.+index*.02,pose=(O[0]+position,O[1],O[2],rotation,0.,0.))

    def test_position_and_orientation_noise_do_not_reset_rest_samples(self):
        from h_group.motion_checks import RestEvidence
        for offsets in ((0.,40e-6,20e-6,60e-6,30e-6,0.),(0.,.0002,0.,.0002,0.,.0002),
                        (0.,40e-6,80e-6,120e-6,160e-6,.0002)):
            with self.subTest(offsets=offsets):
                proof=RestEvidence()
                for i,offset in enumerate(offsets):
                    accepted=proof.add(self.sample(i,offset,.005 if i%2 else 0.),True)
                    self.assertEqual(len(proof.samples),i+1)
                    self.assertEqual(accepted,i>=2)

    def test_motion_above_noise_floor_and_existing_speed_gate_still_reject(self):
        from h_group.motion_checks import RestEvidence
        for kind in ('position','rotation','joint','speed','idle','safety'):
            with self.subTest(kind=kind):
                proof=RestEvidence()
                for i in range(6):
                    sample=self.sample(i,position=i*.0002 if kind=='position' else 0.,rotation=i*.006 if kind=='rotation' else 0.)
                    if kind=='joint':sample.actual_q_deg=(i*.4,)*6
                    if kind=='speed':sample.actual_tcp_speed=(.004,0.,0.,0.,0.,0.)
                    if kind=='safety':sample.safety_mode=3
                    self.assertFalse(proof.add(sample,kind!='idle'))

    def test_duplicate_or_backward_cabinet_samples_still_reject(self):
        from h_group.motion_checks import RestEvidence
        for stamp in (10.,9.):
            proof=RestEvidence();proof.add(self.sample(0),True)
            sample=self.sample(1);sample.robot_timestamp_s=stamp
            self.assertFalse(proof.add(sample,True));self.assertEqual(proof.samples,[])

    def run_check(self,*,settle_at=0,idle=True,cancel_at=None):
        from contextlib import ExitStack
        owner=FaultDiagnosticsTests().owner();clock=[10.];reads=[0]
        owner.controller_idle=lambda:idle
        owner.signals.stop=SimpleNamespace(is_set=lambda:False)
        def wait(seconds):
            clock[0]+=seconds
            return False
        owner.signals.stop.wait=wait
        def read():
            reads[0]+=1
            if cancel_at==reads[0]:raise InterruptedError('test cancellation')
            owner._fresh_at=clock[0]
            pose=list(O);pose[0]+=(40e-6 if reads[0]%2 else 0.)
            sample=state(clock[0],pose=pose)
            if reads[0]<settle_at:sample.actual_tcp_speed=(.003,0.,0.,0.,0.,0.)
            return sample
        owner.read_state=read
        with ExitStack() as stack:
            stack.enter_context(patch('h_group.hardware.time.perf_counter',side_effect=lambda:clock[0]))
            stack.enter_context(patch('h_group.hardware.time.perf_counter_ns',side_effect=lambda:round(clock[0]*1e9)))
            try:
                result=owner.check_start(O)
            except (RobotError,InterruptedError) as exc:
                result=exc
        return owner,clock[0]-10.,reads[0],result

    def test_h1_accepts_jitter_and_reports_rest_proven(self):
        owner,elapsed,reads,result=self.run_check()
        self.assertFalse(isinstance(result,Exception),result)
        self.assertTrue(owner.last_start_check['rest_proven'])
        self.assertTrue(owner.last_start_check['independent_rest'])
        self.assertLessEqual(reads,6)

    def test_h1_can_retry_beyond_seven_rounds_and_one_second(self):
        owner,elapsed,reads,result=self.run_check(settle_at=61)
        self.assertFalse(isinstance(result,Exception),result)
        self.assertGreater(reads,7);self.assertGreater(elapsed,1.)
        self.assertLess(elapsed,2.);self.assertTrue(owner.last_start_check['rest_proven'])

    def test_h1_failure_prints_rest_proven_and_keeps_two_second_window(self):
        owner,elapsed,reads,result=self.run_check(idle=False)
        self.assertIsInstance(result,RobotError)
        self.assertIn("'rest_proven': False",str(result))
        self.assertGreaterEqual(elapsed,2.);self.assertLess(elapsed,2.03)

    def test_h1_cancellation_still_interrupts_before_retry_window(self):
        owner,elapsed,reads,result=self.run_check(cancel_at=2)
        self.assertIsInstance(result,InterruptedError)
        self.assertLess(elapsed,.1);self.assertEqual(reads,2)
