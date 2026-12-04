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
            ('rotation_drift',state(fresh-.01,pose=(*O[:3],O[3]+.002,*O[4:])),'姿态偏差',{}),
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
