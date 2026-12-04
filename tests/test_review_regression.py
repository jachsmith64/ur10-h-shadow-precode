"""Reproduce the independent review's negative cases on the real H pipeline."""
import csv
import os
from pathlib import Path
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from test_h_core import FakeUR, DummyArtifacts
from h_group.artifacts import Artifacts
from h_group.common import ROOT, StateCache, load_json, save_json
from h_group.configuration import Request, read_config
from h_group.hardware import HardwareSession, NominalMotionOwner
from h_group.reporting import peak_window, reversal_marker, replay_timing
from h_group.runner import Signals, run_trial
from h_group.shadow import ShadowEngine
from h_group.streams import LatestResult
from h_group.trajectory import NominalXRoundTrip
from sj_pretest.acquisition import CaptureEngine, CaptureError
from sj_pretest.recorder import RobotStateRecorder
from sj_pretest.sources import FramePump

OUT = ROOT/'validation/r1'
START = [0.,0.,.5,0.,0.,0.]


class FakeMotion(FakeUR):
    def __init__(self, scenario):
        super().__init__()
        self.scenario = scenario
        self.started = None
        self.called_stop = threading.Event()
        self.stop_ns = None
        self.received = threading.Event()
        self.pose = START.copy()
        self.control.moveL = self.move
        self.control.stopL = self.stop
        self.control.getAsyncOperationProgress = self.progress
        self.receive.getActualTCPSpeed = lambda: [self.motion()[1],0.,0.,0.,0.,0.]
        self.receive.getActualQd = lambda: [self.motion()[1],0.,0.,0.,0.,0.]

    def motion(self):
        if self.started is None or self.scenario == 'idle':
            return self.pose[0], 0.
        t = time.perf_counter()-self.started
        if self.stop_ns is not None:
            return (0., .005) if self.scenario=='stop_error' else (0.,0.)
        if t < .21: return .013*t/.21, .005
        if t < .30: return .013, 0.
        if t < .50: return .013*(.50-t)/.20, -.005
        return 0.,0.

    def move(self, path, asynchronous):
        self.control.calls.append(('nominal_moveL',path,asynchronous))
        self.started=time.perf_counter()
        self.received.set()
        return True

    def stop(self, acceleration):
        self.stop_ns=time.perf_counter_ns()
        self.control.calls.append(('stopL', acceleration))
        self.called_stop.set()
        if self.scenario=='stop_error':raise RuntimeError('injected stop rejection')
        return True

    def progress(self):
        return -1 if self.started is None or self.stop_ns is not None or self.scenario=='idle' or time.perf_counter()-self.started>=.50 else 1

    def disconnect(self):
        return dict(confirmed=True,interfaces={name:dict(status='disconnected',confirmed=True)
                                             for name in ('receive','control')},fixture_only=True)

    def read_state(self):
        row=super().read_state()
        row['actual_tcp_pose']=[self.motion()[0],*self.pose[1:]]
        if self.scenario=='stale' and self.stop_ns is not None:
            row['robot_timestamp_s']=1.
        return row


class FakeCamera:
    actual_camera_fps=100.
    actual_camera_fps_source='fake camera fixture'

    def __init__(self, robot, scenario, entered, release):
        self.robot=robot
        self.scenario=scenario
        self.entered,self.release=entered,release

    def __iter__(self):
        index=0
        while True:
            if self.robot.received.is_set() and not self.entered.is_set():
                if self.scenario in ('manual','timeout'):
                    self.entered.set()
                    if not self.release.wait(3):raise RuntimeError('fixture frame block timed out')
                if self.scenario=='capture_fault':
                    self.entered.set()
                    raise CaptureError('injected capture failure after moveL')
            time.sleep(.010)
            index+=1
            yield SimpleNamespace(frame=np.zeros((48,64),np.uint8),frame_id=index,
                                  host_ns=time.perf_counter_ns(),camera_timestamp_raw=index)

    def __exit__(self,*_):pass


class ValidTracker:
    ref=None

    def process(self,*_):
        self.ref=True
        return dict(valid=True,shift_px=[0.,0.],shift_mm=[0.,0.],quality=1.)


def read_csv(path):
    with path.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))


class ReviewRegression(unittest.TestCase):
    def checked_trial(self, scenario, *, gate_root=None, capture_only=False,config_update=None,setup=None,confirm_action=None):
        OUT.mkdir(exist_ok=True,parents=True)
        cfg=read_config(ROOT/'configs/h_config.json')
        cfg.update(static_baseline_s=.25,capture_check_s=.12,pre_motion_s=1.0 if scenario=='long_confirm' else .10,post_motion_s=.13)
        cfg['motion_evidence']['stop_feedback_deadline_s']=.25
        cfg['motion_evidence']['stop_feedback_poll_s']=.01
        if config_update:config_update(cfg)
        config=OUT/f'fake_{scenario}_config.json';save_json(config,cfg)
        cal=load_json(ROOT/'configs/h_offline_calibration.json')
        cal.update(kind='field',camera_serial='FAKE',placement_id='TEST',date='2026-11-30')
        calpath=OUT/'fake_calibration.json';save_json(calpath,cal)
        robot=FakeMotion(scenario)
        frame_entered,frame_release,flush_entered,flush_release=(threading.Event() for _ in range(4))
        signals=Signals()
        timing={}
        block_errors=[]
        original_fsync=os.fsync
        original_validate=NominalMotionOwner.validate_cartesian_path
        validate_calls=[]

        def fake_open(session):
            session.robot=NominalMotionOwner(session.cache,session.signals,robot_factory=lambda:robot)
            session.robot.connect(require_control=True)
            session.robot.workspace_guard=SimpleNamespace(pose=START,check=lambda _:None)
            session.robot.workspace_guard_healthy=lambda:True
            session.robot.workspace_guard.close=lambda:None
            session.start_stop_worker()
            session.recorder=RobotStateRecorder(session.art.root/'robot_states.csv',session.robot,hz=100.,
                                                threaded=True,event_log=session.art.events).open()
            session.camera_serial='FAKE'
            session.pump=FramePump(FakeCamera(robot,scenario,frame_entered,frame_release))
            session.engine=CaptureEngine(session.config,session.pump)
            if setup:setup(session,robot)

        def fake_check(session):
            session.signals.phase='camera_check'
            session.capture('camera_check',duration=cfg['capture_check_s'])

        def validate(owner,*args,**kwargs):
            validate_calls.append(time.perf_counter_ns())
            if len(validate_calls)==2 and scenario=='long_confirm':
                time.sleep(.20)
                timing['slow_preflight_done_ns']=time.perf_counter_ns()
            return original_validate(owner,*args,**kwargs)

        def fsync(fd):
            # Gate only the nominal capture flush; background JSON/CSV are untouched.
            import inspect
            caller=inspect.currentframe().f_back
            if (caller.f_code.co_name=='capture_segment' and caller.f_locals.get('segment_id')=='nominal_trial'
                    and robot.received.is_set() and scenario in ('manual','timeout','capture_fault')):
                timing['injected_fsync_begin_ns']=time.perf_counter_ns()
                flush_entered.set()
                if not flush_release.wait(3):raise RuntimeError('fixture fsync block timed out')
                timing['injected_fsync_end_ns']=time.perf_counter_ns()
            return original_fsync(fd)

        def unblock():
            try:
                if scenario in ('manual','timeout'):
                    assert frame_entered.wait(5)
                    timing['frame_block_ns']=time.perf_counter_ns()
                    if scenario=='manual':signals.manual_stop()
                    assert robot.called_stop.wait(1.5), 'stop not called while get-frame blocked'
                    timing['frame_release_ns']=time.perf_counter_ns()
                    frame_release.set()
                assert flush_entered.wait(5)
                assert robot.called_stop.wait(1.5), 'stop not called while fsync blocked'
                begin=timing['injected_fsync_begin_ns']
                time.sleep(max(0,.30-(time.perf_counter_ns()-begin)/1e9))
            except AssertionError as exc:
                block_errors.append(str(exc))
            finally:
                frame_release.set()
                flush_release.set()

        def confirm(_):
            if confirm_action:confirm_action(robot)
            if scenario=='long_confirm':time.sleep(1.25)
            timing['confirm_ns']=time.perf_counter_ns()
            if scenario=='pose':
                robot.pose[5]=.30
            return True

        blocker=None
        if scenario in ('manual','timeout','capture_fault'):
            blocker=threading.Thread(target=unblock,daemon=True)
            blocker.start()
        timeout=.24 if scenario in ('timeout','idle') else 2.
        import tempfile
        gate_root=gate_root or tempfile.mkdtemp(prefix='fake_cabinet_',dir=OUT)
        with (patch.object(HardwareSession,'open',fake_open),
              patch.object(HardwareSession,'connection_check',fake_check),
              patch.object(NominalMotionOwner,'validate_cartesian_path',validate),
              patch.object(os,'fsync',fsync),
              patch.object(NominalXRoundTrip,'timeout_s',lambda *_:timeout)):
            result=run_trial(Request(mode='hardware',config_path=str(config),calibration_path=str(calpath),
                                     output_root=str(OUT/'fake_runs'/scenario),capture_only=capture_only),signals=signals,confirm=confirm,
                             test_hooks={'tracker_factory':ValidTracker,'session_gate_root':gate_root})
        if blocker:blocker.join(6)
        self.assertFalse(block_errors,block_errors)
        root=Path(result['directory'])
        summary=load_json(root/'stop_summary.json')
        timing.update(fake_api_stop_call_ns=robot.stop_ns,run_id=result['run_id'],result=result,
                      controlled_stop_feedback=summary['controlled_stop_feedback'],first_trigger=summary['first_trigger'],
                      raw_flush_times=summary['raw_flush_times'],motion=summary['nominal_motion_timing'])
        save_json(OUT/f'evidence_{scenario}.json',timing)
        return result, summary, timing, root

    def test_01_blocked_manual_stop(self):
        result,summary,timing,root=self.checked_trial('manual')
        self.assertEqual(result['outcome'],'aborted')
        self.assertEqual(summary['first_trigger']['condition_code'],'manual_stop')
        self.assertLess(timing['fake_api_stop_call_ns'],timing['frame_release_ns'])
        self.assertLess(timing['fake_api_stop_call_ns'],timing['injected_fsync_end_ns'])
        self.assertTrue(any(root.rglob('*.raw*')))
        self.assertTrue(result['zip'])

    def test_02_deadline_while_camera_blocked(self):
        result,summary,timing,root=self.checked_trial('timeout')
        self.assertEqual(result['outcome'],'failed')
        self.assertEqual(summary['first_trigger']['condition_code'],'nominal_timeout')
        self.assertLess(timing['fake_api_stop_call_ns'],timing['frame_release_ns'])
        self.assertTrue(any(root.rglob('*.raw*')))

    def test_03_capture_fault_signals_before_flush_finishes(self):
        result,summary,timing,root=self.checked_trial('capture_fault')
        self.assertEqual(result['outcome'],'failed')
        self.assertEqual(summary['first_trigger']['condition_code'],'capture_failed')
        self.assertLess(timing['fake_api_stop_call_ns'],timing['injected_fsync_end_ns'])
        self.assertTrue(any(root.rglob('*.raw.tmp')))

    def test_04_stop_error_and_moving_feedback_cannot_complete_or_release(self):
        result,summary,_,root=self.checked_trial('stop_error')
        self.assertEqual(summary['controlled_stop_feedback']['observed_stationary'],'unknown')
        self.assertEqual(summary['first_trigger']['condition_code'],'stop_request_failed')
        self.assertIn('stationary_not_confirmed',[r['condition_code'] for r in summary['additional_reasons']])
        self.assertEqual(result['outcome'],'failed')
        self.assertEqual(len(list(root.rglob('frames.raw'))),3)
        self.assertFalse(result['raw_cleanup']['allowed'])

    def test_05_repeated_static_feedback_does_not_establish_stop(self):
        result,summary,_,root=self.checked_trial('stale')
        self.assertEqual(result['outcome'],'failed')
        self.assertEqual(summary['first_trigger']['condition_code'],'stationary_not_confirmed')
        self.assertEqual(summary['controlled_stop_feedback']['stationary_samples'],[])
        self.assertFalse(result['raw_cleanup']['allowed'])

    def test_06_missing_timestamps_cannot_release_raw(self):
        original=Artifacts.package
        def missing(art,outcome,**kwargs):
            if outcome=='completed':
                (art.root/'segments/nominal_trial/frame_timestamps.csv').unlink()
            return original(art,outcome,**kwargs)
        with patch.object(Artifacts,'package',missing):
            result,summary,_,root=self.checked_trial('missing_evidence')
        self.assertEqual(result['outcome'],'failed')
        self.assertIn('frame_timestamps.csv',summary['first_trigger']['exception_original'])
        self.assertTrue(result['zip'])
        self.assertFalse(result['raw_cleanup']['allowed'])
        self.assertEqual(len(list(root.rglob('frames.raw'))),3)

    def test_07_pose_drift_never_submits(self):
        result,summary,_,_=self.checked_trial('pose')
        self.assertEqual(result['outcome'],'failed')
        self.assertIn('0.3',summary['first_trigger']['exception_original'])
        self.assertNotIn('motion_start_ns',summary['nominal_motion_timing'])

    def test_08_idle_progress_never_proves_motion(self):
        result,summary,_,root=self.checked_trial('idle')
        self.assertEqual(result['outcome'],'failed')
        self.assertEqual(summary['nominal_motion_timing']['round_trip_evidence']['reason'],'outbound_not_observed')
        self.assertTrue(any(root.rglob('*.raw*')))

    def test_09_long_confirmation_and_slow_preflight(self):
        result,summary,timing,root=self.checked_trial('long_confirm')
        self.assertEqual(result['outcome'],'completed',summary)
        self.assertTrue(result['raw_cleanup']['allowed'])
        frames=read_csv(root/'capture_frames.csv')
        pre=[int(r['frame_host_ns']) for r in frames if r['phase']=='pre_motion']
        self.assertGreater(pre[0],timing['slow_preflight_done_ns'])
        self.assertGreaterEqual(pre[-1]-pre[0],1_000_000_000)
        self.assertLess(pre[-1],summary['nominal_motion_timing']['motion_start_ns'])
        self.assertEqual(summary['nominal_motion_timing']['round_trip_evidence']['status'],'completed')
        self.assertTrue(summary['controlled_stop_feedback']['observed_stationary'])
        timing['pre_motion']={'first_ns':pre[0],'last_ns':pre[-1],'frames':len(pre),
                              'last_to_send_ms':(summary['nominal_motion_timing']['motion_start_ns']-pre[-1])/1e6}
        save_json(OUT/'evidence_long_confirm.json',timing)

    def test_10_hidden_vision_break_and_stale_virtual_history(self):
        cfg=read_config(ROOT/'configs/h_config.json')
        engine=ShadowEngine(cfg,LatestResult(),StateCache(),Signals(),DummyArtifacts())
        def evaluate(seq,epoch,age_ms=0):
            stamp=1_000_000_000+seq*8_000_000
            result=dict(result_seq=seq,frame_id=seq,reference_id='ref',frame_host_ns=stamp,result_ready_ns=stamp,
                        valid=True,base_y_um=seq*20.,vision_chain_epoch=epoch)
            state=dict(host_ns=stamp-age_ms*1_000_000,q_rad=[.1,-2.9,2.5,-2.3,-.3,-1.9],tcp_offset=[0.]*6)
            return engine.evaluate(result,state,stamp)
        evaluate(1,0)
        initial=evaluate(2,0)
        self.assertTrue(initial['linear_virtual_valid'])
        skipped=evaluate(4,1)
        self.assertTrue(skipped['vision_chain_break'])
        self.assertFalse(skipped['math_update'])
        old=evaluate(5,1,600)
        self.assertTrue(old['math_update'] and old['chain_restart'])
        self.assertFalse(old['linear_virtual_valid'])
        self.assertIn('linear_request_force_n',old)
        new=evaluate(6,1)
        self.assertEqual(new['linear_previous_valid_tick_no'],initial['tick_no'])
        self.assertTrue(new['linear_virtual_valid'])
        save_json(OUT/'evidence_vision_chain.json',dict(skipped=skipped,old=old,next=new))

    def test_11_reversal_requires_stage_and_contiguity_and_uses_one_peak(self):
        def row(t,v,stage):
            return dict(host_ns=round(t*1e9),robot_timestamp_s=t,actual_tcp_speed_x=v,stage=stage)
        data=[row(.03,.001,'baseline'),row(.05,-.001,'baseline'),row(1.0,.005,'nominal_round_trip'),
              row(1.01,0,'nominal_round_trip'),row(1.02,-.005,'nominal_round_trip')]
        result=reversal_marker(data,.0001,bounds=(900_000_000,1_100_000_000),hardware=True)
        self.assertEqual(result['host_ns'],1_010_000_000)
        self.assertEqual(reversal_marker([row(1,.005,'x'),row(4,-.005,'x')],.0001)['status'],'unknown')
        raw=[dict(frame_host_ns=500_000_000+i*10_000_000,frame_id=i,base_y_um=y,valid='True')
             for i,y in enumerate([100,99]+[0]*48+[1,6,10,7,1])]
        peak=peak_window(raw,result['host_ns'],.2,.2,.02)
        self.assertEqual(peak['peak_abs_um'],10)
        self.assertAlmostEqual(peak['half_peak_duration_s'],.02)
        self.assertFalse(peak['duration_censored'])
        save_json(OUT/'evidence_reversal.json',dict(observed=result,window=peak))

    def test_12_eight_tick_elapsed_time_is_measured_from_ticks(self):
        cfg=read_config(ROOT/'configs/h_config.json')
        engine=ShadowEngine(cfg,LatestResult(),StateCache(),Signals(),DummyArtifacts())
        ticks=[]
        # Arm with rising speed, release at the first decline, then allow eight quiet ticks.
        e_um=0
        for i,step in enumerate([0,40,50,45,0,0,0,0,0,0,0,0,0],1):
            stamp=1_000_000_000+i*12_000_000
            e_um+=step
            row=engine.evaluate(dict(result_seq=i,frame_id=i,reference_id='r',frame_host_ns=stamp,
                                     result_ready_ns=stamp,valid=True,base_y_um=e_um),{},stamp)
            row.update(tick_start_ns=stamp,missed_ticks=0,tick_work_ms=.01)
            ticks.append({k:str(v) for k,v in row.items() if v is not None})
        timing=replay_timing(ticks,[],[{'frame_host_ns':ticks[0]['tick_start_ns']},{'frame_host_ns':ticks[-1]['tick_start_ns']}],cfg)
        event,=timing['sfc_eight_tick_resets']
        self.assertEqual(event['first_to_eighth_ms'],84.)
        self.assertEqual(event['previous_to_eighth_ms'],96.)
        save_json(OUT/'evidence_eight_ticks.json',timing)
