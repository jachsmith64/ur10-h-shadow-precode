"""Synthetic cabinet/camera only, exercising the real YZ sampling owner and guard."""
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace
import math,threading,time,uuid
from unittest.mock import patch
import numpy as np
from h_group.common import ROOT,load_json,save_json
from h_group.batch import Context
from h_group.hardware import HardwareSession,NominalMotionOwner
from h_group.h2_runtime import H2Session,QueueMotionOwner
from h_group.streams import VisionWorker
from h_group.runner import run_trial
from sj_pretest.recorder import RobotStateRecorder
from sj_pretest.sources import FramePump
from sj_pretest.acquisition import CaptureEngine
from sj_pretest.workspace_guard import TCPWorkspaceGuard
from test_h2_pipeline import PathCabinet,Camera,Tracker,corners
from test_yz_revision import O,C,registration


class Cabinet(PathCabinet):
    def __init__(self):
        super().__init__();self.pose=np.array(O);self.control.setWatchdog=lambda _:True;self.control.kickWatchdog=lambda:True
        self.control.isProgramRunning=lambda:True
        self._sample_lock=threading.Lock();self._sample_slot=None;self._sample_value=None
        self.packet_period_ns=8_000_000
        self.receive.getTimestamp=lambda:self.sample()['timestamp']
        self.receive.getTCPOffset=lambda:[.02,-.01,.03,.1,-.2,.3]
        self.receive.getPayload=lambda:1.;self.receive.getPayloadCog=lambda:[0.,0.,0.]
        self.speed_override=None
        self.receive.getActualTCPSpeed=lambda:self.sample()['speed']
    def sample(self):
        # Model an actual receive buffer: timestamp, pose and speed all belong
        # to one 8 ms cabinet packet, not independently evaluated wall clocks.
        with self._sample_lock:
            slot=time.perf_counter_ns()//self.packet_period_ns
            if slot!=self._sample_slot:
                pose,speed=self.motion();self._sample_slot=slot
                self._sample_value=dict(timestamp=slot*self.packet_period_ns/1e9,pose=pose.tolist(),speed=list(self.speed_override) if self.speed_override is not None else speed.tolist())
            return self._sample_value
    def read_state(self):
        row=super().read_state();packet=self.sample();row.update(robot_timestamp_s=packet['timestamp'],actual_tcp_pose=packet['pose'],actual_tcp_speed=packet['speed'])
        return row


class Fixture:
    def __init__(self,directory):
        self.root=Path(directory);self.root.mkdir(parents=True,exist_ok=True);self.stack=ExitStack();self.devices=[];self.sessions=[]
        self.gate=self.root/'fake_gate';self.guard_dir=self.root/'fake_guard';self.guard_dir.mkdir()
        tx=registration(self.guard_dir)
        try:tx.preview();tx.commit(first_confirmed=True,second_confirmed=True)
        finally:tx.close()
        cfg=load_json(ROOT/'configs/h_yz_config.json');cfg['capture_check_s']=.15
        site=load_json(ROOT/'configs/h_yz_site.json');site['note']='SYNTHETIC YZ TEST ONLY';site['paths']['min_free_disk_gb']=.01
        site['camera'].update(expected_fps=100.,sensor_width=64,sensor_height=48)
        from test_h2_characteristics import cal
        calibration=cal();calibration.update(plane='YZ',base_axes=['Y','Z'],camera_serial='DA8770877',synthetic=True,test_only=True,
            G_visual_rows_robot_columns=[[.005,.001],[.0005,-.005]])
        calibration['image_settings']['resolution_wh']=[64,48]
        save_json(self.root/'site.json',site);save_json(self.root/'calibration.json',calibration);cfg['site_file']=str(self.root/'site.json');save_json(self.root/'config.json',cfg)
        self.context=Context(str(self.root/'config.json'),str(self.root/'calibration.json'),str(self.root/'runs'),cfg,site,calibration)
    def registration(self,batch):
        return dict(robot_model='UR10 CB3',polyscope='FAKE',installation='FAKE',safety_settings='FAKE',pose_basis='FAKE',
            active_tcp=[.02,-.01,.03,.1,-.2,.3],total_mass_kg=1.,cog_m=[0.,0.,0.],added_mass_kg=1. if batch=='B' else 0.,loaded=batch=='B',
            source='SYNTHETIC TEST ONLY',recorded_at='2026-12-03',placement_id='P',field_verified=True,allowed_command_mm_s=50.,allowed_acceleration_m_s2=1.8,
            camera_roi_offset_px=[0,0],camera_geometry_source='FAKE',clearance_verified=True,clearance_source='FAKE geometry ONLY')
    def __enter__(self):
        from test_yz_revision import Receiver
        from h_group.guard_registration import stationary_samples
        def origin(ip,cfg,stop):
            evidence=[];samples=stationary_samples(ip,cfg,stop,receiver_factory=lambda _:Receiver(O),diagnostic=evidence.append)
            state=samples[-1];state.synthetic=True;state.origin_receive_evidence=dict(evidence[-1],synthetic=True);return state
        self.stack.enter_context(patch('h_group.characteristic_batch.read_batch_origin',origin))
        def opened(s):
            self.sessions.append(s)
            s.reserve(self.gate);device=Cabinet();self.devices.append(device)
            owner=QueueMotionOwner if isinstance(s,H2Session) else NominalMotionOwner
            s.robot=owner(s.cache,s.signals,robot_factory=lambda:device,synthetic=True);s.robot.connect(require_control=True)
            guard=TCPWorkspaceGuard(self.guard_dir,robot_ip='TEST_YZ',radius_m=.1)
            s.robot.arm_workspace_guard(guard,trace_dir=s.art.root,on_trip=lambda reason:s.signals.fail('C_guard','YZ_runtime_fault',error=reason))
            s.robot.tcp_offset=tuple(device.receive.getTCPOffset());s.start_stop_worker();s.camera_serial='DA8770877'
            s.art.freeze('camera_identity.json',dict(actual_enumerated_serial='DA8770877',synthetic=True));s.art.freeze('TEST_ONLY.json',dict(synthetic=True,no_real_device=True))
            s.art.events.synthetic=True
            s.recorder=RobotStateRecorder(s.art.root/'robot_states.csv',s.robot,hz=125.,threaded=True,event_log=s.art.events).open()
            s.source=Camera();s.pump=FramePump(s.source);s.engine=CaptureEngine(s.config,s.pump,synthetic=True)
        def check(s):s.signals.phase='camera_check';s.capture('camera_check',duration=.15)
        self.stack.enter_context(patch.object(HardwareSession,'open',opened));self.stack.enter_context(patch.object(HardwareSession,'connection_check',check))
        self.stack.enter_context(patch('h_group.h2_runtime.ordered_corner_observation',corners))
        self.stack.enter_context(patch('h_group.characteristic_batch.ordered_corner_observation',corners))
        self.stack.enter_context(patch('h_group.h2_runtime.VisionWorker',lambda *a,**kw:VisionWorker(*a,**kw,tracker_factory=Tracker)))
        self.stack.enter_context(patch('h_group.session_gate.GATE_ROOT',self.gate));return self
    def __exit__(self,*args):
        try:
            for session in self.sessions:
                if not getattr(session,'_closed',False):
                    try:session.signals.stop.set();session.finish_stop()
                    finally:session.close()
        finally:self.stack.__exit__(*args)
    def entry(self,request,**kwargs):
        kwargs.setdefault('test_hooks',{}).update(tracker_factory=Tracker,session_gate_root=self.gate)
        return run_trial(request,**kwargs)
