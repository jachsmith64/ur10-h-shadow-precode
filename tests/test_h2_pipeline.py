"""Full A/B queue on fake hardware, original real-time recording windows."""
import csv,math,sys,tempfile,threading,time,unittest,uuid
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
from contextlib import ExitStack
from dataclasses import replace
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'tests')]
from h_group.common import load_json,save_json
from h_group.h2_runtime import H2Session,LightCapture,QueueMotionOwner
from h_group.hardware import HardwareSession,NominalMotionOwner
from h_group.characteristic_batch import CharacteristicRunner
from h_group.batch import Context
from h_group.streams import VisionWorker
from sj_pretest.recorder import RobotStateRecorder
from sj_pretest.sources import FramePump
from sj_pretest.acquisition import CaptureEngine
from test_h_core import FakeUR
from test_h2_characteristics import cal,ORIGIN
OUT=ROOT/'validation/h2/pipeline';OUT.mkdir(parents=True,exist_ok=True)

def synchronized(method):
    def call(self,*args,**kwargs):
        with self.lock:return method(self,*args,**kwargs)
    return call


class PathCabinet(FakeUR):
    def __init__(self):
        super().__init__();self.lock=threading.RLock();self.pose=np.array(ORIGIN);self.segments=[];self.started=None;self.commands=[];self.stops=[]
        self.receive.getActualQd=lambda:[0.]*6
        self.receive.getActualTCPSpeed=lambda:self.motion()[1].tolist()
        self.control.moveL=self.move;self.control.getAsyncOperationProgress=self.progress
        self.control.stopL=self.stop;self.motion_command_time=None
    @synchronized
    def move(self,commands,async_):
        self.pose=self.motion()[0];start=self.pose.copy();self.segments=[];total=0.
        for w in commands:
            end=np.array(w[:6]);duration=max(.08,np.linalg.norm(end[:3]-start[:3])/w[6])
            self.segments.append((total,duration,start.copy(),end.copy()));total+=duration;start=end
        self.commands.append(dict(host_ns=time.perf_counter_ns(),command=commands,async_=async_));self.started=time.perf_counter()
        return True
    @synchronized
    def motion(self):
        if self.started is None:return self.pose.copy(),np.zeros(6)
        t=time.perf_counter()-self.started
        for start_time,duration,a,b in self.segments:
            if t<start_time+duration:
                return a+(b-a)*max(0.,(t-start_time)/duration),(b-a)/duration
        return self.segments[-1][3].copy(),np.zeros(6)
    @synchronized
    def progress(self):
        return -1 if self.started is None or time.perf_counter()-self.started>sum(s[1] for s in self.segments)+.04 else 1
    @synchronized
    def stop(self,a):
        self.pose=self.motion()[0];self.started=None;self.stops.append(dict(host_ns=time.perf_counter_ns(),a=a));return True
    def read_state(self):
        r=super().read_state();r['actual_tcp_pose']=self.motion()[0].tolist();return r
    def disconnect(self):return dict(confirmed=True,interfaces={k:dict(confirmed=True,status='disconnected') for k in ('receive','control')})


class Camera:
    actual_camera_fps=100.;actual_camera_fps_source='SYNTHETIC PIPELINE FIXTURE'
    def __iter__(self):
        i=0
        while True:
            time.sleep(.01);i+=1
            yield SimpleNamespace(frame=np.zeros((48,64),np.uint8),frame_id=i,host_ns=time.perf_counter_ns(),camera_timestamp_raw=i)
    def __exit__(self,*_):pass


class Tracker:
    ref=None
    def process(self,*_):
        self.ref=True
        return dict(valid=True,shift_px=[0.,0.],shift_mm=[0.,0.],marker_px=[20.,20.],reference_marker_px=[20.,20.],quality=1.)


def corners(*_):
    return dict(valid=True,corners_px=[[20+c*2,15+r*2] for r in range(8) for c in range(11)],resolution_wh=[64,48],
        horizontal_spacing_px=2.,vertical_spacing_px=2.,visual_mm_per_pixel=.05)


class Pipeline(unittest.TestCase):
    def context(self,name):
        cfg=load_json(ROOT/'configs/h_config.json');cfg['capture_check_s']=.15
        site=load_json(ROOT/'configs/h_site.json');site['paths']['min_free_disk_gb']=.01
        site['note']='SYNTHETIC TEST ONLY: fake cabinet and fake camera, never scientific measurement'
        site['camera'].update(expected_fps=100.,sensor_width=64,sensor_height=48)
        data=cal();data['synthetic']=True;data['test_only']=True;data['image_settings']['resolution_wh']=[64,48];data['G_visual_rows_robot_columns']=[[.005,0],[0,.005]]
        folder=OUT/name;folder.mkdir(exist_ok=True)
        save_json(folder/'site.json',site);cfg['site_file']=str(folder/'site.json')
        save_json(folder/'cfg.json',cfg);save_json(folder/'cal.json',data)
        return Context(str(folder/'cfg.json'),str(folder/'cal.json'),str(folder),cfg,site,data)
    def fixture(self,context):
        devices=[];stack=ExitStack()
        gate=OUT/('fake_gate_'+uuid.uuid4().hex)
        def opened(s):
            device=PathCabinet();devices.append(device)
            s.reserve(gate)
            s.robot=(QueueMotionOwner if isinstance(s,H2Session) else NominalMotionOwner)(s.cache,s.signals,robot_factory=lambda:device)
            s.robot.connect(require_control=True);s.signals.dispatch_lock=s.robot._control_lock
            read=s.robot.read_state
            s.robot.read_state=lambda **kw:replace(read(**kw),synthetic=True)
            s.art.freeze('TEST_ONLY.json',dict(synthetic=True,source='fake camera/cabinet',scientific_data=False))
            s.art.events.synthetic=True
            s.robot.workspace_guard=SimpleNamespace(pose=ORIGIN,check=lambda _:None,close=lambda:None)
            s.robot.workspace_guard_healthy=lambda:True
            s.start_stop_worker();s.camera_serial='FAKE';s.art.freeze('camera_identity.json',dict(actual_enumerated_serial='FAKE'))
            s.recorder=RobotStateRecorder(s.art.root/'robot_states.csv',s.robot,hz=125.,threaded=True,event_log=s.art.events).open()
            s.pump=FramePump(Camera());s.engine=CaptureEngine(s.config,s.pump)
        def check(s):s.signals.phase='camera_check';s.capture('camera_check',duration=.15)
        stack.enter_context(patch.object(HardwareSession,'open',opened))
        stack.enter_context(patch.object(HardwareSession,'connection_check',check))
        stack.enter_context(patch('h_group.h2_runtime.ordered_corner_observation',corners))
        stack.enter_context(patch('h_group.characteristic_batch.ordered_corner_observation',corners))
        stack.enter_context(patch('h_group.h2_runtime.VisionWorker',lambda *a,**kw:VisionWorker(*a,**kw,tracker_factory=Tracker)))
        from h_group.runner import run_trial
        def entry(request,**kw):
            kw.setdefault('test_hooks',{})['tracker_factory']=Tracker
            return run_trial(request,**kw)
        return stack,devices,entry
    def registration(self,batch):
        return dict(robot_model='UR10 CB3',polyscope='FAKE',installation='FAKE',safety_settings='FAKE',pose_basis='FAKE',
            active_tcp=[0]*6,total_mass_kg=1.,cog_m=[0]*3,added_mass_kg=1. if batch=='B' else 0.,camera_roi_offset_px=[0,0],camera_geometry_source='FAKE',
            loaded=batch=='B',source='SYNTHETIC TEST ONLY',recorded_at='2026-12-02',placement_id='P',field_verified=True,
            allowed_command_mm_s=50.,allowed_acceleration_m_s2=1.8,allowed_observed_mm_s=75.)
    def test_19_full_A_B_original_windows_and_archives(self):
        receipts=[]
        for batch in ('A','B'):
            context=self.context('normal_'+batch);stack,devices,entry=self.fixture(context)
            with stack:
                runner=CharacteristicRunner(context,batch,self.registration(batch),task_entry=entry)
                runner.prepare();self.assertEqual(runner.summary['state'],'ready',runner.summary)
                self.assertEqual(sum(len(d.commands) for d in devices),0,'preflight/prepare sends motion')
                runner.approve();runner.run();self.assertEqual(runner.summary['state'],'completed',str(runner.summary.get('reason'))+' '+str(runner.summary.get('counts')))
                self.assertEqual(sum(len(d.commands) for d in devices),63 if batch=='A' else 9)
            for row in runner.summary['trials']:
                if row['planned']['family']=='H2':
                    root=Path(row['directory']);self.assertFalse(list(root.rglob('*.raw')))
                    save_json(root/'TEST_ONLY.json',dict(synthetic=True,source='fake camera/cabinet',scientific_data=False))
                    metadata=load_json(root/'metadata.json');timing=metadata['timing']
                    if not row['planned']['bands']:self.assertGreaterEqual(timing['static']['span_s'],8.)
                    else:
                        self.assertGreaterEqual(timing['pre_motion']['span_s'],1.5);self.assertGreaterEqual(timing['post_motion']['span_s'],2.)
                        self.assertGreaterEqual(timing['post_motion']['first_frame_ns'],timing['arrival_ns'])
                        if row['planned']['points'][-1]!=[0.,0.] and row['sent_reset']:
                            self.assertGreaterEqual(timing['reset']['start_ns'],timing['post_motion']['last_frame_ns'])
            receipts.append(dict(batch=batch,summary=runner.summary,moveL_count=sum(len(d.commands) for d in devices),
                actual_commands=[cmd for d in devices for cmd in d.commands],synthetic=True))
        save_json(OUT/'full_queue_receipt.json',receipts)
    def test_20_manual_stop_during_V_no_reset_or_next_and_real_ring(self):
        context=self.context('abort');stack,devices,entry=self.fixture(context);holder=[]
        with stack:
            runner=CharacteristicRunner(context,'B',self.registration('B'),task_entry=entry);runner.prepare();runner.approve();runner.precheck()
            session=runner.session;row=runner.plan.trials[4];folder=runner.root/'aborted_V'
            def cancel_at_send():
                deadline=time.monotonic()+10.
                while time.monotonic()<deadline:
                    if devices[-1].commands:runner.cancel();return
                    time.sleep(.002)
            canceller=threading.Thread(target=cancel_at_send);canceller.start()
            with self.assertRaises(Exception):session.run_h2(runner.plan,row,runner.origin,folder,context.calibration)
            canceller.join();self.assertEqual(sum(len(d.commands) for d in devices),1)
            health=load_json(folder/'capture_health.json');self.assertTrue(health['abnormal_coverage']);self.assertFalse(health['RAW_created'])
            self.assertFalse((folder/'reset_intent.json').exists())
            runner.close_session();save_json(OUT/'aborted_receipt.json',dict(root=str(folder),commands=devices[-1].commands,stops=devices[-1].stops,health=health,synthetic=True))


if __name__=='__main__':unittest.main(verbosity=2)
