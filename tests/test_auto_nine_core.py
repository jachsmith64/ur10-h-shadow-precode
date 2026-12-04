"""Targeted synthetic calibration and C handoff checks; never load device SDKs."""
from pathlib import Path
from types import SimpleNamespace
from contextlib import contextmanager
from unittest.mock import patch
import copy,json,sys,threading,time,unittest,uuid
import cv2,numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'tests')]
from h_group.common import StateCache,load_json,save_json,sha_file
from h_group.automatic_calibration import AutomaticCalibration,CalibrationSession,CalibrationMotionOwner,CalibrationPath,camera_precheck,field_view,SNAKE
from h_group.hardware import HardwareSession,NominalMotionOwner
from h_group.h2_runtime import QueueArtifacts
from h_group.runner import Signals
from h_group.trajectory import NominalYRoundTrip
from h_group.calibration_selection import select_field_calibration_file
from h_group.calibration_capture import ordered_corner_observation
from sj_pretest.sources import FramePump
from sj_pretest.recorder import RobotStateRecorder
from sj_pretest.workspace_guard import TCPWorkspaceGuard
from yz_fixtures import Fixture,Cabinet
from test_yz_revision import O
OUT=ROOT/'validation/auto_nine_grouped';OUT.mkdir(exist_ok=True,parents=True)
MAPPING=np.array([[6.,1.5],[-1.2,5.]])

class QuickCabinet(Cabinet):
    frozen=False
    def move(self,commands,async_):
        result=super().move(commands,async_)
        adjusted=[]
        for start,duration,a,b in self.segments:
            b=b.copy();b[1]+=(b[1]-O[1])*.002;b[2]-=(b[2]-O[2])*.001
            adjusted.append((start*.03,max(.1,duration*.03),a,b))
        # Recompute start offsets because each duration is independently bounded.
        elapsed=0.;self.segments=[]
        for _,duration,a,b in adjusted:self.segments.append((elapsed,duration,a,b));elapsed+=duration
        return result
    def motion(self):
        if self.frozen:return np.asarray(O),np.zeros(6)
        return super().motion()

class CalibrationFixture(Fixture):
    def __init__(self,folder,*,actual_detector=False):
        super().__init__(folder);self.actual_detector=actual_detector;self.serial='DA8770877';self.drop=False
        self.context.site['camera'].update(sensor_width=512,sensor_height=512)
        save_json(self.root/'site.json',self.context.site)
    def pose(self):return self.devices[-1].sample()['pose'] if self.devices else O
    def observation(self,image,settings):
        if self.drop:return dict(valid=False,reason='INJECTED missing board',marker_px=None)
        if self.actual_detector:return ordered_corner_observation(image,settings)
        shift=MAPPING@((np.asarray(self.pose())-O)[[1,2]]*1000);marker=np.array([180.,180.])+shift
        pts=[[marker[0]+(c-1)*12,marker[1]+(r-1)*12] for r in range(8) for c in range(11)]
        return dict(valid=True,corners_px=pts,marker_px=marker.tolist(),horizontal_spacing_px=12.,vertical_spacing_px=12.,visual_mm_per_pixel=.25,resolution_wh=[512,512])
    def image(self):
        image=np.full((512,512),160,np.uint8)
        for r in range(9):
            for c in range(12):image[156+r*12:156+(r+1)*12,156+c*12:156+(c+1)*12]=240 if (r+c)%2 else 20
        shift=MAPPING@((np.asarray(self.pose())-O)[[1,2]]*1000)
        return cv2.warpAffine(image,np.array([[1,0,shift[0]],[0,1,shift[1]]],float),(512,512),borderValue=160)
    @contextmanager
    def source(self,site):
        fixture=self
        class Camera:
            device_info=None
            def _device_serial(self,_):return fixture.serial
            def __iter__(self):
                i=0
                while True:
                    time.sleep(.01);i+=1
                    yield SimpleNamespace(frame=fixture.image(),frame_id=i,host_ns=time.perf_counter_ns(),camera_timestamp_raw=i)
            def __exit__(self,*_):pass
        yield Camera()
    def __enter__(self):
        super().__enter__();fixture=self
        def opened(session):
            self.sessions.append(session);session.reserve(self.gate);device=QuickCabinet();self.devices.append(device)
            cls=getattr(session,'owner_factory',NominalMotionOwner)
            session.robot=cls(session.cache,session.signals,robot_factory=lambda:device,synthetic=True);session.robot.connect(require_control=True)
            guard=TCPWorkspaceGuard(self.guard_dir,robot_ip='TEST_YZ',radius_m=.1)
            session.robot.arm_workspace_guard(guard,trace_dir=session.art.root,on_trip=lambda reason:session.signals.request_fault('C_guard','synthetic_guard_fault',error=reason))
            session.robot.tcp_offset=tuple(device.receive.getTCPOffset());session.start_stop_worker();session.camera_serial=self.serial
            session.recorder=RobotStateRecorder(session.art.root/'robot_states.csv',session.robot,hz=125.,threaded=True,event_log=session.art.events).open()
            self.cm=self.source(self.context.site);session.source=self.cm.__enter__();session.pump=FramePump(session.source)
        self.stack.enter_context(patch.object(HardwareSession,'open',opened));return self
    def runner(self,notify=lambda *_:None):
        from h_group.characteristic_batch import read_batch_origin
        return AutomaticCalibration(self.context.cfg,self.context.site,self.registration('A'),storage_root=self.root,
            origin_reader=read_batch_origin,detector=self.observation,notify=notify,
            camera_check=lambda site,stop:camera_precheck(site,stop,source_factory=self.source,detector=self.observation))

class AutomaticNineTests(unittest.TestCase):
    def folder(self,name):return OUT/(name+'_'+uuid.uuid4().hex[:8])
    def test_01_no_existing_calibration_actual_positions_auto_select_and_return(self):
        with CalibrationFixture(self.folder('normal')) as f:
            self.assertFalse((f.root/'calibrations/selected.json').exists());runner=f.runner();result=runner.run()
            self.assertEqual(result['state'],'completed',result.get('reason'));self.assertTrue(result['automatically_selected'])
            pairs=load_json(result['calibration_path'])['raw_point_pairs'];self.assertEqual([p['point_id'] for p in pairs],list(SNAKE))
            self.assertTrue(any(np.linalg.norm(np.asarray(r['known_xy_mm'])-r['commanded_xy_mm'])>.001 for r in pairs[1:]))
            for row in pairs:
                expected=(np.asarray(row['actual_tcp_pose_m_rotvec_rad'])-pairs[0]['actual_tcp_pose_m_rotvec_rad'])[[1,2]]*1000
                np.testing.assert_allclose(row['known_xy_mm'],expected)
                self.assertGreaterEqual(row['valid_frames'],3);self.assertTrue(row['rtde_image_pairs']);self.assertTrue(row['synthetic'])
            self.assertEqual(len(f.devices[0].commands),20);self.assertLess(np.linalg.norm(np.asarray(f.pose())[:3]-O[:3]),.0001)
            self.assertTrue(all(w[0]==O[0] and w[3:6]==list(O[3:]) and w[-1]==0 for command in f.devices[0].commands for w in command['command']))
            save_json(OUT/'automatic_nine_success.json',dict(synthetic=True,result=result,samples=pairs,motions=runner.data['motion_records'],single_Control_owner=True))
    def test_02_real_E_corner_detector_on_synthetic_camera(self):
        with CalibrationFixture(self.folder('E_detector'),actual_detector=True) as f:
            runner=f.runner();result=runner.run();self.assertEqual(result['state'],'completed',result.get('reason'))
            save_json(OUT/'E_detector_automatic_nine.json',dict(synthetic=True,detector='existing E ordered_corner_observation',result=result,fit_samples=len(runner.data['samples'])))
    def test_03_missing_board_preserves_previous_and_sends_no_return(self):
        with CalibrationFixture(self.folder('drop')) as f:
            select_field_calibration_file(f.context.calibration_path,root=f.root,plane='YZ');before=(f.root/'calibrations/selected.json').read_bytes()
            runner=None
            def notify(kind,value):
                if kind=='auto_cal_progress' and value.get('completed_points')==4:f.drop=True
            runner=f.runner(notify);result=runner.run();self.assertEqual(result['state'],'failed');self.assertEqual(len(runner.data['samples']),4)
            self.assertEqual((f.root/'calibrations/selected.json').read_bytes(),before);self.assertFalse(any(m['phase']=='return' for m in runner.data['motion_records']))
            save_json(OUT/'drop_partial_progress.json',dict(synthetic=True,result=result,samples=runner.data['samples'],motions=runner.data['motion_records']))
    def test_04_wrong_camera_before_Control(self):
        with CalibrationFixture(self.folder('wrong_camera')) as f:
            f.serial='WRONG';result=f.runner().run();self.assertEqual(result['state'],'failed');self.assertEqual(len(f.devices),0)
            save_json(OUT/'wrong_camera.json',dict(synthetic=True,result=result,Control_owners_created=0,moves=0))
    def test_05_fifth_point_stop_cancels_tail_and_return(self):
        with CalibrationFixture(self.folder('point5_stop')) as f:
            select_field_calibration_file(f.context.calibration_path,root=f.root,plane='YZ');before=(f.root/'calibrations/selected.json').read_bytes();runner=None
            def notify(kind,value):
                if kind=='auto_cal_progress' and value.get('completed_points')==5:runner.cancel()
            runner=f.runner(notify);result=runner.run();self.assertEqual(result['state'],'aborted',result.get('reason'))
            self.assertEqual(len(runner.data['samples']),5);self.assertFalse(any(m['phase']=='return' for m in runner.data['motion_records']))
            self.assertEqual((f.root/'calibrations/selected.json').read_bytes(),before)
            save_json(OUT/'point5_stop.json',dict(synthetic=True,result=result,motions=runner.data['motion_records'],samples=runner.data['samples']))
    def test_06_stale_actual_pose_cannot_become_a_calibration_pair(self):
        with CalibrationFixture(self.folder('frozen_pose')) as f:
            runner=f.runner();original=runner.stationary_sample
            def sample(*args,**kw):
                result=original(*args,**kw)
                if args[0]=='P1':f.devices[-1].frozen=True
                return result
            runner.stationary_sample=sample
            with patch.object(CalibrationPath,'timeout_s',lambda *a:.35):result=runner.run()
            self.assertEqual(result['state'],'failed');self.assertEqual(len(runner.data['samples']),1);self.assertFalse((f.root/'calibrations/selected.json').exists())
            save_json(OUT/'unchanged_actual_pose.json',dict(synthetic=True,result=result,moves=len(f.devices[-1].commands),partial_samples=runner.data['samples']))

    def test_stationary_sample_discards_timestamp_jitter_and_speed_spike_in_same_round(self):
        with CalibrationFixture(self.folder('frame_jitter')) as f:
            runner = f.runner()
            runner.origin = O
            runner.settings = {'resolution_wh':[512,512]}
            cfg = f.context.cfg['motion_evidence']
            frame_id = 0

            class Pump:
                def clear_buffer(self):
                    pass

                def __next__(self):
                    nonlocal frame_id
                    frame_id += 1
                    return SimpleNamespace(frame=np.zeros((512,512),np.uint8), frame_id=frame_id, host_ns=time.perf_counter_ns())

            def read_state():
                return SimpleNamespace(host_ns=time.perf_counter_ns() + (150_000_000 if frame_id == 1 else 0),
                    actual_tcp_speed=(.003 if frame_id == 2 else 0., 0., 0., 0., 0., 0.),
                    actual_qd_rad_s=(0.,)*6, actual_tcp_pose=O, robot_timestamp_s=frame_id * .008)

            runner.session = SimpleNamespace(pump=Pump(), robot=SimpleNamespace(cfg=cfg, check_start=lambda _:None,
                controller_idle=lambda:True, read_state=read_state, synthetic=True))
            row = runner.stationary_sample('P1', O)
            self.assertEqual([r['frame_id'] for r in row['rtde_image_pairs']], [3,4,5,6,7])
            self.assertEqual(row['capture_attempts'], [dict(valid_frames=5,
                discarded=dict(before_window=0,timestamp_gap=1,not_stationary=1), acquisition_error=None)])

    def test_short_probe_accepts_fresh_idle_at_point_fifteen_mm_displacement(self):
        with CalibrationFixture(self.folder('probe_tolerance')) as f:
            runner = f.runner()
            target = list(O);target[1] += .0005
            actual = list(O);actual[1] += .00015
            path = CalibrationPath(O,tuple(target),0,'probe_Y','synthetic')
            state = SimpleNamespace(actual_tcp_pose=actual,host_ns=20,robot_timestamp_s=2.)
            owner = SimpleNamespace(send_ns=10,last_start_check={'robot_timestamp_s':1.,'instant_displacement':{'final_pose':O}},
                execute_calibration=lambda _:None, read_state=lambda:state, async_progress=lambda:-1, check_start=lambda _:state)
            runner.session = SimpleNamespace(robot=owner,recorder=SimpleNamespace(mark=lambda **_:None))
            runner.move(path)
            self.assertEqual(runner.data['motion_records'][0]['actual_end_pose'], actual)

    def test_legacy_distortion_warning_keeps_real_frame_margin_hard(self):
        with CalibrationFixture(self.folder('legacy_mask')) as f:
            observation = f.observation(None,{})
            settings = dict(resolution_wh=[512,512],camera_matrix=[[100.,0.,256.],[0.,100.,256.],[0.,0.,1.]],distortion=[1.,0.,0.,0.,0.])
            invalid_map = np.full((512,512),-1.,np.float32)
            with patch('h_group.automatic_calibration.cv2.initUndistortRectifyMap',return_value=(invalid_map,invalid_map)):
                view = field_view(observation,settings,[])
                self.assertGreater(view['minimum_margin_px'],0)
                self.assertIn('旧去畸变掩码',view['warnings'][0])
                with self.assertRaisesRegex(RuntimeError,'图框余量'):
                    field_view(observation,settings,[[400.,0.]])
            settings['camera_matrix_resolution_wh']=[1024,1024]
            self.assertIn('与实际帧不匹配',field_view(observation,settings,[])['warnings'][0])

class StopHandoffTests(unittest.TestCase):
    def test_07_H1_three_stop_timings_same_sole_owner(self):
        receipts=[]
        for case in ('before_final_check','after_last_check_before_commit','after_command_accepted'):
            with CalibrationFixture(OUT/(case+'_'+uuid.uuid4().hex[:8])) as f:
                signals=Signals();signals.cfg=f.context.cfg;root=f.root/'H1_handoff';s=HardwareSession(f.context.site,QueueArtifacts(root),signals,StateCache(),lambda *_:None);s.open();owner=s.robot
                path=NominalYRoundTrip(O);owner.validate_cartesian_path(path);ready=threading.Event();resume=threading.Event();original=owner._H_pre_send_check;cancel_check=owner._H_cancel_check
                def final(expected):
                    if case=='before_final_check':signals.manual_stop()
                    original(expected);owner._test_final_checked=True
                owner._H_pre_send_check=final
                if case=='after_last_check_before_commit':
                    def checked():
                        cancel_check()
                        if getattr(owner,'_test_final_checked',False) and not ready.is_set():ready.set();resume.wait(.08)
                    owner._H_cancel_check=checked
                elif case=='after_command_accepted':
                    move=f.devices[-1].control.moveL
                    def accepted(command,async_):
                        result=move(command,async_);ready.set();resume.wait(.08);return result
                    f.devices[-1].control.moveL=accepted
                def press():
                    if ready.wait(2):
                        signals.manual_stop();deadline=time.monotonic()+.05
                        while not getattr(s,'stop_thread_woke_ns',None) and time.monotonic()<deadline:time.sleep(.001)
                        resume.set()
                thread=threading.Thread(target=press);thread.start()
                try:
                    try:owner.execute_nominal(path)
                    except (InterruptedError,RuntimeError):pass
                    thread.join(2);resume.set();report=s.finish_stop();s.close()
                    commands=len(f.devices[-1].commands);stops=f.devices[-1].stops
                    if case=='before_final_check':self.assertEqual(commands,0)
                    else:self.assertEqual(commands,1);self.assertEqual([x['a'] for x in stops],[2.]);self.assertTrue(report['stop_required'])
                    receipts.append(dict(case=case,synthetic=True,commands=commands,stops=stops,stop_report=report,Control_owners=1))
                finally:resume.set();thread.join(2);s.close()
        save_json(OUT/'H1_three_handoffs.json',receipts)

if __name__=='__main__':unittest.main()
