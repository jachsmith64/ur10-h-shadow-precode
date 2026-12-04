"""Calibration math, actual image marker, camera-only UI and real R4 fake-device paths."""
import copy
import gc
import json
from pathlib import Path
from types import SimpleNamespace
from contextlib import contextmanager
import sys
import tempfile
import threading
import time
import tkinter as tk
import unittest
from unittest.mock import patch
import zipfile
import cv2
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'tests'),str(ROOT)]
from h_group.common import load_json,save_json
from h_group.configuration import Calibration
from h_group.plane_calibration import *
from h_group.calibration_capture import marker_observation,collect_packets,sample_camera,sample_images
from h_group.streams import VisionWorker,LatestFrameSlot,LatestResult
from h_group.runtime_sources import PracticeSource
from h_group.vision_backend.tracker import RetryC,Base
from h_group import batch
OUT=ROOT/'validation/r42';OUT.mkdir(parents=True,exist_ok=True)


def fixture(*,perspective=False,noisy=False,poor=False):
    points=grid_points();samples=[]
    h=np.array([[35.,3.,80.],[2.,30.,180.],[.004 if perspective else 0,.006 if perspective else 0,1.]])
    rng=np.random.default_rng(42)
    for row in points:
        xy=row['commanded_xy_mm'];pixel=project(h,xy)
        if poor:pixel=np.array([80+xy[0]*35,180+xy[1]*1e-8])
        if noisy:pixel=pixel+rng.normal(0,12,2)
        samples.append(dict(row,known_xy_mm=xy,actual_readable_xy_mm=None,marker_px=pixel.tolist(),
            known_source='名义指令',reference_basis='SYNTHETIC TEST ONLY',valid_frames=12,total_frames=12,
            scatter_px={'sample_std_xy':[.02,.03]},visual_mm_per_pixel=.03,
            operator_stationary_confirmed=True))
    return dict(metadata=dict(camera_serial='FAKE',placement_id='SYNTHETIC_TEST_ONLY',date='2026-12-01',
        tool_pose='synthetic constant Z/orientation',lens='synthetic',image_settings={'resolution_wh':[64,48],'roi':None}),
        planned_points=points,samples=samples,history=[dict(event='synthetic fixture')]),h


class R42Tests(unittest.TestCase):
    def setUp(self):
        gc.collect();self.temp=tempfile.TemporaryDirectory(dir=OUT);self.folder=Path(self.temp.name)
    def tearDown(self):self.temp.cleanup()
    def saved(self,session,model='G'):
        report=analyze_points(session);path,data=save_calibration(session,report,model,self.folder)
        return Calibration(load_json(path)),path,report,data

    def test_00_poor_precision_load_convert_real_hardware_verification_and_batch(self):
        import test_review_regression as reg
        from h_group.runner import run_trial
        from h_group.hardware import HardwareSession,NominalMotionOwner
        from sj_pretest.recorder import RobotStateRecorder
        from sj_pretest.sources import FramePump
        from sj_pretest.acquisition import CaptureEngine
        reports=[]
        for label in ('noisy','poor'):
            session,_=fixture(noisy=label=='noisy',poor=label=='poor');cal,path,report,_=self.saved(session)
            self.assertTrue(cal.valid)
            self.assertTrue(np.isfinite(cal.convert(None,marker_px=[90,180.00001],reference_px=[80,180])).all())
            if label=='noisy':self.assertGreater(max(report['models']['G']['fit']['rms_xy_um']),100)
            else:self.assertGreater(cal.condition_number,1e8)
            cfg=load_json(ROOT/'configs/h_config.json');cfg.update(static_baseline_s=.25,capture_check_s=.12,pre_motion_s=.10,post_motion_s=.13)
            cfg['motion_evidence'].update(stop_feedback_deadline_s=.25,stop_feedback_poll_s=.01)
            config=self.folder/(label+'_config.json');save_json(config,cfg)
            context=batch.field_context(str(config),str(path),str(self.folder/label))
            devices=[]
            class Tracker:
                ref=None
                def process(self,*_):
                    self.ref=True
                    return dict(valid=True,shift_px=[0,0],shift_mm=[0,0],marker_px=[80,180],reference_marker_px=[80,180],quality=1.)
            def open_fake(s):
                robot=reg.FakeMotion('r42_fixture');devices.append(robot)
                s.robot=NominalMotionOwner(s.cache,s.signals,robot_factory=lambda:robot);s.robot.connect(require_control=True)
                s.robot.workspace_guard=SimpleNamespace(pose=reg.START,check=lambda _:None,close=lambda:None);s.robot.workspace_guard_healthy=lambda:True
                s.start_stop_worker();s.recorder=RobotStateRecorder(s.art.root/'robot_states.csv',s.robot,hz=100.,threaded=True,event_log=s.art.events).open()
                s.camera_serial='FAKE';s.art.freeze('camera_identity.json',dict(actual_enumerated_serial='FAKE'))
                s.pump=FramePump(reg.FakeCamera(robot,'r42_fixture',threading.Event(),threading.Event()));s.engine=CaptureEngine(s.config,s.pump)
            def camera_check(s):s.signals.phase='camera_check';s.capture('camera_check',duration=cfg['capture_check_s'])
            def entry(request,**kw):return run_trial(request,**kw,test_hooks={'tracker_factory':Tracker})
            with patch.object(HardwareSession,'open',open_fake),patch.object(HardwareSession,'connection_check',camera_check),patch('h_group.session_gate.GATE_ROOT',self.folder/(label+'_gates')):
                first=batch.BatchRunner(context,('standard',),0,kind='verify',task_entry=entry,approved=True).run()
                self.assertEqual(first['state'],'waiting_review',first)
                proof=batch.reviewed_proof(first['runs'][0]['zip'],context)
                second=batch.BatchRunner(context,('gentle',),0,kind='batch',task_entry=entry,approved=True,proofs=[proof]).run()
                self.assertEqual(second['state'],'completed',second)
            self.assertEqual(len(devices),2);self.assertTrue(all(sum(c[0]=='nominal_moveL' for c in d.control.calls)==1 for d in devices))
            for result in (first,second):
                self.assertIsNotNone(result['calibration_accuracy']);self.assertEqual(result['calibration_model'],'G')
                with zipfile.ZipFile(result['runs'][0]['zip']) as z:
                    frozen=json.loads(z.read('frozen_calibration.json'));self.assertEqual(frozen['accuracy'],report)
                    text=z.read('vision_frames.csv').decode('utf-8-sig');self.assertIn('精度供参考',text)
            reports.append(dict(fixture_only=True,label=label,first=first,batch=second,accuracy=report))
        save_json(OUT/'poor_precision_actual_R4_paths.json',reports)

    def test_01_affine_axis_direction_units_and_legacy_semantics(self):
        session,h=fixture();cal,_,report,_=self.saved(session)
        self.assertEqual(report['recommended'],'G')
        a,b=[2.,.2],[8.,-.5]
        np.testing.assert_allclose(cal.convert([999,999],marker_px=project(h,b),reference_px=project(h,a)),(np.array(b)-a)*1000,atol=1e-8)
        legacy=Calibration(load_json(ROOT/'configs/h_offline_calibration.json'));g=np.asarray(legacy.data['G_visual_rows_robot_columns'])
        target=np.array([125.,-37.]);np.testing.assert_allclose(legacy.convert(g@target/1000),target,atol=1e-12)

    def test_02_perspective_normalizes_current_and_reference_independently(self):
        session,h=fixture(perspective=True);cal,_,report,_=self.saved(session,'perspective')
        self.assertTrue(cal.valid);self.assertEqual(report['recommended'],'perspective')
        a,b=[1.,-.3],[12.,.4];pa,pb=project(h,a),project(h,b)
        expected=(np.array(b)-a)*1000
        np.testing.assert_allclose(cal.convert(None,marker_px=pb,reference_px=pa),expected,atol=1e-7)
        np.testing.assert_allclose(cal.convert(None,marker_px=pb,reference_px=pb),[0,0],atol=0)
        self.assertIsNone(cal.convert([1,2]));self.assertIn('绝对像素',cal.last_conversion_reason)
        for name in ('G','perspective'):self.assertEqual(report['models'][name]['validation']['samples'],9)

    def test_03_independent_holdout_X_retest_repeat_and_reference_basis(self):
        session,h=fixture(perspective=True)
        for role,xy in [('holdout',[3.,.3]),('x_retest',[2.,0.]),('x_retest',[9.,0.]),('center_repeat',[6.5,0.]),('center_repeat',[6.5,0.])]:
            session['samples'].append(dict(point_id='extra_'+str(len(session['samples'])),role=role,known_xy_mm=xy,marker_px=project(h,xy).tolist(),known_source='独立基准',reference_basis='synthetic independent reference'))
        report=analyze_points(session);m=report['models']['perspective']
        self.assertEqual(report['fit_samples'],9);self.assertEqual(m['validation']['samples'],3)
        self.assertIn('independent',m['validation_method']);self.assertEqual(m['center_repeat']['samples'],2)
        self.assertEqual(len(m['apparent_Y_error_on_static_X_um']),2);self.assertEqual(len(report['independent_reference_basis']),5)
        save_json(OUT/'nine_point_accuracy_report_example.json',dict(fixture_only=True,session=session,report=report))

    def test_04_no_accuracy_threshold_or_small_determinant_lock_in_H(self):
        data=load_json(ROOT/'configs/h_offline_calibration.json')
        for matrix in ([[1,0],[0,1e-12]],[[1e-9,0],[0,1e-9]]):
            cal=Calibration(dict(data,G_visual_rows_robot_columns=matrix,max_condition=1))
            self.assertTrue(cal.valid);self.assertTrue(np.isfinite(cal.convert([.001,.002])).all())
        from h_group.a_mapping import inverse_probe_matrix,ProbeGains
        with self.assertRaises(RuntimeError):inverse_probe_matrix(ProbeGains(gain={'X':{'x':1,'y':0},'Y':{'x':0,'y':1e-12}}))

    def test_05_collinear_missing_and_singular_keep_points_without_truth(self):
        for rows in ([],[dict(point_id=f'P{i+1}',known_xy_mm=[i,0],marker_px=[i,2*i],known_source='RTDE读数') for i in range(9)]):
            session=dict(samples=rows);before=copy.deepcopy(session);report=analyze_points(session)
            self.assertEqual(session,before);self.assertIsNone(report['recommended'])
            self.assertTrue(all(not r['computable'] for r in report['models'].values()))
            with self.assertRaises(ValueError):save_calibration(session,report,'G',self.folder)
        session,_=fixture();session['samples'][0]['marker_px']=None;report=analyze_points(session)
        self.assertEqual(report['missing_points'][0]['point_id'],'P1');self.assertTrue(report['models']['G']['computable'])

    def test_06_undefined_projection_explains_missing_without_zero_fill(self):
        session,_=fixture(perspective=True);_,_,_,data=self.saved(session,'perspective')
        data['H_pixel_to_base_mm']=[[1,0,0],[0,1,0],[1,0,-1]];cal=Calibration(data)
        self.assertTrue(cal.valid);self.assertIsNone(cal.convert(None,marker_px=[1,2],reference_px=[0,0]))
        self.assertIn('分母',cal.last_conversion_reason)
        self.assertIsNotNone(cal.convert(None,marker_px=[2,2],reference_px=[0,0]))

    def test_07_saved_models_are_versions_and_samples_preserved(self):
        session,_=fixture();report=analyze_points(session)
        first,data=save_calibration(session,report,'G',self.folder)
        old=first.read_bytes();second,new=save_calibration(session,report,'perspective',self.folder,previous_path=first)
        self.assertNotEqual(data['calibration_id'],new['calibration_id']);self.assertEqual(old,first.read_bytes())
        self.assertEqual(new['raw_point_pairs'],session['samples']);self.assertEqual(new['previous_calibration_path'],str(first))

    def test_08_actual_image_sampling_and_runtime_marker_match(self):
        image=PracticeSource(.2).image;settings={'roi':[20,10,520,400]}
        observed=marker_observation(image,settings);self.assertTrue(observed['valid'])
        tracker=RetryC();tracker.coordinate_settings=settings;tracker.planar_mapping=True
        initial=tracker.process(image,0);self.assertTrue(initial['valid'])
        np.testing.assert_allclose(initial['marker_px'],observed['marker_px'],atol=.01)
        shifted=cv2.warpAffine(image,np.array([[1,0,2.],[0,1,1.]],np.float32),(560,420),borderMode=cv2.BORDER_REPLICATE)
        result=tracker.process(shifted,.01);self.assertTrue(result['valid'],result)
        np.testing.assert_allclose(np.asarray(result['marker_px'])-result['reference_marker_px'],[2.,1.],atol=.06)

    def test_09_camera_only_sampler_closes_and_never_opens_robot(self):
        events=[];stop=threading.Event()
        class Source:
            device_info=None
            def _device_serial(self,_):return 'FAKE'
            def __iter__(self):
                for i in range(3):yield SimpleNamespace(frame=np.zeros((48,64),np.uint8),frame_id=i,host_ns=i)
        @contextmanager
        def source(_):
            events.append('camera_open')
            try:yield Source()
            finally:events.append('camera_closed')
        detector=lambda *_:dict(valid=True,marker_px=[20.,10.],visual_mm_per_pixel=.03)
        with patch('h_group.runner.HardwareSession',side_effect=AssertionError('calibrator must not connect robot')):
            result,_=sample_camera({'camera':{'serial':'FAKE'}},{},stop,source_factory=source,detector=detector)
        self.assertEqual(events,['camera_open','camera_closed']);self.assertEqual(result['valid_frames'],3)
        self.assertEqual(result['scatter_px']['sample_std_xy'],[0,0]);self.assertEqual(result['actual_camera_serial'],'FAKE')

    def test_10_sampling_missing_and_cancelled_retains_observations(self):
        stop=threading.Event();packets=[SimpleNamespace(frame=np.zeros((48,64),np.uint8),frame_id=i) for i in range(4)]
        count=[0]
        def detector(*_):
            count[0]+=1
            if count[0]==2:stop.set()
            return dict(valid=False,marker_px=None,reason='missing')
        result,_=collect_packets(packets,{},stop,detector=detector)
        self.assertEqual(result['total_frames'],2);self.assertIsNone(result['marker_px']);self.assertTrue(result['cancelled'])
        self.assertEqual(len(result['frame_observations']),2)

    def test_11_stream_perspective_reference_reset_and_schema_values(self):
        session,_=fixture(perspective=True);cal,_,_,_=self.saved(session,'perspective')
        # VisionWorker must call H(current)-H(reference), ignoring relative shift_mm.
        cal.data['image_settings']['resolution_wh']=[64,48]
        number=[0]
        class Tracker:
            ref=None
            def __init__(self):number[0]+=1;self.anchor=[80+number[0],180]
            def process(self,*_):self.ref=True;return dict(valid=True,shift_px=[999,999],shift_mm=[999,999],marker_px=self.anchor,reference_marker_px=self.anchor)
        writer=SimpleNamespace(rows=[],write=lambda row:writer.rows.append(row));slot=LatestFrameSlot();latest=LatestResult();failures=[]
        worker=VisionWorker(slot,latest,cal,writer,'r42','practice',lambda *a,**kw:failures.append((a,kw)),tracker_factory=Tracker);worker.start()
        try:
            for i in range(2):
                if i:worker.new_reference()
                slot.publish(SimpleNamespace(frame=np.zeros((48,64),np.uint8),frame_id=i+1,host_ns=time.perf_counter_ns()),'test')
                deadline=time.monotonic()+2
                while len(writer.rows)<i+1 and time.monotonic()<deadline:time.sleep(.005)
            self.assertEqual(len(writer.rows),2);self.assertFalse(failures)
            for row in writer.rows:self.assertEqual((row['base_x_um'],row['base_y_um']),(0,0));self.assertIn('精度供参考',row['calibration_accuracy_note'])
            self.assertNotEqual(writer.rows[0]['reference_id'],writer.rows[1]['reference_id'])
            self.assertNotEqual(writer.rows[0]['reference_marker_x_px'],writer.rows[1]['reference_marker_x_px'])
        finally:worker.join()

    def test_12_coordinate_mismatch_only_missing_value_not_accuracy_gate(self):
        session,_=fixture();cal,_,_,_=self.saved(session)
        self.assertIsNone(cal.convert(None,marker_px=[90,180],reference_px=[80,180],image_shape=(420,560)))
        self.assertIn('分辨率',cal.last_conversion_reason)
        self.assertIsNotNone(cal.convert(None,marker_px=[9000,8000],reference_px=[80,180],image_shape=(48,64)))

    def test_13_new_marker_model_reports_scope_but_keeps_computable_values(self):
        base=Base();base.center=np.array([50.,50.]);base.scale=.03
        reference=np.array([[0.,0.],[100.,0.],[0.,100.],[100.,100.]])
        points=reference*1.01
        self.assertFalse(base.geometry(reference,points)['valid'])
        base.planar_mapping=True;result=base.geometry(reference,points)
        self.assertTrue(result['valid']);self.assertTrue(result['planar_scope_note']);self.assertTrue(np.isfinite(result['marker_px']).all())

    def test_14_wizard_nine_points_fits_saves_selects_and_does_not_start_trial(self):
        from h_group.calibration_wizard import CalibrationWizard
        root=tk.Tk();root.withdraw();selected=[];calls=[]
        app=SimpleNamespace(root=root,field_calibration=tk.StringVar(value='previous.json'),closing=False,
            status=tk.StringVar(),select_field_calibration=lambda p:selected.append(p),
            _set_busy=lambda v:calls.append(('busy',v)),refresh_field_status=lambda:None)
        wizard=CalibrationWizard(app);app.calibration_wizard=wizard;wizard.window.withdraw()
        try:
            session,h=fixture();wizard.vars['placement_id'].set('SYNTHETIC_TEST_ONLY');wizard.vars['tool_pose'].set('synthetic constant Z/orientation');wizard.vars['camera_serial'].set('FAKE');wizard.vars['resolution'].set('64,48')
            wizard.directory=self.folder/'wizard';wizard.register();self.assertEqual(len(wizard.plan),9)
            def sample(_site,_settings,_stop):
                row=session['samples'][len(wizard.session['samples'])]
                return dict(marker_px=row['marker_px'],valid_frames=12,total_frames=12,missing_frames=0,
                    visual_mm_per_pixel=.03,scatter_px={'sample_std_xy':[.02,.03]},resolution_wh=[64,48],actual_camera_serial='FAKE',frame_observations=[],acquisition='FAKE camera'),None
            wizard.camera_sampler=sample
            for _ in range(9):
                wizard.stationary.set(True);wizard.capture()
                deadline=time.monotonic()+2
                while wizard.worker is not None and time.monotonic()<deadline:root.update();time.sleep(.01)
                self.assertIsNone(wizard.worker)
            self.assertEqual(len(wizard.session['samples']),9);wizard.fit();self.assertTrue(wizard.report['models']['G']['computable'])
            with patch('h_group.calibration_wizard.ROOT',self.folder):wizard.save()
            self.assertEqual(len(selected),1);self.assertTrue(Path(selected[0]).is_file());self.assertIn(('busy',False),calls)
            data=load_json(selected[0]);self.assertEqual(len(data['raw_point_pairs']),9);self.assertIn('operator controlled',data['acquisition_method'])
            save_json(OUT/'wizard_nine_point_sample.json',dict(fixture_only=True,calibration=data))
        finally:
            if app.calibration_wizard:wizard.close()
            root.destroy()

    def test_15_initial_missing_calibration_guides_without_motion(self):
        from h_group.ui import App
        root=tk.Tk();root.withdraw();calls=[];app=App(root,task_entry=lambda *a,**kw:calls.append(True))
        try:
            app.field_calibration.set(str(ROOT/'configs/h_xy_calibration.json'))
            with patch('h_group.calibration_wizard.CalibrationWizard') as wizard:
                app.start_wizard('verify');self.assertEqual(wizard.call_count,1);self.assertTrue(wizard.call_args.kwargs['onboarding'])
            self.assertEqual(calls,[]);self.assertIsNone(app.worker)
            app.calibration_wizard=None;app._set_busy(False)
        finally:app._destroy_window()

    def test_16_missing_retest_not_filled_zero_and_metrics_eligibility_unchanged(self):
        session,_=fixture(noisy=True);report=analyze_points(session)
        for model in report['models'].values():self.assertEqual(model['center_repeat'],'未测');self.assertEqual(model['apparent_Y_error_on_static_X_um'],'未测')
        rows=[dict(band='standard',outcome='completed',calibration_info={'accuracy':report},reversal_window_y=dict(status='observed',comparison_eligible=True,peak_abs_um=123.))]
        self.assertEqual(batch.repeatability(rows)['standard']['valid_runs'],1)

    def test_17_stop_camera_wizard_waits_for_release_before_close(self):
        from h_group.calibration_wizard import CalibrationWizard
        root=tk.Tk();root.withdraw();events=[]
        app=SimpleNamespace(root=root,field_calibration=tk.StringVar(value='old'),closing=False,status=tk.StringVar(),_set_busy=lambda v:events.append(('busy',v)),refresh_field_status=lambda:None)
        def sampler(_site,_settings,stop):
            stop.wait(2);time.sleep(.04);events.append('camera_released')
            return dict(marker_px=None,valid_frames=0,total_frames=0,scatter_px={},resolution_wh=[64,48],frame_observations=[],cancelled=True),None
        wizard=CalibrationWizard(app,camera_sampler=sampler);app.calibration_wizard=wizard;wizard.window.withdraw()
        try:
            wizard.directory=self.folder/'closing';wizard.vars['placement_id'].set('TEST');wizard.vars['tool_pose'].set('TEST');wizard.register();wizard.stationary.set(True);wizard.capture();worker=wizard.worker;wizard.close()
            deadline=time.monotonic()+3
            while app.calibration_wizard is not None and time.monotonic()<deadline:root.update();time.sleep(.01)
            self.assertFalse(worker.is_alive());self.assertEqual(events,['camera_released',('busy',False)])
        finally:
            if app.calibration_wizard:wizard.close()
            root.destroy()

    def test_18_saved_undistortion_and_ROI_define_same_absolute_marker(self):
        image=PracticeSource(.2).image
        settings=dict(roi=[20,10,520,400],camera_matrix=[[800,0,280],[0,800,210],[0,0,1]],distortion=[.02,-.001,0,0,0],gaussian_blur_kernel=1)
        sampled=marker_observation(image,settings);self.assertTrue(sampled['valid'])
        tracker=RetryC();tracker.coordinate_settings=settings;tracker.planar_mapping=True
        tracked=tracker.process(image,0);self.assertTrue(tracked['valid'])
        np.testing.assert_allclose(sampled['marker_px'],tracked['marker_px'],atol=.01)

    def test_19_source_error_keeps_already_sampled_coordinates(self):
        def packets():
            for i in range(2):yield SimpleNamespace(frame=np.zeros((48,64),np.uint8),frame_id=i)
            raise OSError('FAKE camera read failure')
        result,_=collect_packets(packets(),{},threading.Event(),detector=lambda *_:dict(valid=True,marker_px=[3.,4.],visual_mm_per_pixel=.03))
        self.assertEqual(result['valid_frames'],2);self.assertEqual(result['marker_px'],[3.,4.]);self.assertEqual(len(result['frame_observations']),2)
        self.assertIn('FAKE camera read failure',result['acquisition_error'])


if __name__=='__main__':unittest.main()
