"""Additional revised-plane checks; endpoints and all movements are synthetic."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import copy,json,math,subprocess,sys,tempfile,threading,time,unittest,uuid
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'tests'),str(ROOT)]
from h_group.common import load_json,save_json,StateCache
from h_group.runner import Signals
from h_group.configuration import Calibration
from h_group.plane_calibration import analyze_points,save_calibration
from h_group.guard_registration import GuardRegistration
from h_group.hardware import NominalMotionOwner
from h_group.h2_runtime import QueueMotionOwner
from h_group.queue_plan import make_plan,QueuePath,DispatchAuthority,admission_errors
from h_group.trajectory import NominalYRoundTrip
from sj_pretest.workspace_guard import TCPWorkspaceGuard
from test_yz_revision import O,C,Receiver,registration,state
from yz_fixtures import Cabinet,Fixture
OUT=ROOT/'validation/yz_revision';OUT.mkdir(parents=True,exist_ok=True)


class AdditionalYZ(unittest.TestCase):
    def test_15_nine_and_four_point_YZ_save_reload_and_reference_fingerprint(self):
        from test_r42_calibration import fixture
        from calibrate_xy import fit
        from h_group.frame_preflight import field_g
        receipts=[]
        with tempfile.TemporaryDirectory(dir=OUT) as folder:
            for kwargs in ({},{'perspective':True},{'noisy':True},{'poor':True}):
                session,_=fixture(**kwargs);session['metadata'].update(plane='YZ',base_axes=['Y','Z'],camera_serial='DA8770877')
                report=analyze_points(session)
                for name in ('G','perspective'):
                    if not report['models'][name]['computable']:continue
                    path,data=save_calibration(session,report,name,folder);cal=Calibration(load_json(path));cal.require_field('YZ')
                    self.assertIn('apparent_Z_error_on_static_Y_um',report['models'][name]);self.assertNotIn('apparent_Y_error_on_static_X_um',report['models'][name])
                    if name=='perspective':self.assertEqual(field_g(data,{},'YZ')[3],'same_session_auxiliary_G')
                    receipts.append(dict(kind=kwargs,model=name,valid=cal.valid,plane=data['plane']))
                changed=copy.deepcopy(session);changed['samples'][0]['marker_px'][0]+=.1
                with self.assertRaises(ValueError):save_calibration(changed,report,'G',folder)
            g=np.array([[1,.2],[.1,-1.]])
            common=dict(plane='YZ',camera_serial='DA8770877',date='TEST',placement_id='P',calibration_id='TEST4',visual_mm_per_pixel=.05,image_settings={'resolution_wh':[1936,1096]})
            pairs=[(0,0),(1000,0),(0,1000),(1000,1000)]
            data=fit(dict(common,samples=[dict(base_um=list(b),visual_shift_mm=(g@b/1000).tolist()) for b in pairs]));Calibration(data).require_field('YZ')
            np.testing.assert_allclose(Calibration(data).convert(None,marker_px=[24,-18],reference_px=[0,0]),[1000,1000],atol=1e-10)
            four=fit(dict(common,model='perspective',samples=[dict(base_um=list(b),marker_px=(np.array([500.,600.])+g@b/50).tolist()) for b in pairs]));Calibration(four).require_field('YZ')
            np.testing.assert_allclose(Calibration(four).convert(None,marker_px=[524,582],reference_px=[500,600]),[1000,1000],atol=1e-8)
            for change in (dict(plane='XY'),dict(camera_serial='WRONG'),dict(base_axes=['Z','Y'])):
                with self.assertRaises(ValueError):Calibration(dict(data,**change)).require_field('YZ')
            session,_=fixture();session['metadata'].update(plane='YZ',base_axes=['Y','Z'],camera_serial='DA8770877')
            for i,row in enumerate(session['samples']):row['marker_px']=[i,2*i]
            self.assertFalse(analyze_points(session)['models']['G']['computable'])
        save_json(OUT/'YZ_calibration_receipt.json',receipts)

    def test_16_registration_two_process_exclusion_version_cancel_write_failure_and_cleanup(self):
        with tempfile.TemporaryDirectory(dir=OUT) as folder:
            tx=registration(folder)
            try:
                tx.preview()
                code="import sys;sys.path.insert(0,sys.argv[1]);from h_group.session_gate import CabinetLease;CabinetLease('TEST_YZ',sys.argv[2],sys.argv[3]).acquire()"
                child=subprocess.run([sys.executable,'-B','-c',code,str(ROOT/'src'),folder,str(Path(folder)/'gate')],capture_output=True,text=True,encoding='utf-8',timeout=8)
                self.assertNotEqual(child.returncode,0);self.assertIn('RuntimeError',child.stderr)
                save_json(tx.path,dict(robot_ip='TEST_YZ',tcp_pose_m_rotvec_rad=list(C),version='CONCURRENT'))
                with self.assertRaises(ValueError):tx.commit(first_confirmed=True,second_confirmed=True)
                self.assertEqual(load_json(tx.path)['version'],'CONCURRENT')
            finally:tx.close()
            tx=registration(folder)
            try:
                tx.preview();original=tx.path.read_bytes();real_save=save_json
                def failed(path,value):
                    if Path(path)==tx.path:raise OSError('INJECTED atomic replacement failure')
                    return real_save(path,value)
                with patch('h_group.guard_registration.save_json',failed):
                    with self.assertRaises(OSError):tx.commit(first_confirmed=True,second_confirmed=True)
                self.assertEqual(tx.path.read_bytes(),original);self.assertEqual(load_json(tx.record_dir/'receipt.json')['status'],'prepared')
            finally:tx.close()
            tx=registration(folder)
            try:
                tx.preview();tx.stop.set()
                with self.assertRaises(InterruptedError):tx.commit(first_confirmed=True,second_confirmed=True)
                self.assertEqual(tx.path.read_bytes(),original)
            finally:tx.close()
            class Moving(Receiver):
                def getActualTCPSpeed(self):return [.003,0,0,0,0,0]
            tx=registration(folder);tx.receiver_factory=lambda _:Moving()
            try:
                with self.assertRaises(ValueError):tx.preview()
                self.assertEqual(load_json(tx.record_dir/'receive_evidence.json')[0]['status'],'rejected')
            finally:tx.close()
            class Unreleased(Receiver):
                def disconnect(self):pass
            tx=registration(folder);tx.receiver_factory=lambda _:Unreleased()
            with self.assertRaises(ValueError):tx.preview()
            tx.close();self.assertTrue(tx.lease.path.exists());self.assertEqual(load_json(tx.lease.path)['status'],'unresolved')
        save_json(OUT/'guard_failure_receipt.json',dict(synthetic=True,exclusion_two_process=True,write_failure_old_bytes_preserved=True,cancel_no_write=True,moving_rejected=True,unknown_release_retains_lock=True))

    def test_17_actual_C_sender_both_scales_all_72_commands(self):
        outputs=[]
        with tempfile.TemporaryDirectory(dir=OUT) as folder:
            tx=registration(folder)
            try:tx.preview();tx.commit(first_confirmed=True,second_confirmed=True)
            finally:tx.close()
            for scale in (1.,.7):
                actual=[]
                for batch in ('A','B'):
                    plan=make_plan(batch,plane='YZ',scale=scale);signals=Signals();signals.cfg=load_json(ROOT/'configs/h_yz_config.json')
                    dev=Cabinet();owner=QueueMotionOwner(StateCache(),signals,robot_factory=lambda:dev,synthetic=True);owner.connect(require_control=True)
                    owner.workspace_guard=TCPWorkspaceGuard(Path(folder),robot_ip='TEST_YZ',radius_m=.1);owner.workspace_guard_healthy=lambda:True
                    trace=Path(folder)/f'monitor_{scale}_{batch}';trace.mkdir()
                    owner.arm_workspace_guard(owner.workspace_guard,trace_dir=trace,on_trip=lambda reason:signals.request_fault('C_guard','test_monitor_fault',error=reason))
                    owner.fixed_origin=O;owner.authority=DispatchAuthority(plan,O,owner.session_id,signals.stop)
                    current={}
                    def intercepted(command,async_):
                        actual.append(dict(**current,command=copy.deepcopy(command),async_=async_));dev.pose=np.array(command[-1][:6]);dev.started=None;return True
                    dev.control.moveL=intercepted
                    try:
                        for row in plan.trials:
                            if row.static:continue
                            current.update(batch=batch,trial_id=row.trial_id,phase='main')
                            if row.family=='H1':
                                path=NominalYRoundTrip(O,row.name)
                                # H1 uses its exact restricted whitelist owner; same C sender.
                                h1=NominalMotionOwner(owner.cache,signals,robot_factory=lambda:dev,synthetic=True);h1.connect(require_control=True)
                                h1.workspace_guard=TCPWorkspaceGuard(Path(folder),robot_ip='TEST_YZ',radius_m=.1);h1.workspace_guard_healthy=lambda:True
                                trace=Path(folder)/f'monitor_{scale}_{batch}_{row.trial_id}';trace.mkdir()
                                h1.arm_workspace_guard(h1.workspace_guard,trace_dir=trace,on_trip=lambda reason:signals.request_fault('C_guard','test_monitor_fault',error=reason))
                                try:h1.validate_cartesian_path(path);h1.execute_nominal(path)
                                finally:h1.disconnect()
                            else:
                                path=QueuePath(plan,row.trial_id,O);owner.prepare_queue_path(path);owner.execute_queue_path(path)
                                if row.reset:
                                    current['phase']='reset';path=QueuePath(plan,row.trial_id,O,True);owner.prepare_queue_path(path);owner.execute_queue_path(path)
                            self.assertEqual(actual[-1]['command'],path.command())
                    finally:owner.disconnect()
                self.assertEqual(len(actual),72)
                self.assertEqual(sum(r['phase']=='reset' for r in actual),23)
                for row in actual:
                    self.assertTrue(row['async_'])
                    for w in row['command']:self.assertEqual(w[0],O[0]);self.assertEqual(w[3:6],list(O[3:]))
                outputs.append(dict(synthetic=True,scale=scale,origin=O,guard_center=C,actual_commands=actual))
        save_json(OUT/'actual_72_commands_both_scales.json',outputs)

    def test_18_plan_98_9_99_and_hard_faults_override_2mm_warning(self):
        with tempfile.TemporaryDirectory(dir=OUT) as folder:
            tx=registration(folder)
            try:tx.preview();tx.commit(first_confirmed=True,second_confirmed=True)
            finally:tx.close()
            for far,allowed in ((98.9,True),(99.,False)):
                start=(C[0],C[1]+(far-13)/1000,C[2],*C[3:]);dev=Cabinet();dev.pose=np.array(start)
                signals=Signals();signals.cfg=load_json(ROOT/'configs/h_yz_config.json');owner=QueueMotionOwner(StateCache(),signals,robot_factory=lambda:dev);owner.connect(require_control=True)
                owner.workspace_guard=TCPWorkspaceGuard(Path(folder),robot_ip='TEST_YZ',radius_m=.1);owner.workspace_guard_healthy=lambda:True
                path=QueuePath(make_plan('B',plane='YZ'),'B02',start)
                try:
                    if allowed:owner.prepare_queue_path(path)
                    else:
                        with self.assertRaises(Exception):owner.prepare_queue_path(path)
                finally:owner.disconnect()
        for kind in ('cancel','moving','unhealthy','rotation'):
            signals=Signals();signals.cfg=load_json(ROOT/'configs/h_yz_config.json');owner=NominalMotionOwner(StateCache(),signals,robot_factory=Cabinet)
            owner.workspace_guard=SimpleNamespace(check=lambda _:None);owner.workspace_guard_healthy=lambda:kind!='unhealthy';owner.controller_idle=lambda:kind!='moving'
            now=time.perf_counter();p=(O[0],O[1]+.002,*O[2:]);proof=state(now);final=state(now+1e-9,pose=p)
            if kind=='rotation':final=state(now+1e-9,pose=(*p[:3],p[3]+.01,*p[4:]))
            owner.read_state=lambda **_:final;owner._rest_proof=proof;owner._validated_start=final;owner._yz_first_displacement=None
            if kind=='cancel':signals.manual_stop()
            with self.assertRaises(Exception):owner.final_send_yz(O)
        save_json(OUT/'independent_boundaries_receipt.json',dict(plan_98_9_pass=True,plan_99_reject=True,two_mm_with_hard_fault_rejected=['cancel','moving','unhealthy','rotation']))

    def test_19_YZ_UI_profile_stop_label_and_camera_only_warmup(self):
        import tkinter as tk
        from h_group.ui import App,launch
        with patch('h_group.ui.tk.Tk',return_value=SimpleNamespace(mainloop=lambda:None)),patch('h_group.ui.App') as ctor:
            launch();self.assertEqual(ctor.call_args.kwargs,dict(runtime_plane='YZ',prewarm=False))
        root=tk.Tk();root.withdraw();app=App(root,runtime_plane='YZ',prewarm=False)
        try:
            self.assertEqual(app.config_relative,'configs/h_yz_config.json')
            self.assertIsNotNone(app.operator_home)
            self.assertEqual(app.notebook.select(),app.notebook.tabs()[0])
            self.assertEqual(app.stop_button.cget('text'),'受控停止 · 取消后续运动')
            self.assertEqual(app.stop_button.cget('style'),'Danger.TButton')
            with patch('h_group.calibration_capture.sample_camera',return_value=(dict(actual_camera_serial='DA8770877',resolution_wh=[1936,1096],valid_frames=12),None)) as sample:
                app.start_camera_warmup();app.worker.join(3);self.assertFalse(app.worker.is_alive());self.assertEqual(sample.call_count,1)
                self.assertEqual(app.relative_plans['A']['plane'],'YZ')
        finally:app.busy=False;app.on_close()


if __name__=='__main__':unittest.main(verbosity=2)
