"""R4.1 UI/scheduler adversarial fixtures. No device SDK or network allowed."""
import copy
import gc
from dataclasses import asdict, replace
from pathlib import Path
from types import SimpleNamespace
import json
import sys
import tempfile
import threading
import time
import tkinter as tk
import unittest
from unittest.mock import patch
import zipfile

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'tests'),str(ROOT)]
from h_group import batch
from h_group.common import load_json,save_json
from h_group.runner import Signals
from h_group.trajectory import NominalXRoundTrip
from h_group.ui import App,MODES
OUT=ROOT/'validation/r41';OUT.mkdir(parents=True,exist_ok=True)


def frozen(root,request,context):
    root.mkdir(parents=True,exist_ok=True)
    values={'request.json':asdict(request),'frozen_h_config.json':context.cfg,
            'frozen_calibration.json':context.calibration,'frozen_site_source.json':context.site,
            'camera_identity.json':{'actual_enumerated_serial':context.calibration['camera_serial']},
            'trajectory.json':NominalXRoundTrip([.3,-.1,.5,0,3.14,0],request.band).to_dict()}
    for name,data in values.items():save_json(root/name,data)


class FakeTask:
    def __init__(self,context,outcomes=(),warnings=False,no_zip=False,hook=None):
        self.context=context;self.outcomes=outcomes;self.warnings=warnings
        self.no_zip=no_zip;self.hook=hook;self.calls=[];self.confirms=[];self.in_flight=0;self.max_in_flight=0
    def __call__(self,request,*,signals,confirm):
        i=len(self.calls);self.calls.append((request,signals));self.in_flight+=1
        self.max_in_flight=max(self.max_in_flight,self.in_flight)
        try:
            root=Path(request.output_root)/('fixture_'+str(i)+'_'+str(time.perf_counter_ns()))
            frozen(root,request,self.context);signals.art=SimpleNamespace(root=root,run_id=root.name,event=lambda *a,**kw:None,freeze_trigger=lambda *_:None,last_tick=None)
            signals.phase='pre_motion'
            if not request.capture_only:self.confirms.append(confirm('opaque, deliberately unparsed prompt'))
            if self.hook:self.hook(i,request,signals,confirm)
            outcome=self.outcomes[i] if i<len(self.outcomes) else 'completed'
            if signals.stop.is_set():outcome='aborted'
            stop=dict(run_id=root.name,mode='hardware',capture_only=request.capture_only,outcome=outcome,
                      band=request.band,correction_sent=False,
                      first_trigger=None if outcome=='completed' else dict(module='fixture',condition_code='stop_feedback_missing',phase='stopping',exception_original='FAKE'),
                      warnings=[dict(code='fixture_warning',phase='stopping')] if self.warnings else [])
            save_json(root/'stop_summary.json',stop)
            save_json(root/'metrics.json',{'reversal_window_y':dict(status='observed',comparison_eligible=i!=1,peak_abs_um=10+i)})
            cleanup=dict(allowed=not self.warnings,remaining=['fixture RAW retained'] if self.warnings else [],errors=[])
            save_json(root/'raw_cleanup_receipt.json',cleanup)
            (root/'events.jsonl').write_text('{"fixture":true}\n',encoding='utf-8')
            if outcome=='exception':raise RuntimeError('fixture task threw after creating evidence')
            path=root/f'H_fixture_{request.band}_{outcome}.zip'
            if not self.no_zip:
                with zipfile.ZipFile(path,'w') as archive:
                    for p in root.glob('*.json'):archive.write(p,p.name)
            result=dict(run_id=root.name,directory=str(root),zip=None if self.no_zip else str(path),outcome=outcome,
                        warnings=stop['warnings'],raw_cleanup=cleanup)
            signals.phase='finished';signals.notify('finished',result)
            return result
        finally:self.in_flight-=1


class R41Tests(unittest.TestCase):
    def setUp(self):
        gc.collect()  # release destroyed Tk roots on the main thread before any worker starts
        self.tmp=tempfile.TemporaryDirectory(dir=OUT);self.root=Path(self.tmp.name)
        cal=load_json(ROOT/'configs/h_offline_calibration.json')
        cal.update(kind='field',camera_serial='FAKE',placement_id='R41_FIXTURE',date='2026-12-01')
        self.cal=self.root/'field.json';save_json(self.cal,cal)
        self.context=batch.field_context('configs/h_config.json',str(self.cal),str(self.root/'runs'))
        self.patches=[patch('h_group.batch.blocked_reason',return_value=None),patch('h_group.ui.blocked_reason',return_value=None)]
        for p in self.patches:p.start()
    def tearDown(self):
        for p in reversed(self.patches):p.stop()
        self.tmp.cleanup()
    def proof(self):
        task=FakeTask(self.context);request=self.context.request('standard');s=Signals()
        result=task(request,signals=s,confirm=lambda _:True)
        return batch.reviewed_proof(result['zip'],self.context)
    def runner(self,bands=('standard','gentle'),*,kind='verify',task=None,delay=0,notify=lambda *_:None,approved=True):
        return batch.BatchRunner(self.context,bands,delay,kind=kind,task_entry=task or FakeTask(self.context),
                                 approved=approved,proofs=[self.proof()] if kind=='batch' else [],notify=notify)
    def test_01_plan_validation_and_unequal_alternation(self):
        self.assertEqual(batch.plan_runs('3','1','0')[0],('standard','gentle','standard','standard'))
        self.assertEqual(len(batch.plan_runs(5,5,5)[0]),10)
        for values in [(-1,2,0),(1.5,2,0),(0,0,5),(1,1,'nan'),(1,1,'inf'),(1,1,-.1),(True,0,0)]:
            with self.subTest(values=values),self.assertRaises((ValueError,TypeError)):batch.plan_runs(*values)
    def test_02_proof_requires_completed_nominal_same_cabinet_and_calibration(self):
        proof=self.proof();self.assertEqual(proof['controller'],self.context.ip)
        for changed in [dict(mode='practice'),dict(capture_only=True),dict(outcome='failed')]:
            with zipfile.ZipFile(proof['zip']) as z:files={n:z.read(n) for n in z.namelist()}
            summary=json.loads(files['stop_summary.json']);summary.update(changed);files['stop_summary.json']=json.dumps(summary).encode()
            bad=self.root/(next(iter(changed))+'.zip')
            with zipfile.ZipFile(bad,'w') as z:
                for n,data in files.items():z.writestr(n,data)
            with self.assertRaises(ValueError):batch.reviewed_proof(bad,self.context)
        changed=copy.deepcopy(self.context.calibration);changed['calibration_id']='other'
        with self.assertRaises(ValueError):batch.reviewed_proof(proof['zip'],replace(self.context,calibration=changed))
        site=copy.deepcopy(self.context.site);site['robot']['ip']='other'
        with self.assertRaises(ValueError):batch.reviewed_proof(proof['zip'],replace(self.context,site=site))
    def test_03_default_single_and_dual_verification_stop_for_review(self):
        for bands in [('standard',),('standard','gentle')]:
            task=FakeTask(self.context);runner=self.runner(bands,task=task);summary=runner.run()
            self.assertEqual(len(task.calls),len(bands));self.assertEqual(summary['state'],'waiting_review')
            self.assertEqual(task.confirms,[True]*len(bands));self.assertEqual(task.max_in_flight,1)
            self.assertEqual(len({r['zip'] for r in summary['runs']}),len(bands))
    def test_04_alternating_warning_batch_counts_and_existing_metric_only(self):
        bands,_=batch.plan_runs(2,1,0);task=FakeTask(self.context,warnings=True)
        summary=self.runner(bands,kind='batch',task=task).run()
        self.assertEqual([r.band for r,_ in task.calls],list(bands));self.assertEqual(task.confirms,[True]*3)
        self.assertEqual(summary['counts'],dict(planned=3,started=3,completed=3,with_warnings=3,not_started=0))
        self.assertTrue(all(not r['raw_cleanup']['allowed'] and r['raw_cleanup']['remaining'] for r in summary['runs']))
        self.assertEqual(summary['repeatability']['standard'],dict(valid_runs=2,mean_um=11,sample_std_um=2**.5))
        self.assertEqual(summary['repeatability']['gentle'],dict(valid_runs=0,mean_um=None,sample_std_um=None))
        save_json(OUT/'normal_batch_summary_example.json',dict(fixture_only=True,**summary))
    def test_05_failure_abort_exception_and_no_zip_cancel_remainder(self):
        for outcome in ('failed','aborted','exception'):
            for no_zip in (False,True):
                with self.subTest(outcome=outcome,no_zip=no_zip):
                    task=FakeTask(self.context,outcomes=[outcome],no_zip=no_zip)
                    summary=self.runner(task=task).run();row=summary['runs'][0]
                    self.assertEqual(len(task.calls),1);self.assertEqual(summary['counts']['not_started'],1)
                    self.assertEqual(summary['state'],'halted');self.assertTrue(row['directory'])
                    if no_zip or outcome=='exception':self.assertIsNone(row['zip']);self.assertTrue(row['fallback_files'])
                    else:self.assertTrue(Path(row['zip']).is_file())
                    if outcome=='failed' and not no_zip:save_json(OUT/'halted_batch_summary_example.json',dict(fixture_only=True,**summary))
    def test_06_lock_before_and_after_actual_return_halts(self):
        for reasons,wanted in [(['old'],0),([None,'leftover'],1)]:
            task=FakeTask(self.context);runner=self.runner(task=task)
            with patch('h_group.batch.blocked_reason',side_effect=reasons),patch('h_group.batch.inspect_lock',return_value={'data':{'run_directory':str(self.root),'run_id':'old_fixture'}}):
                summary=runner.run()
            self.assertEqual(len(task.calls),wanted);self.assertEqual(summary['old_session']['run_id'],'old_fixture')
    def test_07_normal_active_lock_is_not_polled_during_task(self):
        active=[False]
        def hook(*_):active[0]=True;time.sleep(.01);active[0]=False
        def lock(_):self.assertFalse(active[0]);return None
        task=FakeTask(self.context,hook=hook)
        with patch('h_group.batch.blocked_reason',side_effect=lock):self.assertEqual(self.runner(task=task).run()['state'],'waiting_review')
    def test_08_finished_notification_does_not_dispatch_before_return(self):
        entered=threading.Event();release=threading.Event();task=FakeTask(self.context)
        def entry(request,**kw):
            result=task(request,**kw)
            if len(task.calls)==1:entered.set();self.assertTrue(release.wait(3))
            return result
        runner=self.runner(task=entry);thread=threading.Thread(target=runner.run);thread.start()
        self.assertTrue(entered.wait(3));self.assertEqual(len(task.calls),1);release.set();thread.join(4)
        self.assertFalse(thread.is_alive());self.assertEqual(len(task.calls),2)
    def test_09_repeated_and_expired_confirmation_revoke_plan(self):
        callbacks=[]
        def hook(i,request,signals,confirm):
            callbacks.append(confirm)
            if i==0:self.assertFalse(confirm('duplicate'))
        task=FakeTask(self.context,hook=hook);runner=self.runner(task=task);runner.run()
        self.assertEqual(len(task.calls),1);self.assertFalse(callbacks[0]('expired'))
    def test_10_authorization_rejects_each_changed_frozen_field(self):
        for name in ('request.json','frozen_h_config.json','frozen_site_source.json','frozen_calibration.json','camera_identity.json','trajectory.json'):
            with self.subTest(file=name):
                request=self.context.request('standard');s=Signals();directory=self.root/name.replace('.json','');frozen(directory,request,self.context)
                s.art=SimpleNamespace(root=directory)
                auth=batch.NominalAuthorization(self.context,('standard',),threading.Event());confirm=auth.bind(0,request,s)
                data=load_json(directory/name);data['unexpected_authorization_delta']=True;save_json(directory/name,data)
                if name=='camera_identity.json':data['actual_enumerated_serial']='WRONG';save_json(directory/name,data)
                self.assertFalse(confirm('not parsed'));self.assertTrue(auth.cancelled.is_set())
    def test_11_missing_confirmation_or_no_approval_never_continues(self):
        called=[]
        def task(*args,**kw):called.append(True);return dict(outcome='completed')
        self.assertEqual(self.runner(task=task).run()['state'],'halted');self.assertEqual(len(called),1)
        runner=self.runner(task=task,approved=False)
        with self.assertRaises(ValueError):runner.run()
        self.assertEqual(len(called),1)
    def test_12_cancel_running_once_and_preserve_completed_interval_outcome(self):
        for where in ('running','interval','handoff','before_dispatch'):
            with self.subTest(where=where):
                stops=[];runner=None
                def notify(name,value):
                    if ((where=='interval' and name=='batch_wait') or (where=='handoff' and name=='trial_returned')
                            or (where=='before_dispatch' and name=='trial_started')):
                        runner.cancel();runner.cancel()
                def hook(i,request,signals,confirm):
                    original=signals.manual_stop
                    def manual():stops.append(i);original()
                    signals.manual_stop=manual
                    if where=='running':runner.cancel();runner.cancel()
                task=FakeTask(self.context,hook=hook);runner=self.runner(task=task,delay=.1,notify=notify)
                summary=runner.run();self.assertEqual(len(task.calls),0 if where=='before_dispatch' else 1)
                self.assertEqual(stops,[0] if where=='running' else [])
                if task.calls:self.assertEqual(summary['runs'][0]['outcome'],'aborted' if where=='running' else 'completed')
                self.assertGreater(summary['counts']['not_started'],0)
    def test_13_summary_write_failure_stops_dispatch(self):
        real=batch.save_json
        for failure_at,wanted in [(1,0),(2,1)]:
            task=FakeTask(self.context);runner=self.runner(task=task);calls=[0]
            def save(path,data):
                if Path(path).name=='batch_summary.json':
                    calls[0]+=1
                    if calls[0]==failure_at:raise OSError('fixture disk failure')
                return real(path,data)
            with patch('h_group.batch.save_json',side_effect=save),self.assertRaises(OSError):runner.run()
            self.assertEqual(len(task.calls),wanted)
    def test_14_statistics_preserve_unknown_lower_bound_and_single_sample(self):
        rows=[dict(band='standard',outcome='completed',reversal_window_y=dict(status='observed',comparison_eligible=True,peak_abs_um=9)),
              dict(band='gentle',outcome='completed',reversal_window_y=dict(status='lower_bound',comparison_eligible=False,peak_abs_um=4)),
              dict(band='gentle',outcome='completed',reversal_window_y=dict(status='unknown',comparison_eligible=False))]
        original=copy.deepcopy(rows);stats=batch.repeatability(rows)
        self.assertEqual(stats['standard'],dict(valid_runs=1,mean_um=9,sample_std_um=None))
        self.assertEqual(stats['gentle'],dict(valid_runs=0,mean_um=None,sample_std_um=None));self.assertEqual(rows,original)
    def test_15_explorer_uses_argument_list_with_real_unicode_path(self):
        path=self.root/'中文 空格.zip';path.write_bytes(b'fixture')
        with patch('h_group.batch.subprocess.Popen') as popen:batch.locate_in_explorer(path)
        self.assertEqual(popen.call_args.args[0],['explorer.exe','/select,',str(path.resolve())])
    def ui(self,task):
        root=tk.Tk();root.withdraw();app=App(root,task_entry=task)
        app.field_calibration.set(str(self.cal));app.output.set(str(self.root/'ui_runs'))
        self.addCleanup(lambda:app._destroy_window() if root.winfo_exists() else None)
        return root,app
    def drain(self,root,app):
        deadline=time.monotonic()+8
        while app.busy and time.monotonic()<deadline:root.update();time.sleep(.01)
        self.assertFalse(app.busy)
        if app.worker:self.assertFalse(app.worker.is_alive());self.assertFalse(app.worker.daemon)
    def test_16_UI_single_dual_and_batch_one_modal_confirmation(self):
        task=FakeTask(self.context);root,app=self.ui(task)
        self.assertIn('现场实验',app.notebook.tab(0,'text'));self.assertEqual(app.notebook.index(app.notebook.select()),0)
        app.mode.set(next(k for k,v in MODES.items() if v==('practice',False)))
        with patch('h_group.ui.messagebox.askyesno',return_value=True) as modal:
            app.start_wizard('verify');first=app.worker;app.start_wizard('verify');self.assertIs(app.worker,first);self.drain(root,app)
            self.assertEqual(modal.call_count,1);self.assertEqual(len(task.calls),1)
            self.assertEqual(task.calls[0][0].mode,'hardware');self.assertFalse(task.calls[0][0].capture_only)
            self.assertEqual(app.batch_summary['state'],'waiting_review')
            app.verify_both.set(True);app.start_wizard('verify');self.drain(root,app)
            self.assertEqual(modal.call_count,2);self.assertEqual(len(task.calls),3);self.assertEqual(len(app.target_items),2)
            app.standard_count.set('2');app.gentle_count.set('1');app.interval.set('0');app.start_wizard('batch');self.drain(root,app)
            self.assertEqual(modal.call_count,3);self.assertEqual(len(task.calls),6)
            self.assertEqual(app.batch_summary['state'],'completed');self.assertEqual(task.confirms,[True]*6)
            self.assertIn('batch_summary.json',app.target_items[0][1])
    def test_17_UI_missing_proof_cancel_and_static_capture(self):
        task=FakeTask(self.context);root,app=self.ui(task)
        with patch('h_group.ui.messagebox.askyesno',return_value=False):
            app.start_wizard('batch');app.start_wizard('verify')
        self.assertEqual(task.calls,[]);self.assertIsNone(app.worker)
        app.start_wizard('capture');self.drain(root,app)
        self.assertEqual(len(task.calls),1);self.assertTrue(task.calls[0][0].capture_only);self.assertTrue(app.target_items[0][1].endswith('.zip'))
    def test_18_UI_close_during_task_or_interval_waits_for_worker(self):
        for where in ('running','interval'):
            task=FakeTask(self.context);root,app=self.ui(task);app.verify_both.set(True)
            if where=='running':
                def slow(i,request,signals,confirm):
                    while not signals.stop.wait(.01):pass
                    time.sleep(.05)
                task.hook=slow
            else:
                original=app.queue.put
                def queue(value):
                    if value[0]=='trial_returned':app.batch.interval=.3
                    original(value)
                app.queue.put=queue
            original_destroy=app._destroy_window;closed=[]
            def destroy():closed.append(not app.worker.is_alive());original_destroy()
            app._destroy_window=destroy
            with patch('h_group.ui.messagebox.askyesno',return_value=True):app.start_wizard('verify')
            deadline=time.monotonic()+5
            while time.monotonic()<deadline:
                root.update();time.sleep(.01)
                if (where=='running' and task.calls) or (where=='interval' and app.batch.summary and app.batch.summary['runs']):break
            app.on_close()
            while not closed and time.monotonic()<deadline:root.update();time.sleep(.01)
            self.assertEqual(closed,[True]);self.assertEqual(len(task.calls),1)
            self.assertEqual(app.batch.summary['runs'][0]['outcome'],'aborted' if where=='running' else 'completed')
            self._cleanups.pop()  # this root has already been destroyed

    def test_00_real_R4_entry_uses_scoped_confirmation_and_separate_archives(self):
        import test_review_regression as reg
        from h_group.runner import run_trial
        from h_group.hardware import HardwareSession,NominalMotionOwner
        from sj_pretest.recorder import RobotStateRecorder
        from sj_pretest.sources import FramePump
        from sj_pretest.acquisition import CaptureEngine
        cfg=copy.deepcopy(self.context.cfg)
        cfg.update(static_baseline_s=.25,capture_check_s=.12,pre_motion_s=.10,post_motion_s=.13)
        cfg['motion_evidence'].update(stop_feedback_deadline_s=.25,stop_feedback_poll_s=.01)
        config=self.root/'fast_fixture_config.json';save_json(config,cfg)
        context=batch.field_context(str(config),str(self.cal),str(self.root/'real_entry'))
        devices=[]
        def open_fake(session):
            robot=reg.FakeMotion('r41_fixture');devices.append(robot)
            session.robot=NominalMotionOwner(session.cache,session.signals,robot_factory=lambda:robot)
            session.robot.connect(require_control=True)
            session.robot.workspace_guard=SimpleNamespace(pose=reg.START,check=lambda _:None,close=lambda:None)
            session.robot.workspace_guard_healthy=lambda:True
            session.start_stop_worker()
            session.recorder=RobotStateRecorder(session.art.root/'robot_states.csv',session.robot,hz=100.,threaded=True,event_log=session.art.events).open()
            session.camera_serial='FAKE';session.art.freeze('camera_identity.json',dict(actual_enumerated_serial='FAKE'))
            session.pump=FramePump(reg.FakeCamera(robot,'r41_fixture',threading.Event(),threading.Event()))
            session.engine=CaptureEngine(session.config,session.pump)
        def check_fake(session):
            session.signals.phase='camera_check';session.capture('camera_check',duration=cfg['capture_check_s'])
        def actual_entry(request,**kw):return run_trial(request,**kw,test_hooks={'tracker_factory':reg.ValidTracker})
        runner=batch.BatchRunner(context,('standard','gentle'),0,kind='verify',task_entry=actual_entry,approved=True)
        with patch.object(HardwareSession,'open',open_fake),patch.object(HardwareSession,'connection_check',check_fake),patch('h_group.session_gate.GATE_ROOT',self.root/'gates'):
            summary=runner.run()
        self.assertEqual(summary['state'],'waiting_review',summary)
        self.assertEqual(len(devices),2)
        self.assertTrue(all(sum(c[0]=='nominal_moveL' for c in robot.control.calls)==1 for robot in devices))
        self.assertEqual(len({r['zip'] for r in summary['runs']}),2)
        for row in summary['runs']:
            self.assertEqual(row['outcome'],'completed');self.assertEqual(batch.reviewed_proof(row['zip'],context)['run_id'],row['run_id'])
        save_json(OUT/'real_R4_fake_hardware_summary.json',dict(fixture_only=True,**summary))


if __name__=='__main__':unittest.main()
