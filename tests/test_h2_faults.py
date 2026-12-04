"""Faults through the actual H2 acquisition/owner path, never live hardware."""
import sys,threading,time,unittest
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'tests')]
import test_h2_pipeline as fixture
from h_group.common import load_json,save_json,CsvLog
from h_group.characteristic_batch import CharacteristicRunner
from h_group.h2_runtime import LightCapture,H2Session
from h_group.calibration_wizard import CalibrationWizard


class Faults(unittest.TestCase):
    def test_25_completed_or_running_batch_cannot_dispatch_again(self):
        from types import SimpleNamespace
        for state in ('completed','failed','running','prechecking'):
            runner=SimpleNamespace(lock=threading.RLock(),approved=True,summary=dict(state=state,trials=[]))
            with self.assertRaises(Exception):CharacteristicRunner.run(runner)
    def test_21_rejected_cabinet_never_resets_or_retries(self):
        helper=fixture.Pipeline();context=helper.context('reject');stack,devices,entry=helper.fixture(context)
        with stack:
            runner=CharacteristicRunner(context,'B',helper.registration('B'),task_entry=entry)
            runner.prepare();runner.approve();runner.precheck();session=runner.session;row=runner.plan.trials[4]
            old=devices[-1].control.moveL
            def rejected(cmd,async_):old(cmd,async_);return False
            devices[-1].control.moveL=rejected;folder=runner.root/'rejected'
            try:
                with self.assertRaises(Exception):session.run_h2(runner.plan,row,runner.origin,folder,context.calibration)
                self.assertEqual(len(devices[-1].commands),1);self.assertFalse((folder/'reset_intent.json').exists())
                self.assertTrue(load_json(folder/'capture_health.json')['anomalous_trigger'])
            finally:runner.cancel();runner.close_session()

    def test_22_stop_during_reset_no_second_main(self):
        helper=fixture.Pipeline();context=helper.context('reset_cancel');stack,devices,entry=helper.fixture(context)
        with stack:
            runner=CharacteristicRunner(context,'B',helper.registration('B'),task_entry=entry)
            runner.prepare();runner.approve();runner.precheck();session=runner.session;row=runner.plan.trials[4]
            def stop_reset():
                while not runner.cancelled.is_set():
                    if len(devices[-1].commands)>=2:runner.cancel();return
                    time.sleep(.002)
            worker=threading.Thread(target=stop_reset);worker.start();folder=runner.root/'reset_cancel'
            try:
                with self.assertRaises(Exception):session.run_h2(runner.plan,row,runner.origin,folder,context.calibration)
                self.assertEqual(len(devices[-1].commands),2)
                health=load_json(folder/'capture_health.json');self.assertTrue(health['abnormal_coverage'])
            finally:runner.cancel();worker.join(3.);runner.close_session()

    def test_23_metadata_disk_failure_still_detaches_and_joins_workers(self):
        helper=fixture.Pipeline();context=helper.context('disk');stack,devices,entry=helper.fixture(context)
        with stack:
            runner=CharacteristicRunner(context,'B',helper.registration('B'),task_entry=entry)
            runner.prepare();runner.approve();runner.precheck();session=runner.session;row=runner.plan.trials[4]
            real_write=save_json
            def disk(path,value):
                if Path(path).name in ('main_intent.json','metadata.json'):raise OSError('FAKE disk failure')
                return real_write(path,value)
            try:
                with patch('h_group.h2_runtime.save_json',disk):
                    with self.assertRaises(OSError):session.run_h2(runner.plan,row,runner.origin,runner.root/'disk',context.calibration)
                self.assertIsNone(session.light.writer);self.assertIsNone(session.light.slot)
                self.assertEqual(len(devices[-1].commands),0)
            finally:runner.cancel();runner.close_session()

    def test_24_restored_session_invalidates_previous_report_and_destination(self):
        # The real UI restore method is exercised with tiny text/variable stubs.
        import tempfile
        from types import SimpleNamespace
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder)/'session.json'
            data=dict(metadata=dict(camera_serial='FAKE',placement_id='P',date='TEST',tool_pose='TEST',lens='',image_settings=dict(resolution_wh=[64,48],roi=None)),samples=[],history=[],planned_points=[dict(point_id='P1')])
            save_json(p,data);values={k:SimpleNamespace(set=lambda _:None) for k in ('camera_serial','placement_id','date','tool_pose','lens','resolution','roi')}
            wizard=SimpleNamespace(worker=None,window=None,report={'models':{'G':{'mapping':'OLD'}}},directory=Path(folder),vars=values,
                report_text=SimpleNamespace(delete=lambda *_:None),point_combo=SimpleNamespace(configure=lambda **_:None),point=SimpleNamespace(set=lambda _:None),
                select_point=lambda:None,refresh_table=lambda:None,persist=lambda:None,pages=SimpleNamespace(select=lambda _:None),status=SimpleNamespace(set=lambda _:None))
            with patch('h_group.calibration_wizard.filedialog.askopenfilename',return_value=str(p)):CalibrationWizard.load_session(wizard)
            self.assertIsNone(wizard.report);self.assertNotEqual(wizard.directory,Path(folder))

    def test_26_index_disk_failure_stops_before_send_and_closes_writer(self):
        helper=fixture.Pipeline();context=helper.context('index_disk');stack,devices,entry=helper.fixture(context)
        with stack:
            runner=CharacteristicRunner(context,'B',helper.registration('B'),task_entry=entry)
            runner.prepare();runner.approve();runner.precheck();session=runner.session;row=runner.plan.trials[4]
            original=CsvLog.write
            def fail(writer,value):
                if writer.path.name=='camera_frames.csv':raise OSError('FAKE index disk failure')
                return original(writer,value)
            try:
                with patch.object(CsvLog,'write',fail):
                    with self.assertRaises(Exception):session.run_h2(runner.plan,row,runner.origin,runner.root/'index_disk',context.calibration)
                self.assertFalse(session.light.index_thread.is_alive());self.assertIsNone(session.light.writer)
                self.assertEqual(len(devices[-1].commands),0)
            finally:runner.cancel();runner.close_session()

    def test_27_new_Tk_tab_buttons_and_stop_are_present_without_devices(self):
        import tkinter as tk
        from h_group.ui import App
        root=tk.Tk();root.withdraw()
        try:
            app=App(root);root.update_idletasks()
            self.assertEqual(app.notebook.tab(app.notebook.tabs()[2],'text'),'H1/H2 全特性（44／7 趟）')
            texts=[]
            def collect(widget):
                for child in widget.winfo_children():
                    try:texts.append(child.cget('text'))
                    except tk.TclError:pass
                    collect(child)
            collect(app.characteristic_panel)
            self.assertIn('批次 A：空载全特性一键连跑（44 趟）',texts)
            self.assertIn('批次 B：配重摸底一键连跑（7 趟）',texts)
            self.assertEqual(app.stop_button.cget('style'),'Danger.TButton');self.assertFalse(app.busy)
            app._destroy_window()
        finally:
            try:root.destroy()
            except tk.TclError:pass
