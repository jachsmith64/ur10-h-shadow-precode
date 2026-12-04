"""Focused checks for final reporting changes after the full device-flow run."""
from pathlib import Path
from types import SimpleNamespace
import sys,unittest
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'tests')]
import test_h2_pipeline as fixture
from h_group.common import load_json,save_json
from h_group.runner import Signals
from h_group.characteristic_batch import CharacteristicRunner


class Reporting(unittest.TestCase):
    def test_28_warnings_belong_only_to_trial_that_added_them_and_A_B_difference(self):
        helper=fixture.Pipeline();ctx=helper.context('REPORTING_TEST_ONLY');registration=helper.registration('B')
        prior=Path(ctx.output_root)/'A_TEST_ONLY.json';save_json(prior,dict(plan=dict(scale=.7,probe_acceleration=1.8),timing=dict(finished_at='2026-12-01T00:00:00+08:00')))
        registration['associated_batch_A']=str(prior)
        runner=CharacteristicRunner(ctx,'B',registration);runner.approve();runner.summary['state']='ready'
        runner.origin=(0,0,.5,0,0,0);runner.active=Signals()
        class Cancel:
            def is_set(self):return False
            def wait(self,_):return False
        runner.cancelled=Cancel();runner.precheck=lambda **_:dict(status='green')
        def trial(plan,row,origin,directory,calibration):
            Path(directory).mkdir();save_json(Path(directory)/'TEST_ONLY.json',dict(synthetic=True,scope='reporting unit test; no command sent'))
            if row.trial_id=='B01':runner.active.warn('TEST_WARNING',actual={'case':'first trial only'})
            return dict(directory=str(directory))
        runner.session=SimpleNamespace(robot=SimpleNamespace(check_start=lambda _:None),run_h2=trial)
        runner.close_session=lambda:None
        runner.run();summary=load_json(runner.root/'batch_summary.json')
        code=load_json(runner.root/summary['code_manifest'])
        self.assertTrue(code['files']['src/h_group/control_math.py'].startswith('cf36fba2ec94'))
        self.assertEqual(summary['state'],'completed',summary.get('archive_error'))
        self.assertEqual(summary['counts']['with_warnings'],1)
        self.assertTrue(summary['trials'][0]['warnings']);self.assertTrue(all(not r['warnings'] for r in summary['trials'][1:]))
        self.assertTrue(summary['A_B_parameter_comparison']['scale_differs'])
        self.assertIn('primary_packaging_and_CRC_s',summary['timing'])

    def test_29_UI_keeps_latest_warning_after_summary_refresh(self):
        import tkinter as tk
        from h_group.ui import App
        root=tk.Tk();root.withdraw()
        try:
            app=App(root)
            self.assertIn('现场实验',app.notebook.tab(0,'text'))
            self.assertEqual(app.notebook.tab(2,'text'),'H1/H2 全特性（44／7 趟）')
            app.queue.put(('characteristic_summary',dict(batch='B',state='running',latest_warning='FRAME_GAP_TEST',
                counts=dict(completed=1,planned=7,with_warnings=1),admission_errors=[])))
            app._pump();self.assertIn('FRAME_GAP_TEST',app.result_text.get());app._destroy_window()
        finally:
            try:root.destroy()
            except tk.TclError:pass
