"""Home recalibration UI only: no device connections or calibration execution."""
import tempfile
import tkinter as tk
import unittest
from pathlib import Path
from unittest.mock import Mock,patch

from h_group.common import ROOT,save_json
from h_group.operator_home import OperatorHome
from h_group.ui import App


class HomeRecalibrationTests(unittest.TestCase):
    def setUp(self):
        self.temp=self.enterContext(tempfile.TemporaryDirectory(dir=ROOT/'validation'))
        self.storage=Path(self.temp)
        self.pointer=self.storage/'calibrations/selected.json'
        self.calibration=self.storage/'calibrations/old.json'
        save_json(self.calibration,{'test_only':'UI fixture; no scientific calibration'})
        save_json(self.pointer,{'path':'calibrations/old.json','placement_id':'P'})
        self.original=self.calibration.read_bytes();self.selection=self.pointer.read_bytes()
        self.root=tk.Tk();self.root.withdraw()
        calibration=Mock();calibration.data={'placement_id':'P','camera_serial':'DA8770877'}
        self.enterContext(patch('h_group.operator_home.Calibration',return_value=calibration))
        self.enterContext(patch('h_group.operator_home.OperatorHome.guard_ready',return_value=True))
        self.enterContext(patch('h_group.operator_home.blocked_reason',return_value=None))
        self.enterContext(patch('h_group.field_profiles.FieldProfiles.missing',return_value=[]))
        self.enterContext(patch('h_group.field_profiles.FieldProfiles.load',return_value={'clearance_verified':True}))
        def home_factory(app,panel):
            return OperatorHome(app,panel,storage_root=self.storage)
        self.app=App(self.root,runtime_plane='YZ',prewarm=False,home_factory=home_factory)
        self.home=self.app.operator_home
        self.addCleanup(self.app._destroy_window)
        self.home.clearance_confirmed=True;self.home.refresh()
        self.app.proof_paths=['old-proof.zip']

    def tearDown(self):
        self.assertEqual(self.calibration.read_bytes(),self.original)

    def test_confirm_reenters_existing_automatic_calibration_for_A_and_B(self):
        for batch in ('A','B'):
            with self.subTest(batch=batch):
                save_json(self.pointer,{'path':'calibrations/old.json','placement_id':'P'})
                self.home.batch=batch;self.home.A_complete=True;self.home.B_complete=True
                with patch('h_group.ui.messagebox.askyesno',return_value=True) as confirm, \
                     patch.object(self.home,'start_calibration') as start:
                    self.home.recalibrate_button.invoke()
                    confirm.assert_called_once();self.assertIn('失效当前标定',confirm.call_args.args[1])
                    self.assertEqual(self.home.batch,batch)
                    self.assertEqual(self.home.action.cget('text'),'开始自动九点标定（机械臂将移动）')
                    self.assertFalse(self.pointer.exists());self.assertEqual(self.app.field_calibration.get(),'')
                    self.assertEqual(self.app.proof_paths,[]);start.assert_not_called()
                    self.home.action.invoke();start.assert_called_once()
        backups=list(self.pointer.parent.glob('selected_before_recalibration_*.json'))
        self.assertEqual(len(backups),2)
        self.assertTrue(all(path.read_bytes()==self.selection for path in backups))

    def test_cancel_preserves_selection_and_home_state(self):
        self.home.batch='B';self.home.A_complete=True;self.home.B_complete=True
        selected=self.app.field_calibration.get();action=self.home.action.cget('text')
        with patch('h_group.ui.messagebox.askyesno',return_value=False):
            self.home.recalibrate_button.invoke()
        self.assertEqual(self.pointer.read_bytes(),self.selection)
        self.assertEqual(self.app.field_calibration.get(),selected)
        self.assertEqual(self.app.proof_paths,['old-proof.zip'])
        self.assertTrue(self.home.A_complete);self.assertTrue(self.home.B_complete)
        self.assertEqual(self.home.batch,'B');self.assertEqual(self.home.action.cget('text'),action)

    def test_running_or_closing_does_not_invalidate_selection(self):
        self.app._set_busy(True)
        self.assertEqual(str(self.home.recalibrate_button.cget('state')),'disabled')
        with patch('h_group.ui.messagebox.askyesno') as confirm:
            self.home.recalibrate_button.invoke();self.app.restart_auto_calibration()
            confirm.assert_not_called()
        self.app._set_busy(False);self.app.closing=True
        self.assertEqual(str(self.home.recalibrate_button.cget('state')),'normal')
        with patch('h_group.ui.messagebox.askyesno') as confirm:
            self.app.restart_auto_calibration();confirm.assert_not_called()
        self.assertEqual(self.pointer.read_bytes(),self.selection)

    def test_missing_selection_can_reenter_and_new_selection_restores_batch_entry(self):
        self.pointer.unlink()
        with patch('h_group.ui.messagebox.askyesno',return_value=True):
            self.home.recalibrate_button.invoke()
        self.assertEqual(self.home.action.cget('text'),'开始自动九点标定（机械臂将移动）')
        save_json(self.pointer,{'path':'calibrations/old.json','placement_id':'P'})
        self.home.refresh()
        self.assertEqual(self.home.action.cget('text'),'开始批次 A（44 趟）')


if __name__=='__main__':unittest.main()
