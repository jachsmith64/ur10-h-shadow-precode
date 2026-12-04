"""Actual Tk event pump and synthetic whole-batch controller boundaries."""
from contextlib import redirect_stderr
from io import StringIO
import time
from pathlib import Path
import tkinter as tk
import unittest
from unittest.mock import patch
import uuid

from auto_group_fixture import make_fast_runner
from h_group.guard_registration import GuardRegistration
from h_group.common import load_json
from h_group.operator_home import OperatorHome
from h_group.ui import App
from test_auto_nine_core import OUT
from yz_fixtures import Fixture


class OperatorHomeTests(unittest.TestCase):
    def setUp(self):
        self.fixture = self.enterContext(Fixture(OUT / ('home_' + uuid.uuid4().hex[:8])))
        f = self.fixture
        self.root = tk.Tk()
        self.root.withdraw()

        def home_factory(app, panel):
            app.config_relative = f.context.config_path
            return OperatorHome(app, panel, storage_root=f.root, config_path=f.context.config_path,
                                guard_directory=f.guard_dir,
                                batch_factory=lambda *args, **kwargs: make_fast_runner(f, *args, **kwargs))

        self.app = App(self.root, runtime_plane='YZ', prewarm=False, home_factory=home_factory)
        self.home = self.app.operator_home
        self.fault_path = f.root / 'latest_fault.json'
        self.enterContext(patch('h_group.fault_diagnostics.FAULT_PATH', self.fault_path))
        self.addCleanup(self.close)

    def close(self):
        if self.app.busy:
            self.app.on_stop()
            self.wait_until_returned()
        self.app._destroy_window()

    def wait_until_returned(self, timeout=20):
        deadline = time.monotonic() + timeout
        while self.app.busy and time.monotonic() < deadline:
            self.root.update()
            time.sleep(.005)
        self.assertFalse(self.app.busy, self.home.message.get())
        self.root.update()

    def test_setup_and_fact_errors_survive_worker_return_and_log_specific_reasons(self):
        console = StringIO()
        errors = ['控制柜 30004 端口连接超时', '现场事实读取不到新鲜柜时戳']
        with redirect_stderr(console), patch('h_group.operator_home.messagebox.showerror') as popup:
            with patch.object(GuardRegistration, 'preview', side_effect=ConnectionError(errors[0])):
                self.app.start_guard_registration()
                self.wait_until_returned()
            self.assertIn(errors[0], self.home.message.get())
            self.assertEqual(popup.call_count, 1)
            self.assertIn(errors[0], popup.call_args.args[1])
            fault=load_json(self.fault_path)
            self.assertEqual(fault['entry'],'guard_registration')
            self.assertIn(errors[0],fault['traceback'])
            self.assertTrue(Path(fault['source_result_path']).is_dir())

            self.home.failure = None  # a new explicit action starts a new error display
            with patch.object(self.home.profiles, 'load', return_value={}), \
                    patch.object(self.home, 'facts_reader', side_effect=RuntimeError(errors[1])), \
                    patch.object(self.home, 'facts_dialog'):
                self.home.open_facts('A')
                self.wait_until_returned()
            self.assertEqual(popup.call_count, 2)
            self.assertIn(errors[1], popup.call_args.args[1])
            self.assertIn(errors[1], self.home.message.get())
            fault=load_json(self.fault_path)
            self.assertEqual(fault['entry'],'field_facts')
            self.assertIn(errors[1],fault['traceback'])
        lines = console.getvalue().splitlines()
        self.assertEqual(len(lines), 2)
        for error, line in zip(errors, lines):
            self.assertIn(error, line)

    def test_red_preflight_reports_reason_and_releases_camera_rtde_and_batch_lock(self):
        f = self.fixture
        console = StringIO()
        with patch('h_group.operator_home.messagebox.askyesno', return_value=True) as confirm, \
                patch('h_group.operator_home.messagebox.showerror') as popup, redirect_stderr(console), \
                patch('h_group.characteristic_batch.H2Session.preflight', return_value=dict(
                    status='red', reason='棋盘右侧离开有效图框', minimum_margin_px=-4., limiting_trial='B05', side='right')):
            self.home.batch = 'B'
            self.home.start_batch(f.registration('B'), f.context.calibration_path)
            self.wait_until_returned()
        runner = self.app.characteristic
        self.assertEqual(confirm.call_count, 1)
        self.assertEqual(popup.call_count, 1)
        self.assertIn('棋盘右侧离开有效图框', self.home.message.get())
        self.assertIn('B05', console.getvalue())
        self.assertEqual(runner.summary['state'], 'preflight_rejected')
        self.assertIsNone(runner.session)
        self.assertFalse(runner.batch_lease.lease.path.exists())
        self.assertTrue(f.sessions[-1]._robot_disconnected)
        self.assertFalse(f.sessions[-1].cleanup_report.get('pending'))
        self.assertFalse(any(d.commands for d in f.devices))
        fault=load_json(self.fault_path)
        self.assertEqual(fault['entry'],'batch_B')
        self.assertEqual(fault['details']['preflight']['minimum_margin_px'],-4.)
        self.assertTrue(fault['details']['stop']['observed_stationary'])
        self.assertEqual(Path(fault['source_result_path']),runner.root)

    def test_locates_fixed_diagnostic_file(self):
        self.fault_path.touch()
        with patch('h_group.operator_home.FAULT_PATH',self.fault_path), \
                patch('h_group.batch.subprocess.Popen') as explorer:
            self.home.locate_fault()
        explorer.assert_called_once_with(['explorer.exe','/select,',str(self.fault_path.resolve())])

    def test_home_B_finishes_all_seven_trials_on_one_confirmation(self):
        f = self.fixture
        with patch('h_group.operator_home.messagebox.askyesno', return_value=True) as confirm, \
                patch('h_group.operator_home.messagebox.showerror') as popup:
            self.home.batch = 'B'
            self.home.start_batch(f.registration('B'), f.context.calibration_path)
            self.wait_until_returned()
        runner = self.app.characteristic
        self.assertEqual(confirm.call_count, 1)
        popup.assert_not_called()
        self.assertEqual(runner.summary['state'], 'completed', runner.summary.get('reason'))
        self.assertEqual(runner.summary['counts']['completed'], 7)
        self.assertFalse(runner.grouped)
        self.assertEqual(runner.summary['group_clicks'], [])
        self.assertEqual(sum(len(d.commands) for d in f.devices), 9)
        self.assertEqual(len(f.sessions), 1)
