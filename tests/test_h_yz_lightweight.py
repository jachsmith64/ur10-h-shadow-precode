"""YZ acquisition produces index evidence without recording whole-trial images."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import zipfile

from h_group.artifacts import cleanup_temporary_raw
from h_group.common import ROOT, load_json, save_json
from h_group.configuration import Request
from h_group.runner import run_trial
from sj_pretest.config import AppConfig, ConfigError
from yz_fixtures import Fixture


class LightweightCaptureTests(unittest.TestCase):
    def test_site_opt_in_does_not_change_c_raw_default(self):
        site=load_json(ROOT/'configs/h_yz_site.json')
        with self.assertRaises(ConfigError):
            AppConfig.from_dict(site)
        self.assertFalse(AppConfig.from_dict(site,allow_no_raw=True).camera.save_raw)
        self.assertTrue(AppConfig().camera.save_raw)

    def test_h1_actual_capture_path_keeps_indices_reports_and_samples(self):
        with TemporaryDirectory(dir=ROOT/'validation') as folder, Fixture(folder) as fixture:
            context=fixture.context
            context.cfg['static_baseline_s']=.5
            save_json(context.config_path,context.cfg)
            result=fixture.entry(Request(mode='hardware',config_path=context.config_path,
                calibration_path=context.calibration_path,output_root=str(Path(folder)/'run'),capture_only=True))
            root=Path(result['directory'])
            self.assertEqual(result['outcome'],'completed',load_json(root/'stop_summary.json'))
            self.assertFalse(list(root.rglob('frames.raw*')))
            self.assertTrue(result['raw_cleanup']['allowed'])
            for meta in root.glob('segments/*/capture_metadata.json'):
                self.assertEqual(load_json(meta)['storage_mode'],'frame_index_only')
                self.assertTrue(meta.with_name('frame_timestamps.csv').is_file())
            with zipfile.ZipFile(result['zip']) as archive:
                self.assertIsNone(archive.testzip())
                self.assertTrue({'vision_frames.csv','robot_states.csv','ticks.csv','metrics.json',
                    'stop_summary.json','reversal.png'} <= set(archive.namelist()))
            self.assertGreaterEqual(len(list(root.glob('*_sample.png'))),1)
            self.assertLessEqual(len(list(root.glob('*_sample.png'))),3)

    def test_temporary_raw_is_deleted_after_warning_abort_failure_or_zip_error(self):
        with TemporaryDirectory(dir=ROOT/'validation') as folder:
            work=Path(folder)
            cfg=load_json(ROOT/'configs/h_yz_config.json')
            cfg['practice_seconds']=.8
            config=work/'config.json';save_json(config,cfg)
            for event,expected in [('warning','completed'),('abort','aborted'),('fail','failed'),('zip','failed')]:
                with self.subTest(event=event):
                    def on_frame(index,signals):
                        if index!=20:return
                        path=signals.art.root/'segments/offline_clip'
                        (path/'frames.raw').write_bytes(b'synthetic leftover')
                        (path/'frames.raw.tmp').write_bytes(b'synthetic partial')
                        if event=='warning':signals.warn('synthetic_warning')
                        if event=='abort':signals.manual_stop()
                        if event=='fail':signals.fail('test','synthetic_failure')
                    result=run_trial(Request(config_path=str(config),output_root=str(work/event)),
                        test_hooks=dict(on_frame=on_frame,package_failure=event=='zip'))
                    root=Path(result['directory'])
                    self.assertEqual(result['outcome'],expected,load_json(root/'stop_summary.json'))
                    self.assertFalse(list(root.rglob('frames.raw*')),result['raw_cleanup'])
                    self.assertEqual(len(result['raw_cleanup']['removed']),2)
                    self.assertTrue((root/'reversal.png').is_file())
                    self.assertTrue((root/'vision_frames.csv').is_file())
                    if event=='warning':
                        self.assertTrue(load_json(root/'data_verification.json')['completed_evidence_verified'])

    def test_recovery_keeps_files_only_if_evidence_write_incomplete(self):
        with TemporaryDirectory(dir=ROOT/'validation') as folder:
            root=Path(folder)
            raw=root/'frames.raw.tmp';raw.write_bytes(b'synthetic partial')
            independent=root/'reference.raw';independent.write_bytes(b'other file')
            self.assertFalse(cleanup_temporary_raw(root,evidence_saved=False)['allowed'])
            self.assertTrue(raw.is_file())
            receipt=cleanup_temporary_raw(root,evidence_saved=True)
            self.assertFalse(raw.exists())
            self.assertTrue(independent.is_file())
            self.assertEqual(len(receipt['removed']),1)
