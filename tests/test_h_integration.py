from pathlib import Path
import csv,hashlib,json,math,socket,sys,time,unittest,zipfile
from unittest.mock import patch
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src'));sys.path.insert(0,str(ROOT))
from h_group.common import load_json,save_json
from h_group.configuration import Request
from h_group.runner import run_trial,Signals
from h_group.runtime_sources import PracticeSource
from h_group.vision_backend.tracker import RetryC

OUT=ROOT/'validation/runs';OUT.mkdir(exist_ok=True,parents=True)
def cfg(name,**changes):
    d=load_json(ROOT/'configs/h_config.json');d.update(practice_seconds=1.5);d.update(changes);p=ROOT/'validation'/('config_'+name+'.json');save_json(p,d);return str(p)
def check_zip(path):
    with zipfile.ZipFile(path) as z:
        assert z.testzip() is None
        checks=json.loads(z.read('checksums.json'))
        assert all(hashlib.sha256(z.read(n)).hexdigest()==h for n,h in checks.items())
        return json.loads(z.read('stop_summary.json')),list(csv.DictReader(z.read('ticks.csv').decode('utf-8-sig').splitlines()))

class BlackoutSource(PracticeSource):
    def __iter__(self):
        for i,p in enumerate(super().__iter__()):
            if 15<=i<50:p.frame=np.full_like(p.frame,128)
            yield p
class ExplodingTracker:
    ref=None
    def process(self,image,timestamp):raise RuntimeError('injected visual consumer exception')

class PipelineTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.results=[]
    def call(self,request,**kw):
        with patch.object(socket.socket,'connect',side_effect=AssertionError('No hardware/network allowed in offline acceptance')):
            result=run_trial(request,**kw)
        self.results.append(result);return result
    def test_01_completed_archive_rms_raw_release_after_zip(self):
        r=self.call(Request(config_path=cfg('normal'),output_root=str(OUT/'normal')));self.assertEqual(r['outcome'],'completed');s,ticks=check_zip(r['zip']);self.assertIsNone(s['first_trigger']);self.assertTrue(s['baseline_verified'])
        m=load_json(Path(r['directory'])/'metrics.json');vals=[float(x['e_um']) for x in ticks if x['math_update']=='True' and x['reference_id']==m['reference_id']]
        self.assertGreater(len(vals),2);self.assertAlmostEqual(math.sqrt(sum(v*v for v in vals)/len(vals)),m['full_window_error_rms_um'],places=10)
        if s.get('warnings'):
            self.assertTrue(list(Path(r['directory']).rglob('*.raw')));self.assertFalse(r['raw_cleanup']['allowed'])
        else:self.assertFalse(list(Path(r['directory']).rglob('*.raw')))
        with zipfile.ZipFile(r['zip']) as z:self.assertTrue(json.loads(z.read('raw_manifest.json'))['raw_files']);self.assertNotIn('raw_cleanup_receipt.json',z.namelist())
    def test_02_actual_E_tracking_failure_observed_not_actual_stop(self):
        r=self.call(Request(config_path=cfg('blackout',practice_seconds=2.4),output_root=str(OUT/'blackout')),test_hooks={'source_factory':lambda s:BlackoutSource(2.4,stop=s.stop)})
        self.assertEqual(r['outcome'],'completed');s,ticks=check_zip(r['zip']);self.assertIsNone(s['first_trigger']);self.assertGreater(s['vision_invalid_count'],0);self.assertTrue(any('vision_invalid' in x['inhibit_reasons'] for x in ticks))
    def test_03_age_threshold_observed_only(self):
        r=self.call(Request(config_path=cfg('old',max_frame_age_ms=10.),output_root=str(OUT/'old')));s,ticks=check_zip(r['zip']);self.assertEqual(r['outcome'],'completed');self.assertIsNone(s['first_trigger']);self.assertTrue(any('frame_too_old' in x['inhibit_reasons'] for x in ticks))
    def test_04_manual_stop_abnormal_zip_trigger_linkage_and_RAW_kept(self):
        def stop(i,s):
            if i==32:s.manual_stop()
        r=self.call(Request(config_path=cfg('manual'),output_root=str(OUT/'manual')),test_hooks={'on_frame':stop});self.assertEqual(r['outcome'],'aborted');s,ticks=check_zip(r['zip']);self.assertEqual(s['first_trigger']['condition_code'],'manual_stop');self.assertTrue(list(Path(r['directory']).rglob('*.raw')))
        with zipfile.ZipFile(r['zip']) as z:
            black=list(csv.DictReader(z.read('blackbox_ticks.csv').decode('utf-8-sig').splitlines()));frames=list(csv.DictReader(z.read('vision_frames.csv').decode('utf-8-sig').splitlines()));events=[json.loads(x) for x in z.read('events.jsonl').decode().splitlines()]
        first=s['first_trigger'];self.assertIsNotNone(first['frame_id']);self.assertTrue(any(int(x['tick_no'])==first['tick_no'] and int(x['frame_id'])==first['frame_id'] for x in black if x['frame_id']));self.assertIn(str(first['frame_id']),[x['frame_id'] for x in frames]);self.assertTrue(any(x.get('event')=='actual_stop_trigger' and x['trigger']['host_ns']==first['host_ns'] for x in events))
    def test_05_consumer_crash_preserves_RAW_and_first_cause(self):
        r=self.call(Request(config_path=cfg('crash'),output_root=str(OUT/'crash')),test_hooks={'tracker_factory':ExplodingTracker});self.assertEqual(r['outcome'],'failed');s,_=check_zip(r['zip']);self.assertEqual(s['first_trigger']['module'],'vision_worker');self.assertEqual(s['first_trigger']['condition_code'],'consumer_crash');self.assertTrue(list(Path(r['directory']).rglob('frames.raw*')))
    def test_06_package_failure_keeps_RAW_and_recoverable_without_deletion(self):
        r=self.call(Request(config_path=cfg('packfail'),output_root=str(OUT/'packfail')),test_hooks={'package_failure':True});self.assertIsNone(r['zip']);d=Path(r['directory']);self.assertTrue(list(d.rglob('*.raw')));self.assertEqual(load_json(d/'stop_summary.json')['first_trigger']['module'],'archive')
        from recover_package import recover
        a=recover(d);b=recover(d);self.assertEqual(a,b);self.assertFalse(a['raw_deleted']);self.assertTrue(list(d.rglob('*.raw')))
        with zipfile.ZipFile(a['zip']) as z:self.assertIsNone(z.testzip());self.assertEqual(json.loads(z.read('recovery_summary.json'))['outcome'],'recovered_incomplete')
    def test_07_hardware_precheck_missing_calibration_never_connects(self):
        with patch('h_group.runner.HardwareSession',side_effect=AssertionError('Must not connect without field calibration')):
            r=self.call(Request(mode='hardware',output_root=str(OUT/'precheck')))
        self.assertEqual(r['outcome'],'failed');s,ticks=check_zip(r['zip']);self.assertEqual(s['first_trigger']['condition_code'],'precheck_failed');self.assertEqual(len(ticks),1)
    @classmethod
    def tearDownClass(cls):save_json(ROOT/'validation/pipeline_test_results.json',cls.results)
if __name__=='__main__':unittest.main()
