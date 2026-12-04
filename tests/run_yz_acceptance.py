import hashlib,importlib.abc,json,socket,sys,time,unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'tests')]
attempts=[]
def blocked(*_,**__):attempts.append('network');raise AssertionError('Offline YZ acceptance forbids network')
socket.socket.connect=socket.socket.connect_ex=socket.create_connection=blocked
class NoSDK(importlib.abc.MetaPathFinder):
    def find_spec(self,fullname,path=None,target=None):
        if fullname.split('.')[0] in {'rtde_control','rtde_receive','rtde_io','dashboard_client','MvCameraControl_class','MvImport'}:attempts.append(fullname);raise AssertionError('Offline YZ acceptance forbids hardware SDK')
sys.meta_path.insert(0,NoSDK());start=time.perf_counter()
def source_manifest():
    paths=list((ROOT/'src').rglob('*.py'))+list((ROOT/'configs').glob('h_*.json'))+[ROOT/'calibrate_xy.py',ROOT/'run_H_ui.bat']
    return {p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(paths)}
source_before=source_manifest()
test_paths=sorted((ROOT/'tests').glob('test_yz_*.py'))+[ROOT/'tests/yz_fixtures.py',Path(__file__)]
test_before={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in test_paths}
OUT=ROOT/'validation/yz_revision';OUT.mkdir(parents=True,exist_ok=True)
mode=next((s[2:] for s in sys.argv[1:] if s.startswith('--')),'final')
(OUT/(mode+'_source_start.json')).write_text(json.dumps(dict(start_wall_time_ns=time.time_ns(),source_manifest=source_before,test_manifest=test_before),indent=2),encoding='utf-8')
pattern='test_yz_review_fixes.py' if '--review' in sys.argv else 'test_yz_revision.py' if '--quick' in sys.argv else 'test_yz_additional.py' if '--additional' in sys.argv else 'test_yz_supplement.py' if '--supplement' in sys.argv else 'test_yz_*.py'
names=['test_yz_pipeline.YZPipeline.test_20_reset_fast_stop_with_blocked_event_writer','test_yz_pipeline.YZPipeline.test_21_C_receive_observer_trips_on_four_fresh_X_only_speed_samples'] if '--faults' in sys.argv else ['test_yz_pipeline.YZPipeline.test_12_one_H2_V_and_reference_normals_with_real_sampling_monitor','test_yz_pipeline.YZPipeline.test_13_active_manual_stop_is_stopL_2_once_no_reset'] if '--smoke' in sys.argv else None
suite=unittest.defaultTestLoader.loadTestsFromNames(names) if names else unittest.defaultTestLoader.discover(str(ROOT/'tests'),pattern=pattern)
result=unittest.TextTestRunner(verbosity=2).run(suite)
OUT=ROOT/'validation/yz_revision';OUT.mkdir(parents=True,exist_ok=True)
source_after=source_manifest()
test_after={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in test_paths}
receipt=dict(passed=result.wasSuccessful() and not attempts and source_before==source_after and test_before==test_after,tests=result.testsRun,failures=len(result.failures),errors=len(result.errors),skipped=len(result.skipped),
    elapsed_s=time.perf_counter()-start,SDK_network_attempts=attempts,source_manifest=source_before,source_unchanged_during_run=source_before==source_after,test_manifest=test_before,tests_unchanged_during_run=test_before==test_after)
(OUT/('review_acceptance.json' if '--review' in sys.argv else 'quick_acceptance.json' if '--quick' in sys.argv else 'additional_acceptance.json' if '--additional' in sys.argv else 'supplement_acceptance.json' if '--supplement' in sys.argv else 'fault_acceptance.json' if '--faults' in sys.argv else 'smoke_acceptance.json' if '--smoke' in sys.argv else 'acceptance.json')).write_text(json.dumps(receipt,ensure_ascii=False,indent=2),encoding='utf-8')
print('Blocked device or network attempts:',attempts)
sys.exit(0 if receipt['passed'] else 1)
