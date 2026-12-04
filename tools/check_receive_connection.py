"""Focused offline connection/guard regression; deny all device SDK/network calls."""
from pathlib import Path
import hashlib,importlib.abc,json,socket,sys,time,unittest
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT/'src'),str(ROOT/'tests')]
from runtime_location import prepare_runtime
prepare_runtime(ROOT/'main.py')
attempts=[]
def blocked(*_a,**_kw):attempts.append('network');raise AssertionError('offline network denied')
socket.create_connection=socket.socket.connect=socket.socket.connect_ex=blocked
class Deny(importlib.abc.MetaPathFinder):
    def find_spec(self,fullname,path=None,target=None):
        if fullname.split('.')[0] in {'rtde_control','rtde_receive','rtde_io','dashboard_client','MvCameraControl_class','MvImport'}:attempts.append(fullname);raise AssertionError('offline SDK denied')
sys.meta_path.insert(0,Deny())
def manifest():return {p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted((ROOT/'src').rglob('*.py'))}
before=manifest();start=time.perf_counter()
suite=unittest.defaultTestLoader.loadTestsFromName('test_receive_connection')
suite.addTests(unittest.defaultTestLoader.loadTestsFromName('test_auto_nine_profiles'))
suite.addTests(unittest.defaultTestLoader.loadTestsFromNames([
    'test_yz_revision.YZRevision.test_04_receive_only_atomic_center_and_version_match',
    'test_yz_revision.YZRevision.test_05_registration_cancel_move_changed_generation_and_latch',
]))
result=unittest.TextTestRunner(verbosity=2).run(suite);after=manifest()
receipt=dict(passed=result.wasSuccessful() and before==after and not attempts,tests=result.testsRun,failures=len(result.failures),errors=len(result.errors),
             elapsed_s=time.perf_counter()-start,source_manifest=before,source_unchanged_during_run=before==after,SDK_network_attempts=attempts,synthetic=True,real_hardware=False)
out=ROOT/'validation/receive_connection';out.mkdir(parents=True,exist_ok=True)
(out/'acceptance.json').write_text(json.dumps(receipt,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps({k:v for k,v in receipt.items() if k!='source_manifest'},ensure_ascii=False));raise SystemExit(not receipt['passed'])
