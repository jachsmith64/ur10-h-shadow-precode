"""Only this change's offline acceptance; deny all hardware SDK/network use."""
from pathlib import Path
import hashlib,importlib.abc,json,socket,sys,time,unittest
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'tests')];attempts=[]
def blocked(*a,**kw):attempts.append('network');raise AssertionError('No network in automatic calibration acceptance')
socket.socket.connect=socket.socket.connect_ex=socket.create_connection=blocked
class NoSDK(importlib.abc.MetaPathFinder):
    def find_spec(self,fullname,path=None,target=None):
        if fullname.split('.')[0] in {'rtde_control','rtde_receive','rtde_io','dashboard_client','MvCameraControl_class','MvImport'}:attempts.append(fullname);raise AssertionError('No hardware SDK in acceptance')
sys.meta_path.insert(0,NoSDK());start=time.perf_counter()
def manifest():return {p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted((ROOT/'src').rglob('*.py'))}
before=manifest();suite=unittest.defaultTestLoader.discover(str(ROOT/'tests'),pattern='test_auto_nine_groups.py' if '--groups' in sys.argv else 'test_auto_nine_core.py' if '--core' in sys.argv else 'test_auto_nine_*.py')
result=unittest.TextTestRunner(verbosity=2).run(suite);after=manifest();out=ROOT/'validation/auto_nine_grouped';out.mkdir(parents=True,exist_ok=True)
receipt=dict(passed=result.wasSuccessful() and not attempts and before==after,tests=result.testsRun,failures=len(result.failures),errors=len(result.errors),elapsed_s=time.perf_counter()-start,SDK_network_attempts=attempts,source_manifest=before,source_unchanged_during_run=before==after,synthetic=True,real_hardware=False)
(out/('groups_acceptance.json' if '--groups' in sys.argv else 'core_acceptance.json' if '--core' in sys.argv else 'acceptance.json')).write_text(json.dumps(receipt,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps({k:v for k,v in receipt.items() if k!='source_manifest'},ensure_ascii=False));sys.exit(not receipt['passed'])
