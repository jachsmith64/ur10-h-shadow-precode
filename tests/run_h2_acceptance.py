"""Separate runner: original tests are preserved byte-for-byte."""
import hashlib,importlib.abc,json,socket,sys,time,unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'tests')]
attempts=[]
def block(*a,**kw):
    attempts.append('network');raise AssertionError('Offline verification forbids network')
socket.socket.connect=socket.socket.connect_ex=socket.create_connection=block
class NoSDK(importlib.abc.MetaPathFinder):
    def find_spec(self,fullname,path=None,target=None):
        if fullname.split('.')[0] in {'rtde_control','rtde_receive','rtde_io','dashboard_client','MvCameraControl_class','MvImport'}:
            attempts.append(fullname);raise AssertionError('Offline verification forbids hardware SDK')
sys.meta_path.insert(0,NoSDK())
reporting=len(sys.argv)>1 and sys.argv[1]=='reporting'
start=time.perf_counter();suite=unittest.defaultTestLoader.discover(str(ROOT/'tests'),pattern='test_h2_reporting.py' if reporting else 'test_h2_*.py')
result=unittest.TextTestRunner(verbosity=2).run(suite)
out=ROOT/'validation/h2';out.mkdir(parents=True,exist_ok=True)
(out/('reporting_acceptance.json' if reporting else 'acceptance.json')).write_text(json.dumps(dict(tests=result.testsRun,failures=len(result.failures),errors=len(result.errors),
    skipped=len(result.skipped),device_network_attempts=attempts,elapsed_s=time.perf_counter()-start,passed=result.wasSuccessful() and not attempts,
    source_manifest={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted((ROOT/'src').rglob('*.py'))}),indent=2),encoding='utf-8')
print('Blocked device or network attempts:',attempts)
sys.exit(0 if result.wasSuccessful() and not attempts else 1)
