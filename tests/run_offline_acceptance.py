"""Run on A Windows with the existing H virtual environment."""
import importlib.abc
import os
from pathlib import Path
import runpy
import socket
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / 'validation' / 'r42_acceptance'


def run_case(case):
    attempts = []

    def block(*_args, **_kwargs):
        attempts.append('socket connection')
        raise AssertionError('Device/network connection forbidden during H verification')

    class BlockDeviceImports(importlib.abc.MetaPathFinder):
        def find_spec(self, fullname, path=None, target=None):
            if fullname.split('.')[0] in {'rtde_control', 'rtde_receive', 'rtde_io',
                                         'dashboard_client', 'MvCameraControl_class', 'MvImport'}:
                attempts.append(fullname)
                raise AssertionError('Device SDK forbidden during H verification')

    socket.socket.connect = socket.socket.connect_ex = socket.create_connection = block
    sys.meta_path.insert(0, BlockDeviceImports())
    if case in ('original', 'regressions','r2','r3','r4','r41','r42'):
        pattern = {'original':'test_h_*.py','regressions':'test_review_regression.py','r2':'test_r2_regression.py','r3':'test_r3_regression.py','r4':'test_r4_regression.py','r41':'test_r41_batch.py','r42':'test_r42_calibration.py'}[case]
        suite = unittest.defaultTestLoader.discover(str(ROOT / 'tests'), pattern=pattern)
        success = unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful()
    elif case == 'locked':
        result = runpy.run_path(str(ROOT / 'validate_locked_reference.py'))['validate']()
        print([(r['policy'],r['rows'],r['passed']) for r in result['policies']])
        success = result['all_passed']
    elif case=='equal_replay':
        runpy.run_path(str(ROOT/'tests/replay_equal_rate.py'),run_name='__main__');success=True
    else:
        script = ROOT / 'tests' / 'ui_acceptance.py'
        sys.argv = [str(script), case]
        runpy.run_path(str(script), run_name='__main__')
        success = True
    print('Blocked device or network attempts:', attempts)
    return success and not attempts


if __name__ == '__main__':
    if len(sys.argv) > 1:
        sys.exit(0 if run_case(sys.argv[1]) else 1)
    OUTPUT.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, PYTHONIOENCODING='utf-8', PYTHONDONTWRITEBYTECODE='1')
    for case in ['locked','original','regressions','r2','r3','r4','r41','r42','practice:0','replay:0','practice:1']:
        log = OUTPUT / (case.replace(':', '_') + '.log')
        with log.open('w',encoding='utf-8') as handle:
            child = subprocess.run([sys.executable,'-B',__file__,case],cwd=ROOT,env=env,
                                   stdout=handle,stderr=subprocess.STDOUT,timeout=120)
        print(case, child.returncode, flush=True)
        if child.returncode:
            print(log.read_text(encoding='utf-8'))
            sys.exit(child.returncode)
