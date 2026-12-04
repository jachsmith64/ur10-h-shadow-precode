"""Hardware-free independent field readiness probes. Writes only into a temporary review directory."""
import importlib.abc
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace
import threading
import numpy as np
HERE = Path(__file__).resolve().parent
CANDIDATE = HERE / 'candidate'
sys.path[:0] = [str(CANDIDATE / 'src'), str(CANDIDATE / 'tests')]

def forbidden(*a, **kw):
    raise AssertionError('device or network is forbidden')
socket.socket.connect = socket.socket.connect_ex = socket.create_connection = forbidden

class DenyDevices(importlib.abc.MetaPathFinder):

    def find_spec(self, fullname, path=None, target=None):
        if fullname.split('.')[0] in {'rtde_control', 'rtde_receive', 'rtde_io', 'dashboard_client', 'MvCameraControl_class', 'MvImport'}:
            forbidden()
sys.meta_path.insert(0, DenyDevices())
from h_group.common import StateCache, load_json, save_json
from h_group.hardware import NominalMotionOwner
from h_group.runner import Signals
from h_group.h2_runtime import QueueMotionOwner
from h_group.characteristic_batch import CharacteristicRunner
from h_group.guard_registration import GuardRegistration
from h_group.session_gate import CabinetLease, gate_path
from h_group.queue_plan import DispatchAuthority, QueuePath, make_plan, admission_errors
from sj_pretest.h_safety import ConsecutiveTCPSpeed
from sj_pretest.workspace_guard import TCPWorkspaceGuard
from test_yz_revision import state, C, O, Receiver, registration
from yz_fixtures import Cabinet, Fixture
if len(sys.argv) > 1 and sys.argv[1] == 'child':
    folder = Path(sys.argv[2])
    with_dir = folder / 'fake_guard'
    tx = GuardRegistration('TEST_YZ', load_json(CANDIDATE / 'configs/h_yz_config.json')['motion_evidence'], directory=with_dir, gate_root=folder / 'fake_gate', receiver_factory=lambda _: Receiver(C))
    try:
        old = tx.old['registration_id']
        tx.preview()
        updated = tx.commit(first_confirmed=True, second_confirmed=True)
        print(json.dumps(dict(second_process_acquired=True, version_changed=old != updated['registration_id'], confirmed=tx.committed, center_unchanged=tuple(updated['tcp_pose_m_rotvec_rad']) == C)))
    finally:
        tx.close()
    sys.exit(0)

def stop_reject(d):
    with Fixture(d) as f:
        runner = CharacteristicRunner(f.context, 'B', f.registration('B'), task_entry=f.entry)
        runner.prepare()
        session = runner.session
        dev = f.devices[-1]
        calls = []
        dev.control.stopL = lambda a: calls.append(a) or False
        # The state is uncertain about a previous command. Fresh stationary telemetry remains available.
        session.robot._H_motion_possible = True
        runner.cancel()
        err = None
        try:
            runner.close_session()
        except Exception as exc:
            err = repr(exc)
        old_lock = gate_path(f.context.ip, f.gate).exists()
        second = CabinetLease(f.context.ip, d / 'second', f.gate)
        acquired = False
        try:
            second.acquire()
            acquired = True
        except Exception:
            pass
        finally:
            if acquired:
                second.release()
        return dict(fake_stopL_calls=calls, stop_request=session.stop_report.get('stop_request'), stationary=session.stop_report.get('observed_stationary'), cleanup_pending=session.cleanup_report.get('pending'), old_lock_present=old_lock, second_owner_acquired=acquired, close_error=err, same_batch_cancelled=runner.cancelled.is_set(), moveL_calls=sum((len(x.commands) for x in f.devices)))

def sparse():
    out = {}
    for delta, count in [(0.008, 4), (0.016, 126)]:
        gate = ConsecutiveTCPSpeed();hits=[];peak=0;quality=[];inputs=[]
        for i in range(count):
            sample=state(5+i*delta,160.0,axis=0)
            try:
                if gate.add(sample,sample.host_ns):hits.append(i+1)
            except ValueError as exc:
                quality.append(dict(sample=i+1,cabinet_s=sample.robot_timestamp_s,type=type(exc).__name__,error=str(exc)))
            peak=max(peak,gate.count)
            inputs.append(dict(cabinet_s=sample.robot_timestamp_s,speed_x_mm_s=160.,count=gate.count))
        out[str(delta)]=dict(speed_x_mm_s=160,count=count,span_s=round(delta*(count-1),4),triggers=hits,max_count=peak,gaps=gate.gaps,coverage_faults=quality,input_samples=inputs,statistics=gate.statistics())
    return out

def margin(d):
    d.mkdir()
    tx = registration(d)
    try:
        tx.preview()
        tx.commit(first_confirmed=True, second_confirmed=True)
    finally:
        tx.close()
    o = (C[0], C[1] - 0.09895, C[2], *C[3:])
    last = (C[0], C[1] - 0.09902, C[2], *C[3:])
    dev = Cabinet()
    dev.pose = np.array(o)
    sig = Signals()
    sig.cfg = load_json(CANDIDATE / 'configs/h_yz_config.json')
    owner = QueueMotionOwner(StateCache(), sig, robot_factory=lambda: dev, synthetic=True)
    owner.connect(require_control=True)
    guard = TCPWorkspaceGuard(d, robot_ip='TEST_YZ', radius_m=0.1)
    # The real guard and real command/IK chain are used; suppress only the asynchronous watchdog thread.
    owner.workspace_guard = guard
    owner.workspace_guard_healthy = lambda: True
    plan = make_plan('B', plane='YZ')
    owner.authority = DispatchAuthority(plan, o, owner.session_id, threading.Event())
    path = QueuePath(plan, 'B02', o)
    orig = owner.read_state
    injected = []

    def read(**kwargs):
        if kwargs.get('coherence_budget_s') is not None and (not injected):
            with dev._sample_lock:
                dev.pose = np.array(last)
                dev._sample_slot = None
            injected.append(True)
        return orig(**kwargs)
    owner.read_state = read
    try:
        owner.prepare_queue_path(path)
        err = None
        try:
            owner.execute_queue_path(path)
        except Exception as exc:
            err = repr(exc)
        return dict(validated_actual_mm=1000 * math.dist(C[:3], o[:3]), final_actual_mm=1000 * math.dist(C[:3], last[:3]), nominal_envelope_max_mm=max((1000 * math.dist(C[:3], p[:3]) for p in path.bound_vertices())), send_difference_mm=(owner._yz_first_displacement or {}).get('d_mm'), moveL_calls=len(dev.commands), error=err)
    finally:
        owner.disconnect()

def batch_gap(d):
    with Fixture(d) as f:
        f.context.site['robot']['ip'] = 'TEST_YZ'
        save_json(d / 'site.json', f.context.site)
        observed = {}

        def notified(kind, value):
            if kind == 'phase' and isinstance(value, str) and value.startswith('A01 趟间'):
                observed['batch_state'] = runner.summary['state']
                observed['queue_position'] = [x['status'] for x in runner.summary['trials'][:2]]
                observed['same_cabinet_gate_exists'] = gate_path('TEST_YZ', f.gate).exists()
                proc = subprocess.run([sys.executable, '-B', str(Path(__file__).resolve()), 'child', str(d)], capture_output=True, text=True, timeout=8)
                observed['child_exit'] = proc.returncode
                observed['child'] = json.loads(proc.stdout) if proc.returncode == 0 else proc.stderr[-600:]
                runner.cancel()
        runner = CharacteristicRunner(f.context, 'A', f.registration('A'), notify=notified, task_entry=f.entry)
        runner.prepare()
        runner.approve()
        runner.run()
        observed['final_batch_state'] = runner.summary['state']
        observed['batch_reason'] = runner.summary.get('reason')
        observed['calls'] = sum((len(x.commands) for x in f.devices))
        return observed

def settings(d):
    with Fixture(d) as f:
        r = CharacteristicRunner(f.context, 'B', f.registration('B'), task_entry=f.entry)
        cfg = dict(r.registration)
        finite_settings = dict(payload_kg=cfg['total_mass_kg'], tcp_offset=cfg['active_tcp'], payload_cog_m=cfg['cog_m'])
        actual = dict(finite_settings)
        actual['payload_cog_m'] = [float('nan'), 0.5, 0.0]
        check = None
        try:
            r.check_tool(actual)
        except Exception as exc:
            check = repr(exc)
        levels = {}
        for s, m in [('nan', float('nan')), ('infinite', float('inf')), ('added_exceeds_total', cfg['total_mass_kg'] + 2)]:
            levels[s] = admission_errors(r.plan, dict(cfg, added_mass_kg=m))
        return dict(cog_readback='[NaN, 0.5, 0.0] m', registered_cog=cfg['cog_m'], tool_check_error=check, batch_B_admission_errors=levels)
if __name__ == '__main__':
    results = {}
    with tempfile.TemporaryDirectory(dir=HERE) as temp:
        base = Path(temp)
        for key, fn in [('sparse', lambda _: sparse()), ('rejected', stop_reject), ('margin', margin), ('tool', settings), ('gap', batch_gap)]:
            try:
                results[key] = fn(base / key)
            except Exception:
                import traceback
                results[key] = dict(unexpected=traceback.format_exc())
            print(key, results[key], flush=True)
            (HERE / 'independent_probes.json').write_text(json.dumps(results, ensure_ascii=False, indent=2, allow_nan=False))
