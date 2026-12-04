"""Check the real D: inputs, interpreter, old entry points and advanced Tk fields."""
from pathlib import Path
import hashlib
import importlib.abc
import json
import os
import socket
import subprocess
import sys

TARGET = Path('D:/UR10_Data/H_GROUP/H_UR10_CB3_SHADOW_V1_R4_2')


def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(4 * 1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def run():
    sys.path[:0] = [str(TARGET), str(TARGET / 'src')]
    from runtime_location import prepare_runtime, storage_report
    prepare_runtime(TARGET / 'main.py')
    from h_group.common import load_json, save_json, storage_path
    from h_group.configuration import read_config
    receipt = load_json(TARGET / 'storage_completion_receipt.json')
    out = Path(receipt['audit'])
    source = Path(load_json(TARGET / 'storage_migration_receipt.json')['source'])
    snapshot = lambda: {str(p): (p.stat().st_mtime_ns, sha(p)) for directory in ('configs', 'calibrations', 'results')
                       for p in (source / directory).rglob('*') if p.is_file()}
    before = snapshot()
    rows = receipt['recordings']
    for row in rows:
        original, copied = Path(row['source']), Path(row['target'])
        assert sha(original) == sha(copied) == row['sha256']
        assert original.stat().st_mtime_ns == row['original_modified_ns']
    assert all(Path(p).drive.upper() == 'D:' for k, p in storage_report().items() if k != 'bytecode_writes_disabled')
    for name in ('h_config.json', 'h_yz_config.json'):
        cfg = read_config(TARGET / 'configs' / name)
        assert all(Path(p).drive.upper() == 'D:' for p in cfg['output_roots'].values())
    try:
        storage_path(source / 'results/forbidden_output')
    except ValueError:
        pass
    else:
        raise AssertionError('C: output was accepted')

    reports = []
    for name, command in (
        ('original_BAT', ['cmd', '/d', '/c', str(source / 'run_H_ui.bat'), '--storage-probe']),
        ('original_main', [sys.executable, '-B', str(source / 'main.py'), '--storage-probe']),
    ):
        result = subprocess.run(command, cwd=source, capture_output=True, timeout=60, check=True)
        (out / (name + '.log')).write_bytes(result.stdout + result.stderr)
        report = json.loads(result.stdout.decode('utf-8-sig'))
        assert report['bytecode_writes_disabled']
        assert all(Path(p).drive.upper() == 'D:' for k, p in report.items() if k != 'bytecode_writes_disabled')
        reports.append(dict(entry=name, report=report, passed=True))

    # Observe the actual GUI while blocking all device imports and network calls.
    attempts = []
    def blocked(*args, **kwargs):
        attempts.append('network')
        raise AssertionError('No hardware/network in storage validation')
    socket.socket.connect = socket.socket.connect_ex = socket.create_connection = blocked
    class NoSDK(importlib.abc.MetaPathFinder):
        def find_spec(self, fullname, path=None, target=None):
            if fullname.split('.')[0] in {'rtde_control', 'rtde_receive', 'rtde_io', 'dashboard_client', 'MvCameraControl_class', 'MvImport'}:
                attempts.append(fullname)
                raise AssertionError('No SDK in storage validation')
    sys.meta_path.insert(0, NoSDK())
    import tkinter as tk
    from PIL import ImageGrab
    from h_group.ui import App
    from h_group.runner import Signals, run_trial
    root = tk.Tk()
    app = App(root, runtime_plane='YZ', prewarm=False)
    fields = {}
    try:
        app.notebook.select(1)
        root.geometry('1500x940+0+0')
        root.update()
        fields = {name: getattr(app, name).get() for name in
                  ('calibration', 'field_calibration', 'video', 'sidecar', 'robot_log', 'output')}
        assert all(Path(p).drive.upper() == 'D:' for p in fields.values()), fields
        assert all(Path(p).is_file() for k, p in fields.items() if k != 'output')
        for label, (mode, _) in app.modes.items():
            app.mode.set(label)
            app.on_mode()
            assert app.output.get() == app._output_defaults[mode]
        app.output.set(str(out / 'custom_output'))
        app.on_mode()
        assert app.output.get() == str(out / 'custom_output'), 'Manual D: output must be preserved'
        app.mode.set(next(iter(app.modes)))
        app.output.set('')
        app.on_mode()
        root.update()
        ImageGrab.grab(bbox=(root.winfo_rootx(), root.winfo_rooty(),
                            root.winfo_rootx() + root.winfo_width(), root.winfo_rooty() + root.winfo_height())).save(out / 'advanced_all_D.png')
        replay_label = next(label for label, value in app.modes.items() if value[0] == 'replay')
        app.mode.set(replay_label)
        app.on_mode()
        request = app.make_request()
        assert (request.replay_start_index, request.replay_end_index) == (315, 686)
        request.output_root = str(out / 'real_replay')
    finally:
        app._destroy_window()
    # The original real clip and recorded robot log must still complete the normal replay path.
    result = run_trial(request, signals=Signals(), confirm=lambda *_: False)
    assert result['outcome'] == 'completed', result
    assert Path(result['directory']).drive.upper() == 'D:'
    assert not attempts
    assert before == snapshot(), 'Validation changed C: operator state'
    acceptance = dict(passed=True, fields=fields, entry_points=reports, real_replay=result,
                      recording_SHA256_verified=3, original_recordings_preserved=True,
                      C_operator_state_unchanged=True, device_network_attempts=attempts,
                      screenshot=str(out / 'advanced_all_D.png'), python=storage_report(), real_hardware=False)
    save_json(out / 'acceptance.json', acceptance)
    receipt.update(status='accepted', acceptance=str(out / 'acceptance.json'))
    save_json(TARGET / 'storage_completion_receipt.json', receipt)
    print(json.dumps(dict(passed=True, fields=fields, real_replay_outcome=result['outcome'],
                          acceptance=str(out / 'acceptance.json'), device_network_attempts=attempts), ensure_ascii=False))


if __name__ == '__main__':
    run()
