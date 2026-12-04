"""Check both old entry points and actual Tk scenes with fake devices only."""
from pathlib import Path
import hashlib
import json
import os
import subprocess
import sys

TARGET = Path('D:/UR10_Data/H_GROUP/H_UR10_CB3_SHADOW_V1_R4_2')
SOURCE = Path(json.loads((TARGET / 'storage_migration_receipt.json').read_text('utf-8'))['source'])
OUT = TARGET / 'validation/storage_D'


def snapshot():
    paths = []
    for folder in ('configs', 'calibrations', 'results'):
        paths.extend(p for p in (SOURCE / folder).rglob('*') if p.is_file())
    return {str(p.relative_to(SOURCE)): dict(sha256=hashlib.sha256(p.read_bytes()).hexdigest(), modified_ns=p.stat().st_mtime_ns) for p in paths}


def run():
    sys.path[:0]=[str(TARGET),str(TARGET/'src')]
    from runtime_location import prepare_runtime
    prepare_runtime(TARGET/'main.py')
    OUT.mkdir(parents=True, exist_ok=True)
    before = snapshot()
    from h_group.common import save_json,CsvLog,storage_path
    from h_group.artifacts import Artifacts
    forbidden=SOURCE/'results'/'D_storage_rejection_probe'
    assert not forbidden.exists()
    rejected=[]
    for name,action in (
        ('JSON',lambda:save_json(forbidden/'probe.json',{})),
        ('CSV',lambda:CsvLog(forbidden/'probe.csv',('a',))),
        ('experiment_root',lambda:Artifacts(forbidden,'practice','standard',{})),
        ('existing_C_path',lambda:storage_path(SOURCE/'configs/h_config.json')),
    ):
        try:action()
        except ValueError as exc:rejected.append(dict(kind=name,error=str(exc)))
        else:raise AssertionError('C output accepted: '+name)
    assert len(rejected)==4 and not forbidden.exists()
    save_json(OUT/'actual_D_write.json',dict(passed=True,synthetic=True))
    paths, reports = [], []
    for name, command in (
        ('original_BAT', ['cmd', '/d', '/c', str(SOURCE / 'run_H_ui.bat'), '--storage-probe']),
        ('original_main', [sys.executable, '-B', str(SOURCE / 'main.py'), '--storage-probe']),
    ):
        completed = subprocess.run(command, cwd=SOURCE, capture_output=True, timeout=60)
        (OUT / (name + '.log')).write_bytes(completed.stdout + completed.stderr)
        assert completed.returncode == 0, completed.stderr
        report = json.loads(completed.stdout.decode('utf-8-sig'))
        assert Path(report['runtime_root']).resolve() == TARGET.resolve()
        assert report['bytecode_writes_disabled']
        paths.extend(value for key, value in report.items() if key != 'bytecode_writes_disabled')
        reports.append(dict(entry=name, passed=True, report=report))
    assert all(Path(path).drive.upper() == 'D:' for path in paths)
    # Resume only the paused UI acceptance: no hardware, no full-length scientific run.
    completed = subprocess.run(['cmd', '/d', '/c', str(SOURCE / 'run_H_ui.bat'), '--offline-showcase', str(OUT / 'UI')], cwd=SOURCE, capture_output=True, timeout=150)
    (OUT / 'UI_run.log').write_bytes(completed.stdout + completed.stderr)
    assert completed.returncode == 0, (completed.stdout, completed.stderr)
    showcase = json.loads((OUT / 'UI/showcase_receipt.json').read_text('utf-8'))
    assert showcase['passed'] and len(showcase['scenes']) == 3 and not showcase['SDK_network_attempts']
    after = snapshot()
    assert before == after, 'Old C: state changed during the D: launch checks'
    result = dict(passed=True, entry_points=reports, C_state_unchanged=True, C_state_files=len(before),
                  UI_scenes_passed=3, GUI_visual_review='pending image inspection',C_output_rejections=rejected,
                  screenshots=str(OUT / 'UI'), SDK_network_attempts=showcase['SDK_network_attempts'],
                  real_hardware=False, all_test_outputs_on_D=True)
    (OUT / 'storage_acceptance.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    run()
