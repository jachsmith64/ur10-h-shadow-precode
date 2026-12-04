"""Complete the operator-requested D: migration without changing source recordings."""
from pathlib import Path
from datetime import datetime
import hashlib
import json
import os
import shutil
import subprocess
import time

SOURCE = Path(__file__).resolve().parents[1]
TARGET = Path('D:/UR10_Data/H_GROUP/H_UR10_CB3_SHADOW_V1_R4_2')
BASE_PYTHON = Path('C:/Users/kinli/AppData/Local/Programs/Python/Python312')
OLD_VENV = Path('C:/Users/kinli/Documents/Codex/2026-10-02/UR10_CB3_single_joint_pretest_local_acceptance/.venv')
NEW_BASE = TARGET / '.python312'
NEW_VENV = TARGET / '.venv'


def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(4 * 1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def dump(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    os.replace(temporary, path)


def run():
    assert TARGET.resolve().is_relative_to(Path('D:/UR10_Data/H_GROUP').resolve())
    assert SOURCE.drive.upper() == 'C:' and (TARGET / '.h_runtime_ready.json').is_file()
    assert not NEW_BASE.exists() and not NEW_VENV.exists(), 'Do not overwrite an existing Python deployment'
    assert not list((TARGET.parent / '.h_hardware_sessions').glob('*.json')), 'Active or unrecovered cabinet session'
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    audit = TARGET / 'validation' / ('complete_D_' + stamp)
    audit.mkdir(parents=True, exist_ok=False)
    receipt = dict(status='in_progress', requested_scope='H program runtime and every default input/output on D:',
                   audit=str(audit), started_ns=time.time_ns(), real_hardware=False,
                   original_recordings_preserved=True, research_baseline_freeze=False)
    dump(audit / 'receipt.json', receipt)

    # Save live settings before changing only storage locations.
    config_names = ['h_replay_example.json', 'h_local_paths.json', 'h_config.json', 'h_yz_config.json']
    for name in config_names:
        shutil.copy2(TARGET / 'configs' / name, audit / name)
    replay = json.loads((TARGET / 'configs/h_replay_example.json').read_text('utf-8-sig'))
    copied = []
    for key in ('video', 'sidecar', 'robot_log'):
        old = Path(replay[key])
        assert old.is_file() and old.drive.upper() == 'C:'
        new = TARGET.parent / 'replay_inputs' / old.parent.name / old.name
        assert new.resolve().is_relative_to(TARGET.parent.resolve())
        old_stat = old.stat()
        expected = sha(old)
        new.parent.mkdir(parents=True, exist_ok=True)
        if not new.exists():
            shutil.copy2(old, new)
        assert new.stat().st_size == old_stat.st_size and sha(new) == expected
        assert old.stat().st_mtime_ns == old_stat.st_mtime_ns and sha(old) == expected
        copied.append(dict(kind=key, source=str(old), target=str(new), bytes=old_stat.st_size,
                           sha256=expected, original_modified_ns=old_stat.st_mtime_ns))
        replay[key] = str(new)
    receipt['recordings'] = copied
    dump(audit / 'receipt.json', receipt)
    print('Three real replay files copied and SHA-256 verified.', flush=True)

    # Preserve the exact interpreter and installed dependency files; no downloads/upgrades.
    shutil.copytree(BASE_PYTHON, NEW_BASE)
    env = os.environ.copy()
    env.update(TEMP=str(TARGET.parent / 'runtime_cache/temp'), TMP=str(TARGET.parent / 'runtime_cache/temp'),
               TMPDIR=str(TARGET.parent / 'runtime_cache/temp'), PYTHONDONTWRITEBYTECODE='1')
    env.pop('PYTHONHOME', None)
    env.pop('PYTHONPATH', None)
    for key in ('TEMP', 'TMP', 'TMPDIR'):
        Path(env[key]).mkdir(parents=True, exist_ok=True)
    subprocess.run([str(NEW_BASE / 'python.exe'), '-B', '-m', 'venv', str(NEW_VENV)], env=env, check=True)
    old_packages = OLD_VENV / 'Lib/site-packages'
    new_packages = NEW_VENV / 'Lib/site-packages'
    shutil.copytree(old_packages, new_packages, dirs_exist_ok=True)
    manifest = []
    for old_root, new_root in ((BASE_PYTHON, NEW_BASE), (old_packages, new_packages)):
        for old in old_root.rglob('*'):
            if not old.is_file():
                continue
            new = new_root / old.relative_to(old_root)
            expected = sha(old)
            assert sha(new) == expected, str(new)
            manifest.append(dict(source=str(old), target=str(new), bytes=old.stat().st_size, sha256=expected))
    dump(audit / 'python_file_manifest.json', manifest)
    print('D: Python and dependency files verified: ' + str(len(manifest)), flush=True)

    executable = NEW_VENV / 'Scripts/python.exe'
    probe = subprocess.run([str(executable), '-B', '-c',
        'import sys,json,numpy,cv2,scipy,PIL,matplotlib,tkinter,rtde_control,rtde_receive; '
        'print(json.dumps(dict(executable=sys.executable,base_prefix=sys.base_prefix,paths=sys.path,'
        'numpy=numpy.__version__,opencv=cv2.__version__,scipy=scipy.__version__)))'],
        env=env, check=True, capture_output=True, text=True)
    python_report = json.loads(probe.stdout)
    assert Path(python_report['executable']).resolve() == executable.resolve()
    assert Path(python_report['base_prefix']).resolve() == NEW_BASE.resolve()
    assert all(not p or Path(p).drive.upper() == 'D:' for p in python_report['paths']), python_report
    receipt['python'] = python_report

    # Update defaults on both the live installation and its development source.
    changes = {}
    for name in config_names:
        changes[name] = json.loads((TARGET / 'configs' / name).read_text('utf-8-sig'))
    changes['h_replay_example.json'] = replay
    changes['h_local_paths.json'] = dict(python_executable=str(executable), note='本机H组独立D盘Python环境；依赖版本沿用原环境，不再依赖C盘Python。')
    for name in ('h_config.json', 'h_yz_config.json'):
        for mode in ('practice', 'replay'):
            output = TARGET / 'results' / mode
            output.mkdir(parents=True, exist_ok=True)
            changes[name]['output_roots'][mode] = str(output)
    changed_files = []
    for name, data in changes.items():
        for root in (SOURCE, TARGET):
            path = root / 'configs' / name
            dump(path, data)
            changed_files.append(str(path))
    for name in ('runtime_location.py', 'bootstrap.py', 'run_H_ui.bat', 'src/h_group/ui.py',
                 'tools/complete_d_storage.py', 'tools/verify_complete_d_storage.py'):
        old, new = SOURCE / name, TARGET / name
        backup = audit / 'previous_code' / name
        if new.is_file():
            backup.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(new, backup)
        new.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(old, new)
        assert sha(old) == sha(new)
        changed_files.append(str(new))
    receipt.update(status='deployed_pending_acceptance', changed_files=changed_files,
                   python_manifest=str(audit / 'python_file_manifest.json'), dependency_files_verified=len(manifest),
                   completed_ns=time.time_ns())
    dump(audit / 'receipt.json', receipt)
    dump(TARGET / 'storage_completion_receipt.json', receipt)
    print(json.dumps(dict(audit=str(audit), recordings=len(copied), recording_bytes=sum(r['bytes'] for r in copied),
                          python_executable=str(executable), status=receipt['status']), ensure_ascii=False))


if __name__ == '__main__':
    run()
