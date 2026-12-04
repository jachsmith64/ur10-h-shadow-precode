"""One-time, non-destructive D: deployment. No GUI, SDK or device operations."""
from pathlib import Path
import hashlib
import json
import shutil
import subprocess
import time

SOURCE = Path(__file__).resolve().parents[1]
TARGET = Path('D:/UR10_Data/H_GROUP/H_UR10_CB3_SHADOW_V1_R4_2')
BASE = TARGET.parent


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def dump(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding='utf-8')


def deploy():
    assert TARGET.drive.upper() == 'D:' and TARGET.resolve().is_relative_to(Path('D:/UR10_Data/H_GROUP').resolve())
    if TARGET.exists():
        raise RuntimeError('Target already exists; refusing an unaudited replacement: ' + str(TARGET))
    legacy_gate = SOURCE.parent / '.h_hardware_sessions'
    target_gate = TARGET.parent / '.h_hardware_sessions'
    if list(legacy_gate.glob('*.json')) or list(target_gate.glob('*.json')):
        raise RuntimeError('A cabinet lock needs its existing recovery workflow; migration did not change it.')
    names = set()
    for args in (['ls-files', '-z'], ['ls-files', '--others', '--exclude-standard', '-z']):
        names.update(subprocess.check_output(['git', *args], cwd=SOURCE).decode().split('\0'))
    names = {n for n in names if n and (SOURCE / n).is_file()
             and (not n.startswith('validation/') or n == 'validation/locked_reference_validation.json')}
    # Include real local state, which git deliberately ignores. Historical validation fixtures stay separate.
    field = {}
    for directory in ('configs', 'calibrations', 'results'):
        for path in (SOURCE / directory).rglob('*'):
            if path.is_file() and '__pycache__' not in path.parts:
                name = path.relative_to(SOURCE).as_posix()
                names.add(name)
                field[name] = digest(path)
    manifest = []
    for name in sorted(names):
        source, target = SOURCE / name, TARGET / name
        if source.is_symlink():
            raise RuntimeError('Unexpected source link: ' + str(source))
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, target)
        original, copied = digest(source), digest(target)
        assert original == copied, name
        manifest.append(dict(file=name, sha256=original, bytes=source.stat().st_size))
    target_gate.mkdir(parents=True, exist_ok=True)
    for path in legacy_gate.glob('*.mutex'):
        dest = target_gate / path.name
        if not dest.exists():
            shutil.copy2(path, dest)
    acceptance = json.loads((SOURCE / 'validation/auto_nine_grouped/acceptance.json').read_text('utf-8'))
    assert acceptance['passed'] and acceptance['tests'] == 12
    for name, expected in acceptance['source_manifest'].items():
        assert digest(TARGET / name) == expected, name
    assert all(digest(SOURCE / name) == expected and digest(TARGET / name) == expected for name, expected in field.items())
    receipt = dict(source=str(SOURCE), target=str(TARGET), source_manifest=manifest,
                   original_field_files_copied_without_changes=field,
                   core_runtime_matches_12_passed_targeted_tests=True,
                   original_C_records_preserved=True, old_D_experiments_preserved=True,
                   historical_development_validation_not_copied=True,
                   active_cabinet_locks_seen=False, hardware_connections=0,
                   migration_timestamp_ns=time.time_ns())
    dump(TARGET / 'storage_migration_receipt.json', receipt)
    dump(TARGET / '.h_runtime_ready.json', dict(source=str(SOURCE), target=str(TARGET), ready=True))
    print(json.dumps(dict(target=str(TARGET), files=len(manifest), bytes=sum(row['bytes'] for row in manifest), field_files=len(field), receipt=str(TARGET / 'storage_migration_receipt.json')), ensure_ascii=False, indent=2))


if __name__ == '__main__':
    deploy()
