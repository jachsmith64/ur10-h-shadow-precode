"""Keep the operator's live program, state, caches and temporary files on D:."""
from pathlib import Path
import os
import subprocess
import sys

RUNTIME_ROOT = Path('D:/UR10_Data/H_GROUP/H_UR10_CB3_SHADOW_V1_R4_2')
CACHE_ROOT = Path('D:/UR10_Data/H_GROUP/runtime_cache')
RUNTIME_PYTHON = RUNTIME_ROOT / '.venv/Scripts/python.exe'


def prepare_runtime(entry_file):
    """Forward the old entry to the single D: installation before any device import."""
    sys.dont_write_bytecode = True
    entry = Path(entry_file).resolve()
    target = RUNTIME_ROOT / entry.name
    if not (RUNTIME_ROOT / '.h_runtime_ready.json').is_file() or not target.is_file():
        raise RuntimeError('D盘运行目录尚未完成部署，已停止启动；不会回退到C盘保存：' + str(RUNTIME_ROOT))
    directories = {'TEMP': CACHE_ROOT / 'temp', 'TMP': CACHE_ROOT / 'temp',
                   'TMPDIR': CACHE_ROOT / 'temp', 'MPLCONFIGDIR': CACHE_ROOT / 'matplotlib',
                   'XDG_CACHE_HOME': CACHE_ROOT / 'cache'}
    for key, path in directories.items():
        path.mkdir(parents=True, exist_ok=True)
        os.environ[key] = str(path)
    os.environ['PYTHONIOENCODING'] = 'utf-8'
    os.environ['PYTHONDONTWRITEBYTECODE'] = '1'
    # A caller may have imported tempfile before reaching this entry.
    import tempfile
    tempfile.tempdir = str(CACHE_ROOT / 'temp')
    if not RUNTIME_PYTHON.is_file():
        raise RuntimeError('D盘Python环境不完整，已停止启动：' + str(RUNTIME_PYTHON))
    if entry.parent != RUNTIME_ROOT.resolve() or Path(sys.executable).resolve() != RUNTIME_PYTHON.resolve():
        raise SystemExit(subprocess.call([str(RUNTIME_PYTHON), '-B', str(target), *sys.argv[1:]], cwd=RUNTIME_ROOT))
    os.chdir(RUNTIME_ROOT)
    return RUNTIME_ROOT


def storage_report():
    import tempfile
    return dict(runtime_root=str(RUNTIME_ROOT), working_directory=str(Path.cwd()),
                python_executable=sys.executable, python_base_prefix=sys.base_prefix,
                calibrations=str(RUNTIME_ROOT / 'calibrations'),
                field_profiles=str(RUNTIME_ROOT / 'configs/field_profiles'),
                operator_records=str(RUNTIME_ROOT / 'results'),
                cabinet_sessions=str(RUNTIME_ROOT.parent / '.h_hardware_sessions'),
                temporary_files=tempfile.gettempdir(), matplotlib_cache=os.environ['MPLCONFIGDIR'],
                other_cache=os.environ['XDG_CACHE_HOME'], bytecode_writes_disabled=sys.dont_write_bytecode)
