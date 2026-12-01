"""Standard-library only interpreter discovery; no device operations."""
from pathlib import Path
import json,os,subprocess,sys
ROOT=Path(__file__).resolve().parent
def select_python():
    candidates=[os.environ.get('H_PYTHON'),str(ROOT/'.venv/Scripts/python.exe')]
    local=ROOT/'configs/h_local_paths.json'
    if local.exists():
        try:candidates.append(json.loads(local.read_text(encoding='utf-8-sig')).get('python_executable'))
        except (ValueError,OSError):pass
    candidates.append(sys.executable)
    for exe in dict.fromkeys(x for x in candidates if x):
        if not Path(exe).is_file():continue
        p=subprocess.run([exe,'-c','import numpy,cv2,scipy,PIL,matplotlib,tkinter'],capture_output=True)
        if p.returncode==0:return exe
    raise RuntimeError('No Python with H dependencies. Set H_PYTHON or install requirements in this project .venv; see H_GROUP_GUIDE.md.')
if __name__=='__main__':
    os.environ['PYTHONIOENCODING']='utf-8';os.environ['PYTHONDONTWRITEBYTECODE']='1'
    try:
        exe=select_python()
        if '--probe' in sys.argv:print(exe)
        else:raise SystemExit(subprocess.call([exe,str(ROOT/'main.py'),*sys.argv[1:]],cwd=ROOT))
    except Exception as exc:print(str(exc),file=sys.stderr);raise SystemExit(1)
