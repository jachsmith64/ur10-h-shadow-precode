from __future__ import annotations
import csv,hashlib,json,math,os,threading,time
from pathlib import Path
from types import MappingProxyType
from collections import deque
import numpy as np

ROOT=Path(__file__).resolve().parents[2]

def storage_path(p):
    """Resolve an output and prevent the deployed D: program writing to another drive."""
    p=Path(p).expanduser()
    if not p.is_absolute():p=ROOT/p
    if ROOT.drive.upper()=='D:' and p.resolve().drive.upper()!='D:':
        raise ValueError('程序保存位置必须在D盘，请重新选择输出文件夹：'+str(p))
    return p
def clean(x):
    if isinstance(x,np.ndarray):return clean(x.tolist())
    if isinstance(x,np.generic):return clean(x.item())
    if isinstance(x,(dict,MappingProxyType)):return {str(k):clean(v) for k,v in x.items()}
    if isinstance(x,(tuple,list)):return [clean(v) for v in x]
    if isinstance(x,float) and not math.isfinite(x):return None
    if isinstance(x,Path):return str(x)
    return x
def sha_file(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()
def load_json(p):return json.loads(Path(p).read_text(encoding='utf-8-sig'))
def save_json(p,x):
    p=storage_path(p);p.parent.mkdir(parents=True,exist_ok=True)
    tmp=p.with_name(p.name+'.tmp')
    with tmp.open('w',encoding='utf-8',newline='\n') as f:
        json.dump(clean(x),f,ensure_ascii=False,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
    os.replace(tmp,p)
def finite(x):
    try:return x is not None and math.isfinite(float(x))
    except (TypeError,ValueError):return False
def resolve(p):
    p=Path(p);return p if p.is_absolute() else ROOT/p
class StateCache:
    """Read-only numerical snapshots; no robot or Control handle is retained."""
    def __init__(self):self._lock=threading.Lock();self._value=MappingProxyType({});self._history=deque(maxlen=8192)
    def publish(self,row):
        value=MappingProxyType({k:tuple(v) if isinstance(v,list) else v for k,v in row.items()})
        with self._lock:
            self._value=value;self._history.append(value)
    def latest(self):
        with self._lock:return self._value
    def nearest(self,host_ns,max_gap_ns=300_000_000):
        with self._lock:
            history=tuple(self._history)
        candidates=[r for r in history if finite(r.get('host_ns'))]
        row=min(candidates,key=lambda r:abs(r['host_ns']-host_ns)) if candidates else None
        return row if row is not None and abs(row['host_ns']-host_ns)<=max_gap_ns else None
    def retire_history(self):
        """After all readers and the hardware owner close; keep the last value.

        This is only the live alignment cache. Recorded CSV/RAW and stop
        evidence are independent and remain on disk.
        """
        with self._lock:
            count=len(self._history);self._history.clear();return count
class FirstCause:
    def __init__(self):self._lock=threading.Lock();self.first=None;self.others=[]
    def set(self,module,code,*,actual=None,threshold=None,tick_no=None,frame_id=None,axis=None,error='',host_ns=None):
        row=clean(dict(module=module,condition_code=code,actual=actual,threshold=threshold,tick_no=tick_no,
            frame_id=frame_id,axis=axis,exception_original=str(error),host_ns=host_ns or time.perf_counter_ns()))
        with self._lock:
            if self.first is None:self.first=row
            else:self.others.append(row)
        return row
class CsvLog:
    def __init__(self,path,fields):
        self.path=storage_path(path);self.fields=tuple(fields);self.lock=threading.Lock();self.rows=0;self.digest=hashlib.sha256()
        self.file=self.path.open('x',encoding='utf-8-sig',newline='');self.writer=csv.DictWriter(self.file,fieldnames=self.fields)
        self.writer.writeheader();self.file.flush();self.closed=False
    def write(self,row):
        row=clean(row)
        with self.lock:
            cells={k:('' if row.get(k) is None else row.get(k,'')) for k in self.fields}
            self.writer.writerow(cells);self.file.flush();self.rows+=1
            self.digest.update((json.dumps([str(cells[k]) for k in self.fields],ensure_ascii=False)+'\n').encode('utf-8'))
    def close(self):
        with self.lock:
            if not self.closed:self.file.flush();os.fsync(self.file.fileno());self.file.close();self.closed=True
