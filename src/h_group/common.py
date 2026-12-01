from __future__ import annotations
import csv,hashlib,json,math,os,threading,time
from pathlib import Path
from types import MappingProxyType
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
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
    p=Path(p);p.parent.mkdir(parents=True,exist_ok=True)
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
    def __init__(self):self._lock=threading.Lock();self._value=MappingProxyType({})
    def publish(self,row):
        value=MappingProxyType({k:tuple(v) if isinstance(v,list) else v for k,v in row.items()})
        with self._lock:self._value=value
    def latest(self):
        with self._lock:return self._value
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
        self.path=Path(path);self.fields=tuple(fields);self.lock=threading.Lock();self.rows=0;self.digest=hashlib.sha256()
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
