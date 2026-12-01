"""Offline additions only. Frozen algorithms.py is imported without modification."""
from pathlib import Path
import os,sys,time,json,hashlib,csv,copy
sys.dont_write_bytecode=True
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
import numpy as np,cv2
cv2.setNumThreads(1)
import algorithms as frozen
P=Path(__file__).resolve().parent
R=P/'results';E=P/'evidence'
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def clean(x):
 if isinstance(x,np.ndarray):return clean(x.tolist())
 if isinstance(x,np.generic):return clean(x.item())
 if isinstance(x,dict):return {k:clean(v) for k,v in x.items()}
 if isinstance(x,(list,tuple)):return [clean(v) for v in x]
 if isinstance(x,float) and not np.isfinite(x):return None
 return x
def save(p,x):
 p=Path(p);p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(clean(x),ensure_ascii=False,indent=2),encoding='utf-8')
def load(p):return json.loads(Path(p).read_text(encoding='utf-8'))
def csvout(p,rows):
 if not rows:return
 fields=list(dict.fromkeys(k for x in rows for k in x))
 with Path(p).open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fields);w.writeheader();w.writerows([{k:json.dumps(clean(v),ensure_ascii=False) if isinstance(v,(dict,list,tuple,np.ndarray)) else v for k,v in x.items()} for x in rows])
def ms(a):
 a=np.asarray(a)*1000
 return dict(n=len(a),p50_ms=float(np.percentile(a,50)),p95_ms=float(np.percentile(a,95)),p99_ms=float(np.percentile(a,99)),max_ms=float(np.max(a))) if len(a) else dict(n=0)
class RetryMixin:
 """Only pre-initialization failure is retried, at most once every16 calls."""
 def process(self,image,timestamp):
  if self.ref is None and self.initial_failed:
   if (self.frame+1)%16:
    self.frame+=1;return frozen.bad('initialization_retry_wait')
   self.initial_failed=False
  return super().process(image,timestamp)
class RetryB(RetryMixin,frozen.SparseLK):pass
class RetryC(RetryMixin,frozen.TemplateIC):pass
def robust_scale(images,square_mm=3.0):
 """Fixed rule: pooled scalar similarity slope of centered 11x8 grid, median over8 references.
 Equal-weight all corners in each frame; reject frame with missing detection or residual>1.5px.
 No motion, generator spacing, previous CSV or truth arguments."""
 grid=np.array([[c,r] for r in range(8) for c in range(11)],float);grid-=grid.mean(0)
 vals=[];details=[]
 for image in images:
  gray,*_=frozen.old.preprocess_frame(image)
  tr=frozen.old.CheckerboardTracker();res,pts,timing=tr.process(gray)
  if pts is None:details.append(dict(valid=False));continue
  pts=frozen.ordered(pts).astype(float);pts-=pts.mean(0)
  M=np.linalg.lstsq(grid,pts,rcond=None)[0]
  residual=float(np.sqrt(np.mean(np.sum((grid@M-pts)**2,axis=1))))
  # Best isotropic rotation scale from all88 corners; no known pixel spacing.
  u,s,vt=np.linalg.svd(grid.T@pts);rot=u@vt
  spacing=float(np.sum((grid@rot)*pts)/np.sum(grid*grid))
  value=float(square_mm/spacing);valid=residual<=1.5 and spacing>0
  details.append(dict(valid=valid,mm_px=value,residual_px=residual,pixel_spacing_estimate=spacing))
  if valid:vals.append(value)
 return dict(mm_px=float(np.median(vals)) if len(vals)>=4 else None,accepted=len(vals),requested=len(images),frames=details,rule='median of per-frame global isotropic similarity slopes;>=4/8 required;physical square3mm nominal')
def ledger(kind,name,seconds,**kw):
 f=E/'v2_attempt_ledger.json';d=load(f) if f.exists() else dict(algorithm_limit_s=1800,algorithm_s=0,attempts=[])
 d['algorithm_s']+=seconds;d['attempts'].append(dict(kind=kind,name=name,seconds=seconds,**kw));save(f,d)
 if d['algorithm_s']>1800:raise RuntimeError('V2 algorithm budget exceeded')
def freeze():
 save(E/'v2_rules_freeze.json',dict(created_utc=time.strftime('%Y-%m-%dT%H:%M:%SZ',time.gmtime()),files={x:sha(P/x) for x in ['algorithms.py','real_v2.py','real_run.py','synthetic_v2.py']},retry_interval_calls=16,scale_reference_count=8,scale_rule='single scalar median pooled global grid similarity, residual<=1.5px,>=4validframes',synthetic_conditions=['D0','D7','V0'],independent_seeds=[2026101501,2026101502],real_tuning_allowed=False,exposure='6.5ms configuration reference;actual recording exposure unconfirmed'))
if __name__=='__main__':freeze()
