"""Causal image interface; no renderer, case, truth, velocity or future arguments."""
from pathlib import Path
import sys,importlib
import numpy as np,cv2
P=Path(__file__).resolve().parent
# Tracker library imports no renderer, case manifest, truth arrays or evaluation module.
BASE=P/'baseline_source/vendor';sys.path.insert(0,str(BASE))
old=importlib.import_module('camera');oldconfig=importlib.import_module('config')
assert Path(old.__file__).resolve().parent==BASE.resolve()
oldconfig.CHECKERBOARD_INNER_CORNERS=(11,8);oldconfig.CHECKER_SQUARE_MM=3.
oldconfig.CHECKER_RESIDUAL_WARNING_PX=1.5 # actual C vision._vision_settings override
oldconfig.VISION_ROI=None;oldconfig.SHOW_PREVIEW=False
DEFAULT=dict(B=dict(win=21,levels=2,iterations=20,epsilon=.001,fb_max_px=.25,subpix_window=9,rows=[1,3,4,6],columns=[2,5,8],min_fraction=.8,residual_max_px=.25),
 C=dict(patch=48,iterations=12,step_limit_px=4.,epsilon_px=.0008,final_step_max_px=.06,normalized_rms_max=.12),
 quality=dict(max_abs_rotation_deg=.5,max_scale_change=.0025,relocalize_interval=16))
def ordered(points):
 g=np.asarray(points).reshape(8,11,2)
 if g[-1,:,1].mean()<g[0,:,1].mean():g=g[::-1]
 if g[:,-1,0].mean()<g[:,0,0].mean():g=g[:,::-1]
 return g.reshape(-1,2).copy()
def bad(reason,relocalized=False,**kw):return dict(valid=False,shift_px=np.full(2,np.nan),shift_mm=np.full(2,np.nan),quality=0.,reason=reason,relocalized=relocalized,**kw)
class Base:
 def __init__(self,cfg=None):
  self.cfg=cfg or DEFAULT;self.tracker=old.CheckerboardTracker();self.ref=None;self.scale=None;self.failures=0;self.lost=False;self.frame=-1;self.initial_failed=False
 def initialize(self,image):
  gray,_,_,_=old.preprocess_frame(image);result,pts,timing=self.tracker.process(gray)
  if pts is None:self.initial_failed=True;return None
  self.ref=ordered(pts);self.center=self.ref.mean(0);self.scale=self.tracker.mm_per_pixel;return gray
 def geometry(self,ref,pts,relocalized=False):
  if len(pts)<3:return bad('too_few_points',relocalized)
  mat,inliers=cv2.estimateAffinePartial2D(ref.astype(np.float64),pts.astype(np.float64),method=cv2.LMEDS)
  if mat is None:return bad('affine_failed',relocalized)
  predicted=cv2.transform(ref[None].astype(np.float32),mat)[0];res=float(np.sqrt(np.mean(np.sum((predicted-pts)**2,axis=1))))
  angle=float(np.rad2deg(np.arctan2(mat[1,0],mat[0,0])));scale=float(np.hypot(mat[0,0],mat[1,0]))
  center=mat[:,:2]@self.center+mat[:,2];shift=center-self.center
  reason=''
  if abs(angle)>self.cfg['quality']['max_abs_rotation_deg']:reason='rotation_outside_planar_translation_scope'
  if abs(scale-1)>self.cfg['quality']['max_scale_change']:reason='depth_or_scale_change'
  valid=not reason
  return dict(valid=valid,shift_px=shift if valid else np.full(2,np.nan),shift_mm=shift*self.scale if valid else np.full(2,np.nan),quality=float(np.exp(-res)),reason=reason,relocalized=relocalized,residual_px=res,rotation_deg=angle,scale=scale)
 def recover(self,image):
  if self.frame%self.cfg['quality']['relocalize_interval']:return None
  gray,_,_,_=old.preprocess_frame(image);pts,_,_=self.tracker._find_corners(gray)
  return ordered(pts) if pts is not None else None
class Original(Base):
 name='A'
 def process(self,image,timestamp):
  self.frame+=1;gray,_,_,pretime=old.preprocess_frame(image);r,pts,tt=self.tracker.process(gray)
  if pts is None:return bad('original_board_detection_failed',stage_ms=dict(pretime,**tt))
  center=np.mean(pts,axis=0)
  if self.ref is None:self.ref=pts.copy();self.center=center.copy();self.scale=self.tracker.mm_per_pixel
  shift=center-self.center
  # C vision.py uses all88 corner centroid; retain original C scale estimation, preprocessing and detection.
  return dict(valid=True,shift_px=shift,shift_mm=shift*self.scale,quality=r['checker_quality'],reason='',relocalized=False,rotation_deg=r['checker_angle_deg'],scale=r['checker_scale'],residual_px=r['checker_residual_px'],stage_ms=dict(pretime,**tt))
class SparseLK(Base):
 name='B'
 def process(self,image,timestamp):
  self.frame+=1;relocalized=False
  if self.initial_failed:return bad('initial_board_not_found')
  if self.ref is None:
   gray=self.initialize(image)
   if gray is None:return bad('initial_board_not_found')
   ids=np.array([r*11+c for r in self.cfg['B']['rows'] for c in self.cfg['B']['columns']]);self.ids=ids;self.active_ref=self.ref[ids];self.pts=self.active_ref.copy();self.previous=image
   return self.geometry(self.active_ref,self.pts)
  p=self.pts;ref=self.active_ref;cfg=self.cfg['B'];current=image
  if self.lost:
   points=self.recover(image)
   if points is None:return bad('awaiting_relocalization')
   p=points[self.ids];self.pts=p;self.previous=image;self.lost=False;relocalized=True
   return self.geometry(ref,p,True)
  x0=max(0,int(p[:,0].min())-40);x1=min(image.shape[1],int(p[:,0].max())+41)
  y0=max(0,int(p[:,1].min())-40);y1=min(image.shape[0],int(p[:,1].max())+41);origin=np.array([x0,y0],dtype=np.float32)
  prev=self.previous[y0:y1,x0:x1];cur=current[y0:y1,x0:x1]
  points=(p-origin).astype(np.float32).reshape(-1,1,2)
  criteria=(cv2.TERM_CRITERIA_COUNT|cv2.TERM_CRITERIA_EPS,cfg['iterations'],cfg['epsilon'])
  nex,st,_=cv2.calcOpticalFlowPyrLK(prev,cur,points,None,winSize=(cfg['win'],cfg['win']),maxLevel=cfg['levels'],criteria=criteria)
  if nex is None:self.lost=True;return bad('LK_failed')
  back,sb,_=cv2.calcOpticalFlowPyrLK(cur,prev,nex,None,winSize=(cfg['win'],cfg['win']),maxLevel=cfg['levels'],criteria=criteria)
  good=st.ravel().astype(bool)&sb.ravel().astype(bool)&(np.linalg.norm(back[:,0]-points[:,0],axis=1)<cfg['fb_max_px'])
  if np.mean(good)<cfg['min_fraction']:self.lost=True;return bad('LK_forward_backward_quality')
  nex=cv2.cornerSubPix(cur,nex,(cfg['subpix_window'],)*2,(-1,-1),criteria)[:,0]+origin
  out=self.geometry(ref[good],nex[good],relocalized)
  if out.get('residual_px',99)>cfg['residual_max_px']:out=bad('LK_shape_residual')
  if not out['valid']:self.lost=True
  self.pts=nex;self.previous=current;return out
class TemplateIC(Base):
 name='C'
 def setup_templates(self,image):
  self.ids=np.array([r*11+c for r in [1,6] for c in [1,9]]);self.anchors=self.ref[self.ids];self.T=[];self.J=[];self.Hinv=[];self.std=[]
  n=self.cfg['C']['patch'];self.grid=np.mgrid[:n,:n][::-1].transpose(1,2,0).astype(np.float32)-(n-1)/2
  for anchor in self.anchors:
   patch=self.sample(image,anchor)
   std=max(float(patch.std()),1);T=(patch-patch.mean())/std
   gx=cv2.Sobel(patch,cv2.CV_32F,1,0,ksize=3)/8/std;gy=cv2.Sobel(patch,cv2.CV_32F,0,1,ksize=3)/8/std
   J=np.stack([gx.ravel(),gy.ravel()],axis=1);J-=J.mean(0);tf=T.ravel();J-=tf[:,None]*(tf@J)[None]/(tf@tf)
   self.T.append(T);self.J.append(J);self.Hinv.append(np.linalg.inv(J.T@J));self.std.append(std)
  self.T=np.array(self.T);self.J=np.array(self.J);self.Hinv=np.array(self.Hinv);self.shift=np.zeros((4,2),dtype=float);self.velocity=np.zeros_like(self.shift)
 def sample(self,image,center):
  n=self.cfg['C']['patch'];m=n//2+6;x=int(np.floor(center[0]));y=int(np.floor(center[1]))
  if x-m<0 or y-m<0 or x+m>=image.shape[1] or y+m>=image.shape[0]:raise ValueError('template_outside_image')
  crop=image[y-m:y+m+1,x-m:x+m+1].astype(np.float32);grid=self.grid+np.array([center[0]-(x-m),center[1]-(y-m)],np.float32)
  # Continuous bilinear weights avoid remap's1/32pixel interpolation-table phase quantization.
  return cv2.getRectSubPix(crop,(n,n),(float(center[0]-(x-m)),float(center[1]-(y-m))))
 def process(self,image,timestamp):
  self.frame+=1;relocalized=False
  if self.initial_failed:return bad('initial_board_not_found')
  if self.ref is None:
   if self.initialize(image) is None:return bad('initial_board_not_found')
   self.setup_templates(image);return self.geometry(self.anchors,self.anchors)
  if self.lost:
   points=self.recover(image)
   if points is None:return bad('awaiting_relocalization')
   self.shift=points[self.ids]-self.anchors;self.velocity[:]=0;self.lost=False;relocalized=True
  p=self.shift+np.clip(self.velocity,-12,12);cfg=self.cfg['C'];max_residual=0.;max_step=0.
  try:
   for k in range(4):
    delta=np.ones(2)*99
    for iteration in range(cfg['iterations']):
     patch=self.sample(image,self.anchors[k]+p[k]);I=(patch-patch.mean())/max(float(patch.std()),1.)
     err=(I-self.T[k]).ravel();delta=self.Hinv[k]@(self.J[k].T@err);delta=np.clip(delta,-cfg['step_limit_px'],cfg['step_limit_px']);p[k]-=delta
     if np.linalg.norm(delta)<cfg['epsilon_px']:break
    max_residual=max(max_residual,float(np.sqrt(np.mean(err*err))));max_step=max(max_step,float(np.linalg.norm(delta)))
  except ValueError:self.lost=True;return bad('template_outside_image')
  if max_residual>cfg['normalized_rms_max'] or max_step>cfg['final_step_max_px']:
   self.lost=True;return bad('IC_convergence_or_photometric_quality',normalized_rms=max_residual,final_step_px=max_step)
  out=self.geometry(self.anchors,self.anchors+p,relocalized)
  self.velocity=p-self.shift;self.shift=p.copy()
  if not out['valid']:self.lost=True
  out.update(normalized_rms=max_residual,final_step_px=max_step);return out
CLASSES={'A':Original,'B':SparseLK,'C':TemplateIC}
