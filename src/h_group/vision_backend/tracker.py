"""E TemplateIC equations and quality rules, namespace-isolated for H."""
import numpy as np
import cv2
from .vendor import camera as old, config as oldconfig
oldconfig.CHECKERBOARD_INNER_CORNERS=(11,8)
oldconfig.CHECKER_SQUARE_MM=3.
oldconfig.CHECKER_RESIDUAL_WARNING_PX=1.5
oldconfig.VISION_ROI=None
oldconfig.SHOW_PREVIEW=False
DEFAULT=dict(B=dict(win=21,levels=2,iterations=20,epsilon=.001,fb_max_px=.25,subpix_window=9,rows=[1,3,4,6],columns=[2,5,8],min_fraction=.8,residual_max_px=.25),
 C=dict(patch=48,iterations=12,step_limit_px=4.,epsilon_px=.0008,final_step_max_px=.06,normalized_rms_max=.12),
 quality=dict(max_abs_rotation_deg=.5,max_scale_change=.0025,relocalize_interval=16))

def ordered(points):
 g=np.asarray(points).reshape(8,11,2)
 if g[-1,:,1].mean()<g[0,:,1].mean():g=g[::-1]
 if g[:,-1,0].mean()<g[:,0,0].mean():g=g[:,::-1]
 return g.reshape(-1,2).copy()

def coordinate_image(image,settings=None):
 """Crop for recognition; absolute marker coordinates retain the full-frame origin."""
 settings=settings or {}
 if settings.get('camera_matrix') is not None:
  image=cv2.undistort(image,np.asarray(settings['camera_matrix'],float),np.asarray(settings.get('distortion'),float))
 roi=(settings or {}).get('roi')
 if roi is None:return image,np.zeros(2)
 x,y,w,h=roi
 if any(type(v) is not int for v in roi) or min(x,y)<0 or min(w,h)<=0 or x+w>image.shape[1] or y+h>image.shape[0]:raise ValueError('ROI与实际图像不相容')
 return image[y:y+h,x:x+w],np.array([x,y],float)

def marker_gray(image,settings=None):
 """Saved H marker preprocessing; do not reapply vendor ROI or undistortion."""
 gray=image.copy() if image.ndim==2 else cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
 kernel=(settings or {}).get('gaussian_blur_kernel',oldconfig.GAUSSIAN_BLUR_KERNEL)
 if kernel>1:gray=cv2.GaussianBlur(gray,(kernel,kernel),0)
 return gray

def bad(reason,relocalized=False,**kw):return dict(valid=False,shift_px=np.full(2,np.nan),shift_mm=np.full(2,np.nan),quality=0.,reason=reason,relocalized=relocalized,**kw)

class Base:
 def __init__(self,cfg=None):
  self.cfg=cfg or DEFAULT;self.tracker=old.CheckerboardTracker();self.ref=None;self.scale=None;self.failures=0;self.lost=False;self.frame=-1;self.initial_failed=False
  self.coordinate_settings={};self.crop_origin=np.zeros(2);self.pixel_origin=np.zeros(2);self.planar_mapping=False
 def initialize(self,image):
  if self.planar_mapping:gray=marker_gray(image,self.coordinate_settings);origin=np.zeros(2)
  else:gray,_,origin,_=old.preprocess_frame(image)
  result,pts,timing=self.tracker.process(gray)
  if pts is None:self.initial_failed=True;return None
  self.ref=ordered(pts);self.center=self.ref.mean(0);self.scale=self.tracker.mm_per_pixel;self.pixel_origin=self.crop_origin+origin;return gray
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
  valid=not reason or self.planar_mapping
  return dict(valid=valid,shift_px=shift if valid else np.full(2,np.nan),shift_mm=shift*self.scale if valid else np.full(2,np.nan),quality=float(np.exp(-res)),reason=reason,relocalized=relocalized,residual_px=res,rotation_deg=angle,scale=scale,
              marker_px=np.asarray(pts[0])+self.pixel_origin,reference_marker_px=np.asarray(ref[0])+self.pixel_origin,
              planar_scope_note=reason if self.planar_mapping else '')
 def recover(self,image):
  if self.frame%self.cfg['quality']['relocalize_interval']:return None
  gray=marker_gray(image,self.coordinate_settings) if self.planar_mapping else old.preprocess_frame(image)[0];pts,_,_=self.tracker._find_corners(gray)
  return ordered(pts) if pts is not None else None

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
  image,self.crop_origin=coordinate_image(image,self.coordinate_settings)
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

class RetryMixin:
 """Only pre-initialization failure is retried, at most once every16 calls."""
 def process(self,image,timestamp):
  if self.ref is None and self.initial_failed:
   if (self.frame+1)%16:
    self.frame+=1;return bad('initialization_retry_wait')
   self.initial_failed=False
  return super().process(image,timestamp)
class RetryC(RetryMixin,TemplateIC):
    pass
