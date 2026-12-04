"""One fresh frame, conservative whole-batch envelope, no robot sender."""
from __future__ import annotations
from dataclasses import dataclass
import time
import cv2
import numpy as np
from .configuration import Calibration
from .plane_calibration import inverse_finite,fit_model,COORDINATES
from .calibration_capture import ordered_corner_observation
from .queue_plan import digest


def field_g(calibration,observation,plane=None):
    cal=Calibration(calibration);cal.require_field(plane)
    data=cal.data
    if data.get('pixel_coordinate_system',COORDINATES)!=COORDINATES: raise ValueError('像素坐标系不匹配')
    scale=data.get('visual_mm_per_pixel')
    auxiliary=data.get('queue_G_from_same_session',{})
    if scale is None:scale=auxiliary.get('visual_mm_per_pixel')
    if scale is None and plane=='YZ':
        scales=[r['visual_mm_per_pixel'] for r in data.get('raw_point_pairs',[]) if r.get('role')=='fit' and r.get('visual_mm_per_pixel')]
        scale=float(np.median(scales)) if scales else None
        if scale is None:raise ValueError('YZ预检缺同次现场标定的s(mm/px)，不能用新帧尺度冒充旧参考')
    if scale is None:
        # Legacy G used tracker scale measured at its reference, not a fixed 67 um.
        scale=observation.get('visual_mm_per_pixel')
    if scale is None or not np.isfinite(scale) or scale<=0: raise ValueError('缺视觉尺度单位')
    g=data.get('G_visual_rows_robot_columns',auxiliary.get('G_visual_rows_robot_columns'))
    basis='same_session_auxiliary_G' if auxiliary and cal.model=='perspective' and g is not None else 'selected_G'
    if g is None and cal.model=='perspective':
        rows=[r for r in data.get('raw_point_pairs',[]) if r.get('role')=='fit' and r.get('marker_px') is not None and r.get('known_xy_mm') is not None]
        if len(rows)<3: raise ValueError('透视模型缺同一九点原始点对，不能冒充 G')
        scales=[r['visual_mm_per_pixel'] for r in rows if r.get('visual_mm_per_pixel')]
        scale=float(np.median(scales)) if scales else scale
        g=fit_model('G',[r['marker_px'] for r in rows],[r['known_xy_mm'] for r in rows],scale)['G_visual_rows_robot_columns']
        basis='G_rebuilt_from_selected_perspective_raw_pairs'
    inv=inverse_finite(g,(2,2))
    return np.asarray(g,float),inv,float(scale),basis


def plan_xy(plan):
    for row in plan.trials:
        scale=plan.scale if row.family=='H2' else 1.
        pts=np.asarray(row.points,float)*scale
        # Axis-aligned base box encloses all straights, blends and reset segments.
        for x in (pts[:,0].min(),pts[:,0].max()):
            for y in (pts[:,1].min(),pts[:,1].max()):
                yield row.trial_id,(float(x),float(y))


def evaluate(plan,observation,calibration,*,actual_wh,camera_serial,placement_id,origin,guard_center,frame_pose=None):
    """Returns red/green/unverified. Never trusts configured sensor height."""
    base=dict(status='unverified',plan_sha256=plan.sha256,correction_sent=False,actual_wh=list(actual_wh),warnings=[])
    try:
        if not observation.get('valid'): raise ValueError(observation.get('reason','角点缺测'))
        if calibration.get('camera_serial')!=camera_serial or calibration.get('placement_id')!=placement_id: raise ValueError('相机/摆位与标定不匹配')
        settings=calibration.get('image_settings',{})
        if list(settings.get('resolution_wh',[]))!=list(actual_wh): raise ValueError('实际帧宽高与标定不匹配；不得按名义1464高度放行')
        if list(observation.get('resolution_wh',[]))!=list(actual_wh): raise ValueError('角点与实际帧坐标不同')
        corners=np.asarray(observation['corners_px'],float)
        if corners.shape!=(88,2) or not np.isfinite(corners).all(): raise ValueError('88角点坐标无效')
        g,inv,s,basis=field_g(calibration,observation,'YZ' if plan.plane=='YZ' else None)
        spacing=[observation['horizontal_spacing_px'],observation['vertical_spacing_px']]
        if not all(np.isfinite(v) and v>0 for v in spacing): raise ValueError('本帧格距不可用')
        padding=2.5*max(spacing)
        low,high=corners.min(0)-padding,corners.max(0)+padding
        limits=np.array(actual_wh,float)-1
        lower=np.zeros(2);upper=limits.copy()
        if settings.get('roi'):
            x,y,w,h=settings['roi'];lower=np.array([x,y],float);upper=np.minimum(upper,[x+w-1,y+h-1])
        envelopes=[]
        axes=(1,2) if plan.plane=='YZ' else (0,1)
        offset=(np.asarray(frame_pose)[list(axes)]-np.asarray(origin)[list(axes)])*1000 if frame_pose is not None else np.zeros(2)
        envelopes.append(dict(trial_id='CURRENT',xy_mm=offset.tolist(),low=low.tolist(),high=high.tolist()))
        for trial_id,xy in plan_xy(plan):
            shift=g@(np.asarray(xy)-offset)/s
            envelopes.append(dict(trial_id=trial_id,xy_mm=xy,low=(low+shift).tolist(),high=(high+shift).tolist()))
        lows=np.array([r['low'] for r in envelopes]);highs=np.array([r['high'] for r in envelopes])
        all_low,all_high=lows.min(0),highs.max(0)
        margins=np.c_[lows[:,0]-lower[0],lows[:,1]-lower[1],upper[0]-highs[:,0],upper[1]-highs[:,1]]
        idx,side=np.unravel_index(np.argmin(margins),margins.shape)
        # Legacy undistortion support is diagnostic; real frame/ROI margins remain hard.
        if settings.get('camera_matrix') is not None:
            try:
                k=np.asarray(settings['camera_matrix'],float);dist=np.asarray(settings.get('distortion'),float)
                size=settings.get('camera_matrix_resolution_wh')
                if (size is not None and tuple(size)!=tuple(actual_wh)) or (
                        k.shape==(3,3) and not (0<=k[0,2]<actual_wh[0] and 0<=k[1,2]<actual_wh[1])):
                    base['warnings'].append('旧相机畸变矩阵的尺寸或主点与实际帧不匹配，去畸变掩码仅供诊断')
                elif k.shape!=(3,3) or not np.isfinite(k).all() or not np.isfinite(dist).all():
                    base['warnings'].append('旧相机畸变矩阵或系数无效，去畸变掩码不可用')
                else:
                    mx,my=cv2.initUndistortRectifyMap(k,dist,None,k,tuple(actual_wh),cv2.CV_32FC1)
                    valid=(mx>=0)&(my>=0)&(mx<actual_wh[0])&(my<actual_wh[1])
                    for lo,hi in zip(lows,highs):
                        a=np.maximum(np.floor(lo).astype(int),0);b=np.minimum(np.ceil(hi).astype(int),limits.astype(int))
                        if (a<=b).all() and not valid[a[1]:b[1]+1,a[0]:b[0]+1].all():
                            base['warnings'].append('预测包络进入旧去畸变掩码的无效区，实际图框/ROI余量已核验')
                            break
            except (cv2.error,TypeError,ValueError) as exc:
                base['warnings'].append(f'旧去畸变掩码无法计算：{exc}')
        feasible_low,feasible_high=lower-all_low,upper-all_high
        feasible=bool((feasible_low<=feasible_high).all())
        translation=np.maximum(feasible_low,np.minimum(np.zeros(2),feasible_high)) if feasible else None
        base_move=inv@(s*translation) if feasible else None
        guard_ok=False
        if feasible:
            axes=(1,2) if plan.plane=='YZ' else (0,1)
            def suggested_pose(xy):
                p=np.array(origin[:3]);p[list(axes)]+=(base_move+xy)/1000;return p
            current=np.array((frame_pose if frame_pose is not None else origin)[:3],float);current[list(axes)]+=base_move/1000
            guard_ok=(np.linalg.norm(current-np.asarray(guard_center[:3]))<(.099 if plan.plane=='YZ' else .019)
                and all(np.linalg.norm(suggested_pose(xy)-np.asarray(guard_center[:3]))<(.099 if plan.plane=='YZ' else .019) for _,xy in plan_xy(plan)))
        base.update(status='green' if margins.min()>=0 else 'red',minimum_margin_px=float(margins.min()),
            limiting_trial=envelopes[idx]['trial_id'],limiting_xy_mm=envelopes[idx]['xy_mm'],side=('left','top','right','bottom')[side],
            excess_px=max(0.,float(-margins.min())),horizontal_spacing_px=spacing[0],vertical_spacing_px=spacing[1],padding_px=padding,
            board_box_px=[low.tolist(),high.tolist()],envelopes=envelopes,
            translation_feasible=feasible,suggested_pixel_translation=None if translation is None else translation.tolist(),
            suggested_base_move_mm=None if base_move is None or not guard_ok else base_move.tolist(),suggestion_guard_compatible=guard_ok,
            G_visual_rows_robot_columns=g.tolist(),visual_mm_per_pixel=s,G_basis=basis,calibration_id=calibration['calibration_id'])
        base.update(plane=plan.plane,base_axes=['Y','Z'] if plan.plane=='YZ' else ['X','Y'],frame_pose=frame_pose,frame_relative_to_O_mm=offset.tolist())
    except (ValueError,KeyError,TypeError,np.linalg.LinAlgError) as exc: base['reason']=str(exc)
    return base


@dataclass(frozen=True)
class GreenToken:
    plan_sha256: str
    context_sha256: str
    frame_host_ns: int
    origin: tuple
    guard_center: tuple

    def valid_for(self,plan,context,pose,guard,now_ns):
        return (plan.sha256==self.plan_sha256 and digest(context)==self.context_sha256
            and 0<=now_ns-self.frame_host_ns<=2_000_000_000 and tuple(guard)==self.guard_center
            and np.linalg.norm(np.array(pose[:3])-self.origin[:3])<.0001
            and np.linalg.norm(np.array(pose[3:])-self.origin[3:])<.001)
