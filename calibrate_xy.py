"""Offline coefficient fit from externally known relative X/Y displacements.
No hardware connection or motion implementation exists in this script.
"""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent/'src'))
import argparse,numpy as np
from h_group.common import load_json,save_json,ROOT
from h_group.configuration import Calibration
def fit(data):
    if data.get('model')=='perspective':
        from h_group.plane_calibration import fit_model,MARKER,COORDINATES
        samples=data['samples'];pixels=[r['marker_px'] for r in samples];base=np.asarray([r['base_um'] for r in samples],float)/1000
        if len(samples)<4:raise ValueError('四点单应至少需要四个绝对像素/已知YZ点对')
        plane=data.get('plane','XY');scale=data.get('visual_mm_per_pixel')
        mapping=fit_model('perspective',pixels,base,scale)
        out=load_json(ROOT/'configs'/('h_xy_calibration.json' if plane=='YZ' else 'h_legacy_xy_calibration_template.json'))
        out.update({k:data[k] for k in ('calibration_id','date','camera_serial','placement_id')})
        out.update(mapping);out.update(valid=True,plane=plane,base_axes=['Y','Z'] if plane=='YZ' else ['X','Y'],input_units='absolute_pixel',marker_definition=MARKER,pixel_coordinate_system=COORDINATES,
            visual_mm_per_pixel=scale,image_settings=data.get('image_settings',{}),independent_accuracy='未测',fit_basis='four_point_homography; not independent accuracy',
            raw_point_pairs=[dict(role='fit',point_id=f'P{i+1}',marker_px=list(p),known_xy_mm=list(b),visual_mm_per_pixel=scale,known_source=r.get('known_source','externally supplied known coordinates')) for i,(p,b,r) in enumerate(zip(pixels,base,samples))])
        candidate=Calibration(out)
        if not candidate.valid:raise ValueError(candidate.reason)
        return out
    s=data['samples'];base=np.array([r['base_um'] for r in s],float);visual=np.array([r['visual_shift_mm'] for r in s],float)*1000
    if base.ndim!=2 or base.shape[1]!=2 or len(base)<4 or visual.shape!=base.shape or not np.isfinite(base).all() or not np.isfinite(visual).all():raise ValueError('至少四份同参考X/Y已知位移样本，字段base_um[2]和visual_shift_mm[2]')
    if np.linalg.matrix_rank(base)<2:raise ValueError('缺独立X和Y方向样本，不能只用X直线拟合二维矩阵')
    g=np.linalg.lstsq(base,visual,rcond=None)[0].T
    plane=data.get('plane','XY')
    if plane not in ('XY','YZ'):raise ValueError('未知标定平面')
    if np.linalg.matrix_rank(visual-visual.mean(0))<2:raise ValueError('视觉点严格共线，无法生成二维G')
    out=load_json(ROOT/'configs'/('h_xy_calibration.json' if plane=='YZ' else 'h_legacy_xy_calibration_template.json'))
    out.update({k:data[k] for k in ['calibration_id','date','camera_serial','placement_id']});out.update(valid=True,plane=plane,base_axes=['Y','Z'] if plane=='YZ' else ['X','Y'],G_visual_rows_robot_columns=g.tolist(),validated_known_displacements=s)
    for key in ('visual_mm_per_pixel','image_settings','marker_definition','pixel_coordinate_system'):
        if key in data:out[key]=data[key]
    if plane=='YZ' and out.get('visual_mm_per_pixel'):
        from h_group.plane_calibration import MARKER,COORDINATES
        out.update(marker_definition=MARKER,pixel_coordinate_system=COORDINATES)
    out['independent_accuracy']='未测';out['fit_basis']='four_or_more_known_displacements; fit residual is not independent accuracy'
    c=Calibration(out)
    if not c.valid:raise ValueError(c.reason)
    out['fit_residual_visual_um']=float(np.sqrt(np.mean(np.sum((base@g.T-visual)**2,axis=1))));return out
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('samples');p.add_argument('--output',required=True);a=p.parse_args()
    target=Path(a.output)
    if target.exists():raise SystemExit('输出文件已存在，请另存并核对后手动替换现场标定文件。')
    save_json(target,fit(load_json(a.samples)));print(target)
