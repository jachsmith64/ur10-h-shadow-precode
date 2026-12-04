"""H shadow-only plane calibration. Accuracy is reported, never a motion gate."""
from __future__ import annotations
import copy,hashlib,json
from datetime import datetime, timezone
from pathlib import Path
import uuid
import numpy as np
from .common import clean, save_json,ROOT,sha_file,load_json

MARKER = 'ordered_11x8_corner_r1_c1'
COORDINATES = 'full_frame_after_existing_undistortion_px'
ACCURACY_NOTE = '精度供参考，可继续；偏差相对于所登记参考，不自动代表绝对精度'

def source_fingerprint(session):
    value=clean(dict(metadata=session.get('metadata',{}),samples=session.get('samples',[]),visual_mm_per_pixel=session.get('visual_mm_per_pixel')))
    return hashlib.sha256(json.dumps(value,sort_keys=True,ensure_ascii=False,allow_nan=False).encode()).hexdigest()


def pair(value):
    try:
        a=np.asarray(value,dtype=float)
        return a if a.shape==(2,) and np.isfinite(a).all() else None
    except (TypeError,ValueError):return None


def inverse_finite(matrix, shape):
    a=np.asarray(matrix,float)
    if a.shape!=shape or not np.isfinite(a).all():raise ValueError('矩阵缺失、维度错误或非有限')
    try:
        with np.errstate(over='ignore',invalid='ignore',divide='ignore'):inv=np.linalg.inv(a)
    except np.linalg.LinAlgError as exc:raise ValueError('矩阵不可逆，无法识别二维映射') from exc
    if not np.isfinite(inv).all():raise ValueError('逆矩阵无法以有限数值表示')
    return inv


def project(h, pixel):
    p=pair(pixel)
    if p is None:return None
    with np.errstate(over='ignore',invalid='ignore',divide='ignore'):
        q=np.asarray(h,float)@np.r_[p,1.]
        if not np.isfinite(q).all() or q[2]==0:return None
        xy=q[:2]/q[2]
    return xy if np.isfinite(xy).all() else None


def grid_points(x_start=0.,x_end=13.,y_center=0.,y_half_span=1.):
    v=np.asarray([x_start,x_end,y_center,y_half_span],float)
    if not np.isfinite(v).all():raise ValueError('点位须为有限毫米值')
    return [dict(point_id=f'P{r*3+c+1}',role='fit',commanded_xy_mm=[float(x),float(y)])
            for r,y in enumerate([y_center-y_half_span,y_center,y_center+y_half_span])
            for c,x in enumerate([x_start,(x_start+x_end)/2,x_end])]


def _normalized(points):
    center=points.mean(0);distance=np.sqrt(np.mean(np.sum((points-center)**2,axis=1)))
    if distance==0:raise ValueError('所有点重合')
    scale=np.sqrt(2.)/distance
    t=np.array([[scale,0,-center[0]*scale],[0,scale,-center[1]*scale],[0,0,1.]])
    return (points-center)*scale,t


def fit_model(name, pixels, base_mm, scale):
    p,b=np.asarray(pixels,float),np.asarray(base_mm,float)
    if len(p)<3 or np.linalg.matrix_rank(b-b.mean(0))<2:raise ValueError('缺独立X/Y点：至少三个不共线的已知位置')
    if name=='G':
        if np.linalg.matrix_rank(p-p.mean(0))<2:raise ValueError('像素点严格共线，不能识别二维 G')
        if not np.isfinite(scale) or scale<=0:raise ValueError('缺同一参考下的视觉mm/px尺度')
        g=np.linalg.lstsq((b-b.mean(0))*1000,(p-p.mean(0))*scale*1000,rcond=None)[0].T
        inverse_finite(g,(2,2))
        return dict(model='G',G_visual_rows_robot_columns=g.tolist(),visual_mm_per_pixel=float(scale),
                    pixel_origin=p.mean(0).tolist(),base_origin_mm=b.mean(0).tolist())
    if len(p)<4 or np.linalg.matrix_rank(p-p.mean(0))<2:raise ValueError('透视模型缺四个非共线二维点')
    pn,tp=_normalized(p);bn,tb=_normalized(b);a=[]
    for (u,v),(x,y) in zip(pn,bn):
        a.extend([[-u,-v,-1,0,0,0,x*u,x*v,x],[0,0,0,-u,-v,-1,y*u,y*v,y]])
    a=np.asarray(a)
    if np.linalg.matrix_rank(a)<8:raise ValueError('点组不能识别平面单应关系')
    _,_,vt=np.linalg.svd(a,full_matrices=True)
    h=np.linalg.inv(tb)@vt[-1].reshape(3,3)@tp
    h=h/(h[2,2] if h[2,2]!=0 else np.linalg.norm(h))
    inverse_finite(h,(3,3))
    return dict(model='perspective',H_pixel_to_base_mm=h.tolist())


def predict(model, pixel):
    p=pair(pixel)
    if p is None:return None
    if model['model']=='perspective':return project(model['H_pixel_to_base_mm'],p)
    with np.errstate(over='ignore',invalid='ignore'):
        xy=np.asarray(model['base_origin_mm'])+inverse_finite(model['G_visual_rows_robot_columns'],(2,2))@(
            (p-np.asarray(model['pixel_origin']))*model['visual_mm_per_pixel'])
    return xy if np.isfinite(xy).all() else None


def errors(model, rows):
    out=[]
    for row in rows:
        p,b=pair(row.get('marker_px')),pair(row.get('known_xy_mm'))
        xy=predict(model,p) if p is not None else None
        out.append(dict(point_id=row.get('point_id'),reference_source=row.get('known_source'),
                        residual_xy_um=((xy-b)*1000).tolist() if xy is not None and b is not None else None))
    valid=[r['residual_xy_um'] for r in out if r['residual_xy_um'] is not None]
    a=np.asarray(valid)
    return dict(samples=len(valid),missing=len(rows)-len(valid),residuals=out,
        rms_xy_um=np.sqrt(np.mean(a*a,axis=0)).tolist() if len(valid) else [None,None],
        max_abs_xy_um=np.max(abs(a),axis=0).tolist() if len(valid) else [None,None])


def analyze_points(session):
    """Preserve all supplied points, compare both fits and explicit validation roles."""
    rows=copy.deepcopy(session.get('samples',[]));usable=[];missing=[]
    for row in rows:
        if row.get('coordinate_compatible') is False or pair(row.get('marker_px')) is None or pair(row.get('known_xy_mm')) is None:
            missing.append(dict(point_id=row.get('point_id'),reason=row.get('coordinate_error') or '缺已知XY或有效绝对像素'));continue
        usable.append(row)
    training=[r for r in usable if r.get('role','fit')=='fit']
    external=[r for r in usable if r.get('role') in ('holdout','x_retest')]
    scale=session.get('visual_mm_per_pixel')
    if scale is None:
        scales=[r['visual_mm_per_pixel'] for r in training if r.get('visual_mm_per_pixel') is not None]
        scale=float(np.median(scales)) if scales else float('nan')
    p=np.asarray([r['marker_px'] for r in training]);b=np.asarray([r['known_xy_mm'] for r in training])
    models={}
    for name in ('G','perspective'):
        try:
            model=fit_model(name,p,b,scale);fit=errors(model,training)
            if external:
                validation=errors(model,external);method='independent_registered_holdout_or_static_X_retest'
            else:
                predicted=[]
                for i,row in enumerate(training):
                    try:
                        chosen=[r for j,r in enumerate(training) if j!=i]
                        held=fit_model(name,[r['marker_px'] for r in chosen],[r['known_xy_mm'] for r in chosen],scale)
                        residual=errors(held,[row])['residuals'][0]
                    except (ValueError,np.linalg.LinAlgError):residual=dict(point_id=row.get('point_id'),residual_xy_um=None)
                    predicted.append(residual)
                a=np.asarray([r['residual_xy_um'] for r in predicted if r['residual_xy_um'] is not None])
                validation=dict(samples=len(a),missing=len(training)-len(a),residuals=predicted,
                    rms_xy_um=np.sqrt(np.mean(a*a,axis=0)).tolist() if len(a) else [None,None],
                    max_abs_xy_um=np.max(abs(a),axis=0).tolist() if len(a) else [None,None])
                method='nine_point_leave_one_out; independent_retest_not_measured'
            xrows=[r for r in usable if r.get('role')=='x_retest']
            xerror=errors(model,xrows)
            repeat=[r for r in usable if r.get('role')=='center_repeat']
            repeat_xy=[predict(model,r['marker_px']) for r in repeat]
            repeat_xy=[v for v in repeat_xy if v is not None]
            pure_x=not xrows or len({r['known_xy_mm'][1] for r in xrows})==1
            same_center=not repeat or len({tuple(r['known_xy_mm']) for r in repeat})==1
            matrix=model.get('G_visual_rows_robot_columns',model.get('H_pixel_to_base_mm'))
            condition=float(np.linalg.cond(matrix))
            models[name]=dict(computable=True,mapping=model,fit=fit,validation=validation,
                validation_method=method,condition_number=condition if np.isfinite(condition) else None,
                condition_note='条件数仅显示，不作准入条件',
                apparent_Y_error_on_static_X_um=([r['residual_xy_um'][1] if r['residual_xy_um'] else None for r in xerror['residuals']] if pure_x else '未测：所登记X复测的参考Y不一致') if xrows else '未测',
                center_repeat=(dict(samples=len(repeat_xy),sample_std_xy_um=(np.std(repeat_xy,axis=0,ddof=1)*1000).tolist() if len(repeat_xy)>1 else None) if same_center else '未测：返回位置的已知XY不一致') if repeat else '未测',
                accuracy_note=ACCURACY_NOTE)
        except (ValueError,TypeError,np.linalg.LinAlgError) as exc:
            models[name]=dict(computable=False,reason=str(exc),accuracy_note='缺可计算二维映射；原始点保留，可补点或换模型')
    valid=[n for n in models if models[n]['computable']];recommended=valid[0] if valid else None
    if len(valid)==2:
        g=np.asarray(models['G']['validation']['rms_xy_um'],float)
        h=np.asarray(models['perspective']['validation']['rms_xy_um'],float)
        # A relative preference, never an accuracy qualification or run/statistics gate.
        if np.isfinite(g).all() and np.isfinite(h).all() and np.linalg.norm(h)<.9*np.linalg.norm(g):recommended='perspective'
    plane=session.get('metadata',{}).get('plane','XY')
    if plane=='YZ':
        for result in models.values():
            if result.get('computable'):
                result['apparent_Z_error_on_static_Y_um']=result.pop('apparent_Y_error_on_static_X_um')
                result['residual_axes']=['Y','Z']
    sources=sorted({str(r.get('known_source','unknown')) for r in rows})
    return clean(dict(plane=plane,base_axes=['Y','Z'] if plane=='YZ' else ['X','Y'],source_fingerprint=source_fingerprint(session),models=models,recommended=recommended,samples=len(rows),fit_samples=len(training),
        missing_points=missing,missing_grid_ids=[f'P{i}' for i in range(1,10) if not any(r.get('point_id')==f'P{i}' and r in usable for r in rows)],
        reference_sources=sources,accuracy_basis='相对于登记参考的偏差；独立基准的绝对精度须另附其依据',
        independent_reference_basis=[dict(point_id=r.get('point_id'),basis=r.get('reference_basis')) for r in rows if r.get('known_source')=='独立基准'],
        acquisition_errors=[dict(point_id=r.get('point_id'),error=r.get('acquisition_error')) for r in rows if r.get('acquisition_error')],
        independent_holdout_samples=len(external),accuracy_note=ACCURACY_NOTE,
        applicable_region=dict(pixel_min=p.min(0).tolist(),pixel_max=p.max(0).tolist(),base_min_mm=b.min(0).tolist(),base_max_mm=b.max(0).tolist()) if training else None))


def save_calibration(session, report, model_name, directory, *, previous_path=None,acquisition_method=None):
    if report.get('source_fingerprint') and report['source_fingerprint']!=source_fingerprint(session):raise ValueError('点对/平面/坐标设置已变化，请重新拟合；旧报告不可另存为新现场模型')
    candidate=report['models'].get(model_name,{})
    if not candidate.get('computable'):raise ValueError('该模型不可计算；原始点保留，请补点或选另一模型')
    metadata=copy.deepcopy(session['metadata'])
    if not all(metadata.get(k) for k in ('camera_serial','placement_id','date','tool_pose')):raise ValueError('请登记相机、摆位、日期与工具姿态')
    data=dict(schema_version=2,calibration_id='FIELD_'+uuid.uuid4().hex,valid=True,kind='field',
        date=metadata['date'],camera_serial=metadata['camera_serial'],placement_id=metadata['placement_id'],
        board_inner_corners=[11,8],square_mm=3.,input_units='absolute_pixel' if model_name=='perspective' else 'visual_um',output_units='base_um',
        marker_definition=MARKER,pixel_coordinate_system=COORDINATES,
        model=model_name,metadata=metadata,image_settings=metadata.get('image_settings',{}),
        accuracy=copy.deepcopy(report),raw_point_pairs=copy.deepcopy(session['samples']),
        registration_history=copy.deepcopy(session.get('history',[])),
        previous_calibration_path=str(previous_path) if previous_path else None,
        saved_at_utc=datetime.now(timezone.utc).isoformat(),
        acquisition_method=acquisition_method or 'operator controlled positioning; camera-only automatic stationary sampling; no robot sender in wizard')
    if 'synthetic' in session:data['synthetic']=bool(session['synthetic'])
    data.update(candidate['mapping'])
    if model_name=='perspective' and report['models'].get('G',{}).get('computable'):
        data['queue_G_from_same_session']=copy.deepcopy(report['models']['G']['mapping'])
    if metadata.get('plane'):
        data.update(plane=metadata['plane'],base_axes=metadata['base_axes'])
    source_names=['configuration.py','plane_calibration.py','calibration_capture.py','calibration_wizard.py','streams.py','schema.py','vision_backend/tracker.py']
    if acquisition_method:source_names+=['automatic_calibration.py','calibration_selection.py']
    data['calibration_implementation_sha256']={name:sha_file(ROOT/'src/h_group'/name) for name in source_names}
    previous=Path(previous_path) if previous_path else None
    if previous and previous.is_file():
        data['previous_calibration_record']=dict(path=str(previous.resolve()),sha256=sha_file(previous),calibration_id=load_json(previous).get('calibration_id'))
    from .configuration import Calibration
    Calibration(data).require_field()
    from .common import storage_path
    directory=storage_path(directory);directory.mkdir(parents=True,exist_ok=True)
    target=directory/(data['calibration_id']+'_'+model_name+'.json')
    if target.exists():raise FileExistsError(target)
    save_json(target,data)
    return target,data
