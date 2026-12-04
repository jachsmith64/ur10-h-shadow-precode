"""Derived signed YZ normals. Raw pixel/G/RTDE tables are never rewritten."""
from pathlib import Path
import csv,json
import numpy as np
from .common import CsvLog,finite,load_json,save_json
from .yz_math import normal_error_yz


def derive_normals(directory):
    root=Path(directory);metadata=load_json(root/'metadata.json')
    if metadata.get('trial',{}).get('family')!='H2':return
    origin=np.array(metadata['origin']);points=np.array(metadata['trial']['points'],float)*metadata['scale']
    timing=metadata.get('timing',{});events=timing.get('waypoints',[])
    with (root/'vision_frames.csv').open(encoding='utf-8-sig',newline='') as f:vision=list(csv.DictReader(f))
    with (root/'robot_states.csv').open(encoding='utf-8-sig',newline='') as f:robot=list(csv.DictReader(f))
    robot=[r for r in robot if finite(r.get('host_ns'))];times=np.array([int(r['host_ns']) for r in robot],dtype=np.int64)
    fields=('frame_id','frame_host_ns','reference_id','phase','valid','reason','base_y_um','base_z_um','P_y_mm','P_z_mm',
        'segment','A_y_mm','A_z_mm','B_y_mm','B_z_mm','t_y','t_z','n_y','n_z','e_n_um','reference_tcp_y_m','reference_tcp_z_m',
        'rtde_host_ns','robot_timestamp_s','alignment_error_ns','nominal_along_error_um')
    writer=CsvLog(root/'normal_error_yz.csv',fields);last_segment=None;good=0
    raw_valid=[r for r in vision if r.get('valid')=='True' and all(finite(r.get(k)) for k in ('base_y_um','base_z_um'))]
    axes={}
    for key in ('base_y_um','base_z_um'):
        values=np.asarray([float(r[key]) for r in raw_valid],float)
        axes[key]=dict(samples=len(values),mean_um=float(values.mean()) if len(values) else None,rms_relative_reference_um=float(np.sqrt(np.mean(values*values))) if len(values) else None,
            rms_about_mean_um=float(np.std(values)) if len(values) else None)
    save_json(root/'axes_yz_summary.json',dict(static=len(points)<2,axes=axes,measurement='raw G relative-reference displacement; no temporal filter/zero fill',valid_frames=len(raw_valid),processed_frames=len(vision)))
    try:
        for row in vision:
            out={k:row.get(k) for k in ('frame_id','frame_host_ns','reference_id','phase','base_y_um','base_z_um','reference_tcp_y_m','reference_tcp_z_m')}
            out.update(valid=False,reason='missing_reference_or_measurement')
            stamp=int(row['frame_host_ns']);j=int(np.searchsorted(times,stamp)) if len(times) else -1
            choices=[i for i in (j-1,j) if 0<=i<len(times)]
            index=min(choices,key=lambda i:abs(int(times[i])-stamp)) if choices else None
            state=robot[index] if index is not None else None
            if state:
                out.update(rtde_host_ns=state['host_ns'],robot_timestamp_s=state['robot_timestamp_s'],alignment_error_ns=int(state['host_ns'])-stamp)
            if (row.get('valid')=='True' and all(finite(row.get(k)) for k in ('base_y_um','base_z_um','reference_tcp_y_m','reference_tcp_z_m'))):
                p=np.array([(float(row['reference_tcp_y_m'])-origin[1])*1000+float(row['base_y_um'])/1000,
                            (float(row['reference_tcp_z_m'])-origin[2])*1000+float(row['base_z_um'])/1000])
                out.update(P_y_mm=p[0],P_z_mm=p[1])
                if len(points)<2:out['reason']='static_axes_only'
                elif row['phase']=='reset':out['reason']='reset_excluded'
                elif row['phase'] not in ('main','post_motion'):out['reason']='static_reference_window'
                elif state is None or abs(out['alignment_error_ns'])>30_000_000:out['reason']='RTDE_alignment_gap'
                else:
                    segment=min(sum(int(e['host_ns'])<=stamp for e in events),len(points)-2)
                    if row['phase']=='post_motion':segment=len(points)-2
                    a,b=points[segment:segment+2];out.update(segment=segment+1,A_y_mm=a[0],A_z_mm=a[1],B_y_mm=b[0],B_z_mm=b[1])
                    actual=np.array([float(state['actual_tcp_y'])-origin[1],float(state['actual_tcp_z'])-origin[2]])*1000
                    at_corner=any(np.linalg.norm(actual-v)<=.5 for v in points[1:-1])
                    blend=metadata['trial'].get('blend_middle') and np.linalg.norm(actual-points[1])<=3.
                    if row['phase']=='main' and (at_corner or blend):out['reason']='blend_transition' if blend else 'corner_direction_undefined'
                    else:
                        normal=normal_error_yz(p,a,b);out.update(t_y=normal['t'][0],t_z=normal['t'][1],n_y=normal['n'][0],n_z=normal['n'][1],e_n_um=normal['e_n_um'],valid=True,reason='signed_left_normal; no along-track estimate')
                        good+=1
            writer.write(out)
    finally:writer.close()
    save_json(root/'normal_error_summary.json',dict(rows=len(vision),valid_normals=good,plane='YZ',units='mm geometry, um error',
        reference_basis='per-trial visual origin registered by measured reference TCP relative to fixed batch O',
        transition_policy='r=0 corner within 0.5mm undefined; r=2mm neighbourhood within 3mm labelled transition; no invented arc',
        time_basis='nearest actual RTDE host monotonic sample, signed error saved; exposure latency unknown',raw_tables_unchanged=True))
