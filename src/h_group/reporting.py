from __future__ import annotations
import csv,math
from pathlib import Path
import numpy as np
from .common import save_json,finite,load_json

def read_csv(p):
    with Path(p).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def distribution(values):
    a=np.asarray([float(x) for x in values if finite(x)],float)
    return {'n':len(a),'p50_ms':float(np.percentile(a,50)),'p95_ms':float(np.percentile(a,95)),'p99_ms':float(np.percentile(a,99)),'max_ms':float(np.max(a))} if len(a) else {'n':0}
def reversal_marker(rows,threshold,max_gap_s=.05,*,bounds=None,hardware=False,axis='x'):
    speed_key='actual_tcp_speed_'+axis
    positive=None;zeros=[];previous=None
    for r in rows:
        if not finite(r.get('host_ns')):
            positive=None;zeros=[];previous=None;continue
        t=int(r['host_ns'])
        if bounds and not bounds[0]<=t<=bounds[1]:continue
        if (hardware and r.get('stage')!='nominal_round_trip') or not finite(r.get(speed_key)):
            positive=None;zeros=[];previous=None;continue
        stamp=float(r['robot_timestamp_s']) if finite(r.get('robot_timestamp_s')) else None
        previous_host,previous_stamp=previous or (None,None)
        stamp_gap=(stamp-previous_stamp) if stamp is not None and previous_stamp is not None else None
        if (previous_host is not None and not 0<t-previous_host<=round(max_gap_s*1e9)) or (
                stamp_gap is not None and (stamp_gap<0 or stamp_gap>max_gap_s)) or (hardware and stamp is None):
            positive=None;zeros=[]
        if hardware and stamp is None:
            previous=None;continue
        if hardware and stamp_gap==0:continue
        previous=(t,stamp)
        v=float(r[speed_key])
        if v>threshold:positive=(t,v);zeros=[]
        elif positive is not None:
            if v<-threshold:
                if zeros:return {'status':'observed','host_ns':(zeros[0]+zeros[-1])//2,'method':'midpoint_of_zero_band_between_positive_and_negative','zero_band_interval_ns':[zeros[0],zeros[-1]],'first_negative_ns':t,'threshold_m_s':threshold}
                pt,pv=positive;cross=pt+int((t-pt)*pv/(pv-v))
                return {'status':'observed','host_ns':cross,'method':'linear_interpolation_between_adjacent_opposite_sign_RTDE_samples','bracket_ns':[pt,t],'threshold_m_s':threshold}
            zeros.append(t)
    return {'status':'unknown','reason':'no_contiguous_positive_to_negative_'+axis.upper()+'_speed','threshold_m_s':threshold,
            'max_rtde_gap_s':max_gap_s}

def peak_window(records,center_ns,before_s,after_s,max_gap,value_key='base_y_um'):
    label='Z' if value_key in ('base_z_um','error_z_um') else 'Y'
    lo_ns=center_ns-round(before_s*1e9);hi_ns=center_ns+round(after_s*1e9)
    window=[r for r in records if lo_ns<=int(r['frame_host_ns'])<=hi_ns]
    samples=[(int(r['frame_host_ns']),int(r['frame_id']),
              float(r[value_key]) if r['valid']=='True' and finite(r.get(value_key)) else None) for r in window]
    good=[i for i,(_,_,y) in enumerate(samples) if y is not None]
    result=dict(status='unknown',reason='insufficient_valid_'+label+'_in_reversal_window',window_start_ns=lo_ns,window_end_ns=hi_ns,
                source='raw '+value_key+' in vision_frames.csv, final reference',valid_samples=len(good),comparison_eligible=False)
    times=[samples[i][0] for i in good]
    prior=max((t for t in times if t<=center_ns),default=None)
    following=min((t for t in times if t>=center_ns),default=None)
    gaps=[(b-a)/1e9 for a,b in zip([lo_ns]+times,times+[hi_ns])]
    center_gap=(following-prior)/1e9 if prior is not None and following is not None else None
    result['coverage']=dict(nearest_valid_before_center_ns=prior,nearest_valid_after_center_ns=following,
        center_bracket_gap_s=center_gap,max_valid_gap_including_window_edges_s=max(gaps),
        max_allowed_gap_s=max_gap,valid_first_ns=times[0] if times else None,valid_last_ns=times[-1] if times else None,
        policy='valid samples must bracket center and cover full window; no invalid, frame-id or time gaps')
    if len(good)<2:return result
    def adjacent(i,j):
        a,b=samples[i],samples[j]
        return a[2] is not None and b[2] is not None and b[1]==a[1]+1 and 0<b[0]-a[0]<=round(max_gap*1e9)
    peak=max(good,key=lambda i:abs(samples[i][2]));t,_,y=samples[peak];half=abs(y)*.5
    lo=hi=peak
    while lo>0 and adjacent(lo-1,lo) and abs(samples[lo-1][2])>=half:lo-=1
    while hi+1<len(samples) and adjacent(hi,hi+1) and abs(samples[hi+1][2])>=half:hi+=1
    start_clipped=lo==0 or not adjacent(lo-1,lo)
    end_clipped=hi==len(samples)-1 or not adjacent(hi,hi+1)
    result.update(status='observed',reason=None,peak_y_um=y,peak_abs_um=abs(y),peak_host_ns=t,
                  peak_from_reversal_ms=(t-center_ns)/1e6,half_peak_duration_s=(samples[hi][0]-samples[lo][0])/1e9 if half else None,
                  duration_censored=start_clipped or end_clipped,half_peak_start_censored=start_clipped,
                  half_peak_end_censored=end_clipped,window_clipped_by_recording=not records or
                  int(records[0]['frame_host_ns'])>lo_ns or int(records[-1]['frame_host_ns'])<hi_ns)
    if label=='Z':result['peak_z_um']=result.pop('peak_y_um')
    sufficient=(center_gap is not None and center_gap<=max_gap and max(gaps)<=max_gap
                and len(good)==len(samples) and all(adjacent(i,i+1) for i in range(len(samples)-1)))
    result.update(comparison_eligible=sufficient,peak_interpretation='observed_sample_maximum' if sufficient else 'observed_lower_bound')
    if not sufficient:result.update(status='lower_bound',reason='insufficient_valid_coverage_of_reversal_window')
    return result

def replay_timing(ticks,vision,capture,cfg):
    regular=[r for r in ticks if r['row_kind']=='tick']
    if not capture:return {}
    start,end=int(capture[0]['frame_host_ns']),int(capture[-1]['frame_host_ns'])
    during=[r for r in regular if start<=int(r['tick_start_ns'])<=end]
    def gaps(rows):
        return distribution([(int(b['tick_start_ns'])-int(a['tick_start_ns']))/1e6 for a,b in zip(rows,rows[1:])])
    active_seq={r['result_seq'] for r in vision if r['valid']=='True' and r['stage']=='regular'}
    quiet_start=None;quiet_prior=None;resets=[]
    for i,r in enumerate(regular):
        if r['math_update']!='True' or r.get('chain_restart')=='True':
            quiet_start=quiet_prior=None
        if r.get('sfc_reset_count')=='1':
            quiet_start=int(r['tick_start_ns']);quiet_prior=int(regular[i-1]['tick_start_ns']) if i else None
        elif r.get('sfc_reset')=='True' and quiet_start is not None:
            t=int(r['tick_start_ns'])
            resets.append(dict(start_tick_ns=quiet_start,reset_tick_ns=t,qualifying_pulses=cfg['controller']['reset_ticks'],
                               first_to_eighth_ms=(t-quiet_start)/1e6,
                               previous_to_eighth_ms=(t-quiet_prior)/1e6 if quiet_prior is not None else None))
            quiet_start=quiet_prior=None
        elif r.get('sfc_reset_count') in ('','0'):
            quiet_start=quiet_prior=None
    return dict(capture_bounds_ns=[start,end],all_tick_interval_ms=gaps(regular),capture_tick_interval_ms=gaps(during),
                capture_tick_work_before_write_ms=distribution([r['tick_work_ms'] for r in during]),
                capture_tick_csv_write_ms=distribution([b.get('previous_tick_csv_write_ms') for a,b in zip(regular,regular[1:])
                                                        if start<=int(a['tick_start_ns'])<=end]),
                capture_missed_ticks=sum(int(r['missed_ticks']) for r in during),
                capture_regular_valid_frame_age_ms=distribution([r['frame_age_ms'] for r in during if r['result_seq'] in active_seq]),
                capture_all_result_frame_age_ms=distribution([r['frame_age_ms'] for r in during]),
                sfc_eight_tick_resets=resets)

def phase_timing(capture, nominal, max_gap_s):
    groups={}
    for row in capture:
        groups.setdefault(row['phase'],[]).append(int(row['frame_host_ns']))
    result={}
    for phase,stamps in groups.items():
        gaps=[(b-a)/1e6 for a,b in zip(stamps,stamps[1:])]
        result[phase]=dict(frames=len(stamps),first_host_ns=stamps[0],last_host_ns=stamps[-1],
                           actual_span_s=(stamps[-1]-stamps[0])/1e9,
                           max_frame_gap_ms=max(gaps,default=None),
                           gaps_over_threshold=sum(gap>max_gap_s*1000 for gap in gaps))
    start=nominal.get('motion_start_ns')
    if start:
        if 'pre_motion' in groups:result['pre_last_frame_to_send_ms']=(start-groups['pre_motion'][-1])/1e6
        if 'nominal_round_trip' in groups:result['send_to_nominal_first_frame_ms']=(groups['nominal_round_trip'][0]-start)/1e6
    return result
def render_report(root,cfg,nominal):
    yz=cfg.get('experiment_plane')=='YZ';motion_axis='y' if yz else 'x';error_axis='Z' if yz else 'Y';value_key='error_z_um' if yz else 'base_y_um';window_key='reversal_window_z' if yz else 'reversal_window_y'
    root=Path(root);ticks=read_csv(root/'ticks.csv');vision=read_csv(root/'vision_frames.csv');robot=read_csv(root/'robot_states.csv')
    refs=[r.get('reference_id') for r in vision if r.get('reference_id')];ref=refs[-1] if refs else None
    used=[r for r in ticks if r.get('math_update')=='True' and r.get('reference_id')==ref and finite(r.get('e_um'))]
    req=load_json(root/'request.json'); source=load_json(root/'input_source.json') if (root/'input_source.json').exists() else {}
    hardware=req['mode']=='hardware'
    motion_confirmed=nominal.get('round_trip_evidence',{}).get('status')=='completed'
    bounds=(nominal['motion_start_ns'],nominal['motion_end_ns']) if motion_confirmed else None
    plot=cfg['plot']
    marker=(reversal_marker(robot,plot['x_sign_threshold_m_s'],plot['rtde_max_join_gap_s'],bounds=bounds,hardware=hardware,axis=motion_axis)
            if not hardware or motion_confirmed else {'status':'unknown','reason':'nominal_round_trip_not_confirmed'})
    if marker['status']=='observed':
        marker.update(scope='confirmed_nominal_round_trip' if hardware else req['mode'],
                      max_rtde_gap_s=plot['rtde_max_join_gap_s'])
    a=np.array([float(r['e_um']) for r in used])
    stats={'metric_source':'ticks.csv rows math_update=True, last reference_id only; no filtering','reference_id':ref,'sample_count':len(a),
           'full_window_error_rms_um':float(np.sqrt(np.mean(a*a))) if len(a) else None,'full_window_error_peak_abs_um':float(np.max(abs(a))) if len(a) else None,
           'actual_reversal':marker,'nominal_reversal':nominal,'frame_age_ms':distribution([r.get('frame_age_ms') for r in ticks if r.get('row_kind')=='tick']),
           'regular_recognition_ms':distribution([r.get('recognition_ms') for r in vision if r.get('stage')=='regular']),
           'initialization_ms':distribution([r.get('recognition_ms') for r in vision if r.get('stage')=='initialization']),
           'half_peak_duration_s':None,'duration_definition':'contiguous valid last-reference image samples around peak above half absolute peak; no interpolation across invalid/id/time gaps; censored if interrupted',
           'causal_interpretation':'position morphology only; no sustained-force identification'}
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,(ax,bx)=plt.subplots(2,1,figsize=(10,5.8),sharex=True,layout='constrained')
    origin=nominal.get('motion_start_ns') or (int(vision[0]['frame_host_ns']) if vision else int(ticks[0]['tick_read_ns']) if ticks else 0)
    max_gap=max(cfg['plot']['max_join_gap_s'],2.5/source['fps']) if source.get('fps') else cfg['plot']['max_join_gap_s']
    rr=[r for r in vision if r.get('reference_id')==ref];x=[];y=[];last=None;valid_records=[]
    stats[window_key]=(peak_window(rr,marker['host_ns'],plot['window_before_s'],plot['window_after_s'],max_gap,value_key=value_key)
                                if marker['status']=='observed' else {'status':'unknown','reason':marker['reason']})
    capture=read_csv(root/'capture_frames.csv')
    stats['shadow_timing']=replay_timing(ticks,vision,capture,cfg)
    stats['capture_phase_timing']=phase_timing(capture,nominal,max_gap)
    for r in rr:
        t=(int(r['frame_host_ns'])-origin)/1e9;fid=int(r['frame_id']);v=r.get(value_key);good=r.get('valid')=='True' and finite(v)
        gap=last is not None and (fid-last[0]>1 or t-last[1]>max_gap)
        if gap:x.append(t);y.append(float('nan'));ax.axvline(t,color='gray',alpha=.12,lw=.5)
        x.append(t);y.append(float(v) if good else float('nan'))
        valid_records.append((t,float(v) if good else None,not gap and good))
        if not good:ax.axvline(t,color='red',alpha=.12,lw=.5)
        last=(fid,t)
    ax.plot(x,y,lw=.8,color='#176784');ax.set_ylabel(error_axis+' error using frozen G (um)');ax.grid(alpha=.2)
    if not any(finite(v) for v in y):ax.text(.5,.5,'NO VALID CALIBRATED '+error_axis+' DATA',transform=ax.transAxes,ha='center')
    if valid_records:
        valid_idx=[i for i,r in enumerate(valid_records) if r[1] is not None]
        if valid_idx:
            peak=max(valid_idx,key=lambda i:abs(valid_records[i][1]));half=abs(valid_records[peak][1])*.5;lo=hi=peak
            while lo>0 and valid_records[lo][2] and valid_records[lo-1][1] is not None and abs(valid_records[lo-1][1])>=half:lo-=1
            while hi+1<len(valid_records) and valid_records[hi+1][2] and valid_records[hi+1][1] is not None and abs(valid_records[hi+1][1])>=half:hi+=1
            stats['half_peak_duration_s']=valid_records[hi][0]-valid_records[lo][0] if half>0 else None
            stats['duration_censored']=lo==0 or hi==len(valid_records)-1 or not valid_records[lo][2] or (hi+1<len(valid_records) and not valid_records[hi+1][2])
    rx=[];rv=[];previous=None
    for r in robot:
        if finite(r.get('host_ns')) and finite(r.get('actual_tcp_speed_'+motion_axis)):
            t=(int(r['host_ns'])-origin)/1e9
            if previous is not None and t-previous>plot['rtde_max_join_gap_s']:rx.append(t);rv.append(float('nan'))
            rx.append(t);rv.append(float(r['actual_tcp_speed_'+motion_axis])*1000);previous=t
    bx.plot(rx,rv,lw=.8,color='#a15d18');bx.set_ylabel('TCP '+motion_axis.upper()+' speed (mm/s)')
    bx.set_xlabel('Host monotonic time from motion start (s)' if nominal.get('motion_start_ns') else 'Host monotonic time from first result (s)');bx.grid(alpha=.2)
    if not rx:bx.text(.5,.5,'NO RTDE '+motion_axis.upper()+' SPEED',transform=bx.transAxes,ha='center')
    for axes in [ax,bx]:
        if marker.get('host_ns'):axes.axvline((marker['host_ns']-origin)/1e9,color='purple',ls='--',label='observed '+motion_axis.upper()+' reversal')
        if nominal.get('nominal_reversal_ns'):axes.axvline((nominal['nominal_reversal_ns']-origin)/1e9,color='gray',ls=':',label='nominal estimate')
    window=stats[window_key]
    if window['status'] in ('observed','lower_bound'):
        ax.axvspan((window['window_start_ns']-origin)/1e9,(window['window_end_ns']-origin)/1e9,color='purple',alpha=.07)
        ax.plot((window['peak_host_ns']-origin)/1e9,window['peak_z_um' if yz else 'peak_y_um'],'o',color='purple',ms=4,label='window peak' if window['comparison_eligible'] else 'observed lower bound; insufficient coverage')
    handles,labels=ax.get_legend_handles_labels()
    if handles:ax.legend(fontsize=8)
    title='H V1 '+req['mode']+' / SHADOW: no correction sent'
    if req['mode']!='hardware':title+='\nOFFLINE TEST CALIBRATION: not field Base-Y metrology'
    fig.suptitle(title,fontsize=10)
    stats['plot_window']='full captured last-reference time span; gaps/invalid frames not joined';stats['plot_max_join_gap_s']=max_gap
    fig.savefig(root/'reversal.png',dpi=140);plt.close(fig);stats.update(plane='YZ' if yz else 'XY',motion_axis=motion_axis.upper(),error_axis=error_axis);save_json(root/'metrics.json',stats)
    return stats
