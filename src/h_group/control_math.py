"""Pure shadow calculation. L3400/Szero math comes from verified source excerpts."""
from __future__ import annotations
import math
import numpy as np
from sj_pretest.kinematics import UR10_DH
from .locked_math import Rule,force_terms

def integrated_shear(v,B0,mu,n,cap):
    a=abs(v);vc=((cap-B0)/(mu*n))**(1/(n-1))
    value=mu*min(a,vc)**n+(cap-B0)*max(a-vc,0.)
    return math.copysign(value,v) if a else 0.

class Controllers:
    def __init__(self,p):self.p=p;self.restart()
    def restart(self):self.rules={n:Rule(n) for n in ['L3400','Szero']};self.index=0
    def update(self,e,v,t_ms=None):
        self.index+=1;t_ms=self.index*8 if t_ms is None else t_ms;p=self.p
        was_low=self.rules['Szero'].clock.low;result={}
        for name,policy,mode in [('linear','L3400','Alinear'),('sfc','Szero','ASFC')]:
            b,mu,arm,off,slope,top,low=self.rules[policy].update(t_ms,v)
            force=force_terms(e,v,p['K_n_m'],b,mu,p['n'],mode,p['gamma'])
            result[name]=dict(spring_n=force['F_K'],linear_damping_n=force['F_B'],shear_n=force['F_shear'],request_force_n=force['F_total'],
                B_ns_m=b,mu_eff=mu,arm_event=bool(arm),off_event=bool(off),low=bool(low),tangent_ns_m=slope,cap_hit=bool(top))
        s=result['sfc'];clock=self.rules['Szero'].clock
        result.update(sfc_state='LOW' if clock.low else 'ARMED' if clock.arm is not None else 'READY',sfc_arm=s['arm_event'],
            sfc_over_reference=p['sfc_B0_ns_m']+p['n']*p['mu']*abs(v)**(p['n']-1)>p['reference_tangent_ns_m'],sfc_release=s['off_event'],
            sfc_reset=bool(was_low and not clock.low),sfc_reset_count=clock.quiet,
            sfc_cross_speed_m_s=((p['reference_tangent_ns_m']-p['sfc_B0_ns_m'])/(p['mu']*p['n']))**(1/(p['n']-1)),
            sfc_total_tangent_ns_m=s['tangent_ns_m'],controller_baseline_verified=True)
        return result

def jacobian_y(q_rad,tcp_offset):
    """UR10 CB3 nominal DH spatial geometric Jacobian, translated TCP offset."""
    q=np.asarray(q_rad,float);tcp=np.asarray(tcp_offset,float)
    if q.shape!=(6,) or tcp.shape!=(6,) or not np.isfinite(q).all() or not np.isfinite(tcp).all():raise ValueError('mapping_input_missing')
    T=np.eye(4);orig=[];axes=[]
    for theta,(d,a,alpha) in zip(q,UR10_DH):
        orig.append(T[:3,3].copy());axes.append(T[:3,2].copy());ct,st,ca,sa=math.cos(theta),math.sin(theta),math.cos(alpha),math.sin(alpha)
        T=T@np.array([[ct,-st*ca,st*sa,a*ct],[st,ct*ca,-ct*sa,a*st],[0,sa,ca,d],[0,0,0,1.]])
    point=T[:3,3]+T[:3,:3]@tcp[:3]
    return np.array([np.cross(z,point-o)[1] for z,o in zip(axes,orig)])

class VirtualMapper:
    def __init__(self,cfg):self.cfg=cfg;self.previous={'linear':np.zeros(6),'sfc':np.zeros(6)};self.last_valid_tick={'linear':None,'sfc':None}
    def map(self,name,force,state,tick_no):
        c=self.cfg
        if not c.get('enabled'):return {'virtual_valid':False,'virtual_reason':'mapping_disabled'}
        try:
            ks=np.asarray(c['Ks_nm_rad'],float);step=np.asarray(c['max_step_rad'],float);net=np.asarray(c['max_net_offset_rad'],float)
            if any(a.shape!=(6,) or not np.isfinite(a).all() or np.any(a<=0) for a in [ks,step,net]):raise ValueError('mapping_limits_unconfigured')
            if not state.get('q_rad') or not state.get('tcp_offset'):raise ValueError('measured_q_or_tcp_offset_unavailable')
            j=jacobian_y(state['q_rad'],state['tcp_offset']);raw=j*force/ks
            prev=self.previous[name];delta=raw-prev;delta_clipped=np.clip(delta,-step,step);after_step=prev+delta_clipped;after_net=np.clip(after_step,-net,net)
            row={'virtual_valid':True,'virtual_reason':'','previous_valid_tick_no':self.last_valid_tick[name],
                 'step_limit_hit':bool(np.any(abs(delta)>step)),'net_limit_hit':bool(np.any(abs(after_step)>net)),
                 'step_hit_axes':','.join(str(i+1) for i in np.flatnonzero(abs(delta)>step)),
                 'net_hit_axes':','.join(str(i+1) for i in np.flatnonzero(abs(after_step)>net))}
            for i in range(6):
                for prefix,arr in [('JY_m_rad',j),('offset_raw_rad',raw),('offset_previous_rad',prev),('step_raw_rad',delta),('step_clipped_rad',delta_clipped),('offset_after_step_rad',after_step),('offset_final_rad',after_net)]:row[f'{prefix}_J{i+1}']=float(arr[i])
            self.previous[name]=after_net.copy();self.last_valid_tick[name]=tick_no
            return row
        except (KeyError,TypeError,ValueError) as exc:return {'virtual_valid':False,'virtual_reason':str(exc)}
