"""YZ geometry and Z virtual mapping, outside the byte-locked controller files."""
import math
import numpy as np
from sj_pretest.kinematics import UR10_DH
from .control_math import VirtualMapper


def jacobian_z(q_rad,tcp_offset):
    q=np.asarray(q_rad,float);tcp=np.asarray(tcp_offset,float)
    if q.shape!=(6,) or tcp.shape!=(6,) or not np.isfinite(q).all() or not np.isfinite(tcp).all():raise ValueError('mapping_input_missing')
    T=np.eye(4);orig=[];axes=[]
    for theta,(d,a,alpha) in zip(q,UR10_DH):
        orig.append(T[:3,3].copy());axes.append(T[:3,2].copy())
        ct,st,ca,sa=math.cos(theta),math.sin(theta),math.cos(alpha),math.sin(alpha)
        T=T@np.array([[ct,-st*ca,st*sa,a*ct],[st,ct*ca,-ct*sa,a*st],[0,sa,ca,d],[0,0,0,1.]])
    point=T[:3,3]+T[:3,:3]@tcp[:3]
    return np.array([np.cross(z,point-o)[2] for z,o in zip(axes,orig)])


class VirtualZMapper(VirtualMapper):
    def map(self,name,force,state,tick_no):
        c=self.cfg
        if not c.get('enabled'):return dict(virtual_valid=False,virtual_reason='mapping_disabled')
        try:
            ks=np.asarray(c['Ks_nm_rad'],float);step=np.asarray(c['max_step_rad'],float);net=np.asarray(c['max_net_offset_rad'],float)
            if any(v.shape!=(6,) or not np.isfinite(v).all() or np.any(v<=0) for v in (ks,step,net)):raise ValueError('mapping_limits_unconfigured')
            if not state.get('q_rad') or not state.get('tcp_offset'):raise ValueError('measured_q_or_tcp_offset_unavailable')
            j=jacobian_z(state['q_rad'],state['tcp_offset']);raw=j*force/ks;prev=self.previous[name]
            delta=raw-prev;clipped=np.clip(delta,-step,step);after_step=prev+clipped;final=np.clip(after_step,-net,net)
            row=dict(virtual_valid=True,virtual_reason='',previous_valid_tick_no=self.last_valid_tick[name],
                step_limit_hit=bool(np.any(abs(delta)>step)),net_limit_hit=bool(np.any(abs(after_step)>net)),
                step_hit_axes=','.join(str(i+1) for i in np.flatnonzero(abs(delta)>step)),net_hit_axes=','.join(str(i+1) for i in np.flatnonzero(abs(after_step)>net)))
            for prefix,arr in [('JZ_m_rad',j),('offset_raw_rad',raw),('offset_previous_rad',prev),('step_raw_rad',delta),('step_clipped_rad',clipped),('offset_after_step_rad',after_step),('offset_final_rad',final)]:
                for i,value in enumerate(arr):row[f'{prefix}_J{i+1}']=float(value)
            self.previous[name]=final.copy();self.last_valid_tick[name]=tick_no;return row
        except (KeyError,TypeError,ValueError) as exc:return dict(virtual_valid=False,virtual_reason=str(exc))


def normal_error_yz(point,start,end):
    p,a,b=np.asarray(point,float),np.asarray(start,float),np.asarray(end,float)
    d=b-a
    if any(v.shape!=(2,) or not np.isfinite(v).all() for v in (p,a,b)) or np.linalg.norm(d)==0:raise ValueError('undefined directed segment')
    t=d/np.linalg.norm(d);n=np.array([-t[1],t[0]])
    return dict(t=t.tolist(),n=n.tolist(),e_n_um=float((p-a)@n*1000))
