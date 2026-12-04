"""Declared H1/H2 plans. No device imports; all lengths here are millimetres."""
from __future__ import annotations
from dataclasses import dataclass, asdict
from types import SimpleNamespace
import hashlib, json, math, threading
import numpy as np


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


@dataclass(frozen=True)
class Limits:
    command_mm_s: float
    acceleration_m_s2: float
    observed_mm_s: float
    joint_deg_s: tuple = (10., 10., 10., 20., 10., 10.)
    source: str = 'H2 declared path; observed=max(20,1.5*command); user 2026-12-02 >=1.4'

    def __post_init__(self):
        if not (0 < self.command_mm_s <= 50 and 0 < self.acceleration_m_s2 <= 2
                and math.isfinite(self.observed_mm_s) and self.observed_mm_s >= max(20., 1.4*self.command_mm_s)
                and self.joint_deg_s in ((10.,10.,10.,20.,10.,10.),(30.,30.,30.,45.,30.,30.))):
            raise ValueError('H2 command/observed limits invalid')


@dataclass(frozen=True)
class Trial:
    trial_id: str
    family: str
    name: str
    repeat: int
    points: tuple
    bands: tuple
    blend_middle: bool = False

    @property
    def static(self): return not self.bands
    @property
    def reset(self): return bool(self.bands and self.points[-1] != (0., 0.))
    @property
    def limits(self):
        v=max((b[0] for b in self.bands), default=5.)
        a=max((b[1] for b in self.bands), default=.1)
        return Limits(v,a,max(20.,1.5*v))


@dataclass(frozen=True)
class Plan:
    batch: str
    trials: tuple
    scale: float = 1.
    probe_acceleration: float = 1.8
    plane: str = 'XY'

    @property
    def sha256(self): return digest(asdict(self))
    def scaled(self): return make_plan(self.batch, scale=.7, probe_acceleration=self.probe_acceleration,plane=self.plane)
    def to_dict(self): return dict(asdict(self), sha256=self.sha256, correction_sent=False, max_radius_mm=math.sqrt(200)*self.scale)


def make_plan(batch, *, scale=1., probe_acceleration=1.8,plane='XY'):
    if batch not in ('A','B') or scale not in (1.,.7) or probe_acceleration not in ((1.8,) if plane=='YZ' else (1.8,2.)) or plane not in ('XY','YZ'):
        raise ValueError('Unknown batch/scale/probe acceleration')
    rows=[]
    O=(0.,0.);X=(13.,0.);Y=(0.,13.);P=(10.,0.);Q=(10.,10.)
    def add(n,family,name,points,bands=(),blend=False):
        for repeat in range(1,n+1):
            rows.append(Trial(f'{batch}{len(rows)+1:02}',family,name,repeat,tuple(points),tuple(bands),blend))
    def uniform(n,name,points,v,a,blend=False): add(n,'H2',name,points,[(v,a)]*(len(points)-1),blend)
    if batch=='A':
        add(1,'H1','H1 static shadow 8 s',[O])
        add(1,'H1','standard',[O,X,O],[(5.,.1)]*2)
        add(1,'H1','gentle',[O,X,O],[(5.,.05)]*2)
        for v,a,label in [(5.,.1,'low'),(15.,.4,'medium'),(30.,1.,'high'),(50.,probe_acceleration,'probe')]:
            uniform(3,'X '+label,[O,X,O],v,a)
        uniform(3,'Y return',[O,Y,O],30.,1.)
        uniform(2,'three reversals',[O,P,O,P,O],30.,1.)
        for name,points in [('135 degree',[O,(7.,0.),(11.95,4.95)]),('90 degree',[O,P,Q]),('45 degree',[O,P,(2.93,7.07)])]:
            for v,a in [(15.,.4),(30.,1.)]: uniform(3,name,points,v,a)
        uniform(2,'90 degree blend',[O,P,Q],30.,1.,True)
        add(4,'H2','mixed closed geometry',[O,P,Q,P,O],[(5.,.1),(15.,.4),(30.,1.),(30.,1.)])
    else:
        add(1,'H2','loaded static 8 s',[O])
        uniform(3,'loaded X',[O,X,O],30.,1.)
        uniform(3,'loaded 90 degree',[O,P,Q],30.,1.)
    assert len(rows)==(44 if batch=='A' else 7)
    if plane=='YZ':rows=[Trial(r.trial_id,r.family,r.name.replace('X','Y').replace('Y return','Z return'),r.repeat,r.points,r.bands,r.blend_middle) for r in rows]
    return Plan(batch,tuple(rows),scale,probe_acceleration,plane)


def registration_defaults(plan,registration):
    row=dict(registration)
    if plan.plane=='YZ':
        for key in ('polyscope','installation','safety_settings'):
            if not row.get(key):row[key]='auto_default'
        row['allowed_command_mm_s']=max((r.limits.command_mm_s for r in plan.trials),default=5.)
        row['allowed_acceleration_m_s2']=max((r.limits.acceleration_m_s2 for r in plan.trials),default=.1)
        if row.get('camera_roi_offset_px') is None:row['camera_roi_offset_px']=[0,0]
    return row


@dataclass(frozen=True)
class QueuePath:
    plan: Plan
    trial_id: str
    origin: tuple
    is_reset: bool = False

    def __post_init__(self):
        if self.plan != make_plan(self.plan.batch,scale=self.plan.scale,probe_acceleration=self.plan.probe_acceleration,plane=self.plan.plane):
            raise ValueError('Only declared H2 geometry is accepted')
        if len(self.origin)!=6 or not all(math.isfinite(x) for x in self.origin): raise ValueError('Invalid origin')
        if self.row.family!='H2' or self.row.static or (self.is_reset and not self.row.reset): raise ValueError('Not a moving H2 row')

    @property
    def row(self): return next(r for r in self.plan.trials if r.trial_id==self.trial_id)
    @property
    def xy(self):
        pts=self.row.points[-1:] + ((0.,0.),) if self.is_reset else self.row.points
        return tuple((x*self.plan.scale,y*self.plan.scale) for x,y in pts)
    @property
    def axes(self):return (1,2) if self.plan.plane=='YZ' else (0,1)
    def pose(self,xy):
        pose=list(self.origin)
        for axis,value in zip(self.axes,xy):pose[axis]+=value/1000
        return tuple(pose)
    @property
    def start(self): return self.pose(self.xy[0])
    @property
    def end(self): return self.pose(self.xy[-1])
    @property
    def corner(self): return self.pose(self.xy[1])
    @property
    def limits(self):
        old=Limits(5.,.1,20.) if self.is_reset else self.row.limits
        return Limits(old.command_mm_s,old.acceleration_m_s2,150.,joint_deg_s=(30.,30.,30.,45.,30.,30.),source='YZ: 3D measured TCP >150mm/s for four fresh consecutive cabinet samples') if self.plan.plane=='YZ' else old
    @property
    def settings(self): return SimpleNamespace(start_tolerance_mm=1.)
    def command(self,speed_mm_s=None,*,reverse=False):
        if reverse or (speed_mm_s is not None and speed_mm_s != self.limits.command_mm_s): raise ValueError('Frozen H2 speed')
        bands=((5.,.1),) if self.is_reset else self.row.bands
        return [list(self.pose(p))+[v/1000,a,.002 if self.row.blend_middle and not self.is_reset and i==0 else 0.]
                for i,(p,(v,a)) in enumerate(zip(self.xy[1:],bands))]
    def bound_vertices(self):
        # Convex rectangle includes straights and the 90 degree tangent blend.
        a=np.asarray(self.xy);return [self.pose((x,y)) for x in (a[:,0].min(),a[:,0].max()) for y in (a[:,1].min(),a[:,1].max())]
    def samples(self):
        out=[]
        for a,b in zip(self.xy,self.xy[1:]):
            for t in np.linspace(0,1,max(3,math.ceil(math.dist(a,b)/.25)),endpoint=False):
                out.append(self.pose(tuple((1-t)*x+t*y for x,y in zip(a,b))))
        return out+[self.end]
    def timeout_s(self,scaling=1.):
        if not math.isfinite(scaling) or scaling<=0: raise ValueError('Invalid speed scaling')
        bands=((5.,.1),) if self.is_reset else self.row.bands
        return 10.+2*sum(math.dist(a,b)/(v*min(scaling,1.))+v/1000/acc for a,b,(v,acc) in zip(self.xy,self.xy[1:],bands))
    def to_dict(self): return dict(plan_sha256=self.plan.sha256,trial_id=self.trial_id,is_reset=self.is_reset,origin=self.origin,waypoints_si=self.command(),limits=asdict(self.limits),correction_sent=False)
    @property
    def sha256(self): return digest(self.to_dict())


class DispatchAuthority:
    """At-most-once tokens are spent before C is called, including rejected/unknown sends."""
    def __init__(self,plan,origin,session_id,cancelled):
        self.plan,self.origin,self.session_id=plan,tuple(origin),session_id
        self.cancelled=cancelled;self.used=set();self.lock=threading.RLock();self.revoked=False;self.allowed_trial_ids=None
    def restrict_to(self,trial_ids):
        with self.lock:self.allowed_trial_ids=frozenset(trial_ids)
    def consume(self,path,session_id):
        with self.lock:
            if (type(path) is not QueuePath or path.plan != self.plan or path.origin!=self.origin
                    or session_id!=self.session_id or self.cancelled.is_set() or self.revoked): raise ValueError('H2 authorization expired')
            key=(path.trial_id,path.is_reset)
            if self.allowed_trial_ids is not None and path.trial_id not in self.allowed_trial_ids:raise ValueError('本次点击未授权该组试次')
            if key in self.used: raise ValueError('H2 duplicate dispatch')
            if path.is_reset and (path.trial_id,False) not in self.used: raise ValueError('Reset before main')
            self.used.add(key)


def admission_errors(plan,registration):
    errors=[]
    required=('robot_model','polyscope','installation','safety_settings','pose_basis','active_tcp','total_mass_kg','cog_m','source','recorded_at','placement_id','camera_roi_offset_px','camera_geometry_source')
    if plan.plane=='YZ':required=tuple(k for k in required if k not in ('active_tcp','total_mass_kg','cog_m'))
    for key in required:
        if registration.get(key) is None or registration.get(key)=='': errors.append('未登记 '+key)
    if registration.get('robot_model')!='UR10 CB3': errors.append('机型须核实为 UR10 CB3')
    if registration.get('loaded') is not (plan.batch=='B'): errors.append('空载/带载登记与批次不同')
    added=registration.get('added_mass_kg');total=registration.get('total_mass_kg')
    if plan.batch=='B' and (isinstance(added,bool) or not isinstance(added,(int,float)) or not math.isfinite(added) or added<=0
            or (plan.plane!='YZ' and (not isinstance(total,(int,float)) or not math.isfinite(total) or added>total))):errors.append('附加质量须为有限正数；非YZ还须不大于含夹具总质量')
    if registration.get('field_verified') is not True: errors.append('现场允许范围尚未核实')
    if plan.plane=='YZ' and (registration.get('clearance_verified') is not True or not registration.get('clearance_source')):errors.append('竖板/夹具/配重/桌面及制动净空尚未登记核实')
    for key,size in ([('camera_roi_offset_px',2)] if plan.plane=='YZ' else [('active_tcp',6),('cog_m',3),('camera_roi_offset_px',2)]):
        values=registration.get(key)
        if not isinstance(values,(list,tuple)) or len(values)!=size or not all(isinstance(v,(int,float)) and math.isfinite(v) for v in values):errors.append('登记字段必须为有限数列 '+key)
    if registration.get('camera_roi_offset_px') not in ([0,0],(0,0)):errors.append('非零硬件ROI偏移尚未匹配当前全幅标定，请核对坐标并重标')
    mass=registration.get('total_mass_kg')
    if plan.plane!='YZ' and (not isinstance(mass,(int,float)) or not math.isfinite(mass) or mass<0):errors.append('总质量须为有限非负kg')
    for r in plan.trials:
        if r.family!='H2' or r.static: continue
        for key,value in [('allowed_command_mm_s',r.limits.command_mm_s),('allowed_acceleration_m_s2',r.limits.acceleration_m_s2),('allowed_observed_mm_s',r.limits.observed_mm_s)]:
            if plan.plane=='YZ' and key=='allowed_observed_mm_s':continue # 150 is an anomaly threshold, not nominal permission.
            got=registration.get(key)
            if not isinstance(got,(int,float)) or not math.isfinite(got) or got<value: errors.append(f'{r.trial_id} {key} 需覆盖 {value:g}，缺现场依据')
    return list(dict.fromkeys(errors))
