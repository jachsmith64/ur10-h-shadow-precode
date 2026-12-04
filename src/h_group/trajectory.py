from __future__ import annotations
from types import SimpleNamespace
import math
import numpy as np
from scipy.spatial.transform import Rotation
from .a_geometry import build_relative_motion_trajectory

def rotation_distance_rad(a, b):
    return float((Rotation.from_rotvec(a) * Rotation.from_rotvec(b).inv()).magnitude())

class NominalXRoundTrip:
    axis=0
    """Only nominal A->B->A geometry, submitted once by C's motion owner."""
    def __init__(self,start_pose,band='standard',direction='+X'):
        if band not in ('standard','gentle'):raise ValueError('只有标准/偏缓两档')
        if direction!='+X':raise ValueError('H一期依据B05，仅配置+X出发')
        self.band=band;self.start=tuple(float(x) for x in start_pose)
        self.parameters=dict(speed_mm_s=5.,one_way_time_s=2.6,acceleration_m_s2=.1 if band=='standard' else .05,x_direction='+X',y_direction='+Y',blend_mm=0.)
        self.waypoints,self.computed=build_relative_motion_trajectory('x_line_experiment',list(self.start),self.parameters)
        self.corner=tuple(self.waypoints[1].pose);self.end=self.start
        self.settings=SimpleNamespace(start_tolerance_mm=1.)
    def command(self,speed_mm_s=5.,*,reverse=False):
        if reverse or float(speed_mm_s)!=5.:raise ValueError('一期仅完整名义X往返、固定5mm/s；不接受微动或变速请求')
        cmd=[list(w.pose)+[w.speed_m_s,w.acceleration_m_s2,w.blend_radius_m] for w in self.waypoints[1:]]
        if any(not (0<p[6]<=.005 and 0<p[7]<=.1 and p[8]==0.) for p in cmd):raise ValueError('原路径速度/加速度/零过渡硬限制')
        return cmd
    def bound_vertices(self):return [self.start,self.corner,self.end]
    def samples(self):
        out=[]
        for a,b in [(self.start,self.corner),(self.corner,self.end)]:
            for t in np.linspace(0,1,28,endpoint=False):out.append(tuple(np.array(a)+(np.array(b)-a)*t))
        return out+[self.end]
    def expected_turn_s(self):return .013/.005+.005/self.parameters['acceleration_m_s2']
    def timeout_s(self,scaling=1.):return 2*self.expected_turn_s()/max(.01,float(scaling))+10.
    def to_dict(self):return {'source':'A_B05_X_P05_R01','band':self.band,'parameters':self.parameters,'computed':self.computed,'waypoints_si':self.command(),'frozen_start_pose':self.start,'terminal_pose':self.end,'motion_kind':'one_asynchronous_moveL_path_nominal_only','acceleration_scope':'entire_round_trip','programmed_turn_dwell_s':0.,'nominal_turn_estimate_s':self.expected_turn_s(),'collision_status':'unknown'}


class NominalYRoundTrip(NominalXRoundTrip):
    axis=1
    def __init__(self,start_pose,band='standard'):
        super().__init__(start_pose,band)
        p=list(self.start);p[1]+=.013;self.corner=tuple(p);self.end=self.start
        self.parameters=dict(speed_mm_s=5.,one_way_time_s=2.6,acceleration_m_s2=.1 if band=='standard' else .05,
            departure_axis='+Y',error_axis='+Z',plane='YZ',blend_mm=0.)
    def command(self,speed_mm_s=5.,*,reverse=False):
        if reverse or float(speed_mm_s)!=5.:raise ValueError('H1 Y仅批准13mm完整往返、5mm/s')
        return [list(p)+[.005,self.parameters['acceleration_m_s2'],0.] for p in (self.corner,self.start)]
    def samples(self):
        return [tuple(np.array(a)+(np.array(b)-a)*t) for a,b in ((self.start,self.corner),(self.corner,self.start)) for t in np.linspace(0,1,28,endpoint=False)]+[self.start]
    def to_dict(self):
        return dict(source='H1_YZ_Y13',plane='YZ',motion_axis='Y',shadow_error_axis='Z',band=self.band,parameters=self.parameters,
            waypoints_si=self.command(),frozen_start_pose=self.start,terminal_pose=self.end,motion_kind='one_asynchronous_moveL_path_nominal_only',
            acceleration_scope='entire_round_trip',programmed_turn_dwell_s=0.,nominal_turn_estimate_s=self.expected_turn_s(),collision_status='unknown')


def nominal_type(cfg):return NominalYRoundTrip if cfg.get('experiment_plane')=='YZ' else NominalXRoundTrip
