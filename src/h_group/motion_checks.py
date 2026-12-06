"""Independent evidence of rest; configurable noise thresholds alone never prove rest."""
import math
from .common import finite
from .trajectory import rotation_distance_rad

class RestEvidence:
    def __init__(self):self.samples=[]
    def add(self,state,idle,healthy=True):
        pose=tuple(state.actual_tcp_pose);tcp=state.actual_tcp_speed;qd=state.actual_qd_rad_s
        valid=(idle is True and healthy and state.safety_mode==1 and len(pose)==6 and tcp is not None and qd is not None
               and len(tcp)==len(qd)==6 and all(finite(v) for v in (*pose,*tcp,*qd))
               and math.hypot(*tcp[:3])<.004) # normal 5 mm/s motion remains ineligible at any configured threshold
        if not valid:self.samples=[];return False
        row=dict(host_ns=state.host_ns,robot_timestamp_s=state.robot_timestamp_s,pose=pose,q=tuple(state.actual_q_deg))
        if self.samples:
            prior=self.samples[-1]
            if row['host_ns']<=prior['host_ns'] or not finite(row['robot_timestamp_s']) or row['robot_timestamp_s']<=prior['robot_timestamp_s']:
                self.samples=[];return False
        self.samples.append(row);self.samples=self.samples[-6:]
        first=self.samples[0];dt=(row['host_ns']-first['host_ns'])/1e9
        if len(self.samples)<3 or dt<.015:return False
        # Allow 200 um position and 0.005 rad orientation/joint readout noise.
        # Directional travel counts only beyond the same position noise floor.
        stable=(math.dist(pose[:3],first['pose'][:3])<=.002*dt+.0002
                and rotation_distance_rad(pose[3:],first['pose'][3:])<=.005+1e-12
                and max(abs(math.radians(a-b)) for a,b in zip(row['q'],first['q']))<=.005+1e-12)
        for axis in range(3):
            steps=[b['pose'][axis]-a['pose'][axis] for a,b in zip(self.samples,self.samples[1:])]
            if abs(sum(steps))>.0002+1e-12 and (all(v>2e-7 for v in steps) or all(v< -2e-7 for v in steps)):stable=False
        if not stable:self.samples=[row]
        return stable
