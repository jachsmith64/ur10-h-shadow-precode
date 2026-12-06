from __future__ import annotations
import math,shutil,threading,time
from contextlib import nullcontext
from types import SimpleNamespace
from pathlib import Path
from sj_pretest import bridge
from sj_pretest.config import AppConfig
from sj_pretest.robot_joint import HardwareJointRobot,RobotError,MotionAborted,MotionRecheck
from sj_pretest.sources import open_hardware_source,FramePump
from sj_pretest.acquisition import CaptureEngine,PhasePlan
from sj_pretest.recorder import RobotStateRecorder
from sj_pretest.workspace_guard import TCPWorkspaceGuard
from .common import ROOT,finite,load_json,save_json,sha_file
from .trajectory import NominalXRoundTrip,NominalYRoundTrip,nominal_type,rotation_distance_rad
from sj_pretest.h_safety import yz_profile,ConsecutiveTCPSpeed
from .session_gate import CabinetLease
from .motion_checks import RestEvidence
from .control_gate import ControlGate,priority_context
from .configuration import yz_lightweight_capture

def stationary(state, cfg):
    tcp, qd = state.actual_tcp_speed, state.actual_qd_rad_s
    return bool(tcp is not None and qd is not None and len(tcp)==len(qd)==6
                and all(finite(v) for v in (*tcp,*qd))
                and math.hypot(*tcp[:3]) <= cfg['stationary_tcp_linear_m_s']
                and math.hypot(*tcp[3:]) <= cfg['stationary_tcp_angular_rad_s']
                and max(map(abs,qd)) <= cfg['stationary_joint_rad_s'])

def recheck_stationary(state,cfg):
    buffered=dict(cfg)
    for key in ('stationary_tcp_linear_m_s','stationary_tcp_angular_rad_s','stationary_joint_rad_s'):buffered[key]*=1.2
    return stationary(state,buffered)

def pose_errors(actual, expected):
    if len(actual)!=6 or not all(finite(v) for v in actual):
        raise RobotError('实测 TCP 位姿无效')
    return dict(position_m=math.dist(actual[:3],expected[:3]),
                rotation_rad=rotation_distance_rad(actual[3:],expected[3:]))

def pose_matches(errors,cfg):
    return (errors['position_m'] <= cfg['pose_position_tolerance_m']
            and errors['rotation_rad'] <= cfg['pose_rotation_tolerance_rad'])

class NominalMotionOwner(HardwareJointRobot):
    def connect(self,*,require_control):
        if self.robot_factory is None:
            from .configuration import require_yz_binding
            from .common import resolve
            cfg=self.signals.cfg or {};require_yz_binding(cfg,load_json(resolve(cfg['site_file'])),label='H硬件发令入口')
        return super().connect(require_control=require_control)
    def move_to_joint(self,*args,**kwargs):
        raise RobotError('H一期无连接到旧姿态或moveJ入口')
    def __init__(self,cache,signals,**kwargs):
        super().__init__(**kwargs)
        self.cache=cache;self.signals=signals;self.motion_permitted=True;self.nominal_sent=0;self.tcp_offset=None
        self.cfg=(signals.cfg or load_json(ROOT/'configs/h_config.json'))['motion_evidence']
        self._H_pre_send_check=self.final_send_check
        self._H_validate_start=self.validate_start
        self._H_prepare_send=self.prepare_send
        self._H_cancel_check=signals.check
        self._H_strict_stop_feedback=True
        self._H_strict_disconnect=True
        self.last_start_check={};self.send_ns=None;self._validated_start=None;self._rest_proof=None
        self._h_read_lock=threading.RLock();self._h_safety_profile=yz_profile(signals.cfg)
        if self.robot_factory is not None:self.synthetic=True
        if self._h_safety_profile:
            self._control_lock=ControlGate(signals.stop)
            self.speed_evidence=ConsecutiveTCPSpeed(self._h_safety_profile);self._H_runtime_observer=self.observe_yz_state
            self._H_warn_after_send=self.warn_after_yz_send
            self._H_refresh_rest_before_lock=self.refresh_rest_before_yz_lock
            self.last_yz_send_diagnostic=None
    def read_state(self,**kwargs):
        with self._h_read_lock:state=self._read_state_unlocked(**kwargs)
        # Never acquire the Control lock for a trip while holding the receive
        # lock: the final sender holds Control while reading one last snapshot.
        if self._h_safety_profile and self.workspace_guard is not None:
            self.workspace_guard.check(state)
            reason=getattr(state,'_h_safety_reason',None)
            if reason:self.workspace_guard.trip(reason,state)
        return state
    def _read_state_unlocked(self,**kwargs):
        state=super().read_state(**kwargs);row=state.to_row();row['q_rad']=tuple(math.radians(v) for v in state.actual_q_deg);row['tcp_offset']=self.tcp_offset
        origin=getattr(self,'batch_origin_pose',None)
        fixed_axis=0 if self._h_safety_profile else 2
        if origin is not None:
            displacement=abs(state.actual_tcp_pose[fixed_axis]-origin[fixed_axis])
            rotation=rotation_distance_rad(state.actual_tcp_pose[3:],origin[3:])
            pos_limit=self.cfg['pose_position_tolerance_m'];rot_limit=self.cfg['pose_rotation_tolerance_rad']
            if displacement>pos_limit or rotation>rot_limit:
                if self._h_safety_profile:
                    error=RobotError(f'YZ冻结原点复核失败：X偏差{displacement*1000:.3f} mm（上限{pos_limit*1000:g} mm），'
                                     f'姿态偏差{rotation:.6f} rad（上限{rot_limit:g} rad）')
                    error.diagnostic=dict(condition='frozen_origin_drift',position_error_mm=displacement*1000,
                        position_limit_mm=pos_limit*1000,rotation_error_rad=rotation,rotation_limit_rad=rot_limit)
                    raise error
                raise RobotError('本批实测 Z 或姿态超出冻结原点保护')
        self.cache.publish(row);return state
    def observe_yz_state(self,state):
        if self.workspace_guard is None:return None
        qd=state.actual_qd_deg_s;limits=(30.,30.,30.,45.,30.,30.)
        if state.safety_mode!=1:return f'YZ安全模式不符：safety_mode={state.safety_mode}，要求1（NORMAL）'
        if qd is None or len(qd)!=6 or not all(finite(v) for v in qd):return 'YZ关节速度缺失或存在非有限值'
        if any(abs(v)>lim for v,lim in zip(qd,limits)):return f'YZ关节实测速度超限：{qd} °/s，各轴上限{limits} °/s'
        previous=self.speed_evidence.last_stamp
        try:exceeded=self.speed_evidence.add(state,time.perf_counter_ns())
        except ValueError as exc:return 'YZ反馈失效：'+str(exc)
        peaks=getattr(self,'_path_observed_peaks',None)
        if peaks is not None and previous!=state.robot_timestamp_s:
            peaks['tcp_mm_s']=max(peaks['tcp_mm_s'],self.speed_evidence.last_event['rate_mm_s'])
            peaks['joint_deg_s']=[max(a,abs(b)) for a,b in zip(peaks['joint_deg_s'],qd)];peaks['samples']=peaks.get('samples',0)+1
        return 'YZ三维TCP连续4个新柜样本严格超过150mm/s' if exceeded else None
    def execute_nominal(self,path):
        allowed=(NominalYRoundTrip,) if self._h_safety_profile else (NominalXRoundTrip,)
        if type(path) not in allowed:raise RobotError('H只接收本配置白名单名义往返对象')
        if not self.motion_permitted or self.signals.stop.is_set() or self.nominal_sent:raise MotionAborted('H名义运动门已关闭或本试次已发送')
        # The inherited C path owner is the sole motion sender.
        self.execute_cartesian_path(path,5.,reverse=False,event_id='H_nominal_'+('Y' if self._h_safety_profile else 'X')+'_round_trip');self.nominal_sent+=1
    def check_start(self, expected):
        rest=RestEvidence();deviations=[];last=None;deadline=time.perf_counter()+2.
        while time.perf_counter()<deadline:
            self.signals.check()
            if not self.motion_permitted:raise MotionAborted('H名义运动门已关闭')
            state=self.read_state();self.workspace_guard.check(state)
            errors=pose_errors(state.actual_tcp_pose,expected);now=time.perf_counter_ns()
            fresh=(finite(state.robot_timestamp_s) and 0<=now-state.host_ns<=self.cfg['stop_feedback_max_host_age_ms']*1e6
                   and time.perf_counter()-self._fresh_at<=self.cfg['stop_feedback_max_host_age_ms']/1000)
            # A clearly changed orientation always returns to field confirmation,
            # even when a caller supplies a very broad configurable tolerance.
            if errors['rotation_rad']>.1:raise RobotError('起始姿态明显改变，退回现场确认: '+str(errors))
            primary=fresh and stationary(state,self.cfg) and pose_matches(errors,self.cfg)
            recoverable=(fresh and recheck_stationary(state,self.cfg) and errors['position_m']<=self.cfg['pose_position_tolerance_m']*1.2
                         and errors['rotation_rad']<=self.cfg['pose_rotation_tolerance_rad']*1.2)
            last=dict(**errors,host_ns=state.host_ns,robot_timestamp_s=state.robot_timestamp_s,safety_mode=state.safety_mode,
                      fresh=fresh,stationary=stationary(state,self.cfg),actual_tcp_speed=list(state.actual_tcp_speed or []),
                      actual_qd_rad_s=list(state.actual_qd_rad_s or []),thresholds=dict(self.cfg))
            independent=rest.add(state,self.controller_idle(),self.workspace_guard_healthy()) if fresh else False
            last['rest_proven']=bool(independent and len(rest.samples)>=self.cfg['stop_stationary_samples'])
            if not primary:deviations.append(last)
            if recoverable and last['rest_proven']:
                self.last_start_check=dict(last,independent_rest=True,samples=list(rest.samples));self._rest_proof=state
                if self._h_safety_profile:self._H_motion_possible=False
                if deviations:self.signals.warn('start_recheck_recovered',actual=deviations,thresholds=dict(self.cfg,warning_recheck_factor=1.2),units='SI and ms')
                return state
            if self.signals.stop.wait(.02):self.signals.check()
        raise RobotError('发送前 TCP 位置/姿态、静止状态或 RTDE 新鲜度未通过: '+str(last))
    def controller_idle(self):
        try:
            return self.async_progress()<0
        except Exception:return None
    def async_progress(self):
        from .control_gate import ordinary_context
        with ordinary_context(self,'getAsyncOperationProgress'):return int(self._robot.control.getAsyncOperationProgress())
    def validate_start(self,path):
        state=self.check_start(path.start)
        from sj_pretest.workspace_guard import TCP_RADIUS_M
        TCP_RADIUS_M=getattr(self.workspace_guard,'radius_m',TCP_RADIUS_M)
        if math.dist(state.actual_tcp_pose[:3],self.workspace_guard.pose[:3])>=TCP_RADIUS_M-.001-(1e-12 if self._h_safety_profile else 0.):
            raise RobotError(f'实际连接段起点不满足{TCP_RADIUS_M*1000:g}mm保护及1mm余量')
        import numpy as np
        actual=np.asarray(state.actual_tcp_pose);first=np.asarray(path.command()[0][:6])
        connection=[tuple(actual+(first-actual)*t) for t in np.linspace(0,1,29)]
        self._validated_start=state
        return state,connection
    def prepare_send(self,path):
        state=self.check_start(path.start)
        if self._validated_start is None or math.dist(state.actual_tcp_pose[:3],self._validated_start.actual_tcp_pose[:3])>.001 or rotation_distance_rad(state.actual_tcp_pose[3:],self._validated_start.actual_tcp_pose[3:])>.005:
            self.validate_cartesian_path(path,max_speed_mm_s=5.)
    def final_send_check(self,expected):
        if self._h_safety_profile:return self.final_send_yz(expected)
        # No sleeps or IK sweeps while C holds the send lock. Stop keeps priority.
        self.signals.check();state=self.read_state();self.workspace_guard.check(state);now=time.perf_counter_ns()
        proof=self._rest_proof
        if (not self.motion_permitted or proof is None or self.controller_idle() is not True or not self.workspace_guard_healthy()
            or state.safety_mode!=1 or not recheck_stationary(state,self.cfg) or math.hypot(*state.actual_tcp_speed[:3])>=.004
            or not 0<=now-state.host_ns<=self.cfg['stop_feedback_max_host_age_ms']*1e6
            or state.robot_timestamp_s<proof.robot_timestamp_s or not 0<=now-proof.host_ns<=self.cfg['stop_feedback_max_host_age_ms']*1e6
            or math.dist(state.actual_tcp_pose[:3],proof.actual_tcp_pose[:3])>.0001
            or rotation_distance_rad(state.actual_tcp_pose[3:],proof.actual_tcp_pose[3:])>.001):
            raise RobotError('锁内发送前独立停稳/路径依据失效，拒发')
        self.last_start_check.update(final_host_ns=state.host_ns,final_robot_timestamp_s=state.robot_timestamp_s)
        self.send_ns=now
    def refresh_rest_before_yz_lock(self,expected):
        # An IK sweep may take seconds. Renew the independent proof outside Control.
        proof=self._rest_proof
        if proof is None or not 0<=time.perf_counter_ns()-proof.host_ns<self.cfg['stop_feedback_max_host_age_ms']*0.5e6:
            renewed=self.check_start(expected)
            if proof is not None:
                delta=math.dist(renewed.actual_tcp_pose[:3],proof.actual_tcp_pose[:3])
                rotation=rotation_distance_rad(renewed.actual_tcp_pose[3:],proof.actual_tcp_pose[3:])
                if delta>.005+1e-12 or rotation>.005:
                    self._reject_yz_send(dict(proof_pose=proof.actual_tcp_pose,renewed_pose=renewed.actual_tcp_pose,
                        position_error_mm=delta*1000,rotation_error_rad=rotation),
                        'rest_proof_pose_drift',f'YZ停稳证据更新前后偏差：位置{delta*1000:.3f} mm（上限5），姿态{rotation:.6f} rad（上限0.005）')

    def _reject_yz_send(self,diagnostic,code,message,*,retry=None):
        diagnostic.update(condition_code=code,reason=message)
        self.last_yz_send_diagnostic=diagnostic
        if retry is not None:
            raise MotionRecheck(message,feedback_only=retry=='feedback',diagnostic=diagnostic)
        error=RobotError(message)
        error.diagnostic=diagnostic
        raise error

    def final_send_yz(self,expected):
        self.last_yz_send_diagnostic=None
        self.signals.check()
        profile=self._h_safety_profile
        try:
            state=self.read_state(coherence_budget_s=profile.send_snapshot_retry_s)
            self.workspace_guard.check(state)
        except Exception as exc:
            self.last_yz_send_diagnostic=dict(condition_code=(getattr(exc,'diagnostic',None) or {}).get('condition','snapshot_or_guard_error'),
                reason=str(exc),snapshot=getattr(exc,'diagnostic',None),last_cached_snapshot=dict(self.cache.latest()),
                first_trigger=self.signals.causes.first)
            raise
        self.signals.check()
        idle=self.controller_idle()
        now=time.perf_counter_ns();proof=self._rest_proof
        healthy=self.workspace_guard_healthy();age_limit=self.cfg['stop_feedback_max_host_age_ms']
        profile_event=getattr(getattr(self,'speed_evidence',None),'last_event',None) or {}
        gap=profile_event.get('gap_s') if profile_event.get('robot_timestamp_s')==state.robot_timestamp_s else None
        state_age=(now-state.host_ns)/1e6;proof_age=(now-proof.host_ns)/1e6 if proof is not None else None
        rotation=rotation_distance_rad(state.actual_tcp_pose[3:],proof.actual_tcp_pose[3:]) if proof is not None else None
        tcp=state.actual_tcp_speed;qd=state.actual_qd_rad_s
        speeds=(math.hypot(*tcp[:3]),math.hypot(*tcp[3:]),max(map(abs,qd))) if tcp is not None and qd is not None and len(tcp)==len(qd)==6 else None
        limits=tuple(self.cfg[k]*1.2 for k in ('stationary_tcp_linear_m_s','stationary_tcp_angular_rad_s','stationary_joint_rad_s'))
        diagnostic=dict(safety_mode=state.safety_mode,robot_mode=state.robot_mode,runtime_state=state.runtime_state,
            controller_idle=idle,guard_healthy=healthy,motion_permitted=self.motion_permitted,feedback_age_ms=state_age,
            proof_age_ms=proof_age,age_limit_ms=age_limit,robot_timestamp_s=state.robot_timestamp_s,
            proof_timestamp_s=proof.robot_timestamp_s if proof else None,adjacent_gap_ms=gap*1000 if gap is not None else None,
            adjacent_gap_limit_ms=profile.max_adjacent_gap_s*1000,snapshot_budget_ms=profile.send_snapshot_retry_s*1000,
            stationarity_values=speeds,stationarity_limits=limits,rotation_error_rad=rotation,rotation_limit_rad=.005,
            position_error_mm=math.dist(state.actual_tcp_pose[:3],expected[:3])*1000,actual_pose=state.actual_tcp_pose,
            proof_pose=proof.actual_tcp_pose if proof else None,expected_pose=expected,first_trigger=self.signals.causes.first)
        reject=lambda code,message,**kw:self._reject_yz_send(diagnostic,code,message,**kw)
        if not self.motion_permitted:reject('motion_gate_closed','YZ锁内运动许可已关闭')
        if proof is None:reject('missing_rest_proof','YZ锁内缺少独立停稳证据')
        if state.safety_mode!=1 or state.robot_mode!=7:
            reject('controller_mode_mismatch',f'YZ锁内柜状态不符：safety_mode={state.safety_mode}（要求1），robot_mode={state.robot_mode}（要求7）')
        if idle is not True:reject('controller_not_idle',f'YZ锁内柜端运动进度未证实空闲：controller_idle={idle}')
        if not healthy:reject('workspace_monitor_unhealthy','YZ锁内护栏监控不健康或已锁存')
        if not recheck_stationary(state,self.cfg):
            reject('not_stationary',f'YZ锁内未停稳：线速/角速/关节速={speeds}，上限={limits}（m/s、rad/s、rad/s）')
        if not 0<=state_age<=age_limit:
            cadence=f'，最近相邻柜帧间隔{gap*1000:.3f} ms（连续计数上限{profile.max_adjacent_gap_s*1000:g} ms）' if gap is not None else ''
            reject('stale_snapshot',f'YZ锁内反馈陈旧或来自未来：帧龄{state_age:.1f} ms，允许0–{age_limit:g} ms{cadence}',retry='feedback')
        if not 0<=proof_age<=age_limit:
            reject('stale_rest_proof',f'YZ锁内独立停稳证据过期：证据龄{proof_age:.1f} ms，允许0–{age_limit:g} ms',retry='feedback')
        if state.robot_timestamp_s<proof.robot_timestamp_s:
            reject('cabinet_timestamp_regressed',f'YZ锁内柜时戳倒退：{state.robot_timestamp_s} s < 停稳证据{proof.robot_timestamp_s} s')
        if rotation>.005:
            reject('rotation_drift',f'YZ锁内姿态偏差：{rotation:.6f} rad，允许≤0.005 rad')
        d=math.dist(state.actual_tcp_pose[:3],proof.actual_tcp_pose[:3])
        if self._yz_first_displacement is None:
            self._yz_first_displacement=dict(d_mm=d*1000,proof_pose=list(proof.actual_tcp_pose),final_pose=list(state.actual_tcp_pose),
                proof_host_ns=proof.host_ns,final_host_ns=state.host_ns,proof_stamp=proof.robot_timestamp_s,final_stamp=state.robot_timestamp_s,
                independent_safety=True,decision='normal' if d<=.001+1e-12 else 'warning' if d<=.005+1e-12 else 'reject')
        self.last_start_check['instant_displacement']=self._yz_first_displacement
        if math.dist(state.actual_tcp_pose[:3],self.workspace_guard.pose[:3])>=self._h_safety_profile.radius_m-self._h_safety_profile.path_margin_m-1e-12:
            reject('workspace_margin',f'YZ锁内起点距固定中心{math.dist(state.actual_tcp_pose[:3],self.workspace_guard.pose[:3])*1000:.3f} mm，达到99mm计划边界')
        if d>.005+1e-12 or self._yz_first_displacement['decision']=='reject':
            reject('instantaneous_displacement',f'YZ锁内发前瞬时位移{d*1000:.3f} mm（首读数{self._yz_first_displacement["d_mm"]:.3f} mm），上限5 mm')
        validated=self._validated_start
        if validated is None:reject('validated_connection_drift','YZ锁内缺少已验证的实际连接段',retry='ik')
        dx=math.dist(state.actual_tcp_pose[:3],validated.actual_tcp_pose[:3])*1000
        angle=rotation_distance_rad(state.actual_tcp_pose[3:],validated.actual_tcp_pose[3:])
        diagnostic.update(validated_position_error_mm=dx,validated_rotation_error_rad=angle)
        if dx>5.+1e-9:reject('validated_connection_drift',f'YZ锁内实际连接段位移{dx:.3f} mm，超过5 mm')
        if angle>.005:reject('validated_connection_drift',f'YZ锁内实际连接段姿态{angle:.6f} rad，超过0.005 rad，需重验IK',retry='ik')
        self.last_start_check['validated_connection']=dict(position_error_mm=dx,rotation_error_rad=angle,
            decision='warning' if dx>1.+1e-9 else 'normal')
        if math.dist(state.actual_tcp_pose[:3],expected[:3])>self.cfg['pose_position_tolerance_m']+1e-12:
            reject('origin_position_drift',f'YZ锁内实际起点偏差{diagnostic["position_error_mm"]:.3f} mm，上限{self.cfg["pose_position_tolerance_m"]*1000:g} mm')
        self.last_start_check.update(final_host_ns=state.host_ns,final_robot_timestamp_s=state.robot_timestamp_s,instant_displacement=self._yz_first_displacement)
        self.signals.check() # A stop during the final receive must cancel the send, while stop feedback itself remains readable.
        self.send_ns=now
    def warn_after_yz_send(self):
        record=self._yz_first_displacement
        if record and record['decision']=='warning':self.signals.warn('pre_send_displacement_1_to_5mm',actual=record,thresholds={'normal_mm':1.,'reject_above_mm':5.},units='mm/ns')
        connection=self.last_start_check.get('validated_connection')
        if connection and connection['decision']=='warning':self.signals.warn('validated_connection_1_to_5mm',actual=connection,thresholds={'normal_mm':1.,'reject_above_mm':5.},units='mm/rad')

class RoundTripEvidence:
    def __init__(self,path,cfg,start_ns,start_stamp):
        self.path,self.cfg=path,cfg
        self.last_ns,self.last_stamp=start_ns,start_stamp
        self.rest=RestEvidence()
        self.data=dict(status='unconfirmed', reason='no_fresh_motion_sample', outbound=None,
                       turnaround=None, inbound=None, returned=None, controller_idle=False)

    def update(self,state,progress):
        stamp=state.robot_timestamp_s
        host_age_ns=time.perf_counter_ns()-state.host_ns
        if (not finite(stamp) or stamp<=self.last_stamp or state.host_ns<=self.last_ns or
            not 0<=host_age_ns<=self.cfg['stop_feedback_max_host_age_ms']*1e6):
            return False
        self.last_stamp,self.last_ns=stamp,state.host_ns
        axis=getattr(self.path,'axis',0)
        speed=state.actual_tcp_speed[axis] if state.actual_tcp_speed is not None else None
        sample=dict(host_ns=state.host_ns,robot_timestamp_s=stamp,pose=list(state.actual_tcp_pose),motion_axis=('X','Y','Z')[axis],axis_speed_m_s=speed)
        sample['v'+('x','y','z')[axis]+'_m_s']=speed
        if not finite(speed):return False
        vx=speed;threshold=self.cfg['direction_speed_m_s'];data=self.data
        def at(expected):
            return (pose_matches(pose_errors(state.actual_tcp_pose,expected),self.cfg)
                    and abs(state.actual_tcp_pose[axis]-expected[axis])<=min(self.cfg['pose_position_tolerance_m'],.013/4))
        if vx>threshold and state.actual_tcp_pose[axis]-self.path.start[axis]>.001 and not data['outbound']:data['outbound']=sample
        if data['outbound'] and sample['host_ns']>data['outbound']['host_ns'] and not data['turnaround'] and at(self.path.corner):
            data['turnaround']=sample
        if data['turnaround'] and sample['host_ns']>data['turnaround']['host_ns'] and vx < -threshold and state.actual_tcp_pose[axis]<data['turnaround']['pose'][axis] and not data['inbound']:data['inbound']=sample
        data['controller_idle']=progress<0
        rest=self.rest.add(state,data['controller_idle'])
        if data['inbound'] and rest and data['controller_idle'] and stationary(state,self.cfg) and at(self.path.end):
            data.update(status='completed',reason='observed_outbound_turnaround_inbound_and_stationary_at_start',returned=sample)
            return True
        data['reason']=('outbound_not_observed' if not data['outbound'] else
                        'turnaround_or_inbound_not_observed' if not data['inbound'] else
                        'return_or_stationary_not_confirmed')
        return False

class HardwareSession:
    def __init__(self,site,artifacts,signals,cache,publish):
        self.lightweight_capture=yz_lightweight_capture(signals.cfg or {},site)
        self.config=AppConfig.from_dict(site,allow_no_raw=self.lightweight_capture)
        if self.lightweight_capture:self.config.camera.save_raw=False
        self.config.mode='hardware';self.config.paths.output_root=str(artifacts.root)
        self.config.camera.save_sample_images=False
        self.art=artifacts;self.signals=signals;self.cache=cache;self.publish=publish;self.robot=None;self.recorder=None;self.source=None;self.pump=None;self.engine=None;self.snapshot=None
        self._disk_check_ns=0;self._auto_pretest_active=False;self.run=SimpleNamespace(root=artifacts.root);self.segment_id='';self.nominal={};self.stop_report={};self.current_missing_warned=False
        self.camera_serial=None;self.calibration_note=''
        self._stop_worker=None;self._finish_stop=threading.Event();self._motion_deadline_ns=None
        self._motion_timeout_s=None
        self.raw_flush_times=[]
        self.lease=None;self._closed=False;self._robot_disconnected=False;self._cleanup_worker=None
        self._camera_lease=None;self._camera_closed=False
        self.cleanup_report={}
        self.rtde_recording={}
        self.stop_cfg=(signals.cfg or load_json(ROOT/'configs/h_config.json'))['motion_evidence']
    def reserve(self,root=None):
        if self.lease is None:
            batch=getattr(self.signals,'batch_lease',None)
            if batch is not None:
                self.lease=batch.borrow(self,root);return
            lease=CabinetLease(self.config.robot.ip,self.art.root,root)
            lease.acquire();self.lease=lease;lease.attach(self)
    def open(self):
        from .configuration import require_yz_binding
        require_yz_binding(self.signals.cfg,self.config.to_dict(),label='HardwareSession.open')
        self.reserve()
        from .preview import camera_stream_lease
        camera_lease=camera_stream_lease()
        camera_lease.__enter__()
        self._camera_lease=camera_lease
        self.snapshot=bridge.snapshot()
        applied=bridge.apply(self.config,output_root=self.art.root,allow_no_raw=self.lightweight_capture)
        self.art.freeze('effective_vendor_config.json',applied)
        profile=yz_profile(self.signals.cfg)
        guard=TCPWorkspaceGuard(ROOT/'configs',robot_ip=self.config.robot.ip,radius_m=.100) if profile else None
        self.robot=getattr(self,'owner_factory',NominalMotionOwner)(self.cache,self.signals);self.robot.connect(require_control=True)
        if guard is None:guard=TCPWorkspaceGuard(ROOT/'configs',robot_ip=self.config.robot.ip,radius_m=.020)
        self.robot.arm_workspace_guard(guard,trace_dir=self.art.root,on_trip=lambda reason:self.signals.fail('C_guard','workspace_or_watchdog_or_RTDE',error=reason))
        self.art.freeze('effective_guard.json',dict(path=str(guard.reference_path.resolve()),sha256=sha_file(guard.reference_path),
            radius_mm=guard.effective_radius_mm,version=guard.reference.get('version'),reference=guard.reference))
        self.start_stop_worker()
        settings=self.robot.cartesian_settings_snapshot();self.robot.tcp_offset=tuple(settings['tcp_offset']) if settings.get('tcp_offset') is not None else None
        self.art.freeze('tool_settings.json',settings)
        self.recorder=RobotStateRecorder(self.art.root/'robot_states.csv',self.robot,hz=self.config.robot.rtde_record_hz,threaded=True,event_log=self.art.events).open()
        self.source=open_hardware_source();self.pump=FramePump(self.source)
        preview=getattr(self.signals,'preview',None)
        if preview is not None:self.pump.preview_sink=preview.publish
        self.engine=CaptureEngine(self.config,self.pump)
        self.camera_serial=self.source._device_serial(self.source.device_info)
        self.art.freeze('camera_identity.json',{'actual_enumerated_serial':self.camera_serial or None,'configured_serial':self.config.camera.serial,'exposure_requested_us':self.config.camera.exposure_us,'exposure_readback':'unknown'})
        self.signals.phase='warmup';self.pump.clear_buffer();deadline=time.perf_counter()+self.signals.cfg['warmup_s']
        while time.perf_counter()<deadline:
            self.check_stop();self.recorder.check_health();next(self.pump)
        self.art.event('hardware_connected_no_approach_motion',settings=settings,guard_healthy=self.robot.workspace_guard_healthy())
    def check_stop(self):
        if self.signals.stop.is_set():raise MotionAborted('试次已请求停止')
        if self.robot and self.robot.abort_reason():raise MotionAborted(self.robot.abort_reason())
    def _on_frame(self,packet,frame,index):
        # C _on_frame health/resource checks retained before H's latest-frame branch.
        if self.recorder is not None:self.recorder.check_health()
        if self.config.camera.save_raw and time.perf_counter_ns()-self._disk_check_ns>1_000_000_000:
            self._disk_check_ns=time.perf_counter_ns();raw_bytes=sum(p.stat().st_size for p in self.run.root.rglob('frames.raw*'))
            limit=float(self.config.paths.max_peak_disk_gb)*1024**3;overhead=1.+float(self.config.paths.derived_overhead_ratio)
            if (raw_bytes+frame.nbytes*self.config.effective_fps()*2)*overhead*1.15>=limit:raise RobotError('实际RAW占用接近C组磁盘上限，停止并保留数据')
        if self.robot is not None:self.robot.sync_host_ns(int(packet.host_ns))
        if self.recorder is not None and not self.recorder.threaded:self.recorder.sample(host_ns=int(packet.host_ns))
        if not self.current_missing_warned and self.robot and self.cache.latest().get('actual_current_J1_a') in [None,'']:
            self.art.event('diagnostic_missing_fields',fields=['actual_current_J1_to_J6_a'],effect='diagnostic only; no substituted machine current/torque');self.current_missing_warned=True
        self.publish(packet,self.segment_id)
        self.drain_runtime_safety()
    def drain_runtime_safety(self):
        gate=getattr(self.robot,'speed_evidence',None)
        if gate is not None:
            for row in gate.drain():self.art.event('tcp_3d_speed_sample',**row)
            for row in gate.drain_coverage_warnings():
                self.art.event('rtde_sampling_coverage_warning',**row)
                self.signals.warn('sampling_coverage_warning',actual=row,units='fraction and seconds',
                    thresholds=dict(window_s=gate.profile.coverage_window_s,missing_fraction=gate.profile.coverage_max_missing_fraction))
    def record_runtime_safety(self):
        try:
            self.drain_runtime_safety()
            gate=getattr(self.robot,'speed_evidence',None)
            if gate is not None:self.art.freeze('runtime_safety_sampling.json',dict(gate.statistics(),snapshot_coherence=getattr(self.robot,'_H_receive_statistics',{})))
        except Exception as exc:
            self.cleanup_report['errors'].append(dict(stage='safety_sampling_evidence',error=repr(exc)))
    def capture(self,segment_id,*,duration=None,phases=None):
        self.segment_id=segment_id;self.check_stop()
        out=self.art.root/'segments'/segment_id
        def error(exc):
            self.signals.fail('capture','capture_failed',error=repr(exc))
        def flush(stage,stamp):
            self.raw_flush_times.append(dict(segment_id=segment_id,stage=stage,host_ns=stamp))
        r=self.engine.capture_segment(out,segment_id=segment_id,kind='H_shadow',duration_s=duration,phases=phases,
            stop_requested=self.signals.stop.is_set,on_frame=self._on_frame,on_capture_error=error,raw_flush_observer=flush)
        self.art.event('segment_captured',**r.to_dict())
        for timing in r.phases:
            need=self.signals.cfg.get(timing.label+'_s')
            if timing.label in ('pre_motion','post_motion') and need and timing.duration_s<need:
                if timing.duration_s+ .050000001<need:raise RobotError('实际采集窗明显不足: '+timing.label)
                self.signals.warn('ordered_window_short',actual={'segment':segment_id,'phase':timing.label,'actual_ms':timing.duration_s*1000},thresholds={'requested_ms':need*1000,'slack_ms':50},units='ms')
        if r.stopped_early:raise MotionAborted('采集提前停止')
        return r
    def connection_check(self):
        self.signals.phase='camera_check';r=self.capture('camera_check',duration=self.signals.cfg['capture_check_s']);m=r.metadata
        fps=float(m['delivered_frame_fps'])
        raw=self.config.camera.save_raw
        need=m['frame_bytes']*self.config.camera.expected_fps/1e6*self.config.camera.min_write_headroom if raw else None
        write_mbps=(r.dir/'frames.raw').stat().st_size/max(m['raw_write_seconds'],1e-9)/1e6 if raw else None
        failures=[]
        if fps<self.config.camera.expected_fps*self.config.camera.min_fps_ratio:
            self.signals.warn('C_min_fps',actual={'delivered_fps':fps},thresholds={'expected_min_fps':self.config.camera.expected_fps*self.config.camera.min_fps_ratio,'abort_below_fps':60.},units='fps')
        if fps<60.:failures.append('C_min_fps_60')
        if r.dropped_ratio>.20:failures.append('C_drop_ratio')
        if raw and write_mbps<need:failures.append('C_write_headroom')
        remaining_seconds=self.signals.cfg['static_baseline_s']+self.signals.cfg['pre_motion_s']+self.signals.cfg['post_motion_s']+16.
        need_bytes=self.config.paths.min_free_disk_gb*1024**3
        if raw:need_bytes+=m['frame_bytes']*self.config.camera.expected_fps*remaining_seconds*1.15
        if shutil.disk_usage(self.art.root).free<need_bytes:failures.append('remaining_disk_for_nominal_trial')
        data=dict(ok=not failures,failures=failures,actual_width=m['width'],actual_height=m['height'],delivered_fps=fps,frame_span_fps=r.actual_camera_fps,dropped_ratio=r.dropped_ratio,write_mbps=write_mbps,required_write_mbps=need,remaining_required_bytes=need_bytes,RAW_policy='retain until whole-run completed and package verified' if raw else 'frame_index_only')
        self.art.freeze('connection_check.json',data)
        if failures:raise RobotError('C采集/磁盘检查未通过: '+','.join(failures))
    def nominal_run(self,band,confirm):
        self.check_stop();self.recorder.check_health();state=self.robot.read_state();path=nominal_type(self.signals.cfg)(getattr(self,'batch_origin',state.actual_tcp_pose),band)
        self.art.freeze('trajectory.json',path.to_dict());self.art.freeze('nominal_start_state.json',state.to_row())
        try:self.robot.validate_cartesian_path(path,max_speed_mm_s=5.)
        finally:save_json(self.art.root/'trajectory_preflight.json',getattr(self.robot,'_path_preflight_report',{}))
        axis=('X','Y','Z')[getattr(path,'axis',0)];radius=getattr(self.robot.workspace_guard,'radius_m',.02)*1000
        prompt=f'H SHADOW：仅发名义+{axis}往返13mm、5mm/s，整段加速度{path.parameters["acceleration_m_s2"]}m/s²。{radius:g}mm固定参考点及C保护生效。抑振只计算，不发送。{self.calibration_note} 确认现场安全后开始？'
        if not confirm(prompt):
            self.signals.fail('operator','motion_confirmation_declined');raise MotionAborted('操作者未确认名义运动')
        self.check_stop()
        # Full IK preflight stays ahead of the new pre-motion window. The final
        # pose/stationarity and controller checks still run under the C send lock.
        try:self.robot.validate_cartesian_path(path,max_speed_mm_s=5.)
        finally:save_json(self.art.root/'trajectory_preflight_before_send.json',getattr(self.robot,'_path_preflight_report',{}))
        self.check_stop()
        fresh_after_ns=time.perf_counter_ns()
        camera_queue_cleared=self.pump.clear_buffer()
        self.nominal.update(pre_window_fresh_after_ns=fresh_after_ns,camera_queue_cleared=camera_queue_cleared)
        timeout_s=path.timeout_s(state.speed_scaling or 1.)
        self._motion_timeout_s=timeout_s
        evidence=None
        def mark(name):
            self.signals.phase=name;self.recorder.mark(event_id=f'H_nominal_{axis}_round_trip',stage=name,label=name)
        def send_nominal():
            nonlocal evidence
            self.check_stop();mark('nominal_round_trip');self.recorder.check_health()
            self.robot.execute_nominal(path)
            start=self.robot.send_ns
            self._motion_deadline_ns=start+int(timeout_s*1e9)
            evidence=RoundTripEvidence(path,self.stop_cfg,start,self.robot.last_start_check['robot_timestamp_s'])
            self.nominal.update(motion_start_ns=start,send_return_ns=time.perf_counter_ns(),
                                nominal_reversal_ns=start+int(path.expected_turn_s()*1e9),
                                motion_deadline_ns=self._motion_deadline_ns,
                                method='A_nominal_trapezoid_estimate_not_observed_controller_time')
            self.art.event('nominal_motion_sent',command=path.to_dict(),**self.nominal)
        def movement_observed():
            self.check_stop()
            with self.robot._control_lock:
                progress=int(self.robot._robot.control.getAsyncOperationProgress())
            sample=self.robot.read_state()
            if evidence.update(sample,progress):
                if yz_profile(self.signals.cfg):self.robot._H_motion_possible=False
                self._motion_deadline_ns=None
                self.nominal['motion_end_ns']=sample.host_ns
                return True
            return False
        phases=[PhasePlan('pre_motion',self.signals.cfg['pre_motion_s'],action=lambda:mark('pre_motion'),require_recorded_span=True),
            PhasePlan('nominal_round_trip',.02,action=send_nominal,wait_for=movement_observed,max_duration_s=timeout_s,
                      on_timeout=lambda:self.signals.fail('C_motion','nominal_timeout',threshold=timeout_s),abort_on_timeout=True,
                      first_frame_after_action=True,keep_wait_boundary_frame=True),
            PhasePlan('post_motion',self.signals.cfg['post_motion_s'],action=lambda:mark('post_motion'),
                      require_recorded_span=True,first_frame_after_action=True)]
        try:self.capture('nominal_trial',phases=phases)
        finally:
            self.nominal['start_check']=self.robot.last_start_check
            self.nominal['round_trip_evidence']=evidence.data if evidence else {'status':'not_sent'}
            save_json(self.art.root/'nominal_timing.json',self.nominal)

    def start_stop_worker(self):
        self._stop_worker=threading.Thread(target=self._watch_stop,name='H-priority-stop',daemon=True)
        self._stop_worker.start()

    def _watch_stop(self):
        while True:
            if self.signals.stop.is_set() or self._finish_stop.is_set():break
            deadline=self._motion_deadline_ns
            if deadline and time.perf_counter_ns()>=deadline:
                self.signals.request_fault('C_motion','nominal_timeout',threshold=self._motion_timeout_s,
                                  actual={'deadline_host_ns':deadline,'observed_host_ns':time.perf_counter_ns()})
                break
            self.signals.stop.wait(self.stop_cfg['motion_poll_s'])
        self.stop_thread_woke_ns=time.perf_counter_ns()
        if getattr(self.signals,'manual_stop_requested_ns',None):self.robot._H_manual_fast_stop=True
        try:self.stop_motion()
        except Exception as exc:
            self.stop_report=dict(stop_request='error',stop_error=repr(exc),observed_stationary='unknown')

    def finish_stop(self):
        if not self._stop_worker:return self.stop_motion()
        self._finish_stop.set()
        self._stop_worker.join(self.stop_cfg['stop_worker_join_s'])
        if self._stop_worker.is_alive():
            self.latch_release('stop_worker_timeout')
            self.stop_report.setdefault('timeout_observed_ns',time.perf_counter_ns())
            if getattr(self,'lease',None):self.lease.pending('stop_worker_timeout')
            return dict(self.stop_report,stop_request='worker_timeout',observed_stationary='unknown')
        return self.stop_report

    def latch_release(self,reason):
        if yz_profile(self.signals.cfg):self.release_hold_reason=getattr(self,'release_hold_reason',None) or reason
    def release_allowed(self):
        hold=getattr(self,'release_hold_reason',None) or getattr(self.robot,'release_hold_reason',None)
        if self.robot is None and self.stop_report.get('no_control_connection_created') is True:return not hold
        return not hold and self.stop_report.get('observed_stationary') is True and self.stop_report.get('request_outcome') in ('accepted','not_required')

    def stop_motion(self):
        if self.robot is None:
            report={'stop_request':'no_robot_connected','observed_stationary':'unknown'}
            if yz_profile(self.signals.cfg):
                report.update(stop_required=False,request_outcome='not_required',no_control_connection_created=True,release_allowed=True);self.stop_report=report
            return report
        if getattr(self.signals,'manual_stop_requested_ns',None):self.robot._H_manual_fast_stop=True
        self.robot.motion_permitted=False
        profile=yz_profile(self.signals.cfg)
        required=None
        before=dict(self.cache.latest());attempt_ns=time.perf_counter_ns();cfg=self.stop_cfg
        report={'before':before,'before_age_ms':(attempt_ns-before['host_ns'])/1e6 if before.get('host_ns') else None,
                'stop_attempt_ns':attempt_ns,'stop_request':'unknown','observed_stationary':'unknown',
                'stop_feedback_deadline_s':cfg['stop_feedback_deadline_s'],'stationary_samples':[]}
        report.update(button_request_ns=getattr(self.signals,'manual_stop_requested_ns',None),stop_thread_woke_ns=getattr(self,'stop_thread_woke_ns',None))
        report.update(stop_required=required,request_outcome='unknown')
        self.stop_report=report
        try:
            with priority_context(self.robot) if profile else getattr(self.robot,'_control_lock',nullcontext()):
                # Observe commitment after the sender hands over the same sole
                # Control lock. A pre-lock idle observation can become stale.
                required=bool(getattr(self.robot,'_H_motion_possible',getattr(self.robot,'_cartesian_active',False)))
                report['stop_required']=required
                report['stop_call_ns']=time.perf_counter_ns()
                if not profile or required:
                    if self.robot.stop() is False:raise RobotError('控制器拒绝停止')
                else:report['stop_call_ns']=None
            report['stop_request']='returned_without_exception' if not profile or required else 'not_required_verified_idle'
            report['request_outcome']='accepted' if not profile or required else 'not_required'
        except Exception as exc:
            report['stop_request']='error';report['stop_error']=repr(exc);report['request_outcome']='rejected_or_error';self.latch_release('stop_request_rejected_or_error')
        returned_ns=report['stop_return_ns']=time.perf_counter_ns()
        report['api_returned_after_timeout']=bool(report.get('timeout_observed_ns'))
        deadline=time.perf_counter()+cfg['stop_feedback_deadline_s']
        stamp=before.get('robot_timestamp_s');previous_stamp=float(stamp) if finite(stamp) else None
        previous_host=returned_ns
        rest=RestEvidence();deviation_count=0
        while time.perf_counter()<deadline:
            try:
                state=self.robot.read_state()
                now=time.perf_counter_ns();host=state.host_ns;stamp=state.robot_timestamp_s
                fresh=(finite(stamp) and previous_host<host<=now and
                       now-host<=cfg['stop_feedback_max_host_age_ms']*1e6 and
                       previous_stamp is not None and float(stamp)>previous_stamp and time.perf_counter()<deadline)
                report['after']=state.to_row()
                report['after_age_ms']=(now-host)/1e6
                if previous_stamp is None and finite(stamp):previous_stamp=float(stamp)
                if fresh:
                    previous_host,previous_stamp=host,float(stamp)
                    report.setdefault('first_fresh_feedback_ns',host)
                    idle=self.robot.controller_idle() if hasattr(self.robot,'controller_idle') else None
                    healthy=self.robot.workspace_guard_healthy() if hasattr(self.robot,'workspace_guard_healthy') else False
                    independent=rest.add(state,idle,healthy)
                    report['controller_idle']=idle;report['independent_rest_samples']=list(rest.samples)
                    if not stationary(state,cfg):deviation_count+=1
                    if recheck_stationary(state,cfg) and idle is True and healthy:
                        report['stationary_samples'].append(dict(host_ns=host,robot_timestamp_s=stamp,
                            actual_tcp_speed=list(state.actual_tcp_speed),actual_qd_rad_s=list(state.actual_qd_rad_s)))
                        if independent and len(report['stationary_samples'])>=cfg['stop_stationary_samples']:
                            if deviation_count:self.signals.warn('stop_feedback_recovered',actual={'deviations':deviation_count,'rest_samples':rest.samples},thresholds=dict(cfg,warning_recheck_factor=1.2),units='SI and ms')
                            report['observed_stationary']=True;break
                    else:report['stationary_samples'].clear()
            except Exception as exc:report['feedback_error']=repr(exc);break
            time.sleep(cfg['stop_feedback_poll_s'])
        report['report_host_ns']=time.perf_counter_ns()
        button=report.get('button_request_ns')
        if button:
            report['button_to_call_ms']=(report['stop_call_ns']-button)/1e6 if report.get('stop_call_ns') else None
            report['button_to_proven_stationary_ms']=(report['report_host_ns']-button)/1e6 if report.get('observed_stationary') is True else None
        after=report.get('after',{})
        if all(finite(row.get('actual_tcp_'+axis)) for row in (before,after) for axis in ('x','y','z')):
            report['observable_TCP_displacement_from_before_cache_mm']=1000*math.dist([float(before['actual_tcp_'+a]) for a in ('x','y','z')],[float(after['actual_tcp_'+a]) for a in ('x','y','z')])
            report['displacement_basis']='cached pre-call RTDE to last fresh feedback; cache age saved; not a guaranteed braking distance'
        report['release_allowed']=self.release_allowed()
        report['release_hold_reason']=getattr(self,'release_hold_reason',None) or getattr(self.robot,'release_hold_reason',None)
        gate=getattr(self.robot,'_control_lock',None)
        if isinstance(gate,ControlGate):report['control_arbitration']=gate.timing_report()
        self.stop_report=report;return report
    def close(self):
        if getattr(self,'_closed',False):return []
        self._closed=True
        errors=[]
        try:
            self.signals.flush_stop_events()
        except Exception as exc:errors.append(dict(stage='stop_evidence',error=repr(exc)))
        stop_pending=self._stop_worker and self._stop_worker.is_alive()
        if self.recorder:
            try:
                self.recorder.close()
                thread=self.recorder._thread
                if self.recorder._error:raise self.recorder._error
                self.rtde_recording=dict(rows=self.recorder.row_count,record_hz=self.recorder.hz,threaded=self.recorder.threaded,
                    thread_ended=not (thread and thread.is_alive()),sha256_file=sha_file(self.recorder.path),source='C recorder row_count after close')
            except Exception as exc:errors.append(dict(stage='RTDE recorder',error=repr(exc)))
        camera_reader=getattr(getattr(self,'light',None),'thread',None)
        self._camera_closed=self.pump is None and self.source is None
        if camera_reader and camera_reader.is_alive():
            errors.append(dict(stage='camera',error='取流线程仍活动，保留相机所有权'))
        else:
            try:
                if self.pump:self.pump.close()
                elif self.source:self.source.__exit__(None,None,None)
                self._camera_closed=True
            except Exception as exc:errors.append(dict(stage='camera',error=repr(exc)))
        self.cleanup_report=dict(errors=errors,pending=bool(stop_pending),disconnects=0,disconnect_attempts=0,communications=None)
        if stop_pending:
            # The late worker still owns the C control lock. Join it before the
            # original C disconnect joins its independent workspace monitor.
            self._cleanup_worker=threading.Thread(target=self._late_cleanup,name='H-old-session-cleanup',daemon=False)
            self._cleanup_worker.start()
        else:self._disconnect_owner()
        return errors
    def _late_cleanup(self):
        self._stop_worker.join()
        self._disconnect_owner()
    def _disconnect_owner(self):
        errors=[]
        sampling_recorded=False
        try:
            if self.robot is not None and not getattr(self,'_robot_disconnected',False):
                self.cleanup_report['disconnect_attempts']+=1
                try:report=self.robot.disconnect()
                except Exception as original:
                    diagnostic=getattr(original,'disconnect_report',None);adapter=self.robot._robot
                    reconfirmed={}
                    for channel in ('receive','control'):
                        interface=getattr(adapter,channel,None)
                        try:reconfirmed[channel]=False if interface is None else interface.isConnected()
                        except Exception:reconfirmed[channel]=None
                    guard=getattr(self.robot,'_guard_thread',None)
                    if (diagnostic and all(v is False for v in reconfirmed.values()) and self.stop_report.get('observed_stationary') is True and not (guard and guard.is_alive())):
                        report=dict(confirmed=True,interfaces=diagnostic['interfaces'],original_diagnostic=diagnostic,reconfirmed_connected=reconfirmed)
                        adapter.receive=None;adapter.control=None
                        self.signals.warn('communication_release_reconfirmed',actual=report,units='connection state')
                    else:raise
                self.cleanup_report['communications']=report
                if not isinstance(report,dict) or report.get('confirmed') is not True:
                    raise RobotError('RTDE 通信释放无逐接口确认结果')
                self._robot_disconnected=True
                self.cleanup_report['disconnects']=1
                guard=getattr(self.robot,'_guard_thread',None)
                if guard and guard.is_alive():raise RobotError('旧 C 监控线程尚未结束')
                self.robot._robot=None
            self.record_runtime_safety()
            sampling_recorded=True
            # The original owner/monitor must retain its effective vendor
            # settings until disconnect is complete, including late cleanup.
            if self.snapshot and not getattr(self,'_bridge_restored',False):
                bridge.restore(self.snapshot);self._bridge_restored=True
            safe=(self.robot is None or (self.release_allowed() if yz_profile(self.signals.cfg) else self.stop_report.get('observed_stationary') is True))
            if not safe:raise RobotError('停止/释放许可未通过，待人工处置：'+str(getattr(self,'release_hold_reason',None) or getattr(self.robot,'release_hold_reason',None) or '停止状态未知'))
            if (yz_profile(self.signals.cfg) and not getattr(self,'_cache_history_retired',False)
                    and not any(t.is_alive() for t in getattr(self,'data_workers',[]))):
                self.cleanup_report['retired_alignment_cache_rows']=self.cache.retire_history()
                self.cleanup_report['latest_state_retained']=bool(self.cache.latest())
                self._cache_history_retired=True
            self.cleanup_report['pending']=False
            if getattr(self,'lease',None):
                if not self.cleanup_report['errors']:self.lease.release()
                else:self.lease.pending('cleanup_errors: '+str(self.cleanup_report['errors']))
        except Exception as exc:
            if getattr(exc,'disconnect_report',None) is not None:
                self.cleanup_report['communications']=exc.disconnect_report
            self.cleanup_report['pending']=True
            errors.append(dict(stage='robot_session_cleanup',error=repr(exc)))
            self.cleanup_report['errors'].extend(errors)
            if getattr(self,'lease',None):
                if yz_profile(self.signals.cfg):self.lease.pending(repr(exc),sticky=True)
                else:self.lease.pending(repr(exc))
        finally:
            if not sampling_recorded:self.record_runtime_safety()
            # Never hand the camera to preview while acquisition or the vendor context still owns it.
            if self._camera_lease and self._camera_closed and (not self.snapshot or getattr(self,'_bridge_restored',False)):
                self._camera_lease.__exit__(None,None,None)
                self._camera_lease=None
        # A separate receipt records late cleanup without rewriting the failed
        # trial, its package, or its unknown stop feedback.
        if getattr(self,'art',None):
            try:
                threads={n:bool(getattr(self,n,None) and getattr(self,n).is_alive()) for n in ('_stop_worker','_cleanup_worker')}
                save_json(self.art.root/'session_cleanup.json',dict(self.cleanup_report,stop_feedback=self.stop_report,threads=threads,
                    lease_owned=bool(getattr(self,'lease',None) and self.lease.owned)))
            except Exception:pass
        return errors
