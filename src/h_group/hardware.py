from __future__ import annotations
import math,shutil,threading,time
from contextlib import nullcontext
from types import SimpleNamespace
from pathlib import Path
from sj_pretest import bridge
from sj_pretest.config import AppConfig
from sj_pretest.robot_joint import HardwareJointRobot,RobotError,MotionAborted
from sj_pretest.sources import open_hardware_source,FramePump
from sj_pretest.acquisition import CaptureEngine,PhasePlan
from sj_pretest.recorder import RobotStateRecorder
from sj_pretest.workspace_guard import TCPWorkspaceGuard
from .common import ROOT,finite,load_json,save_json,sha_file
from .trajectory import NominalXRoundTrip,rotation_distance_rad
from .session_gate import CabinetLease
from .motion_checks import RestEvidence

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
    def move_to_joint(self,*args,**kwargs):
        raise RobotError('H一期无连接到旧姿态或moveJ入口')
    def __init__(self,cache,signals,**kwargs):
        super().__init__(**kwargs)
        self.cache=cache;self.signals=signals;self.motion_permitted=True;self.nominal_sent=0;self.tcp_offset=None
        self.cfg=(signals.cfg or load_json(ROOT/'configs/h_config.json'))['motion_evidence']
        self._H_pre_send_check=self.final_send_check
        self._H_validate_start=self.validate_start
        self._H_prepare_send=self.prepare_send
        self._H_strict_stop_feedback=True
        self._H_strict_disconnect=True
        self.last_start_check={};self.send_ns=None;self._validated_start=None;self._rest_proof=None
    def read_state(self,**kwargs):
        state=super().read_state(**kwargs);row=state.to_row();row['q_rad']=tuple(math.radians(v) for v in state.actual_q_deg);row['tcp_offset']=self.tcp_offset
        self.cache.publish(row);return state
    def execute_nominal(self,path):
        if type(path) is not NominalXRoundTrip:raise RobotError('H只接收名义X往返对象')
        if not self.motion_permitted or self.signals.stop.is_set() or self.nominal_sent:raise MotionAborted('H名义运动门已关闭或本试次已发送')
        # The inherited C path owner is the sole motion sender.
        self.execute_cartesian_path(path,5.,reverse=False,event_id='H_nominal_X_round_trip');self.nominal_sent+=1
    def check_start(self, expected):
        rest=RestEvidence();deviations=[];last=None
        for _ in range(7):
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
            if not primary:deviations.append(last)
            if recoverable and independent and len(rest.samples)>=self.cfg['stop_stationary_samples']:
                self.last_start_check=dict(last,independent_rest=True,samples=list(rest.samples));self._rest_proof=state
                if deviations:self.signals.warn('start_recheck_recovered',actual=deviations,thresholds=dict(self.cfg,warning_recheck_factor=1.2),units='SI and ms')
                return state
            if self.signals.stop.wait(.02):self.signals.check()
        raise RobotError('发送前 TCP 位置/姿态、静止状态或 RTDE 新鲜度未通过: '+str(last))
    def controller_idle(self):
        try:
            with self._control_lock:return int(self._robot.control.getAsyncOperationProgress())<0
        except Exception:return None
    def validate_start(self,path):
        state=self.check_start(path.start)
        from sj_pretest.workspace_guard import TCP_RADIUS_M
        if math.dist(state.actual_tcp_pose[:3],self.workspace_guard.pose[:3])>=TCP_RADIUS_M-.001:
            raise RobotError('实际连接段起点不满足原20mm保护及1mm余量')
        import numpy as np
        actual=np.asarray(state.actual_tcp_pose);first=np.asarray(path.command()[0][:6])
        connection=[tuple(actual+(first-actual)*t) for t in np.linspace(0,1,29)]
        self._validated_start=state
        return state,connection
    def prepare_send(self,path):
        state=self.check_start(path.start)
        if self._validated_start is None or math.dist(state.actual_tcp_pose[:3],self._validated_start.actual_tcp_pose[:3])>.0001 or rotation_distance_rad(state.actual_tcp_pose[3:],self._validated_start.actual_tcp_pose[3:])>.001:
            self.validate_cartesian_path(path,max_speed_mm_s=5.)
    def final_send_check(self,expected):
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
        sample=dict(host_ns=state.host_ns,robot_timestamp_s=stamp,pose=list(state.actual_tcp_pose),
                    vx_m_s=state.actual_tcp_speed[0] if state.actual_tcp_speed is not None else None)
        if not finite(sample['vx_m_s']):return False
        vx=sample['vx_m_s'];threshold=self.cfg['direction_speed_m_s'];data=self.data
        def at(expected):
            return (pose_matches(pose_errors(state.actual_tcp_pose,expected),self.cfg)
                    and abs(state.actual_tcp_pose[0]-expected[0])<=min(self.cfg['pose_position_tolerance_m'],.013/4))
        if vx>threshold and state.actual_tcp_pose[0]-self.path.start[0]>.001 and not data['outbound']:data['outbound']=sample
        if data['outbound'] and sample['host_ns']>data['outbound']['host_ns'] and not data['turnaround'] and at(self.path.corner):
            data['turnaround']=sample
        if data['turnaround'] and sample['host_ns']>data['turnaround']['host_ns'] and vx < -threshold and state.actual_tcp_pose[0]<data['turnaround']['pose'][0] and not data['inbound']:data['inbound']=sample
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
        self.config=AppConfig.from_dict(site);self.config.mode='hardware';self.config.paths.output_root=str(artifacts.root)
        self.config.camera.save_sample_images=False
        self.art=artifacts;self.signals=signals;self.cache=cache;self.publish=publish;self.robot=None;self.recorder=None;self.source=None;self.pump=None;self.engine=None;self.snapshot=None
        self._disk_check_ns=0;self._auto_pretest_active=False;self.run=SimpleNamespace(root=artifacts.root);self.segment_id='';self.nominal={};self.stop_report={};self.current_missing_warned=False
        self.camera_serial=None;self.calibration_note=''
        self._stop_worker=None;self._finish_stop=threading.Event();self._motion_deadline_ns=None
        self._motion_timeout_s=None
        self.raw_flush_times=[]
        self.lease=None;self._closed=False;self._robot_disconnected=False;self._cleanup_worker=None
        self.cleanup_report={}
        self.rtde_recording={}
        self.stop_cfg=(signals.cfg or load_json(ROOT/'configs/h_config.json'))['motion_evidence']
    def reserve(self,root=None):
        if self.lease is None:
            lease=CabinetLease(self.config.robot.ip,self.art.root,root)
            lease.acquire();self.lease=lease;lease.attach(self)
    def open(self):
        self.reserve()
        self.config.validate();self.snapshot=bridge.snapshot();applied=bridge.apply(self.config,output_root=self.art.root);self.art.freeze('effective_vendor_config.json',applied)
        self.robot=NominalMotionOwner(self.cache,self.signals);self.robot.connect(require_control=True)
        guard=TCPWorkspaceGuard(ROOT/'configs',robot_ip=self.config.robot.ip)
        self.robot.arm_workspace_guard(guard,trace_dir=self.art.root,on_trip=lambda reason:self.signals.fail('C_guard','workspace_or_watchdog_or_RTDE',error=reason))
        self.start_stop_worker()
        settings=self.robot.cartesian_settings_snapshot();self.robot.tcp_offset=tuple(settings['tcp_offset']) if settings.get('tcp_offset') is not None else None
        self.art.freeze('tool_settings.json',settings)
        self.recorder=RobotStateRecorder(self.art.root/'robot_states.csv',self.robot,hz=self.config.robot.rtde_record_hz,threaded=True,event_log=self.art.events).open()
        self.source=open_hardware_source();self.pump=FramePump(self.source);self.engine=CaptureEngine(self.config,self.pump)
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
        if time.perf_counter_ns()-self._disk_check_ns>1_000_000_000:
            self._disk_check_ns=time.perf_counter_ns();raw_bytes=sum(p.stat().st_size for p in self.run.root.rglob('frames.raw*'))
            limit=float(self.config.paths.max_peak_disk_gb)*1024**3;overhead=1.+float(self.config.paths.derived_overhead_ratio)
            if (raw_bytes+frame.nbytes*self.config.effective_fps()*2)*overhead*1.15>=limit:raise RobotError('实际RAW占用接近C组磁盘上限，停止并保留数据')
        if self.robot is not None:self.robot.sync_host_ns(int(packet.host_ns))
        if self.recorder is not None and not self.recorder.threaded:self.recorder.sample(host_ns=int(packet.host_ns))
        if not self.current_missing_warned and self.robot and self.cache.latest().get('actual_current_J1_a') in [None,'']:
            self.art.event('diagnostic_missing_fields',fields=['actual_current_J1_to_J6_a'],effect='diagnostic only; no substituted machine current/torque');self.current_missing_warned=True
        self.publish(packet,self.segment_id)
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
                if timing.duration_s+ .005000001<need:raise RobotError('实际采集窗明显不足: '+timing.label)
                self.signals.warn('ordered_window_short',actual={'segment':segment_id,'phase':timing.label,'actual_ms':timing.duration_s*1000},thresholds={'requested_ms':need*1000,'slack_ms':5},units='ms')
        if r.stopped_early:raise MotionAborted('采集提前停止，RAW保留')
        return r
    def connection_check(self):
        self.signals.phase='camera_check';r=self.capture('camera_check',duration=self.signals.cfg['capture_check_s']);m=r.metadata
        fps=float(m['delivered_frame_fps']);need=m['frame_bytes']*self.config.camera.expected_fps/1e6*self.config.camera.min_write_headroom
        write_mbps=(r.dir/'frames.raw').stat().st_size/max(m['raw_write_seconds'],1e-9)/1e6
        failures=[]
        if fps<self.config.camera.expected_fps*self.config.camera.min_fps_ratio:failures.append('C_min_fps')
        if r.dropped_ratio>self.config.camera.max_dropped_ratio:failures.append('C_drop_ratio')
        if write_mbps<need:failures.append('C_write_headroom')
        remaining_seconds=self.signals.cfg['static_baseline_s']+self.signals.cfg['pre_motion_s']+self.signals.cfg['post_motion_s']+16.
        need_bytes=m['frame_bytes']*self.config.camera.expected_fps*remaining_seconds*1.15+self.config.paths.min_free_disk_gb*1024**3
        if shutil.disk_usage(self.art.root).free<need_bytes:failures.append('remaining_disk_for_nominal_trial')
        data=dict(ok=not failures,failures=failures,actual_width=m['width'],actual_height=m['height'],delivered_fps=fps,frame_span_fps=r.actual_camera_fps,dropped_ratio=r.dropped_ratio,write_mbps=write_mbps,required_write_mbps=need,remaining_required_bytes=need_bytes,RAW_policy='retain until whole-run completed and package verified')
        self.art.freeze('connection_check.json',data)
        if failures:raise RobotError('C采集/磁盘检查未通过: '+','.join(failures))
    def nominal_run(self,band,confirm):
        self.check_stop();self.recorder.check_health();state=self.robot.read_state();path=NominalXRoundTrip(state.actual_tcp_pose,band)
        self.art.freeze('trajectory.json',path.to_dict());self.art.freeze('nominal_start_state.json',state.to_row())
        try:self.robot.validate_cartesian_path(path,max_speed_mm_s=5.)
        finally:save_json(self.art.root/'trajectory_preflight.json',getattr(self.robot,'_path_preflight_report',{}))
        prompt=f'H SHADOW：仅发名义+X往返13mm、5mm/s，整段加速度{path.parameters["acceleration_m_s2"]}m/s²。原20mm固定参考点及C保护保留。抑振只计算，不发送。{self.calibration_note} 确认现场安全后开始？'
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
            self.signals.phase=name;self.recorder.mark(event_id='H_nominal_X_round_trip',stage=name,label=name)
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
                self.signals.fail('C_motion','nominal_timeout',threshold=self._motion_timeout_s,
                                  actual={'deadline_host_ns':deadline,'observed_host_ns':time.perf_counter_ns()})
                break
            self.signals.stop.wait(self.stop_cfg['motion_poll_s'])
        try:self.stop_motion()
        except Exception as exc:
            self.stop_report=dict(stop_request='error',stop_error=repr(exc),observed_stationary='unknown')

    def finish_stop(self):
        if not self._stop_worker:return self.stop_motion()
        self._finish_stop.set()
        self._stop_worker.join(self.stop_cfg['stop_worker_join_s'])
        if self._stop_worker.is_alive():
            if getattr(self,'lease',None):self.lease.pending('stop_worker_timeout')
            return dict(self.stop_report,stop_request='worker_timeout',observed_stationary='unknown')
        return self.stop_report

    def stop_motion(self):
        if self.robot is None:return {'stop_request':'no_robot_connected','observed_stationary':'unknown'}
        self.robot.motion_permitted=False
        before=dict(self.cache.latest());attempt_ns=time.perf_counter_ns();cfg=self.stop_cfg
        report={'before':before,'before_age_ms':(attempt_ns-before['host_ns'])/1e6 if before.get('host_ns') else None,
                'stop_attempt_ns':attempt_ns,'stop_request':'unknown','observed_stationary':'unknown',
                'stop_feedback_deadline_s':cfg['stop_feedback_deadline_s'],'stationary_samples':[]}
        self.stop_report=report
        try:
            with getattr(self.robot,'_control_lock',nullcontext()):
                report['stop_call_ns']=time.perf_counter_ns()
                if self.robot.stop() is False:raise RobotError('控制器拒绝停止')
            report['stop_request']='returned_without_exception'
        except Exception as exc:report['stop_request']='error';report['stop_error']=repr(exc)
        returned_ns=report['stop_return_ns']=time.perf_counter_ns()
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
        report['report_host_ns']=time.perf_counter_ns();self.stop_report=report;return report
    def close(self):
        if getattr(self,'_closed',False):return []
        self._closed=True
        errors=[]
        stop_pending=self._stop_worker and self._stop_worker.is_alive()
        for label,obj,method in [('RTDE recorder',self.recorder,'close'),('camera',self.pump,'close')]:
            if obj:
                try:
                    getattr(obj,method)()
                    if label=='RTDE recorder':
                        thread=obj._thread
                        if obj._error:raise obj._error
                        self.rtde_recording=dict(rows=obj.row_count,record_hz=obj.hz,threaded=obj.threaded,thread_ended=not (thread and thread.is_alive()),
                                                 sha256_file=sha_file(obj.path),source='C recorder row_count after close')
                except Exception as exc:errors.append({'stage':label,'error':repr(exc)})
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
            # The original owner/monitor must retain its effective vendor
            # settings until disconnect is complete, including late cleanup.
            if self.snapshot and not getattr(self,'_bridge_restored',False):
                bridge.restore(self.snapshot);self._bridge_restored=True
            safe=(self.robot is None or self.stop_report.get('observed_stationary') is True)
            if not safe:raise RobotError('停止状态未知，旧会话待处置')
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
            if getattr(self,'lease',None):self.lease.pending(repr(exc))
        # A separate receipt records late cleanup without rewriting the failed
        # trial, its package, or its unknown stop feedback.
        if getattr(self,'art',None):
            try:
                threads={n:bool(getattr(self,n,None) and getattr(self,n).is_alive()) for n in ('_stop_worker','_cleanup_worker')}
                save_json(self.art.root/'session_cleanup.json',dict(self.cleanup_report,stop_feedback=self.stop_report,threads=threads,
                    lease_owned=bool(getattr(self,'lease',None) and self.lease.owned)))
            except Exception:pass
        return errors
