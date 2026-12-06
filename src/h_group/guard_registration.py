"""Audited receive-only, generation-checked guard registration. No Control."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,math,os,threading,time,uuid
from sj_pretest.robot_joint import RobotState
from .common import ROOT,save_json,load_json,sha_file
from .motion_checks import RestEvidence
from .hardware import stationary
from .trajectory import rotation_distance_rad
from .session_gate import CabinetLease,cabinet_mutex
from .receive_connection import open_receive_only,ReceiveCleanupUnknown


def stationary_samples(ip,cfg,stop,*,receiver_factory=None,diagnostic=lambda _:None,require_program_stopped=True):
    receiver=None;proof=RestEvidence();samples=[];last=None
    report=dict(samples=[],status='sampling',receive_closed=False,no_control_created=True,motion_sends=0,
        require_program_stopped=require_program_stopped,purpose='manual guard registration' if require_program_stopped else 'stationary origin/facts only; C owner must independently prove idle before motion')
    try:
        if receiver_factory is None:
            receiver=open_receive_only(ip,stop,diagnostic=lambda value:report.update(connection=value))
        else:receiver=receiver_factory(ip)
        # Establishment/retries do not consume the continuous stationary sampling window.
        report['sampling_started_host_ns']=time.perf_counter_ns();deadline=time.perf_counter()+1.5
        while time.perf_counter()<deadline:
            if stop.is_set():raise InterruptedError('设点已取消')
            before=float(receiver.getTimestamp())
            pose=tuple(receiver.getActualTCPPose());qd=tuple(receiver.getActualQd());q=tuple(receiver.getActualQ());tcp=tuple(receiver.getActualTCPSpeed())
            mode=receiver.getSafetyMode();runtime=receiver.getRuntimeState();bits=receiver.getRobotStatus();robot_mode=receiver.getRobotMode();stamp=float(receiver.getTimestamp())
            if stamp!=before:continue
            if not math.isfinite(stamp) or last is not None and stamp<last:raise ValueError('柜端时间倒序/无效')
            if stamp==last:stop.wait(.002);continue
            last=stamp
            state=RobotState(time.perf_counter_ns(),None,tuple(math.degrees(v) for v in q),tuple(math.degrees(v) for v in qd),pose,
                robot_mode=robot_mode,safety_mode=mode,runtime_state=runtime,robot_timestamp_s=stamp,actual_tcp_speed=tcp,actual_qd_rad_s=qd,robot_status_bits=bits,full_precision=True)
            report['samples'].append(state.to_row())
            # Read-only registration accepts standby states only with measured rest.
            idle=runtime in (0,1,2,4) and robot_mode==7
            if not idle or mode!=1 or not stationary(state,cfg):raise ValueError(f'控制柜非正常空闲或实测速率未停稳（robot_mode={robot_mode}, safety_mode={mode}, runtime_state={runtime}, bits={bits}, tcp_speed={tcp}, qd={qd}）')
            samples.append(state)
            if proof.add(state,True,True) and len(samples)>=6:
                report['status']='stationary_proven';return samples
            stop.wait(.008)
        raise ValueError('未取得新鲜递增连续停稳证据')
    except BaseException as exc:
        if isinstance(exc,ReceiveCleanupUnknown):receiver=exc.receiver
        report.update(status='rejected',error=repr(exc));raise
    finally:
        try:
            if receiver is None:report['receive_closed']=True
            else:
                receiver.disconnect()
                if not callable(getattr(receiver,'isConnected',None)) or receiver.isConnected() is not False:
                    raise ValueError('只读接收连接未证实释放；保留会话锁待现场处置')
                report['receive_closed']=True
        except BaseException as exc:
            report.update(status='receive_cleanup_unknown',cleanup_error=repr(exc));raise
        finally:diagnostic(report)


class GuardRegistration:
    def __init__(self,ip,cfg,*,directory=None,gate_root=None,receiver_factory=None,_lease=None):
        self.ip=ip;self.cfg=cfg;self.directory=Path(directory or ROOT/'configs');self.receiver_factory=receiver_factory
        self.path=self.directory/'tcp_guard_reference.json';self.stop=threading.Event();self.id=uuid.uuid4().hex
        self.record_dir=self.directory/'guard_updates'/self.id;self.record_dir.mkdir(parents=True,exist_ok=False)
        self.lease=_lease or CabinetLease(ip,self.record_dir,gate_root);self._owns_lease=_lease is None
        if self._owns_lease:self.lease.acquire()
        self.closed=False
        self.receive_closed=True;self.committed=False;self.sample_passes=[]
        try:
            self.old_bytes=self.path.read_bytes() if self.path.exists() else b'';self.old_sha=hashlib.sha256(self.old_bytes).hexdigest()
            self.old=load_json(self.path) if self.path.exists() else dict(robot_ip=ip,tcp_pose_m_rotvec_rad=None)
            if self.old.get('robot_ip')!=ip:raise ValueError('旧参考控制柜身份与本柜不符')
        except BaseException:self.close();raise
    def _sample(self,phase):
        def diagnostic(report):
            self.receive_closed=report['receive_closed'];self.sample_passes.append(dict(phase=phase,**report))
            save_json(self.record_dir/'receive_evidence.json',self.sample_passes)
        return stationary_samples(self.ip,self.cfg,self.stop,receiver_factory=self.receiver_factory,diagnostic=diagnostic)
    def preview(self):
        if self.closed or self.committed:raise ValueError('设点事务已结束')
        self.samples=self._sample('preview')
        self.proposed=self.samples[-1]
        return dict(old_center=self.old['tcp_pose_m_rotvec_rad'],new_center=self.proposed.actual_tcp_pose,
            distance_mm=1000*math.dist(self.old['tcp_pose_m_rotvec_rad'][:3],self.proposed.actual_tcp_pose[:3]) if self.old['tcp_pose_m_rotvec_rad'] is not None else None,robot_ip=self.ip,radius_mm=100.,sample_count=len(self.samples))
    def commit(self,*,first_confirmed,second_confirmed):
        if self.closed or self.committed or not hasattr(self,'proposed'):raise ValueError('设点事务已结束或缺少预览')
        if first_confirmed is not True or second_confirmed is not True:raise ValueError('缺少两次人工确认')
        fresh=self._sample('final');current=fresh[-1]
        if math.dist(current.actual_tcp_pose[:3],self.proposed.actual_tcp_pose[:3])>.005 or rotation_distance_rad(current.actual_tcp_pose[3:],self.proposed.actual_tcp_pose[3:])>.005:raise ValueError('预览后已移动，取消设点')
        return self._commit(current,fresh)
    def _commit(self,current,fresh,*,automatic=False):
        with cabinet_mutex(self.lease.path):
            actual=sha_file(self.path) if self.path.exists() else hashlib.sha256(b'').hexdigest()
            if self.stop.is_set() or not self.lease.owned or not self.lease._matches() or actual!=self.old_sha:raise ValueError('停止、互斥或参考版本已变化')
            with (self.record_dir/'previous_reference.json').open('wb') as backup:
                backup.write(self.old_bytes);backup.flush();os.fsync(backup.fileno())
            data=dict(schema_version=2,robot_ip=self.ip,tcp_pose_m_rotvec_rad=list(current.actual_tcp_pose),tcp_radius_mm=100.,
                coordinate_frame='robot_base; active controller TCP',joint_angles_deg=list(current.actual_q_deg),host_ns=current.host_ns,
                robot_timestamp_s=current.robot_timestamp_s,version=self.id,registration_id=self.id,recorded_at=datetime.now(timezone.utc).isoformat(),
                reference_source='receive_only_new_task_stationary_origin' if automatic else 'receive_only_manual_double_confirmation',previous_sha256=self.old_sha,
                confirmation_sources=['operator started a new task','fresh stationary origin; receive disconnected; no device session opened'] if automatic else
                    ['operator reviewed preview','operator explicitly confirmed current point as origin and guard center'])
            save_json(self.record_dir/'proposed_reference.json',data);expected=sha_file(self.record_dir/'proposed_reference.json')
            receipt=dict(status='prepared',registration_id=self.id,old_sha256=self.old_sha,new_sha256=expected,robot_ip=self.ip,
                first_confirmed=not automatic,second_confirmed=not automatic,automatic=automatic,
                preview_samples=[s.to_row() for s in self.samples],final_samples=[s.to_row() for s in fresh],no_control_created=True,motion_sends=0)
            alarm=self.directory/'tcp_guard_alarm.json'
            receipt['previous_alarm']='previous_alarm.json' if alarm.exists() else None
            save_json(self.record_dir/'receipt.json',receipt);save_json(self.path,data)
            if sha_file(self.path)!=expected:raise ValueError('参考回读与确认摘要不一致')
            # Clear only after the replacement is verified; keep the exact old alarm.
            if receipt['previous_alarm']:os.replace(alarm,self.record_dir/receipt['previous_alarm'])
            receipt['status']='committed';save_json(self.record_dir/'receipt.json',receipt);self.committed=True
            return data
    def close(self):
        if not self.closed:
            if self.receive_closed:
                if self._owns_lease:self.lease.release()
            else:self.lease.pending('guard_registration_receive_cleanup_unknown')
            self.closed=True


def register_idle_origin(ip,cfg,state,stop,*,batch_lease,directory=None):
    """Register once under a new task's lease, before any device can borrow it."""
    if (batch_lease.finished or batch_lease.children or getattr(batch_lease,'guard_registration',None)
            or batch_lease.lease.data['controller']!=ip):
        raise ValueError('仅全新任务、尚未打开设备会话时可同步护栏中心')
    evidence=getattr(state,'origin_receive_evidence',{}) or {}
    if stop.is_set() or len(state.actual_tcp_pose) != 6 or not all(math.isfinite(v) for v in state.actual_tcp_pose):
        raise ValueError('新任务护栏中心位姿无效或已取消')
    tx=GuardRegistration(ip,cfg,directory=directory,_lease=batch_lease.lease)
    try:
        tx.stop=stop;tx.samples=[state]
        save_json(tx.record_dir/'receive_evidence.json',[dict(phase='new_task_origin',**evidence)])
        value=tx._commit(state,[state],automatic=True)
        registered=dict(reference=value,record_directory=str(tx.record_dir.resolve()),
            identity=dict(path=str(tx.path.resolve()),sha256=sha_file(tx.path),version=value['version'],registration_id=value['registration_id']))
        batch_lease.guard_registration=registered
        return registered
    finally:tx.close()
