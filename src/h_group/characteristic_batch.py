"""A/B queue coordinator. Explicit preparation, one approval, no restart replay."""
from __future__ import annotations
from dataclasses import asdict,replace
from datetime import datetime,timezone,timedelta
from pathlib import Path
import copy,csv,json,math,subprocess,sys,threading,time,uuid,zipfile
from contextlib import nullcontext
from .common import ROOT,save_json,load_json,StateCache,sha_file,storage_path
from .queue_plan import make_plan,QueuePath,DispatchAuthority,admission_errors,digest,registration_defaults
from .frame_preflight import evaluate,GreenToken
from .calibration_capture import ordered_corner_observation
from .hardware import RobotError,rotation_distance_rad
from .h2_runtime import H2Session,QueueArtifacts,camera_geometry
from .runner import Signals,run_trial
from .batch import NominalAuthorization
from .session_gate import BatchLeaseState
from .guard_registration import stationary_samples,register_idle_origin
from .fault_diagnostics import exception_trace, report_fault
from .artifacts import cleanup_temporary_raw,IncompleteEvidence
from sj_pretest.robot_joint import MotionAborted
from sj_pretest.workspace_guard import WorkspaceAlarm
from .control_gate import ControlPendingStop

ORIGIN_POSITION_TOLERANCE_M = 0.001
ORIGIN_ROTATION_TOLERANCE_RAD = 0.005


def preflight_failure(result):
    reason = result.get('reason') or '未取得适用于本批的有效视野证据'
    margin = result.get('minimum_margin_px')
    if margin is not None:
        reason += f'（最小边距 {margin:.1f} px，限制趟 {result.get("limiting_trial", "未知")}，边界 {result.get("side", "未知")}）'
    return reason


def read_batch_origin(ip,cfg,stop):
    evidence=[];samples=stationary_samples(ip,cfg,stop,diagnostic=evidence.append,require_program_stopped=False);state=samples[-1]
    state.origin_receive_evidence=evidence[-1];return state


def split_csv(source,root,trial_id):
    """Keep reset/idle rows out of the per-trial scientific RTDE table."""
    if not Path(source).exists():return
    with Path(source).open(encoding='utf-8-sig',newline='') as f:
        reader=csv.DictReader(f);rows=[r for r in reader if r['event_id']==trial_id];fields=reader.fieldnames
    for name,chosen in [('robot_states.csv',[r for r in rows if r['stage']!='reset']),('reset_robot_states.csv',[r for r in rows if r['stage']=='reset'])]:
        with (Path(root)/name).open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(chosen)


def review_zip(root,summary,extra_roots=()):
    root=Path(root);files=[]
    for p in root.rglob('*'):
        if p.is_file() and p.name!='review_index.json' and p.suffix.lower() in ('.json','.jsonl','.csv','.md','.png'):
            files.append((p,p.relative_to(root).as_posix()))
    for trial_id,folder in extra_roots:
        for p in Path(folder).rglob('*'):
            if p.is_file() and p.suffix.lower() in ('.json','.jsonl','.csv','.md','.png'):
                files.append((p,f'H1/{trial_id}/'+p.relative_to(folder).as_posix()))
    total_bytes=sum(p.stat().st_size for p,_ in files)
    if total_bytes>190*1024**2:
        warning=dict(code='review_zip_budget_exceeded',count=1,total_bytes=total_bytes,budget_bytes=190*1024**2,
            reason='轻量汇总超过190 MiB，已跳过生成ZIP；原始目录数据已保留')
        summary.setdefault('warnings',[]).append(warning);summary['latest_warning']=warning['code']
        summary['review_zip_skipped']=warning
        return None
    index=[dict(file=name,bytes=p.stat().st_size,sha256=sha_file(p)) for p,name in files]
    save_json(root/'review_index.json',index)
    out=root/'发给AI_汇总包.zip';tmp=out.with_suffix('.zip.tmp')
    with zipfile.ZipFile(tmp,'w',compression=zipfile.ZIP_DEFLATED) as z:
        for p,name in files:z.write(p,name)
        z.write(root/'review_index.json','review_index.json')
    with zipfile.ZipFile(tmp) as z:
        if z.testzip() is not None:raise RobotError('汇总 CRC 失败')
        for r in index:
            import hashlib
            if hashlib.sha256(z.read(r['file'])).hexdigest()!=r['sha256']:raise RobotError('汇总索引校验失败')
    tmp.replace(out);return out


class CharacteristicRunner:
    kind='characteristics'
    def __init__(self,context,batch,registration,*,notify=lambda *_:None,task_entry=run_trial,clicked_ns=None,grouped=False,scale=1.,preview=None):
        self.context=context;self.plan=make_plan(batch,probe_acceleration=registration.get('probe_acceleration_m_s2',1.8),plane=context.cfg.get('experiment_plane','XY'))
        self.registration=registration_defaults(self.plan,copy.deepcopy(registration));self.notify=notify;self.task_entry=task_entry
        self.preview=preview
        if scale==.7:self.plan=self.plan.scaled()
        elif scale!=1.:raise ValueError('仅允许1.0或0.7尺寸')
        self.cancelled=threading.Event();self.lock=threading.RLock();self.active=None;self.session=None;self.approved=False
        self.clicked_ns=clicked_ns or time.perf_counter_ns();self.batch_lease=None;self._in_batch_loop=False;self.guard_identity=None
        from .grouped_runs import groups_for,GroupGate
        self.grouped=grouped;self.groups=groups_for(self.plan);self.active_group_index=0
        self.group_gate=GroupGate(self.groups,self.cancelled) if grouped else None
        self.root=storage_path(context.output_root)/('H2_'+batch+'_'+time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:8]);self.root.mkdir(parents=True,exist_ok=False)
        try:head=subprocess.check_output(['git','-C',str(ROOT),'rev-parse','HEAD'],stderr=subprocess.DEVNULL,text=True).strip()
        except (OSError,subprocess.SubprocessError):head=None
        save_json(self.root/'source_runtime_manifest.json',dict(git_HEAD=head,python_executable=sys.executable,python_version=sys.version,
            source_basis='actual source file SHA-256 at batch creation; working tree may include reviewed uncommitted changes',
            files={p.relative_to(ROOT).as_posix():sha_file(p) for p in sorted((ROOT/'src').rglob('*.py'))}))
        self.summary=dict(kind=self.kind,batch=batch,state='created',plan=self.plan.to_dict(),registration=self.registration,
            controller=context.ip,summary_path=str(self.root/'batch_summary.json'),correction_sent=False,code_manifest='source_runtime_manifest.json',
            trials=[dict(trial_id=r.trial_id,status='not_started',planned=asdict(r),sent_main=False,sent_reset=False) for r in self.plan.trials],
            timing=dict(first_click_ns=self.clicked_ns,created_ns=time.perf_counter_ns(),created_at=datetime.now(timezone(timedelta(hours=8))).isoformat(),field_first_batch='未实测',operator_payload_wait_s='未单独测量；关联A时另记A结束至B创建墙钟间隔'))
        self.origin=None;self.guard_center=None;self.h1_roots=[];self.session_roots=[];self.green=None;self.session_number=0
        self.summary.update(grouped=grouped,completed_groups=[],group_clicks=[])
        self.save()
    def save(self):
        with self.lock:self._save_locked()
    def _save_locked(self):
        if self.group_gate:self.summary['group_clicks']=list(self.group_gate.clicks)
        rows=self.summary['trials'];self.summary['counts']=dict(planned=len(rows),started=sum(r['status']!='not_started' for r in rows),
            completed=sum(r['status']=='completed' for r in rows),with_warnings=sum(bool(r.get('warnings')) for r in rows),
            failed=sum(r['status']=='failed' for r in rows),aborted=sum(r['status']=='aborted' for r in rows),not_started=sum(r['status']=='not_started' for r in rows))
        self.summary['plan']=self.plan.to_dict();self.summary['updated_ns']=time.perf_counter_ns();save_json(self.root/'batch_summary.json',self.summary)
        self.notify('characteristic_summary',copy.deepcopy(self.summary))
    def cancel(self):
        # C's final check also tests Signals.stop while holding the send lock.
        self.cancelled.set()
        active = self.active
        if active and not active.stop.is_set():
            active.manual_stop()
        with self.lock:
            self.green = None
        if self.group_gate:
            self.group_gate.revoke()
    def open_session(self):
        self.validate_runtime_binding()
        if self.plan.plane=='YZ':self.reserve_batch()
        self.session_number+=1;root=self.root/f'session_{self.session_number:02}'
        art=QueueArtifacts(root);signals=Signals(lambda n,v:self.notify('phase',v) if n=='phase' else None);signals.cfg=self.context.cfg;signals.art=art
        signals.preview=self.preview
        warn=signals.warn
        def report_warning(code,**kw):
            result=warn(code,**kw)
            with self.lock:self.summary['latest_warning']=code
            self.notify('characteristic_warning',code);return result
        signals.warn=report_warning
        self.active=signals
        signals.batch_lease=self.batch_lease
        if self.cancelled.is_set():signals.manual_stop();signals.check()
        self.session=H2Session(self.context.site,art,signals,StateCache(),lambda *_:None)
        self.session_roots.append(root);self.session.open()
        robot=self.session.robot;state=robot.read_state()
        if self.origin is None:
            if self.plan.plane=='YZ':state=robot.check_start(state.actual_tcp_pose)
            self.origin=tuple(state.actual_tcp_pose);self.guard_center=tuple(robot.workspace_guard.pose)
            self.summary.update(origin=self.origin,fixed_guard_center=self.guard_center,origin_state=state.to_row(),origin_frozen_host_ns=state.host_ns)
            save_json(self.root/'frozen_context.json',dict(config=self.context.cfg,site=self.context.site,calibration=self.context.calibration,registration=self.registration,origin=self.origin,fixed_guard_center=self.guard_center))
        if self.guard_center is None:
            self.guard_center=tuple(robot.workspace_guard.pose)
            self.summary['fixed_guard_center']=self.guard_center
            save_json(self.root/'frozen_context.json',dict(config=self.context.cfg,site=self.context.site,calibration=self.context.calibration,registration=self.registration,origin=self.origin,fixed_guard_center=self.guard_center))
        if tuple(robot.workspace_guard.pose)!=self.guard_center:raise RobotError('设备交接后固定护栏中心变化')
        self.check_guard_identity(robot.workspace_guard)
        robot.fixed_origin=self.origin;robot.batch_origin_pose=self.origin;robot.check_start(self.origin)
        robot.authority=DispatchAuthority(self.plan,self.origin,robot.session_id,self.cancelled)
        if self.grouped:robot.authority.restrict_to(self.groups[self.active_group_index].trial_ids)
        self.summary.setdefault('hardware_settings',[]).append(dict(session=str(root),settings=robot.cartesian_settings_snapshot()))
        self.check_tool(robot.cartesian_settings_snapshot())
        return self.session
    def check_tool(self,settings):
        # Cabinet readbacks are evidence, not a comparison with old manual entries.
        self.summary['controller_tool_readbacks']=copy.deepcopy(settings)
    def validate_runtime_binding(self):
        # Constructing a historical plan/report is read-only. Enforce the live
        # profile before preparation or opening any device; custom task entries
        # are an explicit offline test seam, with HardwareSession still gated.
        if self.task_entry is run_trial:
            from .configuration import require_yz_binding
            require_yz_binding(self.context.cfg,self.context.site,self.context.calibration,label=self.context.config_path)
    def reserve_batch(self):
        if self.batch_lease is None:self.batch_lease=BatchLeaseState(self.context.ip,self.root)
    def check_guard_identity(self,guard):
        if self.plan.plane!='YZ':return
        actual=dict(path=str(guard.reference_path.resolve()),sha256=sha_file(guard.reference_path),version=guard.reference.get('version'),registration_id=guard.reference.get('registration_id'))
        if self.guard_identity is None:
            self.guard_identity=actual;self.summary['fixed_guard_identity']=actual;save_json(self.root/'fixed_guard_identity.json',actual)
        elif self.guard_identity!=actual:
            self.batch_lease.lease.pending('guard_generation_changed',sticky=True)
            raise RobotError('同一球心的护栏登记版本/摘要也不得在批次中改变')
    def finish_batch(self):
        if self.batch_lease:self.batch_lease.finish()
    def report_failure(self,trace=None):
        if self.summary['state'] not in ('failed','aborted','blocked','preflight_rejected','preflight_wait','archive_failed'):
            return
        cleanup=(self.summary.get('session_cleanup') or [{}])[-1]
        preflight=(self.summary.get('preflight_history') or [{}])[-1]
        result={key:self.summary[key] for key in ('state','batch','counts','reason','cleanup_error',
                'admission_errors','archive_error','origin_receive_evidence') if key in self.summary}
        reason=result.get('reason') or '；'.join(result.get('admission_errors',[])) or result.get('archive_error') or result.get('cleanup_error') or '未取得整批完成回执'
        self.failure_reported=report_fault('batch_'+self.plan.batch,'整批实验未完成',reason,trace=trace,
            source=self.root,details=dict(result=result,preflight=preflight,stop=cleanup.get('stop'),
                cleanup=cleanup.get('cleanup'),safety=self.summary.get('safety')))
    def close_session(self):
        if not self.session:
            if self.cancelled.is_set() and not self._in_batch_loop:self.finish_batch()
            return
        session=self.session
        safety=getattr(session.robot,'last_yz_send_diagnostic',None)
        if safety:self.summary['safety']=safety
        report=session.finish_stop();errors=session.close()
        self.summary.setdefault('session_cleanup',[]).append(dict(root=str(session.art.root),stop=report,errors=errors,cleanup=session.cleanup_report))
        self.session=None;self.active=None;self.green=None
        session.signals.phase='finished'
        if self.cancelled.is_set() and not self._in_batch_loop:self.finish_batch()
        if report.get('observed_stationary') is not True or errors or session.cleanup_report.get('pending'):raise RobotError('停止或设备交接未证实')
    def precheck(self,after_ns=None):
        if self.session is None:self.open_session()
        self.check_guard_identity(self.session.robot.workspace_guard)
        # Before the first trial, a person may jog XY in response to the red lamp.
        # This creates a new work origin, never a new persistent guard centre.
        if all(r['status']=='not_started' for r in self.summary['trials']):
            state=self.session.robot.read_state();candidate=tuple(state.actual_tcp_pose)
            if self.plan.plane == 'YZ':
                if (math.dist(candidate[:3], self.origin[:3]) > ORIGIN_POSITION_TOLERANCE_M + 1e-12
                        or rotation_distance_rad(candidate[3:], self.origin[3:]) > ORIGIN_ROTATION_TOLERANCE_RAD + 1e-12):
                    self.green = None
                    raise RobotError('开批后原点偏移超过1.0 mm或0.005 rad，计划与授权失效，请重新点击A/B取得新起点')
            elif abs(candidate[2]-self.origin[2])>.0001 or rotation_distance_rad(candidate[3:],self.origin[3:])>.001:
                raise RobotError('预检前高度/姿态变化，请核对并重新选择现场标定')
            elif math.dist(candidate[:2],self.origin[:2])>.0001:
                self.green=None
                self.summary.setdefault('prestart_origin_revisions',[]).append(dict(previous=self.origin,current=candidate,reason='operator XY reposition before first trial',host_ns=state.host_ns))
                self.origin=candidate;self.summary['origin']=candidate
                self.session.robot.fixed_origin=candidate;self.session.robot.batch_origin_pose=candidate
                self.session.robot.authority=DispatchAuthority(self.plan,self.origin,self.session.robot.session_id,self.cancelled)
                save_json(self.root/'frozen_context.json',dict(config=self.context.cfg,site=self.context.site,calibration=self.context.calibration,
                    registration=self.registration,origin=self.origin,fixed_guard_center=self.guard_center,prestart_origin_revisions=self.summary['prestart_origin_revisions']))
        self.session.robot.check_start(self.origin)
        result=self.session.preflight(self.plan,self.context.calibration,self.registration,self.origin,after_ns=after_ns)
        for warning in result.get('warnings',[]):self.session.signals.warn('preflight_legacy_undistortion',actual={'warning':warning},units='px')
        self.summary.setdefault('preflight_history',[]).append({k:v for k,v in result.items() if k in ('status','reason','minimum_margin_px','side','frame_id','frame_host_ns','evidence_path','plan_sha256')})
        timing=self.summary['timing'];timing['precheck_result_ns']=time.perf_counter_ns();timing['first_click_to_precheck_s']=(timing['precheck_result_ns']-self.clicked_ns)/1e9
        if timing.get('confirmed_ns'):timing['confirmation_to_precheck_s']=(timing['precheck_result_ns']-timing['confirmed_ns'])/1e9
        if result['status']=='green':
            self.green=GreenToken(self.plan.sha256,digest(asdict(self.context)),result['frame_host_ns'],tuple(self.origin),self.guard_center)
        else:self.green=None
        self.save();self.notify('characteristic_preflight',result);return result
    def prepare(self):
        self.validate_runtime_binding()
        start=time.perf_counter_ns();self.notify('phase','准备中：预热相机、识别器和队列，不发运动')
        self.summary['admission_errors']=self.admission_errors()
        # Missing site range is shown before approval; preparation still has no motion.
        if self.summary['admission_errors']:
            self.summary['state']='blocked';self.save();return
        if self.plan.plane=='YZ':
            self.reserve_batch()
            if self.origin is None:
                self.summary['timing']['origin_receive_started_ns']=time.perf_counter_ns()
                try:state=read_batch_origin(self.context.ip,self.context.cfg['motion_evidence'],self.cancelled)
                except BaseException:
                    self.batch_lease.lease.pending('batch_origin_receive_failed_requires_review',sticky=True);raise
                registered=register_idle_origin(self.context.ip,self.context.cfg['motion_evidence'],state,self.cancelled,batch_lease=self.batch_lease)
                self.guard_identity=registered['identity'];self.summary.update(guard_registration=registered,fixed_guard_identity=self.guard_identity)
                save_json(self.root/'fixed_guard_identity.json',self.guard_identity)
                self.origin=tuple(state.actual_tcp_pose);self.summary.update(origin=self.origin,origin_state=state.to_row(),origin_frozen_host_ns=state.host_ns)
                self.summary['origin_receive_evidence']=getattr(state,'origin_receive_evidence',None)
                self.summary['timing']['origin_sample_ns']=state.host_ns
        self.open_session();self.summary['state']='ready'
        self.summary['timing']['cold_start_s']=(time.perf_counter_ns()-start)/1e9;self.save()
        self.notify('characteristic_ready',None)
    def scale(self):
        if self.cancelled.is_set() or any(r['status']!='not_started' for r in self.summary['trials']):raise RobotError('缩放授权已过期')
        self.green=None;self.plan=self.plan.scaled()
        if self.session:self.session.robot.authority=DispatchAuthority(self.plan,self.origin,self.session.robot.session_id,self.cancelled)
        self.summary['scale_selected']=.7;return self.precheck()
    def confirmation(self):
        if self.plan.plane=='YZ':
            return (f'YZ批次{self.plan.batch}：{len(self.plan.trials)}趟；相机DA8770877，H1沿+Y13mm，Z向影子只计算。\n'
                f'本批O={self.origin}；固定C={self.guard_center}；三维球100mm，计划留边1mm。\n'
                '三维TCP严格>150mm/s的连续4个新柜样本才触发该项保护；其余独立保护直接生效。\n'
                '50/1.80三次同值；主运动、慢速复位与停止参数分别记录。\n'
                f'H2原尺寸最大14.14mm，可选一次0.7版9.90mm；H1仍13mm。当前缩放{self.plan.scale:g}。\n'
                '整批确认一次；超框后人工挪动使本次授权失效，重新点击A/B取得新O。\n确认以上整批及可选0.7版？')
        return (f'本批 {self.plan.batch} 共 {len(self.plan.trials)} 趟；H1仍为13mm、5mm/s。\n'
            f'H2缩放 {self.plan.scale:g}，原最大半径14.14mm，0.7版9.90mm（H1保留13mm）。\n'
            'H2监控：15→22.5、30→45、50→75 mm/s；关节原限速及20mm护栏保留。\n'
            f'高探针50/{self.plan.probe_acceleration:g}；现场依据：{self.registration.get("source")}\n'
            '全批一次批准；点击后取新帧验框，绿灯自动开跑；红灯可选择0.7后自动复检。\n'
            '补偿始终不发送；故障/停止锁住余下计划。确认本批及可选0.7版？')
    def approve(self):
        if self.cancelled.is_set() or self.admission_errors():raise RobotError('批次准入依据无效')
        self.approved=True;self.summary['timing']['confirmed_ns']=time.perf_counter_ns()
    def admission_errors(self):
        plan=self.plan
        if self.grouped:plan=replace(plan,trials=tuple(r for r in plan.trials if r.trial_id in self.groups[self.active_group_index].trial_ids))
        return admission_errors(plan,self.registration)
    def authorize_group(self,index,token):
        if not self.group_gate:
            return False
        # Batch lock first. Keep the waiter behind the condition until the click is saved.
        with self.lock, self.group_gate.condition:
            accepted = self.group_gate.grant(index, token)
            if accepted:
                self._save_locked()
            return accepted
    def _enter_group(self,index):
        self.group_gate.wait(index)
        if self.cancelled.is_set():
            raise InterruptedError('组授权已取消')
        self.active_group_index=index
        errors=self.admission_errors()
        if errors:raise RobotError('本组现场条件不满足：'+'；'.join(errors))
        if self.session is None:self.open_session()
        state=self.session.robot.check_start(self.origin)
        if (math.dist(state.actual_tcp_pose[:3], self.origin[:3]) > ORIGIN_POSITION_TOLERANCE_M + 1e-12
                or rotation_distance_rad(state.actual_tcp_pose[3:], self.origin[3:]) > ORIGIN_ROTATION_TOLERANCE_RAD + 1e-12):
            raise RobotError('组间人工移位使本批授权失效；不自动回O或续跑')
        self.session.robot.authority.restrict_to(self.groups[index].trial_ids)
        self.summary.update(state='running',active_group=index);self.save()
        from .grouped_runs import group_display
        self.notify('group_running',group_display(self.plan,self.groups[index]))
    def h1_trial(self,row):
        self.close_session()
        cfg=copy.deepcopy(self.context.cfg);cfg.update(pre_motion_s=1.5,post_motion_s=2.,static_baseline_s=8.)
        if self.plan.plane=='YZ':cfg['batch_origin']=list(self.origin)
        config_path=self.root/'h1_run_config.json';save_json(config_path,cfg)
        ctx=replace(self.context,config_path=str(config_path),cfg=cfg,output_root=str(self.root/'H1_runs'))
        signals=Signals();self.active=signals
        signals.preview=self.preview
        signals.batch_lease=self.batch_lease
        if self.cancelled.is_set():signals.manual_stop();signals.check()
        band='standard' if row.static else row.name
        request=ctx.request(band,capture_only=row.static)
        auth=NominalAuthorization(ctx,(band,),self.cancelled)
        bound_confirm=auth.bind(0,request,signals) if not row.static else None
        def confirm(prompt):
            trajectory=load_json(signals.art.root/'trajectory.json');actual=trajectory['frozen_start_pose']
            if math.dist(actual[:3],self.origin[:3])>.0005 or rotation_distance_rad(actual[3:],self.origin[3:])>cfg['motion_evidence']['pose_rotation_tolerance_rad']:
                raise RobotError('H1原路径实际冻结起点偏离本批O')
            signals.art.freeze('batch_origin_at_nominal_freeze.json',dict(batch_origin=self.origin,actual_h1_start=actual,
                difference_m=[a-b for a,b in zip(actual[:3],self.origin[:3])]))
            return bound_confirm(prompt)
        def ready(hw,cal):
            self.check_guard_identity(hw.robot.workspace_guard)
            if self.plan.plane=='YZ':hw.batch_origin=self.origin
            hw.robot.batch_origin_pose=self.origin
            state=hw.robot.check_start(self.origin)
            if math.dist(state.actual_tcp_pose[:3],self.origin[:3])>(self.context.cfg['motion_evidence']['pose_position_tolerance_m']+1e-12 if self.plan.plane=='YZ' else .0005):raise RobotError('H1起点偏离固定 O')
            if tuple(hw.robot.workspace_guard.pose)!=self.guard_center:raise RobotError('H1固定护栏变化')
            self.check_tool(hw.robot.cartesian_settings_snapshot())
            geometry=camera_geometry(hw.source);hw.art.freeze('camera_geometry.json',geometry)
            for key,index in [('OffsetX',0),('OffsetY',1)]:
                if key in geometry['values'] and geometry['values'][key]!=self.registration['camera_roi_offset_px'][index]:raise RobotError('H1交接后硬件ROI与登记不同')
            hw.art.freeze('batch_origin_comparison.json',dict(batch_origin=self.origin,actual_h1_start=state.actual_tcp_pose,
                difference_m=[a-b for a,b in zip(state.actual_tcp_pose[:3],self.origin[:3])]))
            # Actual camera ownership has transferred. Fresh precheck, zero sends.
            clicked=time.perf_counter_ns();packet=next(hw.pump)
            if packet.host_ns<=clicked:raise RobotError('H1设备交接后没有新帧')
            obs=ordered_corner_observation(packet.frame,cal.data.get('image_settings',{}))
            check=evaluate(self.plan,obs,cal.data,actual_wh=packet.frame.shape[1::-1],camera_serial=hw.camera_serial,
                placement_id=self.registration['placement_id'],origin=self.origin,guard_center=self.guard_center,frame_pose=state.actual_tcp_pose)
            hw.art.freeze('handoff_frame_preflight.json',check)
            for warning in check.get('warnings',[]):hw.signals.warn('preflight_legacy_undistortion',actual={'warning':warning},units='px')
            if check['status']!='green':raise RobotError('H1设备交接后视野依据无效')
        result=self.task_entry(request,signals=signals,confirm=confirm if bound_confirm else (lambda _:False),test_hooks={'hardware_ready':ready})
        if not row.static:auth.returned(0)
        self.h1_roots.append((row.trial_id,result['directory']))
        if result['outcome']!='completed':
            error=IncompleteEvidence('H1试次未完成：'+str(result));error.trial_result=result;raise error
        self.active=None
        return result
    def safety_failure(self,exc):
        # Classify existing alarms/pending states; never clear an old stop or lock.
        if self.cancelled.is_set() or isinstance(exc,(MotionAborted,WorkspaceAlarm,ConnectionError,ControlPendingStop)):return True
        batch=self.batch_lease
        if batch:
            if not batch.lease.owned or batch.lease.data.get('status')=='unresolved':return True
            if any(child.cleanup_report.get('pending') for child in batch.children):return True
        active=self.active;causes=[]
        if active:causes=[active.causes.first,*active.causes.others]
        if batch:
            for child in batch.children:causes.extend([child.signals.causes.first,*child.signals.causes.others])
        result=getattr(exc,'trial_result',None)
        if result:
            if result.get('outcome')=='aborted':return True
            try:summary=load_json(Path(result['directory'])/'stop_summary.json')
            except (OSError,ValueError):summary={}
            if summary.get('correction_sent') is True:return True
            causes.extend([summary.get('first_trigger'),*summary.get('additional_reasons',[])])
        for cause in causes:
            module=(cause or {}).get('module','')
            if module.startswith('C_') or module in ('operator','controlled_stop','RTDE_or_workspace'):return True
        if self.session and self.session.robot.abort_reason():return True
        return isinstance(exc,RobotError)
    def run(self, *, allow_preflight_retry=True):
        with self.lock:
            if (not self.approved or self.summary['state'] not in ('ready','preflight_wait')
                    or any(r['status']!='not_started' for r in self.summary['trials'])):
                raise RobotError('缺整批确认、队列已开始或旧队列不得重发')
            self.summary['state']='prechecking'
            self._in_batch_loop=True
        begun=time.perf_counter_ns();current=None;failure_trace=None
        self.failure_reported=False
        try:
            if self.cancelled.is_set():raise InterruptedError('已停止')
            if self.grouped:self._enter_group(0)
            # Always refresh right before a batch; an old green cannot start a new plan.
            result=self.precheck(after_ns=getattr(self,'precheck_requested_ns',None) or time.perf_counter_ns())
            if result['status'] != 'green':
                self.summary.update(state='preflight_wait' if allow_preflight_retry else 'preflight_rejected',
                                    reason='批前视野预检未通过：' + preflight_failure(result))
                if allow_preflight_retry:
                    self.save()
                return
            self.summary.pop('reason', None)
            self.summary['state']='running';self.save()
            for row,record in zip(self.plan.trials,self.summary['trials']):
                if self.grouped:
                    group_index=next(g.index for g in self.groups if row.trial_id in g.trial_ids)
                    if group_index!=self.active_group_index:self._enter_group(group_index)
                if self.cancelled.is_set():raise InterruptedError('已停止')
                current=record;record.update(status='running',started_ns=time.perf_counter_ns());self.save()
                self.notify('phase',f'{row.trial_id} {row.name} 重复 {row.repeat}')
                try:
                    if row.family=='H1':
                        result=self.h1_trial(row)
                        record.update(directory=result['directory'],warnings=result.get('warnings',[]),sent_main=not row.static)
                        if self.plan.plane=='YZ':
                            metrics=load_json(Path(result['directory'])/'metrics.json')
                            record['H1_Y_motion_Z_error']=dict(motion_axis='Y',error_axis='fixed base +Z',
                                actual_reversal=metrics.get('actual_reversal'),Z_peak_window=metrics.get('reversal_window_z'),
                                full_window_Z_RMS_um=metrics.get('full_window_error_rms_um'),
                                full_window_Z_peak_abs_um=metrics.get('full_window_error_peak_abs_um'),
                                correction_sent=False,source='metrics.json; archived CSV independently recomputed')
                    else:
                        if self.session is None:
                            self.open_session()
                            result = self.precheck()
                            if result['status'] != 'green':
                                raise RobotError('设备交接后全批视野预检未通过：' + preflight_failure(result))
                        self.session.robot.check_start(self.origin)
                        # Revalidate current image at every trial after motion/settling.
                        result = self.precheck()
                        if result['status'] != 'green':
                            raise RobotError('当前视野不再适用于冻结队列：' + preflight_failure(result))
                        directory=self.root/'trials'/row.trial_id;directory.parent.mkdir(exist_ok=True)
                        record['directory']=str(directory);self.save()
                        prior_warnings={(r['code'],r['phase']):r['count'] for r in self.active.warning_rows()}
                        result=self.session.run_h2(self.plan,row,self.origin,directory,self.context.calibration)
                        warnings=[]
                        for warning in self.active.warning_rows():
                            added=warning['count']-prior_warnings.get((warning['code'],warning['phase']),0)
                            if added>0:warnings.append(dict(warning,count=added))
                        record.update(sent_main=not row.static,sent_reset=row.reset,warnings=warnings)
                    record.update(status='completed',ended_ns=time.perf_counter_ns())
                except Exception as exc:
                    if self.safety_failure(exc):raise
                    trial_result=getattr(exc,'trial_result',{})
                    if trial_result:record.update(directory=trial_result.get('directory'),warnings=trial_result.get('warnings',[]))
                    # Finish the original stop/connection cleanup before another owner opens.
                    if self.session:self.close_session()
                    if self.safety_failure(exc):raise
                    self.active=None
                    record.update(status='failed',ended_ns=time.perf_counter_ns(),exception=repr(exc),
                        non_safety_failure=True,continued_after_cleanup=True)
                    record.setdefault('warnings',[]).append(dict(code='non_safety_trial_failure',reason=str(exc)))
                    self.summary.setdefault('non_safety_failures',[]).append(dict(trial_id=row.trial_id,reason=repr(exc)))
                    self.notify('phase',row.trial_id+' 软件/数据瑕疵已记录；停止清理完成，继续下一趟')
                record['elapsed_s']=(record['ended_ns']-record['started_ns'])/1e9;self.save()
                self.notify('phase',row.trial_id+' 趟间静置 2.5 s')
                if self.cancelled.wait(2.5):raise InterruptedError('趟间停止')
                if self.grouped and row.trial_id==self.groups[self.active_group_index].trial_ids[-1]:
                    self.close_session();self.summary['completed_groups'].append(self.active_group_index)
                    if self.active_group_index+1<len(self.groups):
                        from .grouped_runs import group_display
                        upcoming=self.active_group_index+1;token=self.group_gate.arm_next(upcoming)
                        self.summary.update(state='group_wait',waiting_group=upcoming);self.save()
                        self.notify('group_wait',dict(group_display(self.plan,self.groups[upcoming]),token=token))
            self.close_session();self.summary['state']='completed'
            self.summary['completed_with_non_safety_failures']=bool(self.summary.get('non_safety_failures'))
        except BaseException as exc:
            failure_trace=exception_trace(exc)
            self.summary.update(state='aborted' if self.cancelled.is_set() else 'failed',reason=repr(exc))
            if current and current['status']=='running':current.update(status=self.summary['state'],exception=repr(exc))
            if self.active and not self.active.stop.is_set():self.active.fail('H2_batch','execution_failure',error=repr(exc))
            self.cancel()
        finally:
            if self.summary['state'] == 'preflight_rejected':
                try:
                    self.close_session()
                except Exception as exc:
                    failure_trace=failure_trace or exception_trace(exc)
                    self.summary.update(state='failed', cleanup_error=str(exc))
                finally:
                    self._in_batch_loop = False
                    self.finish_batch()
                    self.save()
            elif self.summary['state'] != 'preflight_wait':
                try:self.close_session()
                except Exception as exc:
                    failure_trace=failure_trace or exception_trace(exc)
                    self.summary.update(state='failed',cleanup_error=repr(exc))
                self.summary['timing']['occupied_run_s']=(time.perf_counter_ns()-begun)/1e9
                self.summary['timing']['wall_since_creation_s']=(time.perf_counter_ns()-self.summary['timing']['created_ns'])/1e9
                for record in self.summary['trials']:
                    folder=record.get('directory')
                    if folder and Path(folder).is_relative_to(self.root/'trials'):
                        try:
                            for source in self.session_roots:split_csv(source/'robot_states.csv',folder,record['trial_id'])
                            if self.plan.plane=='YZ' and (Path(folder)/'metadata.json').is_file():
                                from .yz_analysis import derive_normals
                                derive_normals(folder)
                                trial_root=Path(folder)
                                if any(trial_root.rglob('frames.raw*')):
                                    health_path=trial_root/'capture_health.json'
                                    required=('vision_frames.csv','camera_frames.csv','recognition_index.csv','robot_states.csv')
                                    complete=health_path.is_file() and all((trial_root/name).is_file() for name in required)
                                    if complete:
                                        health=load_json(health_path)
                                        complete=not health.get('index_writer_error') and (
                                            not health['acquired_frames'] or any(trial_root.glob('*.png')))
                                    cleanup_temporary_raw(trial_root,evidence_saved=complete)
                        except Exception as exc:
                            record.update(status='failed',postprocess_error=repr(exc))
                            record.setdefault('warnings',[]).append(dict(code='postprocess_failed',reason=str(exc)))
                        record['sent_main']=(Path(folder)/'main_dispatch.json').exists()
                        record['sent_reset']=(Path(folder)/'reset_dispatch.json').exists()
                        record['main_dispatch_unknown']=(Path(folder)/'main_intent.json').exists() and not record['sent_main']
                        record['reset_dispatch_unknown']=(Path(folder)/'reset_intent.json').exists() and not record['sent_reset']
                self.save()
                try:
                    archive_begin=time.perf_counter_ns();archive=review_zip(self.root,self.summary,self.h1_roots)
                    self.summary['review_zip']=str(archive) if archive is not None else None
                    timing=self.summary['timing'];timing['primary_packaging_and_CRC_s']=(time.perf_counter_ns()-archive_begin)/1e9
                    timing['finished_at']=datetime.now(timezone(timedelta(hours=8))).isoformat()
                    timing['occupied_including_packaging_s']=(time.perf_counter_ns()-begun)/1e9
                    timing['wall_since_creation_s']=(time.perf_counter_ns()-timing['created_ns'])/1e9
                    associated=self.registration.get('associated_batch_A')
                    if associated and Path(associated).is_file():
                        prior=load_json(associated);end=prior.get('timing',{}).get('finished_at')
                        if end:timing['A_end_to_B_creation_wall_s']=(datetime.fromisoformat(timing['created_at'])-datetime.fromisoformat(end)).total_seconds()
                        self.summary['A_B_parameter_comparison']=dict(associated_A=str(associated),
                            A_scale=prior.get('plan',{}).get('scale'),B_scale=self.plan.scale,
                            scale_differs=prior.get('plan',{}).get('scale')!=self.plan.scale,
                            A_probe_acceleration=prior.get('plan',{}).get('probe_acceleration'),
                            B_probe_acceleration=self.plan.probe_acceleration,
                            note='B运动档固定30/1.00；对照A相同工况、同有效尺寸，实际命令另列')
                    receipt=self.root/'timing_receipt.json';save_json(receipt,dict(timing=timing,counts=self.summary['counts'],state=self.summary['state'],note='primary packaging timing includes initial CRC; final ZIP append/CRC and summary I/O are included in the external batch_summary final wall time'))
                    if archive is not None:
                        index=load_json(self.root/'review_index.json');index.append(dict(file=receipt.name,bytes=receipt.stat().st_size,sha256=sha_file(receipt)))
                        save_json(self.root/'review_index_final.json',index)
                        with zipfile.ZipFile(archive,'a',compression=zipfile.ZIP_DEFLATED) as z:
                            z.write(receipt,receipt.name);z.write(self.root/'review_index_final.json','review_index_final.json')
                        with zipfile.ZipFile(archive) as z:
                            if z.testzip() is not None:raise RobotError('最终汇总CRC失败')
                    timing['occupied_including_packaging_s']=(time.perf_counter_ns()-begun)/1e9
                    timing['wall_since_creation_s']=(time.perf_counter_ns()-timing['created_ns'])/1e9
                    self.save()
                except Exception as exc:
                    failure_trace=failure_trace or exception_trace(exc)
                    self.summary.update(state='archive_failed',archive_error=repr(exc),review_zip=None);self.save()
            if self._in_batch_loop:
                self._in_batch_loop=False
                if self.summary['state']!='preflight_wait':self.finish_batch()
            self.report_failure(failure_trace)
