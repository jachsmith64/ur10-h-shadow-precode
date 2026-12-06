"""Finite YZ calibration authorization through the existing sole C sender."""
from dataclasses import dataclass
from datetime import datetime,timezone
from .fault_diagnostics import exception_trace, report_fault
from pathlib import Path
from types import SimpleNamespace
import copy,math,threading,time,uuid
import cv2,numpy as np
from .common import ROOT,StateCache,load_json,save_json,sha_file,storage_path
from .configuration import require_yz_binding,Calibration
from .hardware import HardwareSession,RobotError,rotation_distance_rad
from .h2_runtime import QueueMotionOwner,QueueArtifacts,camera_geometry
from .queue_plan import Limits
from .runner import Signals
from .characteristic_batch import read_batch_origin,CharacteristicRunner
from .session_gate import BatchLeaseState
from .guard_registration import register_idle_origin
from .calibration_capture import camera_source,collect_packets,ordered_corner_observation
from .plane_calibration import grid_points,analyze_points,save_calibration,MARKER,COORDINATES

SNAKE=('P1','P2','P3','P6','P5','P4','P7','P8','P9')

@dataclass(frozen=True)
class CalibrationPath:
    start:tuple
    end:tuple
    index:int
    phase:str
    authorization_id:str
    @property
    def corner(self):return self.end
    @property
    def settings(self):return SimpleNamespace(start_tolerance_mm=.5)
    @property
    def limits(self):return Limits(5.,.1,150.)
    def command(self,speed_mm_s=None,*,reverse=False):
        if reverse or speed_mm_s not in (None,5.):raise ValueError('标定仅批准5mm/s单段、r=0')
        if self.start[0]!=self.end[0] or self.start[3:]!=self.end[3:]:raise ValueError('标定锁定X和姿态')
        return [list(self.end)+[.005,.1,0.]]
    def bound_vertices(self):return [self.start,self.end]
    def samples(self):return [tuple(np.asarray(self.start)*(1-t)+np.asarray(self.end)*t) for t in np.linspace(0,1,max(3,math.ceil(math.dist(self.start[:3],self.end[:3])/.00025)))]
    def timeout_s(self,scaling=1.):return 5.+2*math.dist(self.start[:3],self.end[:3])/(.005*max(.01,float(scaling)))
    def to_dict(self):return dict(start=self.start,end=self.end,index=self.index,phase=self.phase,authorization_id=self.authorization_id,waypoints_si=self.command(),correction_sent=False)

class CalibrationAuthority:
    def __init__(self,origin,stop):
        self.id=uuid.uuid4().hex;self.stop=stop;self.index=0;self.origin=tuple(origin)
        self.points={r['point_id']:self.pose(r['commanded_xy_mm']) for r in grid_points(0,13,6.5,6.5)}
        y=self.pose((.5,0));z=self.pose((0,.5));o=self.points['P1']
        edges=[(o,y,'probe_Y'),(y,o,'probe_return'),(o,z,'probe_Z'),(z,o,'probe_return')]
        edges += [(self.points[a],self.points[b],'grid') for a,b in zip(SNAKE,SNAKE[1:])]
        reverse=SNAKE[::-1];edges += [(self.points[a],self.points[b],'return') for a,b in zip(reverse,reverse[1:])]
        self.paths=tuple(CalibrationPath(a,b,i,phase,self.id) for i,(a,b,phase) in enumerate(edges))
    def pose(self,yz):
        p=list(self.origin);p[1]+=yz[0]/1000;p[2]+=yz[1]/1000;return tuple(p)
    def consume(self,path):
        if self.stop.is_set() or self.index>=len(self.paths) or path!=self.paths[self.index]:raise RobotError('标定授权过期、越序或非白名单路径')
        self.index+=1

class CalibrationMotionOwner(QueueMotionOwner):
    def prepare_send(self,path):
        if type(path) is not CalibrationPath or path is not self.active_path:raise RobotError('标定路径未绑定')
        state=self.check_start(path.start)
        if self._validated_start is None or math.dist(state.actual_tcp_pose[:3],self._validated_start.actual_tcp_pose[:3])>.0001:
            self.validate_cartesian_path(path,max_speed_mm_s=5.)
    def execute_calibration(self,path):
        if type(path) is not CalibrationPath:raise RobotError('标定只接收有限白名单')
        self.active_path=path;self.validate_cartesian_path(path,max_speed_mm_s=5.)
        with self._control_lock:self.signals.check();self.calibration_authority.consume(path)
        self.execute_cartesian_path(path,5.,reverse=False,event_id='calibration_'+path.phase+f'_{path.index}')

class CalibrationSession(HardwareSession):
    owner_factory=CalibrationMotionOwner

def camera_precheck(site,stop,*,source_factory=camera_source,detector=ordered_corner_observation):
    with source_factory(site) as source:
        serial=source._device_serial(source.device_info)
        if serial!='DA8770877':raise RobotError('自动标定实际相机序列号不符')
        geometry=camera_geometry(source);packet=next(iter(source))
        settings=dict(resolution_wh=list(packet.frame.shape[1::-1]),roi=None,coordinate_system=COORDINATES,marker_definition=MARKER)
        from .vision_backend.tracker import oldconfig
        settings.update(camera_matrix=copy.deepcopy(oldconfig.CAMERA_MATRIX),distortion=copy.deepcopy(oldconfig.DISTORTION_COEFFICIENTS),gaussian_blur_kernel=oldconfig.GAUSSIAN_BLUR_KERNEL)
        observation=detector(packet.frame,settings)
        if stop.is_set():raise InterruptedError('已停止标定')
        if not observation.get('valid'):raise RobotError('先调整摆位，使88个角点完整可见')
        return dict(actual_camera_serial=serial,actual_wh=list(packet.frame.shape[1::-1]),geometry=geometry,observation=observation,settings=settings,
            configured_camera_settings=dict(exposure_us=site['camera'].get('exposure_us'),gain=site['camera'].get('gain'),source='configuration, not a readback'))

def field_view(observation,settings,shifts,*,on_preview=None):
    """Enforce the real frame/ROI margin and report legacy undistortion concerns."""
    corners=np.asarray(observation.get('corners_px'),float);wh=observation.get('resolution_wh')
    if not observation.get('valid') or corners.shape!=(88,2) or not np.isfinite(corners).all() or wh!=settings.get('resolution_wh'):raise RobotError('当前88角点/实帧尺寸未验证')
    padding=2.5*max(observation['horizontal_spacing_px'],observation['vertical_spacing_px'])
    lower=np.zeros(2);upper=np.asarray(wh,float)-1
    if settings.get('roi'):
        x,y,w,h=settings['roi'];lower=np.array([x,y]);upper=np.minimum(upper,[x+w-1,y+h-1])
    shifts = [np.asarray(shift) for shift in shifts]
    envelopes = [(corners.min(0) - padding + shift, corners.max(0) + padding + shift)
                 for shift in [np.zeros(2), *shifts]]
    margin = min(float(min(*(lo - lower), *(upper - hi))) for lo, hi in envelopes)
    if on_preview is not None:
        on_preview(wh, envelopes[0], (np.min([lo for lo,_ in envelopes],axis=0),
                                       np.max([hi for _,hi in envelopes],axis=0)), 'red' if margin < 0 else 'green')
    if margin < 0:
        raise RobotError('下一步无法证明图框余量，请调整棋盘/相机摆位后重试')

    warnings = []
    if settings.get('camera_matrix') is not None:
        size = settings.get('camera_matrix_resolution_wh')
        try:
            k = np.asarray(settings['camera_matrix'], float)
            d = np.asarray(settings.get('distortion'), float)
            if (size is not None and tuple(size) != tuple(wh)) or (
                    k.shape == (3, 3) and not (0 <= k[0, 2] < wh[0] and 0 <= k[1, 2] < wh[1])):
                warnings.append('旧相机畸变矩阵的尺寸或主点与实际帧不匹配，去畸变掩码仅供诊断')
            elif k.shape != (3, 3) or not np.isfinite(k).all() or not np.isfinite(d).all():
                warnings.append('旧相机畸变矩阵或系数无效，去畸变掩码不可用')
            else:
                mx, my = cv2.initUndistortRectifyMap(k, d, None, k, tuple(wh), cv2.CV_32FC1)
                validity = (mx >= 0) & (my >= 0) & (mx < wh[0]) & (my < wh[1])
                for lo, hi in envelopes:
                    x0, y0 = np.floor(lo).astype(int)
                    x1, y1 = np.ceil(hi).astype(int)
                    if not validity[y0:y1+1, x0:x1+1].all():
                        warnings.append('标定包络进入旧去畸变掩码的无效区，实际图框/ROI余量已核验')
                        break
        except (cv2.error, TypeError, ValueError) as exc:
            warnings.append(f'旧去畸变掩码无法计算：{exc}')
    return dict(minimum_margin_px=margin, padding_px=padding, actual_wh=wh,
                shifts_px=[shift.tolist() for shift in shifts], warnings=warnings)

class AutomaticCalibration:
    kind='automatic_calibration'
    def __init__(self,cfg,site,registration,*,storage_root=ROOT,notify=lambda *_:None,session_factory=CalibrationSession,
                 origin_reader=read_batch_origin,camera_check=camera_precheck,detector=ordered_corner_observation,clicked_ns=None,preview=None):
        require_yz_binding(cfg,site,label='自动标定入口')
        self.cfg=copy.deepcopy(cfg);self.site=copy.deepcopy(site);self.registration=copy.deepcopy(registration);self.storage_root=storage_path(storage_root)
        self.notify=notify;self.session_factory=session_factory;self.origin_reader=origin_reader;self.camera_check=camera_check;self.detector=detector
        self.cancelled=threading.Event();self.signals=Signals();self.signals.cfg=self.cfg;self.active=self.signals;self.session=None;self.batch_lease=None
        self.signals.preview=preview
        self.clicked_ns=clicked_ns or time.perf_counter_ns();self.root=self.storage_root/'calibrations'/('auto_'+uuid.uuid4().hex)
        self.root.mkdir(parents=True);self.data=dict(metadata={},samples=[],probe_samples=[],motion_records=[],history=[],synthetic=False,
            acquisition_method='automatic nine-point finite C-owned YZ motion; actual stationary RTDE with matching image frames')
        self.result=dict(state='created',directory=str(self.root),motion_sends=0,first_click_ns=self.clicked_ns,correction_sent=False)
        try:self.previous_selection=load_json(self.storage_root/'calibrations/selected.json')
        except (OSError,ValueError):self.previous_selection=None
    def cancel(self):self.cancelled.set();self.signals.manual_stop()
    def progress(self,text,**kw):self.notify('auto_cal_progress',dict(text=text,**kw))
    def persist(self):save_json(self.root/'session.json',self.data);save_json(self.root/'result.json',self.result)
    def check(self):
        if self.cancelled.is_set():raise InterruptedError('标定已停止；取消后续段和自动返回')
        self.signals.check()
    def check_field_view(self, stage, shifts):
        preview=self.signals.preview
        view = field_view(self.last_observation, self.settings, shifts,
                          on_preview=(lambda wh,board,motion,state:preview.predict(
                              wh,board,motion,state,'九点 '+stage,corners=self.last_observation['corners_px'])) if preview else None)
        for warning in view['warnings']:
            self.data.setdefault('visibility_warnings', []).append(dict(stage=stage, warning=warning))
            self.signals.warn('calibration_legacy_undistortion', actual=dict(stage=stage, warning=warning), units='px')
        return view
    def stationary_sample(self,point_id,target,*,role='fit'):
        self.check();self.progress('正在采图',point=point_id);owner=self.session.robot;owner.check_start(target)
        self.session.pump.clear_buffer();after=time.perf_counter_ns()
        from .hardware import stationary

        def packets(deadline, aligned, discarded):
            while time.monotonic() < deadline:
                self.check()
                packet = next(self.session.pump, None)
                if packet is None or time.monotonic() >= deadline:
                    return
                if packet.host_ns <= after:
                    discarded['before_window'] += 1
                    continue
                state=owner.read_state();idle=owner.controller_idle()
                if time.monotonic() >= deadline:
                    return
                if abs(state.host_ns - packet.host_ns) > 100_000_000:
                    discarded['timestamp_gap'] += 1
                    continue
                if idle is not True or not stationary(state, owner.cfg):
                    discarded['not_stationary'] += 1
                    continue
                if math.dist(state.actual_tcp_pose[:3],target[:3])>.0005 or rotation_distance_rad(state.actual_tcp_pose[3:],target[3:])>.01:raise RobotError('本点未到位或停稳时坐标变化')
                aligned[packet.frame_id]=state;yield packet
        chosen=None;image=None;attempts=[]
        for _ in range(3):
            aligned = {}
            discarded = dict(before_window=0, timestamp_gap=0, not_stationary=0)
            deadline = time.monotonic() + .5
            sample,image=collect_packets(packets(deadline, aligned, discarded),self.settings,self.cancelled,limit=5,duration_s=.5,detector=self.detector)
            attempts.append(dict(valid_frames=sample['valid_frames'], discarded=discarded, acquisition_error=sample['acquisition_error']))
            if sample['valid_frames']>=3:
                chosen=sample
                break
        self.check()
        if chosen is None:
            save_json(self.root/(point_id+'_failed_capture.json'),dict(point_id=point_id,attempts=3,attempt_details=attempts,last_capture=sample,synthetic=bool(owner.synthetic)))
            reason = next((row['acquisition_error'] for row in reversed(attempts) if row['acquisition_error']), None)
            raise RobotError('本点连续3轮不足3张有效停稳图像，保留部分进度；不继续移动或自动返回' + (f'：{reason}' if reason else ''))
        valid=[r for r in chosen['frame_observations'] if r['valid']]
        states=[aligned[r['frame_id']] for r in valid]
        if len({s.robot_timestamp_s for s in states})<2:raise RobotError('本点柜坐标未更新，不能冒充多帧实测')
        pose=np.median([s.actual_tcp_pose for s in states],axis=0).tolist();obs=copy.deepcopy(valid[-1])
        row=dict(chosen,point_id=point_id,role=role,capture_attempts=attempts,actual_tcp_pose_m_rotvec_rad=pose,planned_tcp_pose_m_rotvec_rad=list(target),
            actual_readable_recorded_by='RTDE Receive actual base TCP; m/rad',known_source='RTDE读数',
            reference_basis='stationary frame-matched actual TCP relative to actual P1',source='actual_RTDE_and_image',
            rtde_image_pairs=[dict(frame_id=r['frame_id'],frame_host_ns=r['host_ns'],tcp_host_ns=s.host_ns,robot_timestamp_s=s.robot_timestamp_s,actual_tcp_pose_m_rotvec_rad=list(s.actual_tcp_pose)) for r,s in zip(valid,states)],
            commanded_xy_mm=[1000*(target[i]-self.origin[i]) for i in (1,2)],coordinate_compatible=True)
        self.last_observation=obs;self.last_pose=tuple(pose);cv2.imencode('.png',image)[1].tofile(str(self.root/(point_id+'.png')))
        row['synthetic']=bool(owner.synthetic);return row
    def move(self,path):
        self.check()
        text=('正在沿验证路径返回起点' if path.phase=='return' else f'正在去第{path.index-2}个点' if path.phase=='grid' else '正在做局部 +Y/+Z 辨向探测')
        self.progress(text,segment=path.index+1)
        self.session.recorder.mark(event_id='calibration_'+path.phase,stage='calibration_motion',label=str(path.index))
        self.session.robot.execute_calibration(path);self.result['motion_sends']+=1
        start_ns=self.session.robot.send_ns;deadline=time.monotonic()+path.timeout_s();self.session._motion_deadline_ns=time.perf_counter_ns()+int(path.timeout_s()*1e9)
        observed=False;send_evidence=self.session.robot.last_start_check;before_stamp=send_evidence['robot_timestamp_s']
        length = math.dist(path.start[:3], path.end[:3])
        small_probe = path.phase in ('probe_Y', 'probe_Z', 'probe_return') and math.isclose(length, .0005, abs_tol=1e-9)
        actual_start = send_evidence['instant_displacement']['final_pose'] if small_probe else None
        while True:
            self.check();s=self.session.robot.read_state();progress=self.session.robot.async_progress()
            if s.host_ns>start_ns and s.robot_timestamp_s>before_stamp:
                if small_probe:
                    if progress < 0 and math.dist(s.actual_tcp_pose[:3], actual_start[:3]) + 1e-12 >= .00015:
                        break
                else:
                    observed |= progress >= 0 or math.dist(s.actual_tcp_pose[:3], path.start[:3]) > length * .5
                    if observed and progress < 0 and math.dist(s.actual_tcp_pose[:3], path.end[:3]) + 1e-12 <= .0005:
                        break
            if time.monotonic()>deadline:raise RobotError('标定段实际坐标/进度未证实到位；取消后续和返回')
            self.cancelled.wait(.005)
        self.session._motion_deadline_ns=None;state=self.session.robot.check_start(path.end)
        self.data['motion_records'].append(dict(path.to_dict(),send_ns=start_ns,arrived_host_ns=state.host_ns,actual_end_pose=list(state.actual_tcp_pose),robot_timestamp_s=state.robot_timestamp_s,observed_stationary=True))
        self.persist();self.progress('已经停稳',segment=path.index+1)
    def run(self):
        if self.batch_lease is not None:raise RobotError('标定会话不可重复启动，请新建任务')
        candidate=None;failure_trace=None
        self.failure_reported=False
        try:
            self.batch_lease=BatchLeaseState(self.site['robot']['ip'],self.root);self.signals.batch_lease=self.batch_lease
            origin_state=self.origin_reader(self.site['robot']['ip'],self.cfg['motion_evidence'],self.cancelled);self.origin=tuple(origin_state.actual_tcp_pose)
            registered=register_idle_origin(self.site['robot']['ip'],self.cfg['motion_evidence'],origin_state,self.cancelled,batch_lease=self.batch_lease)
            self.result.update(origin_pose=list(self.origin),origin_host_ns=origin_state.host_ns,origin_robot_timestamp_s=origin_state.robot_timestamp_s,guard_registration=registered)
            self.persist()
            self.progress('正在核对相机和当前棋盘');pre=self.camera_check(self.site,self.cancelled)
            for key,index in [('OffsetX',0),('OffsetY',1)]:
                value=pre['geometry']['values'].get(key)
                if value is not None and value!=self.registration.get('camera_roi_offset_px',[None,None])[index]:raise RobotError('实际相机ROI偏移与现场档案不同，先调整并核对')
            save_json(self.root/'camera_before_Control.json',pre);self.settings=pre['settings']
            if self.signals.preview is not None:self.signals.preview.settings=self.settings
            art=QueueArtifacts(self.root/'hardware');self.signals.art=art
            self.session=self.session_factory(self.site,art,self.signals,StateCache(),lambda *_:None);self.session.open();self.session.check_stop()
            owner=self.session.robot
            if (tuple(owner.workspace_guard.pose)!=self.origin
                    or owner.workspace_guard.reference.get('registration_id')!=registered['identity']['registration_id']
                    or sha_file(owner.workspace_guard.reference_path)!=registered['identity']['sha256']):
                raise RobotError('标定启动前固定护栏登记已变化')
            if self.session.camera_serial!='DA8770877':raise RobotError('会话实际相机与自动标定绑定不符')
            checker=SimpleNamespace(registration=self.registration,summary={});CharacteristicRunner.check_tool(checker,owner.cartesian_settings_snapshot())
            for key,need in [('allowed_command_mm_s',5.),('allowed_acceleration_m_s2',.1)]:
                value=self.registration.get(key)
                if not isinstance(value,(int,float)) or not math.isfinite(value) or value<need:raise RobotError('标定速度/加速度缺现场批准范围')
            if self.registration.get('field_verified') is not True or self.registration.get('clearance_verified') is not True:raise RobotError('标定的实物及净空未核实')
            if self.registration.get('camera_roi_offset_px')!=[0,0]:raise RobotError('当前自动标定需已核对的全幅ROI偏移[0,0]')
            owner.fixed_origin=self.origin;owner.batch_origin_pose=self.origin;owner.calibration_authority=CalibrationAuthority(self.origin,self.signals.stop)
            auth=owner.calibration_authority
            if any(math.dist(p[:3],owner.workspace_guard.pose[:3])>=.099-1e-12 for p in auth.points.values()):raise RobotError('九点实际18.38mm包络超出99mm计划留边')
            self.data['synthetic']=bool(owner.synthetic);self.data['metadata']=dict(camera_serial=self.session.camera_serial,placement_id=self.registration['placement_id'],
                date=datetime.now(timezone.utc).date().isoformat(),tool_pose=json_pose(self.origin),lens=None,image_settings=self.settings,plane='YZ',base_axes=['Y','Z'])
            p1=self.stationary_sample('P1',auth.points['P1']);self.p1=np.asarray(p1['actual_tcp_pose_m_rotvec_rad']);self.data['samples'].append(p1)
            p1['known_xy_mm']=[0.,0.];p1['actual_readable_xy_mm']=[0.,0.]
            pixel_rate=2.*max(self.last_observation['horizontal_spacing_px'],self.last_observation['vertical_spacing_px'])/3.
            bound=.5*pixel_rate;save_json(self.root/'bootstrap_visibility.json',dict(estimated_conservative_pixel_per_mm=pixel_rate,measured_square_mm=3.,bound_factor=2.,
                assumption='registered vertical board and camera optical axis along fixed base X; no assumed image sign',local_probe_mm=.5,
                view=self.check_field_view('bootstrap',[np.array([a,b]) for a in (-bound,bound) for b in (-bound,bound)])))
            probes=[]
            for path,label in zip(auth.paths[:4],('probe_Y','probe_return_Y','probe_Z','probe_return_Z')):
                self.move(path);row=self.stationary_sample(label,path.end,role='bootstrap');self.data['probe_samples'].append(row)
                if path.phase in ('probe_Y','probe_Z'):probes.append(row)
            dp=np.array([np.asarray(r['marker_px'])-p1['marker_px'] for r in probes]).T
            db=np.array([(np.asarray(r['actual_tcp_pose_m_rotvec_rad'])-self.p1)[[1,2]]*1000 for r in probes]).T
            if not np.isfinite(db).all() or abs(np.linalg.det(db))<1e-6:raise RobotError('实际探测位移不能建立二维映射')
            mapping=dp@np.linalg.inv(db)
            if not np.isfinite(mapping).all() or abs(np.linalg.det(mapping))<1e-6:raise RobotError('实际像素响应不能辨向，停住调整摆位')
            self.data['temporary_mapping']=dict(pixel_rows_base_YZ_mm_columns=mapping.tolist(),actual_probe_displacements_mm=db.tolist(),pixel_responses=dp.tolist(),not_a_selected_field_calibration=True)
            remaining=[np.asarray(p)[[1,2]]*1000 for p in auth.points.values()]
            shifts=[mapping@(p-np.asarray(self.last_pose)[[1,2]]*1000) for p in remaining]
            save_json(self.root/'grid_visibility.json',self.check_field_view('grid',shifts))
            for path,point_id in zip(auth.paths[4:12],SNAKE[1:]):
                self.check_field_view(point_id,[mapping@((np.asarray(path.end)-self.last_pose)[[1,2]]*1000)])
                self.move(path);row=self.stationary_sample(point_id,path.end)
                row['known_xy_mm']=((np.asarray(row['actual_tcp_pose_m_rotvec_rad'])-self.p1)[[1,2]]*1000).tolist();row['actual_readable_xy_mm']=row['known_xy_mm']
                self.data['samples'].append(row);self.persist()
                self.progress('正在采图',point=point_id,completed_points=len(self.data['samples']))
            for path in auth.paths[12:]:
                self.check_field_view('return_'+str(path.index),[mapping@((np.asarray(path.end)-self.last_pose)[[1,2]]*1000)])
                self.move(path);row=self.stationary_sample('return_'+str(path.index),path.end,role='return');self.data['history'].append(row)
            for row in self.data['samples']:
                row['known_xy_mm']=((np.asarray(row['actual_tcp_pose_m_rotvec_rad'])-self.p1)[[1,2]]*1000).tolist();row['actual_readable_xy_mm']=row['known_xy_mm']
            self.data['visual_mm_per_pixel']=float(np.median([r['visual_mm_per_pixel'] for r in self.data['samples']]))
            self.check();self.persist();report=analyze_points(self.data);self.check();save_json(self.root/'both_model_errors.json',report)
            if report['missing_grid_ids'] or not report['recommended']:raise RobotError('九点未齐备或模型不可计算；保留原标定')
            previous=None
            if self.previous_selection:
                previous=Path(self.previous_selection['path'])
                if not previous.is_absolute():previous=self.storage_root/previous
            candidate,data=save_calibration(self.data,report,report['recommended'],self.root,previous_path=previous,acquisition_method=self.data['acquisition_method'])
            Calibration(load_json(candidate)).require_field('YZ');self.check();self.result.update(state='completed',calibration_path=str(candidate),model=data['model'],calibration_sha256=sha_file(candidate))
        except BaseException as exc:
            failure_trace=exception_trace(exc)
            primary = str(exc) or type(exc).__name__
            first = self.signals.causes.first
            if first is not None:
                self.result['primary_trigger'] = first
                trigger = first.get('exception_original') or first.get('condition_code')
                if trigger and trigger not in primary and first.get('condition_code') != 'manual_stop':
                    primary = f'{trigger}：{primary}'
            self.result.update(state='aborted' if self.cancelled.is_set() else 'failed',
                               primary_error=primary,reason=primary)
            self.cancel()
        finally:
            if self.session:
                safety=getattr(getattr(self.session,'robot',None),'last_yz_send_diagnostic',None)
                if safety:self.result['safety']=safety
            cleanup_errors=[]
            if self.session:
                try:self.result['stop']=self.session.finish_stop()
                except Exception as exc:
                    failure_trace=failure_trace or exception_trace(exc)
                    cleanup_errors.append('停稳收尾：'+(str(exc) or type(exc).__name__))
                try:
                    errors=self.session.close()
                    self.result['cleanup']=self.session.cleanup_report
                    self.result['warnings']=self.signals.warning_rows()
                    cleanup_errors.extend(f"{row.get('stage','清理')}：{row.get('error',row)}" for row in errors)
                    if self.session.cleanup_report.get('pending') or not self.session.release_allowed():
                        cleanup_errors.append('标定会话停止或释放未证实')
                except Exception as exc:
                    failure_trace=failure_trace or exception_trace(exc)
                    cleanup_errors.append('关闭会话：'+(str(exc) or type(exc).__name__))
            if self.batch_lease:
                try:self.batch_lease.finish()
                except Exception as exc:
                    failure_trace=failure_trace or exception_trace(exc)
                    cleanup_errors.append('释放批次权属：'+(str(exc) or type(exc).__name__))
            if cleanup_errors:
                primary=self.result.get('primary_error') or self.result.get('reason')
                cleanup='；'.join(dict.fromkeys(cleanup_errors))
                self.result.update(state='failed',primary_error=primary,cleanup_error=cleanup,
                                   reason=f'{primary}。设备收尾：{cleanup}' if primary else cleanup)
            self.persist()
        if self.result['state']=='completed':
            try:
                self.check()
                from .calibration_selection import select_field_calibration_file
                select_field_calibration_file(candidate,root=self.storage_root,plane='YZ');self.result['automatically_selected']=True
            except Exception as exc:
                failure_trace=exception_trace(exc)
                self.result.update(state='aborted' if self.cancelled.is_set() else 'failed',reason='新版本未能校验并选用：'+repr(exc),automatically_selected=False)
            self.persist()
        if self.result['state']!='completed':
            self.failure_reported=report_fault('auto_calibration','自动九点标定未完成',self.result.get('reason'),
                trace=failure_trace,source=self.root,details={'result':self.result})
        return self.result

def json_pose(pose):return str(list(pose))+'; base TCP m/rad; fresh RTDE, not operator transcription'
