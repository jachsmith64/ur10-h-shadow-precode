"""H2 nominal-only execution and lightweight raw-observation recording."""
from __future__ import annotations
from collections import deque
from dataclasses import asdict
from pathlib import Path
from types import SimpleNamespace
from queue import Queue,Full
import csv,math,shutil,threading,time,uuid
import cv2,numpy as np
from sj_pretest.recorder import EventLog
from sj_pretest.robot_joint import RobotError
from .artifacts import IncompleteEvidence
from .common import CsvLog,save_json,StateCache,sha_file,finite
from .hardware import HardwareSession,NominalMotionOwner,stationary,pose_errors,pose_matches
from .motion_checks import RestEvidence
from .trajectory import rotation_distance_rad
from .queue_plan import QueuePath,DispatchAuthority
from .frame_preflight import evaluate,field_g,GreenToken
from .calibration_capture import ordered_corner_observation
from .configuration import Calibration
from .streams import LatestFrameSlot,LatestResult,VisionWorker
from .schema import VISION_FIELDS


def camera_geometry(source):
    """Read GenICam geometry without changing camera nodes; unknown stays unknown."""
    sdk=getattr(source,'sdk',None);camera=getattr(source,'camera',None);out={}
    integers=('Width','Height','OffsetX','OffsetY','WidthMax','HeightMax');floats=('ExposureTime','Gain')
    for type_name,method_name in [('MVCC_INTVALUE_EX','MV_CC_GetIntValueEx'),('MVCC_INTVALUE','MV_CC_GetIntValue')]:
        value_type=getattr(sdk,type_name,None);getter=getattr(camera,method_name,None)
        if value_type and callable(getter):
            for name in integers:
                if name in out:continue
                value=value_type()
                try:
                    if int(getter(name,value))==0:out[name]=int(value.nCurValue)
                except Exception:pass
    value_type=getattr(sdk,'MVCC_FLOATVALUE',None);getter=getattr(camera,'MV_CC_GetFloatValue',None)
    if value_type and callable(getter):
        for name in floats:
            value=value_type()
            try:
                if int(getter(name,value))==0 and math.isfinite(value.fCurValue):out[name]=float(value.fCurValue)
            except Exception:pass
    return dict(values=out,unavailable=[k for k in (*integers,*floats) if k not in out],units=dict(Width='px',Height='px',OffsetX='px',OffsetY='px',ExposureTime='us',Gain='SDK camera units'),source='GenICam readback' if out else 'unavailable; operator registration required')


class QueueArtifacts:
    def __init__(self,root):
        self.root=Path(root);self.root.mkdir(parents=True,exist_ok=True)
        self.events=EventLog(self.root/'events.jsonl');self.last_tick=None
    def freeze(self,name,value): save_json(self.root/name,value)
    def event(self,name,**kw): return self.events.write(name,**kw)
    def freeze_trigger(self,cause): self.freeze('first_trigger.json',cause)


class BoundedRest:
    """Keep original RestEvidence; optional long-window bounded readout evidence.

    Not a visual micrometre gate: RTDE pose samples, fresh idle and all old speed
    ceilings are mandatory. Small one-way readout changes remain within the noise floor.
    """
    def __init__(self,cfg): self.cfg=cfg;self.short=RestEvidence();self.rows=[];self.kind=None
    def add(self,state,idle,healthy,now_ns):
        if (idle is not True or not healthy or state.safety_mode!=1 or not stationary(state,self.cfg)
                or not finite(state.robot_timestamp_s) or not 0<=now_ns-state.host_ns<=self.cfg['stop_feedback_max_host_age_ms']*1e6):
            self.rows=[];self.short=RestEvidence();return False
        row=dict(host_ns=state.host_ns,robot_timestamp_s=state.robot_timestamp_s,pose=tuple(state.actual_tcp_pose),q=tuple(state.actual_q_deg))
        if self.rows and (row['host_ns']<=self.rows[-1]['host_ns'] or row['robot_timestamp_s']<=self.rows[-1]['robot_timestamp_s']):
            self.rows=[];self.short=RestEvidence();return False
        self.rows.append(row);self.rows=[r for r in self.rows if row['host_ns']-r['host_ns']<=1_200_000_000]
        if self.short.add(state,idle,healthy): self.kind='original_RestEvidence';return True
        if len(self.rows)<30 or (row['host_ns']-self.rows[0]['host_ns'])<1_000_000_000: return False
        p=np.array([r['pose'] for r in self.rows]);q=np.array([r['q'] for r in self.rows])
        if np.ptp(p[:,:3],axis=0).max()>.0003+1e-12 or np.linalg.norm(p[-1,:3]-p[0,:3])>.0001+1e-12: return False
        if np.max(np.ptp(q,axis=0))*math.pi/180>.005+1e-12 or max(rotation_distance_rad(r[3:],p[0,3:]) for r in p)>.005+1e-12: return False
        self.kind='bounded_RTDE_readout_window';return True


class QueueMotionOwner(NominalMotionOwner):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs);self.active_path=None;self.authority=None;self.session_id=uuid.uuid4().hex
        self.fixed_origin=None;self._path_observed_peaks=dict(tcp_mm_s=0.,joint_deg_s=[0.]*6)
    def cartesian_speed_limits(self):
        if self.active_path is None:return super().cartesian_speed_limits()
        return self.active_path.limits.observed_mm_s,self.active_path.limits.joint_deg_s
    def cartesian_observation_safe(self,state):
        axis=0 if self._h_safety_profile else 2
        return (super().cartesian_observation_safe(state) and
            (self.fixed_origin is None or (abs(state.actual_tcp_pose[axis]-self.fixed_origin[axis])<=self.cfg['pose_position_tolerance_m']
              and rotation_distance_rad(state.actual_tcp_pose[3:],self.fixed_origin[3:])<=self.cfg['pose_rotation_tolerance_rad'])))
    def check_start(self,expected):
        proof=BoundedRest(self.cfg);begun=time.perf_counter();deadline=begun+3.;warned=False
        while time.perf_counter()<deadline:
            self.signals.check()
            if not self.motion_permitted:raise RobotError('H2 motion gate closed')
            state=self.read_state();self.workspace_guard.check(state)
            # The old 5 mm pose tolerance is never a short-path completion gate.
            near=math.dist(state.actual_tcp_pose[:3],expected[:3])<=(self.cfg['pose_position_tolerance_m']+1e-12 if self._h_safety_profile else .0005)
            orient=rotation_distance_rad(state.actual_tcp_pose[3:],expected[3:])<=self.cfg['pose_rotation_tolerance_rad']
            if near and orient and proof.add(state,self.controller_idle(),self.workspace_guard_healthy(),time.perf_counter_ns()):
                self._rest_proof=state;self.last_start_check=dict(host_ns=state.host_ns,robot_timestamp_s=state.robot_timestamp_s,
                    kind=proof.kind,samples=proof.rows,thresholds=dict(self.cfg),bounded_window=dict(span_s=1.,max_range_um=300.,max_net_um=100.,joint_rotation_rad=.005))
                if warned:self.signals.warn('H2_rest_recheck_recovered',actual=self.last_start_check,units='raw SI')
                if self._h_safety_profile:self._H_motion_possible=False
                return state
            warned=time.perf_counter()-begun>.15
            self.signals.stop.wait(.02)
        raise RobotError('H2 停稳复核失败：不补发复位或下一条')
    def prepare_send(self,path):
        if type(path) is not QueuePath or path is not self.active_path: raise RobotError('H2 path/profile mismatch')
        state=self.check_start(path.start)
        if (self._validated_start is None or math.dist(state.actual_tcp_pose[:3],self._validated_start.actual_tcp_pose[:3])>.001
                or rotation_distance_rad(state.actual_tcp_pose[3:],self._validated_start.actual_tcp_pose[3:])>.005):
            self.validate_cartesian_path(path,max_speed_mm_s=path.limits.command_mm_s)
    def prepare_queue_path(self,path):
        if type(path) is not QueuePath:raise RobotError('H2 only accepts frozen queue paths')
        if self._h_safety_profile and path.plan.plane!='YZ':raise RobotError('YZ所有者拒绝其他平面路径')
        self.active_path=path
        self.validate_cartesian_path(path,max_speed_mm_s=path.limits.command_mm_s)
    def execute_queue_path(self,path):
        if path is not self.active_path or self.authority is None:raise RobotError('H2 missing paired profile/authorization')
        # Same C send lock serializes cancel, token spending and the sole moveL.
        with self._control_lock:
            self.signals.check()
            self.authority.consume(path,self.session_id)
        self._path_observed_peaks=dict(tcp_mm_s=0.,joint_deg_s=[0.]*6)
        self._path_previous_velocity=None
        self.execute_cartesian_path(path,path.limits.command_mm_s,reverse=False,event_id=path.trial_id+('_reset' if path.is_reset else '_main'))


class SegmentEvidence:
    """Ordered geometric evidence; idle or X sign alone never proves completion."""
    def __init__(self,path,start_ns,start_stamp,*,cfg=None):
        self.path=path;self.cfg=cfg;self.warnings=[];self.last_host=start_ns;self.last_stamp=start_stamp;self.segment=0
        self.events=[];self.started=False;self.arrived_ns=None;self.idle_ns=None;self.active_observed=False
    def update(self,state,progress,now_ns):
        if (not finite(state.robot_timestamp_s) or state.robot_timestamp_s<=self.last_stamp or state.host_ns<=self.last_host
                or not 0<=now_ns-state.host_ns<=300_000_000):return False
        self.last_host,self.last_stamp=state.host_ns,state.robot_timestamp_s
        if progress>=0:self.active_observed=True
        axes=list(self.path.axes);p=np.asarray(state.actual_tcp_pose)[axes];pts=[np.asarray(self.path.pose(xy))[axes] for xy in self.path.xy]
        if self.segment>=len(pts)-1:return self.complete(state,progress)
        a,b=pts[self.segment:self.segment+2];d=b-a;length=np.linalg.norm(d);u=d/length
        t=float((p-a)@u);cross=float(np.linalg.norm((p-a)-t*u))
        v=np.asarray(state.actual_tcp_speed)[axes];forward=float(v@u)
        if t>.0005 and forward>0.0001:self.started=self.active_observed=True
        blend=(not self.path.is_reset and self.path.row.blend_middle and self.segment==0)
        tolerance=.0035 if blend else .002
        if self.started and cross<=tolerance and t>=length-tolerance and t<=length+.003:
            self.events.append(dict(event='blend_passage' if blend else 'waypoint_arrival',waypoint=self.segment+1,host_ns=state.host_ns,
                robot_timestamp_s=state.robot_timestamp_s,pose=list(state.actual_tcp_pose),speed=list(state.actual_tcp_speed),tolerance_m=tolerance))
            self.segment+=1;self.started=False
            if self.segment==len(pts)-1:self.arrived_ns=state.host_ns
        if progress<0:self.idle_ns=self.idle_ns or state.host_ns
        return self.complete(state,progress)
    def complete(self,state,progress):
        error=math.dist(state.actual_tcp_pose[:3],self.path.end[:3])
        if self.arrived_ns is not None and progress<0 and self.active_observed and error<=.002:return True
        if (self.cfg is not None and progress<0 and self.active_observed and state.safety_mode==1
                and stationary(state,self.cfg) and error<=max(.002,self.cfg['pose_position_tolerance_m'])):
            self.warnings.append(dict(reason='controller finished stationary; geometric evidence incomplete',
                completed_segments=self.segment,expected_segments=len(self.path.xy)-1,endpoint_error_mm=error*1000,
                actual_pose=list(state.actual_tcp_pose),observed_waypoints=list(self.events)))
            self.arrived_ns=self.arrived_ns or state.host_ns;self.idle_ns=self.idle_ns or state.host_ns
            return True
        return False


CAPTURE_FIELDS=('frame_id','camera_ts_raw','frame_host_ns','phase','missing_before','reference_id','writer_ns')


class LightCapture:
    """One camera reader; bounded latest-frame recognition, each acquired ID indexed."""
    def __init__(self,session):
        self.session=session;self.stop=threading.Event();self.condition=threading.Condition();self.lock=threading.RLock()
        self.latest=None;self.writer=None;self.slot=None;self.ring=deque(maxlen=24);self.thread=None;self.error=None
        self.index_queue=None;self.index_thread=None;self.index_error=None
        self.count=0;self.missing=0;self.last_id=None;self.phase='ready';self.last_host=0
    def start(self):
        self.thread=threading.Thread(target=self.loop,name='H2-single-camera-reader',daemon=False);self.thread.start()
    def loop(self):
        try:
            while not self.stop.is_set():
                packet=next(self.session.pump);self.count+=1
                if packet.host_ns<=self.last_host:raise RobotError('Camera timestamp reversed')
                if self.last_id is not None and packet.frame_id<=self.last_id:raise RobotError('Camera frame identity reversed or repeated')
                self.last_host=packet.host_ns
                gap=0 if self.last_id is None else max(0,packet.frame_id-self.last_id-1);self.missing+=gap;self.last_id=packet.frame_id
                image=np.array(packet.frame,copy=True);owned=SimpleNamespace(frame=image,frame_id=packet.frame_id,host_ns=packet.host_ns,
                    camera_timestamp_raw=getattr(packet,'camera_timestamp_raw',None))
                with self.condition:self.latest=owned;self.condition.notify_all()
                with self.lock:
                    self.ring.append(owned)
                    if self.writer:
                        row=dict(frame_id=packet.frame_id,camera_ts_raw=owned.camera_timestamp_raw,frame_host_ns=packet.host_ns,
                            phase=self.phase,missing_before=gap,reference_id=self.reference_id)
                        try:self.index_queue.put_nowait(row)
                        except Full:
                            self.session.art.event('capture_index_queue_overflow',frame_id=packet.frame_id,frame_host_ns=packet.host_ns)
                            raise RobotError('H2帧索引写盘队列已满，停止并保留实际缓存')
                        self.slot.publish(owned,self.phase)
                self.session.check_stop();self.session.recorder.check_health()
                self.session.drain_runtime_safety()
        except BaseException as exc:
            self.error=repr(exc)
            if not self.stop.is_set():self.session.signals.fail('H2_camera','light_capture_failed',error=repr(exc))
    def fresh(self,after_ns,timeout=.9):
        deadline=time.monotonic()+timeout
        with self.condition:
            while not self.latest or self.latest.host_ns<=after_ns:
                self.session.signals.check()
                remaining=deadline-time.monotonic()
                if remaining<=0:raise TimeoutError('未验证，请重试：点击后无新鲜帧')
                self.condition.wait(min(.02,remaining))
            return self.latest
    def begin(self,root,calibration,trial_id,origin=None):
        slot=LatestFrameSlot();latest=LatestResult()
        vision_log=CsvLog(root/'vision_frames.csv',tuple(k for k in VISION_FIELDS if calibration.data.get('plane')!='YZ' or k!='base_x_um'))
        worker=VisionWorker(slot,latest,calibration,vision_log,trial_id,'hardware',self.session.signals.fail,state_cache=self.session.cache,batch_origin=origin)
        worker.start()
        with self.lock:
            self.ring.clear();self.writer=CsvLog(root/'camera_frames.csv',CAPTURE_FIELDS);self.slot=slot;self.reference_id=f'{trial_id}:ref1'
            self.index_queue=Queue(maxsize=1024);self.index_error=None
            self.index_thread=threading.Thread(target=self.write_indices,args=(self.index_queue,self.writer),name='H2-bounded-index-writer',daemon=False)
            self.index_thread.start()
        return worker,vision_log
    def write_indices(self,queue,writer):
        try:
            while True:
                row=queue.get()
                if row is None:return
                row['writer_ns']=time.perf_counter_ns();writer.write(row)
        except BaseException as exc:
            self.index_error=repr(exc);self.session.signals.fail('H2_index_writer','disk_write_failed',error=repr(exc))
    def end(self,worker,vision_log,root,failed):
        with self.lock:
            writer=self.writer;queue=self.index_queue;self.writer=None;self.slot=None;ring=list(self.ring)
        index_failure=None
        try:
            if self.index_thread.is_alive():queue.put(None,timeout=2.)
            self.index_thread.join(5.)
            if self.index_thread.is_alive():raise RobotError('H2帧索引写盘线程未结束')
        except Exception as exc:index_failure=exc
        try:worker.join()
        finally:
            try:vision_log.close()
            finally:
                if not self.index_thread.is_alive():writer.close()
        if index_failure:raise index_failure
        with writer.path.open(encoding='utf-8-sig',newline='') as f:frames=list(csv.DictReader(f))
        with vision_log.path.open(encoding='utf-8-sig',newline='') as f:results=list(csv.DictReader(f))
        result_by_id={r['frame_id']:r for r in results}
        index=CsvLog(root/'recognition_index.csv',('frame_id','frame_host_ns','phase','status','result_ready_ns','reason'))
        for frame in frames:
            result=result_by_id.get(frame['frame_id'])
            index.write(dict(frame_id=frame['frame_id'],frame_host_ns=frame['frame_host_ns'],phase=frame['phase'],
                status=('valid' if result['valid']=='True' else 'invalid') if result else 'slot_overwritten_not_processed',
                result_ready_ns=result['result_ready_ns'] if result else None,reason=result.get('reason') if result else 'bounded_latest_slot'))
        index.close()
        for name,rows in [('main_vision_frames.csv',[r for r in results if r['phase']!='reset']),('reset_vision_frames.csv',[r for r in results if r['phase']=='reset'])]:
            table=CsvLog(root/name,vision_log.fields)
            for row in rows:table.write(row)
            table.close()
        for name,image in [('reference.png',worker.first_image),('last.png',worker.last_image)]:
            if image is not None:cv2.imencode('.png',image)[1].tofile(str(root/name))
        coverage=[]
        if failed:
            # The existing reference and last-recognized images use two of the three sample slots.
            samples=ring[-1:] if getattr(self.session.robot,'_h_safety_profile',None) else ring
            for p in samples:
                name=f'abnormal_{p.frame_id}.png';cv2.imencode('.png',p.frame)[1].tofile(str(root/name))
                coverage.append(dict(frame_id=p.frame_id,host_ns=p.host_ns,file=name))
        save_json(root/'capture_health.json',dict(acquired_frames=writer.rows,identified_results=worker.seq,invalid_results=worker.invalid_count,
            slot=worker.slot.stats(),ring_capacity_frames=24,abnormal_coverage=coverage,RAW_created=False,
            index_queue_capacity=1024,index_writer_error=self.index_error,
            first_valid=worker.first_valid,references=worker.reference_records,algorithm='existing RetryC; no added temporal filter',
            recognition_rate=worker.seq/writer.rows if writer.rows else None,
            missing_camera_frames=sum(int(r['missing_before']) for r in frames),
            camera_span_s=(int(frames[-1]['frame_host_ns'])-int(frames[0]['frame_host_ns']))/1e9 if len(frames)>1 else 0.,
            anomalous_trigger=self.session.signals.causes.first if failed else None))
        if worker.seq<writer.rows or worker.invalid_count:
            self.session.signals.warn('H2_recognition_coverage',actual=dict(frames=writer.rows,processed=worker.seq,invalid=worker.invalid_count),units='frames')
        return dict(frames=writer.rows,recognized=worker.seq,first_valid=worker.first_valid)
    def close(self):
        self.stop.set()
        if self.thread:self.thread.join(2.)
        if self.thread and self.thread.is_alive():raise RobotError('H2 camera owner did not return')


class H2Session(HardwareSession):
    owner_factory=QueueMotionOwner
    def open(self):
        super().open();self.camera_geometry=camera_geometry(self.source)
        self.art.freeze('camera_geometry.json',self.camera_geometry)
        self.light=LightCapture(self);self.light.start()
    def close(self):
        errors=[]
        try:
            if getattr(self,'light',None):self.light.close()
        except Exception as exc:errors.append(dict(stage='light_capture_close',error=repr(exc)))
        errors.extend(super().close())
        if errors and self.lease:self.lease.pending(str(errors))
        return errors
    def light_health(self,root):
        self.check_stop();self.recorder.check_health();now=time.perf_counter_ns()
        packet=self.light.latest
        if packet is None or not 0<=now-packet.host_ns<=300_000_000:raise RobotError('H2没有新鲜相机帧')
        free=shutil.disk_usage(self.art.root).free
        required=self.config.paths.min_free_disk_gb*1024**3+32*1024**2
        result=dict(frame_host_ns=packet.host_ns,frame_age_ms=(now-packet.host_ns)/1e6,
            camera_frames=self.light.count,missing_frames=self.light.missing,free_disk_bytes=free,required_free_bytes=required,
            policy='lightweight indices/CSV plus bounded sample ring; no RAW throughput probe',RAW_created=False)
        save_json(root/'light_health_before_send.json',result)
        if free<required:raise RobotError('H2轻量记录剩余空间不足')
        if self.light.error:raise RobotError(self.light.error)
    def preflight(self,plan,calibration,registration,origin,*,after_ns=None):
        clicked=after_ns or time.perf_counter_ns();start=time.perf_counter_ns()
        packet=self.light.fresh(clicked);captured=time.perf_counter_ns()
        if not 0<=captured-packet.host_ns<=300_000_000:raise RobotError('预检帧时间在未来或陈旧，未验证')
        obs=ordered_corner_observation(packet.frame,calibration.get('image_settings',{}));recognized=time.perf_counter_ns()
        state=self.robot.read_state()
        result=evaluate(plan,obs,calibration,actual_wh=packet.frame.shape[1::-1],camera_serial=self.camera_serial,
            placement_id=registration['placement_id'],origin=origin,guard_center=self.robot.workspace_guard.pose,frame_pose=state.actual_tcp_pose)
        result.update(frame_RTDE_alignment_ns=state.host_ns-packet.host_ns,frame_robot_timestamp_s=state.robot_timestamp_s)
        actual_geometry=self.camera_geometry['values']
        for key,index in [('OffsetX',0),('OffsetY',1)]:
            if key in actual_geometry and actual_geometry[key]!=registration['camera_roi_offset_px'][index]:
                result.update(status='unverified',reason='硬件ROI偏移与本批登记不同')
        result['camera_geometry']=self.camera_geometry
        move=result.get('suggested_base_move_mm')
        if plan.plane=='YZ' and move and move[1]<0:
            result['downward_clearance_source']=registration.get('clearance_source')
            if registration.get('clearance_verified') is not True:
                result['unverified_downward_suggestion_mm']=move;result['suggested_base_move_mm']=None
                result['downward_clearance_status']='待现场核实下移净空；可先缩放H2，或调整相机后重标/复检'
        finished=time.perf_counter_ns()
        result.update(frame_id=packet.frame_id,frame_host_ns=packet.host_ns,click_ns=clicked,
            capture_ms=(captured-start)/1e6,recognition_ms=(recognized-captured)/1e6,decision_ms=(finished-recognized)/1e6,end_to_end_ms=(finished-clicked)/1e6)
        if finished-clicked>=1_000_000_000 or self.signals.stop.is_set():result.update(status='unverified',reason='回调过期或已停止，请重试')
        preview=getattr(self.signals,'preview',None)
        if preview is not None:
            boxes=result.get('envelopes')
            envelope=(np.min([row['low'] for row in boxes],axis=0),
                      np.max([row['high'] for row in boxes],axis=0)) if boxes else None
            preview.predict(packet.frame.shape[1::-1],result.get('board_box_px'),envelope,result['status'],'批次预检',
                            corners=obs.get('corners_px') if obs.get('valid') else None)
        filename='preflight_'+uuid.uuid4().hex+'.json';result['evidence_path']=str(self.art.root/filename)
        self.art.freeze(filename,result)
        self.preflight_result=result
        return result
    def wait_recorded(self,seconds,*,after_ns=None):
        boundary=after_ns or time.perf_counter_ns();first=None;last=None;deadline=time.monotonic()+seconds+3.
        while time.monotonic()<deadline:
            self.check_stop();self.recorder.check_health();packet=self.light.fresh(boundary if first is None else last,.5)
            first=packet.host_ns if first is None else first;last=packet.host_ns
            if (last-first)/1e9>=seconds:return dict(first_frame_ns=first,last_frame_ns=last,span_s=(last-first)/1e9)
        raise IncompleteEvidence('H2 fresh recorded window incomplete')
    def run_h2(self,plan,row,origin,directory,calibration):
        root=Path(directory);root.mkdir(parents=True,exist_ok=False)
        caldata=dict(calibration);g,_,s,basis=field_g(caldata,{'visual_mm_per_pixel':self.preflight_result['visual_mm_per_pixel']},'YZ' if plan.plane=='YZ' else None)
        caldata.update(model='G',input_units='visual_um',G_visual_rows_robot_columns=g.tolist(),visual_mm_per_pixel=s)
        cal=Calibration(caldata);cal.require_field();save_json(root/'frozen_calibration.json',caldata)
        worker,log=self.light.begin(root,cal,row.trial_id,origin)
        begun=time.perf_counter_ns();timing={};evidence=None;failed=True;metadata=dict(trial=asdict(row),plane=plan.plane,plan_sha256=plan.sha256,origin=origin,
            fixed_guard_center=self.robot.workspace_guard.pose,scale=plan.scale,original_points_mm=row.points,correction_sent=False,G_basis=basis)
        self.recorder.mark(event_id=row.trial_id,stage='pre_motion',label=row.name)
        try:
            self.robot.check_start(origin)
            if row.static:
                self.light.phase='static';timing['static']=self.wait_recorded(8.)
            else:
                path=QueuePath(plan,row.trial_id,tuple(origin));metadata['main']=path.to_dict()
                self.robot.prepare_queue_path(path);save_json(root/'preflight_ik.json',self.robot._path_preflight_report)
                self.light.phase='pre_motion';timing['pre_motion']=self.wait_recorded(1.5)
                self.light_health(root)
                if worker.first_valid is None:raise RobotError('新参考未识别，不发送 H2')
                if plan.plane=='YZ' and worker.reference_state is None:raise RobotError('新视觉参考缺匹配的实测RTDE，不发送H2')
                self.signals.phase_to(row.trial_id+' 主运动');self.light.phase='main';self.recorder.mark(event_id=row.trial_id,stage='main')
                # Persist intent before the only sender; restart never replays it.
                save_json(root/'main_intent.json',dict(path=path.to_dict(),status='unknown_until_feedback',host_ns=time.perf_counter_ns()))
                self.robot.execute_queue_path(path);timing['send_ns']=self.robot.send_ns
                save_json(root/'main_dispatch.json',dict(status='accepted',command=path.command(),host_ns=self.robot.send_ns))
                evidence=SegmentEvidence(path,self.robot.send_ns,self.robot.last_start_check['robot_timestamp_s'],cfg=self.robot.cfg)
                deadline=time.monotonic()+path.timeout_s(self.robot.read_state().speed_scaling)
                self._motion_deadline_ns=time.perf_counter_ns()+int(path.timeout_s(self.robot.read_state().speed_scaling)*1e9)
                self._motion_timeout_s=path.timeout_s(self.robot.read_state().speed_scaling)
                while True:
                    self.check_stop();self.recorder.check_health();state=self.robot.read_state()
                    if evidence.update(state,self.robot.async_progress(),time.perf_counter_ns()):break
                    if time.monotonic()>=deadline:raise RobotError('H2 ordered segment evidence timeout')
                    self.signals.stop.wait(.005)
                self._motion_deadline_ns=None
                for warning in evidence.warnings:self.signals.warn('H2_trajectory_quality',actual=warning,units='mm')
                timing.update(arrival_ns=evidence.arrived_ns,controller_idle_ns=evidence.idle_ns,waypoints=evidence.events,quality_warnings=evidence.warnings)
                metadata['observed_peaks']=dict(self.robot._path_observed_peaks)
                self.signals.phase_to(row.trial_id+' 终点余震');self.light.phase='post_motion';self.recorder.mark(event_id=row.trial_id,stage='post_motion')
                timing['post_motion']=self.wait_recorded(2.,after_ns=evidence.arrived_ns)
                # Record ringing continuously before proving permission for reset.
                timing['rest']=self.robot.check_start(path.end).host_ns
                save_json(root/'main_sealed.json',dict(timing=timing,main_scientific_record_sealed_ns=time.perf_counter_ns()))
                if row.reset:
                    reset=QueuePath(plan,row.trial_id,tuple(origin),True);metadata['reset']=reset.to_dict()
                    self.robot.prepare_queue_path(reset)
                    self.light.phase='reset';self.recorder.mark(event_id=row.trial_id,stage='reset');self.signals.phase_to(row.trial_id+' 复位')
                    save_json(root/'reset_intent.json',dict(path=reset.to_dict(),status='unknown_until_feedback',host_ns=time.perf_counter_ns()))
                    self.robot.execute_queue_path(reset);reset_start=self.robot.send_ns
                    save_json(root/'reset_dispatch.json',dict(status='accepted',command=reset.command(),host_ns=reset_start))
                    end=time.monotonic()+reset.timeout_s(self.robot.read_state().speed_scaling)
                    reset_evidence=SegmentEvidence(reset,reset_start,self.robot.last_start_check['robot_timestamp_s'],cfg=self.robot.cfg)
                    self._motion_deadline_ns=time.perf_counter_ns()+int(reset.timeout_s(self.robot.read_state().speed_scaling)*1e9)
                    self._motion_timeout_s=reset.timeout_s(self.robot.read_state().speed_scaling)
                    while True:
                        self.check_stop();state=self.robot.read_state()
                        if reset_evidence.update(state,self.robot.async_progress(),time.perf_counter_ns()):break
                        if time.monotonic()>end:raise RobotError('H2 reset evidence timeout')
                        self.signals.stop.wait(.005)
                    self._motion_deadline_ns=None
                    for warning in reset_evidence.warnings:self.signals.warn('H2_reset_trajectory_quality',actual=warning,units='mm')
                    self.robot.check_start(origin);timing['reset']=dict(start_ns=reset_start,end_ns=time.perf_counter_ns(),evidence=reset_evidence.events,quality_warnings=reset_evidence.warnings)
            failed=False
        except BaseException as exc:
            if not self.signals.stop.is_set():self.signals.fail('H2_trial','execution_failure',error=repr(exc))
            raise
        finally:
            if evidence is not None:timing.setdefault('waypoints',evidence.events)
            metadata.update(timing=timing,elapsed_s=(time.perf_counter_ns()-begun)/1e9,failed=failed,start_check=self.robot.last_start_check,
                first_instant_displacement=getattr(self.robot,'_yz_first_displacement',None))
            try:save_json(root/'metadata.json',metadata)
            finally:health=self.light.end(worker,log,root,failed)
        if not health['frames'] or not health['first_valid']:raise IncompleteEvidence('H2 lightweight evidence incomplete')
        return dict(directory=str(root),timing=timing,metadata=metadata)
