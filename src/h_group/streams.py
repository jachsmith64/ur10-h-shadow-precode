from __future__ import annotations
from dataclasses import dataclass
from types import MappingProxyType
import threading,time,numpy as np
from .common import finite
from .vision_backend.tracker import RetryC

@dataclass(frozen=True)
class OwnedFrame:
    image:np.ndarray
    frame_id:int
    camera_ts_raw:int|None
    frame_host_ns:int
    source_frame_host_ns:int|None
    phase:str
    capture_missing_before:int

class LatestFrameSlot:
    """Producer never waits for recognition. Only a short pointer swap is locked."""
    def __init__(self):
        self.lock=threading.Lock();self.wake=threading.Event();self.pending=None;self.closed=False
        self.overwrites=0;self.published=0;self.missing=0;self.last_frame_id=None
    def publish(self,packet,phase):
        image=np.asarray(packet.frame)
        if image.dtype!=np.uint8 or image.ndim!=2:raise ValueError('H视觉输入必须为二维uint8 Mono8')
        owned=np.array(image,copy=True,order='C');owned.flags.writeable=False
        fid=int(packet.frame_id);gap=0 if self.last_frame_id is None else max(0,fid-self.last_frame_id-1)
        item=OwnedFrame(owned,fid,getattr(packet,'camera_timestamp_raw',None),int(packet.host_ns),getattr(packet,'source_host_ns',None),str(phase),gap)
        with self.lock:
            if self.closed:return
            if self.pending is not None:self.overwrites+=1
            self.pending=item;self.published+=1;self.missing+=gap;self.last_frame_id=fid;self.wake.set()
    def take(self):
        with self.lock:
            item=self.pending;self.pending=None;self.wake.clear();return item
    def close(self):
        with self.lock:self.closed=True;self.wake.set()
    def stats(self):
        with self.lock:return dict(slot_overwrites_total=self.overwrites,published=self.published,capture_missing_total=self.missing,closed=self.closed,pending=self.pending is not None)

class LatestResult:
    def __init__(self):self.lock=threading.Lock();self.value=None
    def publish(self,row):
        value=MappingProxyType(dict(row))
        with self.lock:self.value=value
    def latest(self):
        with self.lock:return self.value

class VisionWorker:
    def __init__(self,slot,latest,calibration,writer,run_id,mode,on_fatal,*,tracker_factory=RetryC,state_cache=None,batch_origin=None):
        self.slot=slot;self.latest=latest;self.cal=calibration;self.writer=writer;self.run_id=run_id;self.mode=mode;self.on_fatal=on_fatal;self.tracker_factory=tracker_factory
        self.thread=None;self.reset=threading.Event();self.reset.set();self.reference_id=0;self.seq=0;self.invalid_count=0;self.first_valid=None;self.first_image=None;self.last_image=None;self.fatal=None
        self.initializations=[];self.regular_ms=[];self.processing_ms=[]
        self.reference_records=[];self.current_reference_record=None
        self.chain_epoch=0;self.pixel_anchor=None
        self.state_cache=state_cache;self.batch_origin=batch_origin;self.reference_state=None
    def start(self):
        self.thread=threading.Thread(target=self._loop,name='H-one-serial-RetryC',daemon=False);self.thread.start()
    def new_reference(self):self.reset.set();return f'{self.run_id}:ref{self.reference_id+1}'
    def _loop(self):
        tracker=None
        try:
            while True:
                self.slot.wake.wait(.02);item=self.slot.take();stats=self.slot.stats()
                if item is None:
                    if stats['closed']:break
                    continue
                if self.reset.is_set():
                    tracker=self.tracker_factory();tracker.coordinate_settings=self.cal.data.get('image_settings',{});tracker.planar_mapping=bool(self.cal.data.get('marker_definition'));self.pixel_anchor=None;self.reference_state=None;self.reference_id+=1;self.reset.clear()
                    self.current_reference_record={'reference_id':f'{self.run_id}:ref{self.reference_id}','first_processed_frame_id':item.frame_id,'first_valid':None}
                    self.reference_records.append(self.current_reference_record)
                initial=tracker.ref is None;begin=time.perf_counter_ns()
                result=tracker.process(item.image,item.frame_host_ns/1e9)
                recognized=time.perf_counter_ns();self.seq+=1
                shift_px=result.get('shift_px');shift_mm=result.get('shift_mm')
                def vector(v):
                    return tuple(float(x) for x in v) if v is not None and np.asarray(v).shape==(2,) and np.isfinite(v).all() else (None,None)
                px=vector(shift_px);mm=vector(shift_mm)
                valid=bool(result.get('valid')) and all(finite(v) for v in (*px,*mm))
                marker=vector(result.get('marker_px'));reference=vector(result.get('reference_marker_px'))
                if self.pixel_anchor is None and all(finite(v) for v in reference):
                    self.pixel_anchor=reference
                    if self.state_cache is not None:self.reference_state=self.state_cache.nearest(item.frame_host_ns)
                base=self.cal.convert(mm,marker_px=marker,reference_px=self.pixel_anchor,image_shape=item.image.shape) if valid else None
                stage='initialization' if initial else 'relocalized' if result.get('relocalized') else 'regular' if valid else 'invalid'
                if not valid or result.get('relocalized'):
                    self.chain_epoch+=1
                row=dict(run_id=self.run_id,mode=self.mode,phase=item.phase,result_seq=self.seq,reference_id=f'{self.run_id}:ref{self.reference_id}',frame_id=item.frame_id,
                    camera_ts_raw=item.camera_ts_raw,frame_host_ns=item.frame_host_ns,source_frame_host_ns=item.source_frame_host_ns,
                    processing_begin_ns=begin,recognition_ms=(recognized-begin)/1e6,stage=stage,valid=valid,reason=str(result.get('reason','')) if valid else str(result.get('reason') or 'missing_or_nonfinite_shift'),
                    quality=result.get('quality'),relocalized=bool(result.get('relocalized',False)),shift_x_px=px[0],shift_y_px=px[1],shift_x_mm=mm[0],shift_y_mm=mm[1],
                    calibration_id=self.cal.id,calibration_valid=self.cal.valid,base_x_um=None if base is None else base[0],base_y_um=None if base is None else base[1],
                    slot_overwrites_total=stats['slot_overwrites_total'],capture_missing_before=item.capture_missing_before,capture_missing_total=stats['capture_missing_total'])
                row.update(marker_x_px=marker[0],marker_y_px=marker[1],reference_marker_x_px=self.pixel_anchor[0] if self.pixel_anchor else None,
                    reference_marker_y_px=self.pixel_anchor[1] if self.pixel_anchor else None,calibration_model=self.cal.model,
                    calibration_accuracy_note=self.cal.accuracy_note,calibration_condition_number=self.cal.condition_number,
                    conversion_reason=self.cal.last_conversion_reason if valid else '图像识别无效')
                row['planar_scope_note']=result.get('planar_scope_note','')
                row['plane']=self.cal.data.get('plane','XY')
                if row['plane']=='YZ':
                    row.update(base_x_um=None,base_y_um=None if base is None else base[0],base_z_um=None if base is None else base[1],error_z_um=None)
                    ref=self.reference_state;origin=self.batch_origin
                    if ref and origin is not None and base is not None:
                        ry,rz=float(ref['actual_tcp_y']),float(ref['actual_tcp_z'])
                        row.update(reference_tcp_y_m=ry,reference_tcp_z_m=rz,reference_rtde_host_ns=ref['host_ns'],
                            aligned_base_y_um=(ry-origin[1])*1e6+base[0],aligned_base_z_um=(rz-origin[2])*1e6+base[1],
                            error_z_um=(rz-origin[2])*1e6+base[1])
                row['result_ready_ns']=time.perf_counter_ns()
                row['vision_invalid_total']=self.invalid_count+(not valid)
                row['vision_chain_epoch']=self.chain_epoch
                self.latest.publish(row)  # invalid results replace the previous valid result too
                self.writer.write(row)
                if not valid:self.invalid_count+=1
                if initial:self.initializations.append(row['recognition_ms'])
                elif valid and not row['relocalized']:self.regular_ms.append(row['recognition_ms'])
                self.processing_ms.append(row['recognition_ms'])
                if valid and self.first_valid is None:self.first_valid={k:row[k] for k in ['frame_id','frame_host_ns','result_ready_ns','reference_id']}
                if valid and self.current_reference_record['first_valid'] is None:
                    self.current_reference_record['first_valid']={k:row[k] for k in ['frame_id','frame_host_ns','result_ready_ns']};self.first_image=item.image
                self.last_image=item.image
        except BaseException as exc:
            self.fatal=repr(exc);self.on_fatal('vision_worker','consumer_crash',error=repr(exc))
    def join(self,timeout=10.):
        self.slot.close()
        if self.thread:self.thread.join(timeout)
        if self.thread and self.thread.is_alive():raise RuntimeError('H视觉消费者未结束，RAW保留')
