from __future__ import annotations
import math,threading,time
from collections import Counter
from .common import finite
from .control_math import Controllers,VirtualMapper
from .yz_math import VirtualZMapper

class ShadowEngine:
    """Only numerical snapshots and a recorder. No robot/RTDE objects accepted."""
    def __init__(self,cfg,latest_result,state_cache,signals,artifacts):
        self.cfg=cfg;self.latest_result=latest_result;self.state_cache=state_cache;self.signals=signals;self.artifacts=artifacts
        self.controllers=Controllers(cfg['controller']);self.mapper=(VirtualZMapper if cfg.get('experiment_plane')=='YZ' else VirtualMapper)(cfg['virtual_mapping']);self.stop_event=threading.Event();self.thread=None
        self.tick_no=0;self.anchor=None;self.last_seq=None;self.last_fid=None;self.last_reference=None;self.last_v=None;self.pair_dt=None;self.need_restart=True
        self.first_pair=None;self.first_pairs_by_reference={};self.counters=Counter();self.frame_ages=[];self.fatal=None;self.last_tick_start=None
        self.vision_chain_epoch=None;self.tick_csv_write_ms=[]
    def start(self):
        self.thread=threading.Thread(target=self._loop,name='H-shadow-8ms-no-hardware-handle',daemon=False);self.thread.start()
    def _loop(self):
        due=time.perf_counter_ns();period_ns=int(self.cfg['tick_period_s']*1e9)
        try:
            while not self.stop_event.is_set():
                wait=(due-time.perf_counter_ns())/1e9
                # Windows Python 3.12 time.sleep uses a high-resolution waitable
                # timer. Event.wait was rounding short deadlines to a larger tick.
                while wait>0 and not self.stop_event.is_set():
                    time.sleep(min(wait,self.cfg['tick_period_s']))
                    wait=(due-time.perf_counter_ns())/1e9
                if self.stop_event.is_set():break
                begin=time.perf_counter_ns();result=self.latest_result.latest();read_ns=time.perf_counter_ns()
                row=self.evaluate(result,self.state_cache.latest(),read_ns)
                missed=max(0,(begin-due)//period_ns)
                row.update(tick_start_ns=begin,tick_due_ns=due,dt_s=None if self.last_tick_start is None else (begin-self.last_tick_start)/1e9,
                    clock_lag_ms=max(0,begin-due)/1e6,missed_ticks=missed,
                    previous_tick_csv_write_ms=self.tick_csv_write_ms[-1] if self.tick_csv_write_ms else None)
                end=time.perf_counter_ns();row.update(tick_end_ns=end,tick_work_ms=(end-begin)/1e6)
                self.artifacts.write_tick(row)
                self.tick_csv_write_ms.append((time.perf_counter_ns()-end)/1e6)
                self.last_tick_start=begin
                # Leave a full period after a late start and never emit catch-up rows.
                due=begin+period_ns
        except BaseException as exc:
            self.fatal=repr(exc);self.signals.fail('shadow_clock','worker_failure',error=repr(exc))
    def evaluate(self,result,state,read_ns):
        self.tick_no+=1;cfg=self.cfg;yz=cfg.get('experiment_plane')=='YZ';error_key='base_z_um' if yz else 'base_y_um'
        row=dict(run_id=self.artifacts.run_id,mode=self.artifacts.mode,row_kind='tick',tick_no=self.tick_no,phase=self.signals.phase,
            tick_read_ns=read_ns,nominal_y_um=0.,previous_consumed_frame_id=self.last_fid,correction_sent=False,math_update=False,
            controller_baseline_verified=cfg['controller']['baseline_verified'],deadzone_enabled=cfg['deadzone_m_s']>0,deadzone_hit=False,velocity_valid=False,
            velocity_time_source='frame_host_ns_seconds_SDK_return_host;device_unit_unverified',chain_restart=False)
        row.update(plane='YZ' if yz else 'XY',error_axis='Z' if yz else 'Y')
        if yz:row['nominal_z_um']=0.
        state_stamp=state.get('host_ns');row['rtde_host_ns']=state_stamp
        row['rtde_age_ms']=(read_ns-float(state_stamp))/1e6 if finite(state_stamp) and float(state_stamp)>0 else None
        rtde_fresh=row['rtde_age_ms'] is not None and 0<=row['rtde_age_ms']<=cfg['max_virtual_rtde_age_ms']
        for k in ['robot_timestamp_s','safety_mode','robot_mode','runtime_state','speed_scaling','robot_status_bits','safety_status_bits']:
            row[k]=state.get(k)
        row['actual_tcp_speed_x_m_s']=state.get('actual_tcp_speed_x')
        for i in range(1,7):
            for f in ['actual_qd_J%d_rad_s','actual_current_J%d_a']:row[f%i]=state.get(f%i)
        reasons=[];input_reason=None;new=False
        if result is None:input_reason='no_result'
        else:
            error_value=result.get('error_z_um',result.get(error_key)) if yz else result.get(error_key)
            for k in ['frame_id','result_seq','reference_id','frame_host_ns','source_frame_host_ns','result_ready_ns','camera_ts_raw','calibration_id','base_x_um','base_y_um','base_z_um','relocalized','capture_missing_total']:
                row[k]=result.get(k)
            row['vision_slot_overwrites_total']=result.get('slot_overwrites_total');row['vision_valid']=result.get('valid');row['vision_reason']=result.get('reason')
            row['vision_invalid_total']=result.get('vision_invalid_total')
            age=(read_ns-result['frame_host_ns'])/1e6;row['frame_age_ms']=age;self.frame_ages.append(age)
            new=result['result_seq']!=self.last_seq;row['repeat_frame']=not new
            epoch=result.get('vision_chain_epoch',result.get('vision_invalid_total'))
            row['vision_chain_epoch']=epoch
            interruption=new and self.vision_chain_epoch is not None and epoch is not None and epoch!=self.vision_chain_epoch
            row['vision_chain_break']=bool(interruption)
            if new and epoch is not None:self.vision_chain_epoch=epoch
            if interruption:
                self.anchor=None;self.last_v=None;self.need_restart=True
            row['control_skipped_results']=max(0,result['result_seq']-(self.last_seq or result['result_seq'])-1) if new else 0
            row['control_frame_id_gap']=max(0,result['frame_id']-(self.last_fid or result['frame_id'])-1) if new else 0
            if not result.get('valid'):input_reason='vision_invalid:'+str(result.get('reason','unknown'))
            elif result['result_ready_ns']>read_ns:input_reason='result_not_ready_at_read'
            elif age<0:input_reason='future_frame_host_time'
            elif age>cfg['max_frame_age_ms']:input_reason='frame_too_old'
            elif not finite(error_value):input_reason='calibration_or_base_z_unavailable' if yz else 'calibration_or_base_y_unavailable'
            elif new and self.last_fid is not None and result['frame_id']<=self.last_fid:input_reason='frame_id_duplicate_or_out_of_order'
            elif new and result.get('relocalized'):input_reason='first_relocalized_frame'
            if finite(error_value):
                row['e_um']=float(error_value);row['e_m']=row['e_um']*1e-6
            if self.last_reference is not None and result['reference_id']!=self.last_reference:
                self.anchor=None;self.last_v=None;self.need_restart=True
            self.last_reference=result['reference_id']
            if input_reason is None:
                if new:
                    if self.anchor is None:
                        input_reason='vision_chain_interrupted_need_pair' if interruption else 'first_frame_needs_distinct_valid_pair'
                    else:
                        dt=(result['frame_host_ns']-self.anchor['frame_host_ns'])/1e9
                        if dt<=0:input_reason='frame_time_not_increasing'
                        else:
                            self.last_v=(row['e_m']-self.anchor['e_m'])/dt;self.pair_dt=dt
                    self.anchor={'frame_host_ns':result['frame_host_ns'],'e_m':row['e_m'],'frame_id':result['frame_id']}
                elif self.last_v is None:input_reason='repeated_first_frame_no_velocity'
            if new:self.last_seq=result['result_seq'];self.last_fid=result['frame_id']
        if input_reason:
            row['velocity_reason']=input_reason;reasons.append(input_reason);self.need_restart=True;self.last_v=None
            if input_reason not in ['first_frame_needs_distinct_valid_pair','repeated_first_frame_no_velocity','vision_chain_interrupted_need_pair']:self.anchor=None
            self.counters[input_reason]+=1
        else:
            row['velocity_valid']=True;row['velocity_reason']='new_distinct_valid_frame_pair' if new else 'held_pair_velocity_no_redifferentiation'
            row['velocity_pair_dt_s']=self.pair_dt;row['v_raw_m_s']=self.last_v
            hit=cfg['deadzone_m_s']>0 and abs(self.last_v)<=cfg['deadzone_m_s'];used=0. if hit else self.last_v
            row.update(v_used_m_s=used,deadzone_hit=hit,math_update=True)
            if self.need_restart:self.controllers.restart();row['chain_restart']=True;self.need_restart=False
            out=self.controllers.update(row['e_m'],used,(read_ns-self.artifacts.started_ns)/1e6)
            for k,v in out.items():
                if k not in ['linear','sfc']:row[k]=v
            for name in ['linear','sfc']:
                for k,v in out[name].items():row[f'{name}_{k}']=v
                mapped=(self.mapper.map(name,out[name]['request_force_n'],state,self.tick_no) if rtde_fresh else
                        {'virtual_valid':False,'virtual_reason':'rtde_snapshot_unavailable_or_old_for_virtual_mapping'})
                for k,v in mapped.items():row[f'{name}_{k}']=v
                if not mapped['virtual_valid']:reasons.append(name+':'+mapped['virtual_reason'])
            if self.first_pair is None:self.first_pair={'tick_no':self.tick_no,'frame_id':row.get('frame_id'),'frame_host_ns':row.get('frame_host_ns'),'tick_read_ns':read_ns}
            self.first_pairs_by_reference.setdefault(row.get('reference_id'),{'tick_no':self.tick_no,'frame_id':row.get('frame_id'),'frame_host_ns':row.get('frame_host_ns'),'tick_read_ns':read_ns})
        # These inhibit hypothetical actuation only; they never request physical stop.
        if not rtde_fresh:reasons.append('rtde_snapshot_unavailable_or_old_for_virtual_mapping')
        if not cfg['controller']['baseline_verified']:reasons.append('locked_controller_baseline_unverified')
        row['would_inhibit']=bool(reasons);row['inhibit_reasons']=';'.join(reasons)
        self.counters['ticks']+=1;self.counters['repeat_consumptions']+=bool(row.get('repeat_frame'))
        self.counters['skipped_processed_results']+=row.get('control_skipped_results',0);self.counters['would_inhibit_ticks']+=row['would_inhibit']
        return row
    def stop(self):
        self.stop_event.set()
        if self.thread:self.thread.join(5.)
        if self.thread and self.thread.is_alive():raise RuntimeError('影子时钟未结束，证据保留')
