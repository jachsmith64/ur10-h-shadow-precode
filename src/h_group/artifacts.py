from __future__ import annotations
from collections import deque
from datetime import datetime,timezone,timedelta
from pathlib import Path
import csv,json,os,threading,time,uuid,zipfile
from .common import ROOT,CsvLog,save_json,sha_file,clean,load_json,finite,resolve,storage_path
from .schema import TICK_FIELDS,VISION_FIELDS
from sj_pretest.recorder import EventLog,ROBOT_STATE_COLUMNS

class IncompleteEvidence(ValueError):
    pass

def cleanup_temporary_raw(root, *, evidence_saved):
    """Release only temporary recordings owned by this newly created trial."""
    root=storage_path(root).resolve(strict=True)
    candidates=[p for p in root.rglob('frames.raw*') if p.name in ('frames.raw','frames.raw.tmp')]
    removed=[];errors=[]
    if evidence_saved:
        for path in candidates:
            try:
                if path.is_symlink() or not path.resolve(strict=True).is_relative_to(root):
                    raise ValueError('RAW 路径不属于本次试验')
                size=path.stat().st_size
                path.unlink()
                removed.append(dict(path=str(path),relative_path=path.relative_to(root).as_posix(),bytes=size))
            except (OSError,ValueError) as exc:
                errors.append(dict(path=str(path),error=str(exc)))
    receipt=dict(allowed=evidence_saved,removed=removed,errors=errors,
                 remaining=[str(p) for p in candidates if p.exists()],
                 reason='lightweight_evidence_saved' if evidence_saved else 'lightweight_evidence_incomplete')
    save_json(root/'raw_cleanup_receipt.json',receipt)
    return receipt

def required_table(path, fields):
    if not path.is_file():raise IncompleteEvidence(f'必要文件缺失: {path.name} ({path.parent.name})')
    with path.open(encoding='utf-8-sig',newline='') as f:
        reader=csv.DictReader(f)
        missing=set(fields)-set(reader.fieldnames or ())
        if missing:raise IncompleteEvidence(f'{path.name}缺列: {sorted(missing)}')
        return list(reader)

class Artifacts:
    def __init__(self,root,mode,band,request):
        stamp=datetime.now(timezone(timedelta(hours=8))).strftime('%Y%m%d_%H%M%S')
        self.run_id=stamp+'_'+uuid.uuid4().hex[:10];self.mode=mode;self.band=band
        self.root=storage_path(root)/self.run_id;self.root.mkdir(parents=True,exist_ok=False)
        self.events=EventLog(self.root/'events.jsonl');self.started_ns=time.perf_counter_ns()
        try:yz=load_json(resolve(request.get('config_path','configs/h_config.json'))).get('experiment_plane')=='YZ'
        except (OSError,ValueError,TypeError):yz=False
        self.ticks=CsvLog(self.root/'ticks.csv',tuple(k for k in TICK_FIELDS if not yz or k not in ('base_x_um','nominal_y_um')))
        self.vision=CsvLog(self.root/'vision_frames.csv',tuple(k for k in VISION_FIELDS if not yz or k!='base_x_um'))
        self.capture=CsvLog(self.root/'capture_frames.csv',('run_id','segment_id','phase','frame_id','frame_host_ns','camera_ts_raw','source_frame_host_ns'))
        CsvLog(self.root/'robot_states.csv',ROBOT_STATE_COLUMNS).close()
        self.ring=deque();self.lock=threading.Lock();self.last_tick=None;self.blackbox=None;self.trigger_snapshot=None;self.io_errors=[]
        self.zip_path=None;self.summary={};self.frozen_files=[];self._verified_completed_raw=None
        self.lightweight_capture=False
        save_json(self.root/'request.json',request)
        self.events.write('run_created',run_id=self.run_id,mode=mode,band=band,correction_sent=False)
    def freeze(self,name,data):
        p=self.root/name;save_json(p,data);self.frozen_files.append({'file':name,'sha256':sha_file(p)})
    def event(self,name,**kw):
        try:return self.events.write(name,**kw)
        except Exception as exc:self.io_errors.append({'stage':'event_write','event':name,'error':repr(exc)});raise
    def write_tick(self,row):
        self.ticks.write(row)
        now=row.get('tick_read_ns') or time.perf_counter_ns()
        with self.lock:
            self.last_tick=dict(row);self.ring.append(dict(row))
            while self.ring and self.ring[0].get('tick_read_ns',now)<now-3_000_000_000:self.ring.popleft()
    def freeze_trigger(self,cause):
        with self.lock:
            if self.trigger_snapshot is None:
                now=cause['host_ns'];self.trigger_snapshot=[r for r in self.ring if now-3_000_000_000<=r.get('tick_read_ns',now)<=now]
    def seal_blackbox(self,cause,phase):
        now=(cause or {}).get('host_ns') or time.perf_counter_ns()
        with self.lock:
            frozen=self.trigger_snapshot if self.trigger_snapshot is not None else [r for r in self.ring if now-3_000_000_000<=r.get('tick_read_ns',now)<=now]
            near=next((r for r in reversed(frozen) if r.get('tick_no')==(cause or {}).get('tick_no')),frozen[-1] if frozen else {}) if cause else self.last_tick or {}
            partial={k:near.get(k) for k in ['frame_id','result_seq','reference_id','frame_host_ns','result_ready_ns','camera_ts_raw','calibration_id','rtde_host_ns','robot_timestamp_s','safety_mode','robot_mode','runtime_state','robot_status_bits','safety_status_bits']}
            partial.update(run_id=self.run_id,mode=self.mode,row_kind='trigger_partial' if cause else 'completed_partial',tick_no=near.get('tick_no',0),phase=(cause or {}).get('phase',phase),
                tick_start_ns=now,tick_read_ns=now,tick_end_ns=now,correction_sent=False,math_update=False,velocity_valid=False,velocity_reason='stop_boundary_partial_no_new_math',
                actual_stop_source=(cause or {}).get('module','lifecycle'),actual_stop_condition=(cause or {}).get('condition_code','completed'))
            if partial.get('frame_host_ns'):partial['frame_age_ms']=(now-partial['frame_host_ns'])/1e6
            self.blackbox=list(frozen)+[partial]
        try:self.ticks.write(partial)
        except Exception as exc:self.io_errors.append({'stage':'trigger_partial_write','error':repr(exc)})
        log=CsvLog(self.root/'blackbox_ticks.csv',self.ticks.fields)
        for row in self.blackbox:log.write(row)
        log.close()
        return partial
    def close_logs(self):
        for log in [self.capture,self.vision,self.ticks]:
            try:log.close()
            except Exception as exc:self.io_errors.append({'stage':'close_log','file':str(log.path),'error':repr(exc)})
    def raw_inventory(self):
        return [{'path':str(p.resolve()),'relative_path':p.relative_to(self.root).as_posix(),'bytes':p.stat().st_size,'status':'exists_at_pack_time'} for p in self.root.rglob('*') if p.is_file() and (p.name.endswith('.raw') or p.name.endswith('.raw.tmp'))]

    def quality_check(self,condition,message):
        if condition:return True
        warning=dict(code='archive_quality',reason=message)
        if not hasattr(self,'quality_warnings'):self.quality_warnings=[]
        self.quality_warnings.append(warning)
        if callable(getattr(self,'warn',None)):self.warn('archive_quality',actual=warning,units='recorded evidence')
        return False
    def validate_completed(self,captured,tick_rows,visions):
        def require(condition,message):
            if not condition:raise IncompleteEvidence(message)
        quality=self.quality_check
        def required_json(path):
            require(path.is_file(),f'必要文件缺失: {path.relative_to(self.root)}')
            return load_json(path)
        req=required_json(self.root/'request.json')
        summary=required_json(self.root/'stop_summary.json')
        require(req.get('mode')==self.mode and summary.get('mode')==self.mode and summary.get('run_id')==self.run_id
                and summary.get('outcome')=='completed' and 'first_trigger' in summary and summary['first_trigger'] is None
                and not summary.get('cleanup_errors') and not summary.get('io_errors')
                and summary.get('correction_sent') is False,'stop_summary.json 缺正常结束且无补偿的证据')
        cfg=required_json(self.root/'frozen_h_config.json')
        generated=summary.get('generated_records',{})
        ordinary=[r for r in tick_rows if r['row_kind']=='tick']
        for name,rows,key,expected in [('ticks.csv',ordinary,'tick_no',generated.get('ordinary_ticks')),
                                       ('vision_frames.csv',visions,'result_seq',generated.get('vision_results'))]:
            if not quality(isinstance(expected,int) and expected>0,f'{name} 缺实际生成数量'):continue
            seq=[int(r[key]) for r in rows]
            missing=sorted(set(range(1,expected+1))-set(seq))
            quality(seq==list(range(1,expected+1)),f'{name} 完整序列不符: expected={expected}, actual={len(seq)}, missing={missing[:20]}')
        quality(len(tick_rows)==len(ordinary)+1 and bool(tick_rows) and tick_rows[-1]['row_kind']=='completed_partial',
                'ticks.csv 停止边界行不唯一或位置不符')
        captured_keys={(r['frame_id'],r['frame_host_ns'],r.get('camera_ts_raw',''),r.get('source_frame_host_ns','')) for r in captured}
        by_seq={r['result_seq']:r for r in visions}
        for v in visions:
            require(v['run_id']==self.run_id and v['mode']==self.mode and v['reference_id'].startswith(self.run_id+':ref'),
                    'vision_frames.csv 试次、模式或参考错误')
            require((v['frame_id'],v['frame_host_ns'],v['camera_ts_raw'],v['source_frame_host_ns']) in captured_keys,
                    'vision_frames.csv 帧身份或时间不符')
        for t in tick_rows:
            require(t['run_id']==self.run_id and t['mode']==self.mode,'ticks.csv 试次或模式不符')
            if not t['result_seq']:
                require(not t['frame_id'] and t['math_update']!='True' and t.get('velocity_valid')!='True',
                        'ticks.csv 无视觉结果拍仍声明消费或数学更新')
                continue
            v=by_seq.get(t['result_seq'])
            require(v is not None,f"ticks.csv 引用不存在视觉结果: {t['result_seq']}")
            for key in ('reference_id','frame_id','frame_host_ns','result_ready_ns','camera_ts_raw','calibration_id'):
                require(t[key]==v[key],f"ticks.csv 结果 {t['result_seq']} 的 {key} 不符")
            if t['row_kind']=='tick':
                require(t['vision_valid']==v['valid'],'ticks.csv 视觉有效状态不符')
                require(v['valid']=='True' or t['math_update']!='True','无效视觉结果仍数学更新')
        import hashlib
        for name,rows in [('ticks.csv',tick_rows),('vision_frames.csv',visions)]:
            record=generated.get('logs',{}).get(name,{})
            digest=hashlib.sha256()
            fields=self.ticks.fields if name=='ticks.csv' else self.vision.fields
            for row in rows:digest.update((json.dumps([row[k] for k in fields],ensure_ascii=False)+'\n').encode('utf-8'))
            quality(record.get('rows')==len(rows) and record.get('sha256_cells')==digest.hexdigest(),
                    f'{name} 与运行期已写出记录数量或内容摘要不符')
        require(captured and visions and any(r['row_kind']=='tick' for r in tick_rows),'缺采集帧、视觉帧或普通控制拍')
        require(any(r['row_kind']=='completed_partial' for r in tick_rows),'缺正常停止边界拍')
        hardware=self.mode=='hardware'
        if hardware:
            expected={'camera_check':['capture'],'static_reference_baseline':['capture']}
            if not req.get('capture_only'):expected['nominal_trial']=['pre_motion','nominal_round_trip','post_motion']
            stop=summary.get('controlled_stop_feedback',{})
            samples=stop.get('stationary_samples',[])
            idle_without_api=(cfg.get('experiment_plane')=='YZ' and stop.get('stop_request')=='not_required_verified_idle'
                and stop.get('request_outcome')=='not_required' and stop.get('stop_required') is False and stop.get('release_allowed') is True)
            require((stop.get('stop_request')=='returned_without_exception' or idle_without_api) and stop.get('observed_stationary') is True
                    and len(samples)>=cfg['motion_evidence']['stop_stationary_samples']
                    and all(b['host_ns']>a['host_ns'] and b['robot_timestamp_s']>a['robot_timestamp_s'] for a,b in zip(samples,samples[1:]))
                    and samples[0]['host_ns']>stop['stop_return_ns'],'stop_summary.json 缺新鲜停稳样本')
            if 'nominal_trial' in expected:
                motion=required_json(self.root/'nominal_timing.json')
                require(motion.get('round_trip_evidence',{}).get('status')=='completed'
                        and motion.get('motion_start_ns',0)<motion.get('motion_end_ns',0),'缺实际完整往返证据')
        else:expected={'offline_clip':['capture']}
        groups={name:[] for name in expected}
        for row in captured:
            require(row['run_id']==self.run_id and row['segment_id'] in groups,'capture_frames.csv 试次或采集段错误')
            groups[row['segment_id']].append(row)
        expected_raw=set()
        for name,labels in expected.items():
            folder=self.root/'segments'/name
            table=required_table(folder/'frame_timestamps.csv',('capture_index','frame_id','host_ns','analysis_time_s'))
            meta=required_json(folder/'capture_metadata.json')
            for filename in ['missing_frames.csv','capture_summary.txt']:
                require((folder/filename).is_file(),f'{name}缺 {filename}')
            matching=[(int(r['frame_id']),int(r['frame_host_ns'])) for r in groups[name]]
            times=[(int(r['frame_id']),int(r['host_ns'])) for r in table]
            require(len(times)>=2 and matching==times and [int(r['capture_index']) for r in table]==list(range(len(times)))
                    and all(b[0]>a[0] and b[1]>a[1] for a,b in zip(times,times[1:]))
                    and all(finite(r['analysis_time_s']) for r in table),f'{name} 帧号、时间或顺序与采集索引不一致')
            quality(meta.get('segment_id')==name and meta.get('frame_count')==len(times)
                    and (meta.get('first_frame_id'),meta.get('first_host_ns'))==times[0]
                    and (meta.get('last_frame_id'),meta.get('last_host_ns'))==times[-1]
                    and not meta.get('stopped_early') and not meta.get('aborted_by_timeout'),f'{name} 采集元数据不完整')
            phases=meta.get('phases',[])
            label_list=[p['label'] for p in phases]
            if labels==['capture']:labels=['static']
            quality(label_list==labels and meta.get('phase_count')==len(labels)
                    and all(p['frames']>0 for p in phases)
                    and sum(p['frames'] for p in phases)==len(times),f'{name} 阶段名称或帧数不符: {label_list}')
            if name=='nominal_trial':
                offset=0
                for plan in phases:
                    phase=plan['label'];end=min(len(times),offset+plan['frames']);subset=groups[name][offset:end]
                    if end<=offset:
                        quality(False,f'{name}/{phase} 元数据阶段边界超出实测帧范围');continue
                    quality(all(r['phase']==phase for r in subset),f'{name}/{phase} 相位索引不一致')
                    if phase in ('pre_motion','post_motion'):
                        span=times[end-1][1]-times[offset][1]
                        need=round(cfg[phase+'_s']*1e9)
                        quality(plan['ended_by']=='duration' and span+50_000_000>=need,f'{name}/{phase} 实际窗口不足')
                        already_warned=any(w.get('code')=='ordered_window_short' and w.get('phase')==phase for w in summary.get('warnings',[]))
                        if span<need and not already_warned and getattr(self,'warn',None):
                            self.warn('ordered_window_short',actual={'segment':name,'phase':phase,'actual_ms':span/1e6},thresholds={'requested_ms':need/1e6,'slack_ms':50},units='ms')
                    else:quality(plan['ended_by']=='settled' and times[offset][1]>=motion['motion_start_ns'],f'{name} 往返相位未完成或早于发送')
                    if phase=='pre_motion':
                        quality(motion['pre_window_fresh_after_ns']<=times[offset][1]<=times[end-1][1]<motion['motion_start_ns'],
                                f'{name}/{phase} 帧不在确认后、发送前')
                    if phase=='post_motion':
                        quality(times[offset][1]>=motion['motion_end_ns'],f'{name}/{phase} 早于确认返回')
                    offset=end
            else:
                phase={'camera_check':'camera_check','static_reference_baseline':'static_reference_baseline',
                       'offline_clip':'offline_practice' if self.mode=='practice' else 'real_video_replay'}[name]
                quality(all(r['phase']==phase for r in groups[name]),f'{name} 相位索引不一致')
                require(phases[0]['ended_by'] in ('duration','verified_replay_eof'),f'{name} 采集未正常结束')
                if not hardware:
                    source=required_json(self.root/'input_source.json')
                    require(len(times)==source.get('selected_frame_count',source.get('frames')),f'{name} 帧数与输入不一致')
            width,height=meta.get('width',0),meta.get('height',0)
            require(isinstance(width,int) and isinstance(height,int) and width>0 and height>0
                    and meta.get('dtype')=='uint8' and meta.get('channels')==1 and meta.get('frame_bytes')==width*height,
                    f'{name} 帧尺寸或格式不符')
            if self.lightweight_capture:
                require(meta.get('storage_mode')=='frame_index_only' and meta.get('raw_file') is None,f'{name} 轻量帧索引策略不符')
            else:
                require(meta.get('raw_file')=='frames.raw',f'{name} RAW 文件名不符')
                raw=folder/'frames.raw'
                require(raw.is_file() and raw.stat().st_size==len(times)*width*height,f'{name} RAW 缺失或字节数不符')
                expected_raw.add(raw.relative_to(self.root).as_posix())
        if not self.lightweight_capture:
            require(expected_raw=={r['relative_path'] for r in self.raw_inventory()},'存在未核验的 RAW 或临时 RAW')
        require(all(int(b['frame_id'])>int(a['frame_id']) and int(b['frame_host_ns'])>int(a['frame_host_ns'])
                    for a,b in zip(captured,captured[1:])),'capture_frames.csv 全程帧号或主机时间未递增')
        robot=required_table(self.root/'robot_states.csv',ROBOT_STATE_COLUMNS)
        require(robot and all(finite(r['host_ns']) for r in robot)
                and all(int(a['host_ns'])<=int(b['host_ns']) for a,b in zip(robot,robot[1:])),
                'robot_states.csv 缺样本或主机时间顺序错误')
        if hardware:
            required=['robot_timestamp_s','safety_mode']
            required += [f'{prefix}_{a}' for prefix in ('actual_tcp','actual_tcp_speed') for a in ('x','y','z','rx','ry','rz')]
            required += [f'actual_qd_J{i}_rad_s' for i in range(1,7)]
            require(all(all(finite(r[k]) for k in required) for r in robot),'robot_states.csv 缺真机必要状态')
            # Compare final archived evidence with the already stopped writer,
            # then recompute the same RTDE marker on these final rows.
            from .reporting import reversal_marker
            events=[json.loads(line) for line in (self.root/'events.jsonl').read_text(encoding='utf-8-sig').splitlines() if line.strip()]
            stopped=[e for e in events if e.get('event')=='rtde_recorder_stopped']
            writer=generated.get('rtde_recording') or {}
            final_motion=motion if 'nominal_trial' in expected else {}
            confirmed=final_motion.get('round_trip_evidence',{}).get('status')=='completed'
            bounds=(final_motion['motion_start_ns'],final_motion['motion_end_ns']) if confirmed else None
            plot=cfg['plot']
            marker=(reversal_marker(robot,plot['x_sign_threshold_m_s'],plot['rtde_max_join_gap_s'],bounds=bounds,hardware=True,axis='y' if cfg.get('experiment_plane')=='YZ' else 'x')
                    if confirmed else {'status':'unknown','reason':'nominal_round_trip_not_confirmed'})
            if marker['status']=='observed':marker.update(scope='confirmed_nominal_round_trip',max_rtde_gap_s=plot['rtde_max_join_gap_s'])
            metrics=required_json(self.root/'metrics.json')
            problems=[]
            event_rows=stopped[0].get('rows') if len(stopped)==1 else None
            if len(stopped)!=1:problems.append(f'robot_states.csv 记录器结束事件数量={len(stopped)}，应为1')
            if not writer.get('thread_ended') or not isinstance(writer.get('rows'),int):problems.append('robot_states.csv 缺已结束记录器实际行数')
            if writer.get('rows')!=len(robot) or event_rows!=len(robot):
                problems.append(f"robot_states.csv 行数不符: writer={writer.get('rows')}, event={event_rows}, final={len(robot)}")
            if writer.get('sha256_file')!=sha_file(self.root/'robot_states.csv'):
                problems.append('robot_states.csv 与记录器关闭时的文件摘要不符')
            if metrics.get('actual_reversal')!=marker:
                problems.append('metrics.json actual_reversal 与最终 robot_states.csv 复算不符')
            if metrics.get('nominal_reversal')!=final_motion or ('nominal_trial' in expected and summary.get('nominal_motion_timing')!=final_motion):
                problems.append('metrics.json/stop_summary.json 与 nominal_timing.json 的同窗运动依据不符')
            save_json(self.root/'rtde_verification.json',dict(verified=not problems,final_rows=len(robot),writer=writer,
                recorder_event_rows=event_rows,reported_reversal=metrics.get('actual_reversal'),recomputed_reversal=marker,
                motion_bounds_ns=bounds,actual_plot_parameters=plot,problems=problems,
                documented_gaps=[e for e in events if e.get('event') in ('rtde_recorder_paused','rtde_recorder_resumed','rtde_read_failed')]))
            quality(not problems,'; '.join(problems))
            for phase in ('pre_motion','nominal_round_trip','post_motion') if 'nominal_trial' in expected else ():
                require(any(r['stage']==phase for r in robot),f'robot_states.csv 缺 {phase} 状态')
        elif self.mode=='practice':
            require([int(r['host_ns']) for r in robot]==[int(r['frame_host_ns']) for r in captured]
                    and all(r['synthetic']=='1' for r in robot),'robot_states.csv 模拟样本与帧未对齐')
        else:
            require([int(r['host_ns']) for r in robot]==[int(r['frame_host_ns']) for r in captured],
                    'robot_states.csv 历史关联行与录像帧未对齐')
        return expected_raw

    def validate_small_data(self,outcome,*,persist=True):
        stats={}
        for name,fields in [('ticks.csv',self.ticks.fields),('blackbox_ticks.csv',self.ticks.fields),('vision_frames.csv',self.vision.fields)]:
            with (self.root/name).open(encoding='utf-8-sig',newline='') as f:
                reader=csv.DictReader(f)
                if tuple(reader.fieldnames or [])!=tuple(fields):raise ValueError(name+'表头缺失')
                rows=list(reader)
            stats[name]={'rows':len(rows),'bytes':(self.root/name).stat().st_size}
            if name=='blackbox_ticks.csv' and not rows:raise ValueError('黑匣子缺最后部分记录')
            if name=='ticks.csv' and any(r.get('correction_sent') not in ['False','false','0'] for r in rows):raise ValueError('correction_sent invariant')
        captured=required_table(self.root/'capture_frames.csv',('run_id','segment_id','phase','frame_id','frame_host_ns'))
        captured_ids={int(r['frame_id']) for r in captured}
        with (self.root/'ticks.csv').open(encoding='utf-8-sig') as f:tick_rows=list(csv.DictReader(f))
        self.quality_check(not any(int(r['frame_id']) not in captured_ids for r in tick_rows if r.get('frame_id')),'控制拍引用帧号不在采集索引中')
        for r in tick_rows:
            self.quality_check(r.get('math_update')!='True' or int(r['frame_host_ns'])<=int(r['result_ready_ns'])<=int(r['tick_read_ns']),'控制拍消费了未就绪或时间倒序结果')
        with (self.root/'vision_frames.csv').open(encoding='utf-8-sig') as f:visions=list(csv.DictReader(f))
        self.quality_check(not any(int(r['frame_id']) not in captured_ids for r in visions),'视觉帧号不在采集索引中')
        for p in self.root.glob('segments/*/frame_timestamps.csv'):
            with p.open(encoding='utf-8-sig') as f:ts=list(csv.DictReader(f))
            self.quality_check(not any(int(r['frame_id']) not in captured_ids for r in ts),'分段时间戳帧号不一致')
            metadata=p.with_name('capture_metadata.json')
            if outcome=='completed' and metadata.exists():
                meta=load_json(metadata)
                self.quality_check(len(ts)==meta['frame_count'],'RAW时间戳长度不一致')
                raw_file=meta.get('raw_file','frames.raw')
                if raw_file is not None:
                    raw=p.with_name(raw_file)
                    if raw.exists() and raw.stat().st_size!=len(ts)*meta['width']*meta['height']:raise ValueError('RAW字节与帧表长度不一致')
        expected_raw=self.validate_completed(captured,tick_rows,visions) if outcome=='completed' else set()
        stats['quality_warnings']=list(getattr(self,'quality_warnings',[]))
        stats['capture_rows']=len(captured);stats['frame_id_linkage_verified']=not stats['quality_warnings']
        stats['completed_evidence_verified']=outcome=='completed' and not stats['quality_warnings']
        stats['verified_raw_paths']=sorted(expected_raw)
        if persist:save_json(self.root/'data_verification.json',stats)
        return stats
    def package(self,outcome,*,inject_failure=False):
        self._verified_completed_raw=None
        if inject_failure:raise OSError('injected packaging failure for offline evidence-retention test')
        raw=self.raw_inventory()
        save_json(self.root/'raw_manifest.json',{'raw_files':raw,'state':'truth_at_archive_time',
            'release_allowed_only_after_completed_and_all_checks_and_zip_verified':not self.lightweight_capture,
            'post_delete_receipt':'local raw_cleanup_receipt.json, excluded from this pre-cleanup archive'})
        try:self.validate_small_data(outcome)
        except (KeyError,TypeError,ValueError,OSError) as exc:
            if outcome=='completed' and not isinstance(exc,IncompleteEvidence):raise IncompleteEvidence(str(exc)) from exc
            raise
        files=sorted(p for p in self.root.rglob('*') if p.is_file() and not (p.name.endswith(('.raw','.raw.tmp','.zip','.zip.tmp')) or p.name in ['raw_cleanup_receipt.json','archive_receipt.json','checksums.json']))
        checksums={p.relative_to(self.root).as_posix():sha_file(p) for p in files};save_json(self.root/'checksums.json',checksums);files.append(self.root/'checksums.json')
        folder=self.root.parent/'packages';folder.mkdir(exist_ok=True)
        tag='SHADOW' if self.mode in ['hardware','practice'] else 'REPLAY'
        target=folder/f'H_CB3_{self.run_id}_{self.band}_{tag}_{outcome}.zip';tmp=target.with_suffix('.zip.tmp')
        if target.exists():raise FileExistsError(target)
        with zipfile.ZipFile(tmp,'x',compression=zipfile.ZIP_DEFLATED,compresslevel=6) as z:
            for p in files:z.write(p,p.relative_to(self.root).as_posix())
        with zipfile.ZipFile(tmp) as z:
            if z.testzip() is not None:raise OSError('ZIP CRC failed')
            packed=json.loads(z.read('checksums.json'))
            if set(packed)|{'checksums.json'}!=set(z.namelist()):raise ValueError('ZIP file list mismatch')
            import hashlib
            for name,h in packed.items():
                if hashlib.sha256(z.read(name)).hexdigest()!=h:raise OSError('ZIP member hash mismatch: '+name)
            if outcome=='completed':self.validate_archived_records(z)
        os.replace(tmp,target);self.zip_path=target
        save_json(self.root/'archive_receipt.json',{'zip':str(target),'sha256':sha_file(target),'crc_and_member_hashes_verified':True})
        if outcome=='completed':
            self._verified_completed_raw={r['relative_path']:(r['bytes'],Path(r['path']).stat().st_mtime_ns) for r in raw}
        return target
    def validate_archived_records(self,z):
        import hashlib,io
        errors=[];details={}
        expected=getattr(self,'runtime_evidence',{})
        for name in ('robot_states.csv','ticks.csv','vision_frames.csv'):
            record=expected.get(name,{})
            try:
                data=z.read(name)
                reader=csv.DictReader(io.StringIO(data.decode('utf-8-sig'),newline=''));fields=reader.fieldnames;rows=list(reader)
                required_fields=list(ROBOT_STATE_COLUMNS) if name=='robot_states.csv' else list(self.ticks.fields if name=='ticks.csv' else self.vision.fields)
                if fields!=required_fields or not rows:raise IncompleteEvidence(name+' 核心数据表头损坏或无记录')
                actual=dict(rows=len(rows))
                if name=='robot_states.csv':
                    actual['sha256_file']=hashlib.sha256(data).hexdigest()
                    okay=record.get('rows')==len(rows) and record.get('sha256_file')==actual['sha256_file'] and fields==list(ROBOT_STATE_COLUMNS)
                else:
                    digest=hashlib.sha256()
                    for row in rows:digest.update((json.dumps([row[k] for k in record.get('fields',[])],ensure_ascii=False)+'\n').encode('utf-8'))
                    actual['sha256_cells']=digest.hexdigest()
                    okay=record.get('rows')==len(rows) and record.get('fields')==fields and record.get('sha256_cells')==digest.hexdigest()
                details[name]=dict(expected=record,actual=actual,verified=okay)
                if not okay:errors.append(f'{name}: expected={record}, actual={actual}')
            except (KeyError,ValueError,UnicodeError,csv.Error) as exc:
                raise IncompleteEvidence(f'{name}: 核心数据缺失或无法读取 {exc!r}') from exc
        if errors:
            save_json(self.root/'zip_runtime_verification.json',dict(verified=False,details=details,errors=errors))
            self.quality_check(False,'最终 ZIP 与独立运行期依据不符: '+'; '.join(errors))
    def release_raw(self,allowed):
        before=self.raw_inventory();removed=[];errors=[]
        current={r['relative_path']:(r['bytes'],Path(r['path']).stat().st_mtime_ns) for r in before}
        allowed=bool(allowed and self.zip_path and self.zip_path.is_file()
                     and self._verified_completed_raw is not None and current==self._verified_completed_raw)
        if allowed:
            for r in before:
                p=Path(r['path'])
                try:
                    if not p.resolve().is_relative_to(self.root.resolve()):raise ValueError('RAW path escaped run')
                    p.unlink();removed.append(r)
                except Exception as exc:errors.append({'path':str(p),'error':repr(exc)})
        receipt={'allowed':bool(allowed and self.zip_path),'removed':removed,'errors':errors,'remaining':self.raw_inventory(),'reason':'verified completed package' if allowed else 'abnormal/incomplete/unverified: retain RAW'}
        save_json(self.root/'raw_cleanup_receipt.json',receipt);return receipt
