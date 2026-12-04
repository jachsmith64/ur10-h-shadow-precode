from __future__ import annotations
from dataclasses import asdict
from pathlib import Path
from types import SimpleNamespace
import csv,json,math,os,platform,threading,time,traceback
from queue import SimpleQueue,Empty
import cv2,numpy as np
from .common import ROOT,StateCache,FirstCause,CsvLog,load_json,save_json,resolve,sha_file,clean,finite
from .configuration import Request,Calibration,read_config,yz_lightweight_capture
from .artifacts import Artifacts, IncompleteEvidence, cleanup_temporary_raw
from .streams import LatestFrameSlot,LatestResult,VisionWorker
from .shadow import ShadowEngine
from .runtime_sources import PracticeSource,ReplaySource,OfflineRobotFeed
from .hardware import HardwareSession
from .reporting import render_report,distribution
from sj_pretest.config import AppConfig
from sj_pretest.acquisition import CaptureEngine
from sj_pretest.sources import FramePump
from sj_pretest.recorder import ROBOT_STATE_COLUMNS

class Signals:
    def __init__(self,notify=lambda *_:None):
        self.stop=threading.Event();self.causes=FirstCause();self.phase='created';self.cfg=None;self.art=None;self.notify=notify;self.pending_stop_events=SimpleQueue()
        self.warnings={};self.warning_lock=threading.RLock()
    def warn(self,code,*,actual=None,thresholds=None,units=None,count=1):
        with self.warning_lock:
            phase=actual.get('phase',self.phase) if isinstance(actual,dict) else self.phase
            key=(code,phase);now=time.perf_counter_ns()
            if key not in self.warnings:
                self.warnings[key]=dict(code=code,phase=phase,count=0,first_host_ns=now,units=units,thresholds=clean(thresholds))
                if self.art:self.art.event('quality_warning',code=code,phase=phase,actual=clean(actual),thresholds=clean(thresholds),units=units)
            row=self.warnings[key];row.update(count=row['count']+count,last_host_ns=now,last_actual=clean(actual))
            if self.art:
                summary=self.art.root/'stop_summary.json'
                if summary.exists():
                    data=load_json(summary);data['warnings']=self.warning_rows();save_json(summary,data)
        return row
    def warning_rows(self):
        with self.warning_lock:return [dict(r) for r in self.warnings.values()]
    def phase_to(self,phase):
        self.phase=phase;self.notify('phase',phase)
        if self.art:self.art.event('phase',phase=phase)
    def fail(self,module,code,**kw):
        last=self.art.last_tick if self.art else None
        if last:
            kw.setdefault('tick_no',last.get('tick_no'));kw.setdefault('frame_id',last.get('frame_id'))
        row=self.causes.set(module,code,**kw);row['phase']=self.phase;self.stop.set()
        if self.art and self.causes.first is row:self.art.freeze_trigger(row)
        self.pending_stop_events.put((row,self.causes.first is row))
        return row
    def flush_stop_events(self):
        while True:
            try:row,first=self.pending_stop_events.get_nowait()
            except Empty:break
            if first:
                try:self.art.freeze_trigger(row)
                except Exception:pass
            try:self.art.event('actual_stop_trigger',trigger=row,first=first)
            except Exception:pass
    def manual_stop(self):
        # UI stop must never wait on disk, camera, plotting, or a Control/IK lock.
        if self.stop.is_set():return
        self.manual_stop_requested_ns=time.perf_counter_ns()
        last=self.art.last_tick if self.art else None
        row=self.causes.set('operator','manual_stop',host_ns=self.manual_stop_requested_ns,
            tick_no=last.get('tick_no') if last else None,frame_id=last.get('frame_id') if last else None);row['phase']=self.phase
        self.stop.set();self.pending_stop_events.put((row,self.causes.first is row))
    def request_fault(self,module,code,**kw):
        row=self.causes.set(module,code,**kw);row['phase']=self.phase
        self.stop.set();self.pending_stop_events.put((row,self.causes.first is row));return row
    def check(self):
        if self.stop.is_set():raise InterruptedError('试次已请求停止')

def run_trial(request:Request,*,signals=None,confirm=lambda _:False,test_hooks=None):
    """The one task entry used by UI and CLI. Test injection is not a runtime setting."""
    hooks=test_hooks or {};signals=signals or Signals();defaults=load_json(ROOT/'configs/h_config.json')
    mode=request.mode;root=resolve(request.output_root or defaults['output_roots'].get(mode,'results/failed'))
    try:art=Artifacts(root,mode,request.band,asdict(request))
    except OSError as exc:
        art=Artifacts(ROOT/'results/recovery',mode,request.band,asdict(request))
        signals.causes.set('output','requested_root_unwritable',actual=str(root),error=repr(exc));signals.stop.set()
    signals.art=art;signals.cfg=defaults;art.warn=signals.warn
    slot=LatestFrameSlot();latest=LatestResult();cache=StateCache();vision=None;shadow=None;hardware=None;source=None;offline_log=None
    nominal={};stop_feedback={'stop_request':'not_connected','observed_stationary':'unknown'};cfg=defaults;outcome='failed';cleanup_errors=[];metrics=None
    try:
        signals.phase_to('precheck');cfg=read_config(request.config_path);signals.cfg=cfg
        art.lightweight_capture=cfg.get('experiment_plane')=='YZ' and not cfg.get('save_trial_raw',False)
        if mode not in ['hardware','replay','practice']:raise ValueError('运行方式只能hardware/replay/practice')
        if request.band not in ['standard','gentle']:raise ValueError('换向档只能standard/gentle')
        calpath=resolve(request.calibration_path or (cfg['calibration_file'] if mode=='hardware' else 'configs/h_offline_calibration.json'))
        calibration=Calibration(load_json(calpath))
        art.freeze('frozen_h_config.json',cfg);art.freeze('frozen_calibration.json',calibration.data)
        art.freeze('source_versions.json',{'H_version':'1.0.0-shadow-r4','C_candidate':'21f64981133a8f63ffdb45a7ccb105ba63b7abdb','C_stable_checkpoint_preserved':'a857ce87630bcb3d2bf92fe9ebe33a9e67ccba70','A_parent':'0039dd7d01b0cd3f547ea4e62abfdf4458fbd3b7','E_visual_source':'b7681e43c571e5cf532e425292ec259670c83840','source_manifest_sha256':sha_file(ROOT/'provenance/source_manifest.json'),'H_build_manifest_sha256':sha_file(ROOT/'provenance/h_build_manifest.json') if (ROOT/'provenance/h_build_manifest.json').exists() else None,'locked_blind_sim_verified':True,'runtime_source_sha256':{p.relative_to(ROOT).as_posix():sha_file(p) for p in sorted((ROOT/'src').rglob('*.py'))},'reference_bundle_sha256':cfg['controller']['reference_bundle_sha256']})
        art.freeze('locked_reference_validation.json',load_json(ROOT/'validation/locked_reference_validation.json'))
        art.freeze('environment.json',{'python':platform.python_version(),'python_executable':os.sys.executable,'platform':platform.platform(),'processor':platform.processor(),'cpu_count':os.cpu_count(),'numpy':np.__version__,'opencv':cv2.__version__,'opencv_thread_count':cv2.getNumThreads(),'replay_rate':cfg['replay_rate'],'host_time_basis':'perf_counter_ns for frame reception/result/ticks; exposure offset unmeasured'})
        signals.check()
        if mode=='hardware' and not request.capture_only:calibration.require_field('YZ' if cfg.get('experiment_plane')=='YZ' else None)
        art.event('calibration_status',valid=calibration.valid,reason=calibration.reason,id=calibration.id,kind=calibration.data.get('kind'))
        art.event('controller_baseline_status',status=cfg['controller']['baseline_status'],verified=True,physical_correction_implementation=False)
        def publish(packet,segment_id):
            art.capture.write(dict(run_id=art.run_id,segment_id=segment_id,phase=signals.phase,frame_id=packet.frame_id,frame_host_ns=packet.host_ns,camera_ts_raw=getattr(packet,'camera_timestamp_raw',None),source_frame_host_ns=getattr(packet,'source_host_ns',None)))
            slot.publish(packet,signals.phase)
        kwargs={}
        if hooks.get('tracker_factory'):kwargs['tracker_factory']=hooks['tracker_factory']
        vision=VisionWorker(slot,latest,calibration,art.vision,art.run_id,mode,signals.fail,state_cache=cache,batch_origin=cfg.get('batch_origin'),**kwargs);vision.start()
        shadow=ShadowEngine(cfg,latest,cache,signals,art);shadow.start()
        if mode=='hardware':
            site=load_json(resolve(cfg['site_file']));art.freeze('frozen_site_source.json',site)
            if cfg.get('experiment_plane')=='YZ':
                from .configuration import require_yz_binding
                require_yz_binding(cfg,site,calibration,label=str(request.config_path),motion=not request.capture_only)
            hardware=HardwareSession(site,art,signals,cache,publish);art.freeze('frozen_effective_site.json',hardware.config.to_dict())
            art.lightweight_capture=hardware.lightweight_capture
            hardware.data_workers=[vision.thread,shadow.thread]
            if list(hardware.config.camera.board_inner_corners)!=calibration.data['board_inner_corners'] or hardware.config.camera.square_mm!=calibration.data['square_mm']:raise ValueError('现场配置与标定/跟踪器的棋盘格规格不一致')
            hardware.reserve(hooks.get('session_gate_root'))
            hardware.open()
            if hooks.get('hardware_ready'):hooks['hardware_ready'](hardware,calibration)
            if cfg.get('experiment_plane')=='YZ':
                if not hasattr(hardware,'batch_origin'):
                    initial=hardware.robot.read_state();hardware.batch_origin=tuple(hardware.robot.check_start(initial.actual_tcp_pose).actual_tcp_pose)
                vision.batch_origin=hardware.batch_origin;hardware.robot.batch_origin_pose=hardware.batch_origin
                art.freeze('physical_batch_origin.json',dict(origin=hardware.batch_origin,source='fresh independent stationary TCP; never a home/approach command'))
            hardware.connection_check();signals.check()
            expected_reference=vision.new_reference();signals.phase_to('static_reference_baseline');hardware.capture('static_reference_baseline',duration=cfg['static_baseline_s'])
            if not request.capture_only:
                result=latest.latest()
                if (result is None or not result.get('valid') or not result.get('calibration_valid')
                    or cfg.get('experiment_plane')=='YZ' and not finite(result.get('error_z_um'))
                    or result['reference_id']!=expected_reference):raise ValueError('新静止参考尚未有效；未发送名义运动')
                if not hardware.camera_serial or calibration.data.get('camera_serial')!=hardware.camera_serial:raise ValueError('现场标定相机序列号与实际枚举设备不一致或无法读取；未发送运动')
                hardware.calibration_note=f'标定ID={calibration.id}，相机={hardware.camera_serial}，摆位={calibration.data["placement_id"]}，日期={calibration.data["date"]}。请确认现场未换摆位。'
                hardware.nominal_run(request.band,confirm);nominal=hardware.nominal
        else:
            signals.phase_to('offline_practice' if mode=='practice' else 'real_video_replay')
            if mode=='practice':source=PracticeSource(cfg['practice_seconds'],stop=signals.stop)
            else:
                if not request.replay_video or not request.replay_sidecar:raise ValueError('真实回放需要原录像及一对一帧号/时间sidecar')
                end=request.replay_end_index
                if cfg['replay_frame_limit']>0:end=min(end or 2**63,request.replay_start_index+int(cfg['replay_frame_limit']))
                source=ReplaySource(request.replay_video,request.replay_sidecar,start_index=request.replay_start_index,end_index=end,rate=cfg['replay_rate'],stop=signals.stop)
            if hooks.get('source_factory'):source=hooks['source_factory'](signals)
            art.freeze('input_source.json',source.meta)
            site=load_json(resolve(cfg['site_file']));site['mode']='dry_run' if mode=='practice' else 'replay';site['replay_source']=request.replay_video
            art.lightweight_capture=yz_lightweight_capture(cfg,site)
            core=AppConfig.from_dict(site,allow_no_raw=art.lightweight_capture)
            if art.lightweight_capture:core.camera.save_raw=False
            core.paths.output_root=str(art.root);core.camera.save_sample_images=False;core.dry_run.fps=source.actual_camera_fps
            art.freeze('frozen_effective_site.json',core.to_dict())
            offline_log=CsvLog(art.root/'offline_robot_samples.csv',ROBOT_STATE_COLUMNS)
            feed=OfflineRobotFeed(cache,offline_log,mode,request.replay_robot_log if mode=='replay' else None)
            with source:
                pump=FramePump(source);engine=CaptureEngine(core,pump,synthetic=mode=='practice')
                def on_frame(packet,frame,index):
                    feed.frame(packet,signals.phase);publish(packet,'offline_clip')
                    if hooks.get('on_frame'):hooks['on_frame'](index,signals)
                record=engine.capture_segment(art.root/'segments/offline_clip',segment_id='offline_clip',kind=mode,duration_s=source.duration_s+1.,
                    stop_requested=signals.stop.is_set,on_frame=on_frame,expected_replay_eof_frames=len(source.rows),metadata_extra={'input_mode':mode,'historical_pixel_source':mode=='replay','rate':cfg['replay_rate'],'no_motion_sent':True})
                art.event('segment_captured',**record.to_dict())
                if record.stopped_early:raise InterruptedError('离线任务被中止')
            offline_log.close()
            art.robot_evidence=dict(rows=offline_log.rows,sha256_file=sha_file(art.root/'offline_robot_samples.csv'),source='closed offline writer')
            offline_log=None
            # A historical log has no qd/current; values remain blank. Practice data explicitly simulated.
            (art.root/'robot_states.csv').write_bytes((art.root/'offline_robot_samples.csv').read_bytes())
            (art.root/'offline_robot_samples.csv').unlink()
        signals.check();outcome='completed'
    except BaseException as exc:
        if signals.causes.first is None:
            code='precheck_failed' if signals.phase=='precheck' else 'trial_exception'
            module='RTDE_or_workspace' if type(exc).__name__ in ['RobotError','RecorderError','WorkspaceAlarm'] else 'capture' if type(exc).__name__ in ['CaptureError','TimeoutError'] else 'pipeline'
            signals.fail(module,code,error=repr(exc))
        outcome='aborted' if signals.causes.first.get('module')=='operator' else 'failed'
        try:art.event('trial_exception',exception_original=repr(exc),traceback=traceback.format_exc())
        except Exception:pass
    finally:
        signals.phase='stopping'
        # Disable the nominal gate and request existing C controlled stop before closing workers/files.
        if hardware:
            try:stop_feedback=hardware.finish_stop()
            except Exception as exc:stop_feedback=dict(stop_request='error',stop_error=repr(exc),observed_stationary='unknown')
            nominal=hardware.nominal or nominal
            idle_without_api=(cfg.get('experiment_plane')=='YZ' and stop_feedback.get('stop_request')=='not_required_verified_idle'
                and stop_feedback.get('request_outcome')=='not_required' and stop_feedback.get('stop_required') is False and stop_feedback.get('release_allowed') is True)
            if stop_feedback['stop_request'] not in ('not_connected','no_robot_connected','returned_without_exception') and not idle_without_api:
                signals.fail('controlled_stop','stop_request_failed',error=stop_feedback.get('stop_error',stop_feedback['stop_request']))
                outcome='failed'
            if hardware.robot is not None and stop_feedback.get('observed_stationary') is not True:
                signals.fail('controlled_stop','stationary_not_confirmed',error=stop_feedback.get('feedback_error','缺少停止后的新鲜静止样本'))
                outcome='failed'
        try:
            if vision:vision.join()
        except Exception as exc:cleanup_errors.append({'stage':'vision_join','error':repr(exc)});signals.fail('cleanup','vision_join_failed',error=repr(exc));outcome='failed'
        try:
            if shadow:shadow.stop()
        except Exception as exc:cleanup_errors.append({'stage':'shadow_join','error':repr(exc)});signals.fail('cleanup','shadow_join_failed',error=repr(exc));outcome='failed'
        if offline_log:
            try:offline_log.close();(art.root/'robot_states.csv').write_bytes((art.root/'offline_robot_samples.csv').read_bytes())
            except Exception as exc:cleanup_errors.append({'stage':'offline_robot_log_close','error':repr(exc)})
        if hardware:
            try:cleanup_errors.extend(hardware.close())
            except Exception as exc:cleanup_errors.append({'stage':'hardware_close','error':repr(exc)})
        if cleanup_errors:
            signals.fail('cleanup','close_failure',error=json.dumps(cleanup_errors,ensure_ascii=False));outcome='failed'
        if signals.causes.first and outcome=='completed':outcome='failed'
        signals.flush_stop_events()
        try:partial=art.seal_blackbox(signals.causes.first,signals.phase)
        except Exception as exc:
            signals.fail('io','blackbox_write_failure',error=repr(exc));cleanup_errors.append({'stage':'blackbox_write','error':repr(exc)});partial={};outcome='failed'
        art.close_logs()
        art.runtime_evidence={'ticks.csv':dict(rows=art.ticks.rows,fields=list(art.ticks.fields),sha256_cells=art.ticks.digest.hexdigest()),
                              'vision_frames.csv':dict(rows=art.vision.rows,fields=list(art.vision.fields),sha256_cells=art.vision.digest.hexdigest()),
                              'robot_states.csv':dict(hardware.rtde_recording if hardware else getattr(art,'robot_evidence',{}))}
        if vision and vision.invalid_count:
            by_phase={}
            try:
                with (art.root/'vision_frames.csv').open(encoding='utf-8-sig') as f:
                    for row in csv.DictReader(f):
                        if row['valid']=='True':continue
                        item=by_phase.setdefault(row['phase'],dict(phase=row['phase'],invalid_count=0,first_frame_host_ns=row['frame_host_ns']))
                        item.update(invalid_count=item['invalid_count']+1,last_frame_host_ns=row['frame_host_ns'])
            except (KeyError,OSError,ValueError):by_phase={'unknown':dict(phase='unknown',invalid_count=vision.invalid_count)}
            for item in by_phase.values():signals.warn('vision_invalid_frames',actual=item,count=item['invalid_count'],units='frames and host ns')
        if art.io_errors:
            signals.fail('io','log_write_or_close_failure',error=str(art.io_errors));outcome='failed'
        if vision:
            for name,image in [('reference_sample.png',vision.first_image),('last_sample.png',vision.last_image)]:
                if image is not None:
                    try:cv2.imencode('.png',image)[1].tofile(str(art.root/name))
                    except Exception as exc:cleanup_errors.append({'stage':'sample_image','error':repr(exc)});signals.fail('io','sample_write_failed',error=repr(exc));outcome='failed'
        # Plotting/compression only after capture, shadow clock and recognition have stopped.
        try:metrics=render_report(art.root,cfg,nominal)
        except Exception as exc:
            cleanup_errors.append({'stage':'report','error':repr(exc)});signals.fail('report','processing_failed',error=repr(exc));outcome='failed'
        signals.flush_stop_events()
        if metrics and metrics.get('shadow_timing',{}).get('capture_missed_ticks',0):
            signals.warn('shadow_clock_late',actual=dict(metrics['shadow_timing'],phase='capture_period'),thresholds={'nominal_ms':cfg['tick_period_s']*1000,'missed_ticks':0},units='ms and ticks')
        now=time.perf_counter_ns();state=dict(cache.latest());stamp=state.get('host_ns')
        summary={'run_id':art.run_id,'mode':mode,'control_mode':'SHADOW','band':request.band,'capture_only':request.capture_only,'outcome':outcome,'correction_sent':False,
            'warnings':signals.warning_rows(),
            'generated_records':{'ordinary_ticks':shadow.tick_no if shadow else 0,'vision_results':vision.seq if vision else 0,
                                 'rtde_recording':hardware.rtde_recording if hardware else None,
                                 'logs':{p.path.name:{'rows':p.rows,'sha256_cells':p.digest.hexdigest()} for p in (art.ticks,art.vision)}},
            'source_versions_file':'source_versions.json','first_trigger':signals.causes.first,'additional_reasons':signals.causes.others,
            'trigger_boundary_tick':{k:partial.get(k) for k in ['tick_no','frame_id','tick_read_ns','row_kind']},
            'latest_readable_RTDE_state':state or 'unknown','latest_RTDE_age_ms_at_summary':(now-int(stamp))/1e6 if stamp else None,
            'controlled_stop_feedback':stop_feedback,'raw_flush_times':hardware.raw_flush_times if hardware else [],
            'cleanup_errors':cleanup_errors,'io_errors':art.io_errors,'configuration_hashes':art.frozen_files,
            'trajectory_file':'trajectory.json' if (art.root/'trajectory.json').exists() else None,'nominal_motion_timing':nominal or 'unknown',
            'first_valid_vision':vision.first_valid if vision else None,'first_distinct_valid_frame_pair':shadow.first_pair if shadow else None,
            'per_reference_first_valid':vision.reference_records if vision else [],'per_reference_first_valid_pair':shadow.first_pairs_by_reference if shadow else {},
            'capture_and_slot_counts':slot.stats(),'vision_invalid_count':vision.invalid_count if vision else 0,'shadow_counters':dict(shadow.counters) if shadow else {},
            'would_inhibit_is_observation_only':True,'baseline_verified':bool(cfg['controller']['baseline_verified']),'baseline_missing_files':[],
            'initialization_ms':distribution(vision.initializations) if vision else {'n':0},'regular_recognition_ms':distribution(vision.regular_ms) if vision else {'n':0},
            'frame_age_ms':distribution(shadow.frame_ages) if shadow else {'n':0},
            'tick_csv_write_ms':distribution(shadow.tick_csv_write_ms) if shadow else {'n':0},'metrics_file':'metrics.json' if metrics else None,
            'RAW_state_at_pack':art.raw_inventory(),'result_directory':str(art.root),'package_naming':'H_CB3_<run_id>_<band>_<SHADOW_or_REPLAY>_<outcome>.zip',
            'limits':'Host age is not exposure-to-actuation latency. Python finally cannot guarantee a ZIP after power loss or process hard kill.'}
        save_json(art.root/'stop_summary.json',summary)
        (art.root/'RUN_README.md').write_text(f'# H V1 {mode} / SHADOW\n\nOutcome: {outcome}. correction_sent=false.\n\nStart with stop_summary.json, then blackbox_ticks.csv, ticks.csv, vision_frames.csv, capture_frames.csv, robot_states.csv, events.jsonl.\n\nFrozen calibration: {calibration.id if "calibration" in locals() else "unknown"}. Offline calibration is NOT field metrology. Missing values are empty, never zero-filled.\n\nRAW state in this archive is truth at packaging. Actual release, if allowed, is in the local raw_cleanup_receipt.json.\n',encoding='utf-8')
        try:
            signals.notify('phase','packaging');path=art.package(outcome,inject_failure=hooks.get('package_failure',False))
            allowed=outcome=='completed' and not cleanup_errors and not signals.warning_rows() and cfg['release_raw_on_verified_completion'] and not art.io_errors
            result={'outcome':outcome,'directory':str(art.root),'zip':str(path),'run_id':art.run_id,'warnings':signals.warning_rows()}
            if not art.lightweight_capture:result['raw_cleanup']=art.release_raw(allowed)
        except Exception as exc:
            code='completed_evidence_incomplete' if isinstance(exc,IncompleteEvidence) else 'packaging_or_verification_failed'
            signals.fail('archive',code,error=repr(exc));summary.update(outcome='failed',warnings=signals.warning_rows(),first_trigger=signals.causes.first,additional_reasons=signals.causes.others,archive_error=repr(exc),RAW_state_at_pack=art.raw_inventory())
            signals.flush_stop_events()
            save_json(art.root/'stop_summary.json',summary)
            path=None
            if isinstance(exc,IncompleteEvidence):
                readme=art.root/'RUN_README.md'
                readme.write_text(readme.read_text(encoding='utf-8').replace('Outcome: completed.', 'Outcome: failed. See stop_summary.json for missing evidence.'),encoding='utf-8')
                try:path=art.package('failed')
                except Exception as pack_exc:
                    summary['failure_archive_error']=repr(pack_exc)
                    save_json(art.root/'stop_summary.json',summary)
            result={'outcome':'failed','directory':str(art.root),'zip':str(path) if path else None,
                    'archive_error':repr(exc),'run_id':art.run_id}
            if not art.lightweight_capture:result['raw_cleanup']=art.release_raw(False)
        finally:
            if art.lightweight_capture:
                evidence_saved=not art.io_errors and bool(metrics) and not any(error['stage'] in (
                    'vision_join','shadow_join','offline_robot_log_close','blackbox_write','sample_image','RTDE recorder')
                    for error in cleanup_errors)
                essential=('ticks.csv','vision_frames.csv','robot_states.csv','metrics.json','stop_summary.json','reversal.png','events.jsonl')
                evidence_saved=evidence_saved and all((art.root/name).is_file() for name in essential)
                if evidence_saved and art.raw_inventory():
                    try:art.validate_small_data('failed',persist=False)
                    except (KeyError,ValueError,OSError):evidence_saved=False
                receipt=cleanup_temporary_raw(art.root,evidence_saved=evidence_saved)
                if 'result' in locals():result['raw_cleanup']=receipt
        signals.phase='finished';signals.notify('finished',result)
    return result
