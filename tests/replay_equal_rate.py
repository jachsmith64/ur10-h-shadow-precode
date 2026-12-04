"""Predecode the original 371 frames, then deliver on their original time axis.

Run through run_offline_acceptance.py equal_replay (SDK and network blocked).
No tracking substitute or controller parameter changes are used here.
"""
import hashlib,json,sys,time
from pathlib import Path
from types import SimpleNamespace
import cv2
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT)]
from h_group.common import load_json,save_json
from h_group.configuration import Request,read_config
from h_group.runtime_sources import ReplaySource
from h_group.runner import run_trial
from h_group.reporting import read_csv,distribution

class PredecodedReplay(ReplaySource):
    def __init__(self,*a,**kw):
        super().__init__(*a,**kw);begin=time.perf_counter();self.images=[];digest=hashlib.sha256()
        super().__enter__()
        try:
            for row in self.rows:
                ok,bgr=self.cap.read()
                if not ok:raise RuntimeError('original frame decode failed; no substitution permitted')
                image=cv2.cvtColor(bgr,cv2.COLOR_BGR2GRAY);image.flags.writeable=False
                self.images.append(image);digest.update(image.tobytes())
        finally:super().__exit__()
        self.meta.update(predecoded=True,predecode_s=time.perf_counter()-begin,decoded_image_bytes=sum(i.nbytes for i in self.images),
                         ordered_mono8_pixels_sha256=digest.hexdigest(),timing_method='original sidecar deadlines after all selected images decoded; no frame dropping')
    def __enter__(self):return self
    def __exit__(self,*_):pass
    def __iter__(self):
        base=time.perf_counter_ns()+20_000_000;first=int(self.rows[0]['host_ns'])
        for row,image in zip(self.rows,self.images):
            due=base+round((int(row['host_ns'])-first)/self.rate)
            while True:
                wait=(due-time.perf_counter_ns())/1e9
                if wait<=0:break
                if self.stop.wait(min(wait,.005)):return
            if self.stop.is_set():return
            raw=row.get('camera_timestamp_raw')
            yield SimpleNamespace(frame=image,frame_id=int(row['frame_id']),host_ns=time.perf_counter_ns(),source_host_ns=int(row['host_ns']),
                                  camera_timestamp_raw=int(raw) if raw and raw.isdigit() else None)

def main():
    example=load_json(ROOT/'configs/h_replay_example.json');cfg=read_config(ROOT/'configs/h_config.json')
    def factory(signals):
        return PredecodedReplay(example['video'],example['sidecar'],start_index=example['start_index'],end_index=example['end_index_exclusive'],rate=cfg['replay_rate'],stop=signals.stop)
    result=run_trial(Request(mode='replay',replay_video=example['video'],replay_sidecar=example['sidecar'],replay_robot_log=example['robot_log'],
                            replay_start_index=example['start_index'],replay_end_index=example['end_index_exclusive'],output_root=str(ROOT/'validation/r2/equal_replay_runs')),
                     test_hooks={'source_factory':factory})
    assert result['outcome']=='completed',result
    root=Path(result['directory']);capture=read_csv(root/'capture_frames.csv');ticks=read_csv(root/'ticks.csv');vision=read_csv(root/'vision_frames.csv')
    metrics=load_json(root/'metrics.json');summary=load_json(root/'stop_summary.json')
    a,b=int(capture[0]['frame_host_ns']),int(capture[-1]['frame_host_ns'])
    active=[r for r in ticks if r['row_kind']=='tick' and a<=int(r['tick_start_ns'])<=b]
    historical=(int(capture[-1]['source_frame_host_ns'])-int(capture[0]['source_frame_host_ns']))/1e9
    actual=(b-a)/1e9
    source=load_json(root/'input_source.json')
    import csv
    with Path(example['sidecar']).open(encoding='utf-8-sig') as f:original=list(csv.DictReader(f))[example['start_index']:example['end_index_exclusive']]
    identities=[(r['frame_id'],r['source_frame_host_ns'],r['camera_ts_raw']) for r in capture]
    expected=[(r['frame_id'],r['host_ns'],r.get('camera_timestamp_raw','')) for r in original]
    assert identities==expected and len(capture)==371
    record=dict(result=result,predecoded=True,source=source,actual_parameters=cfg,environment=load_json(root/'environment.json'),
        historical_span_s=historical,actual_host_span_s=actual,requested_rate=cfg['replay_rate'],actual_rate=historical/actual,
        delivered_fps=(len(capture)-1)/actual,historical_fps=(len(capture)-1)/historical,
        frame_id_source_host_camera_fields_identical=True,
        source_order_sha256=hashlib.sha256(json.dumps(identities).encode()).hexdigest(),
        delivery_lateness_relative_to_first_ms=distribution([(int(r['frame_host_ns'])-a-(int(r['source_frame_host_ns'])-int(capture[0]['source_frame_host_ns']))/cfg['replay_rate'])/1e6 for r in capture]),
        capture_tick_count=len(active),repeated_result_ticks=sum(r['repeat_frame']=='True' for r in active),
        same_actual_capture_period_timing=metrics['shadow_timing'],slot_counts=summary['capture_and_slot_counts'],
        eight_tick_resets=metrics['shadow_timing']['sfc_eight_tick_resets'],reversal_window=metrics['reversal_window_y'],
        scientific_limits='Historical pixels and RTDE; offline calibration. Host scheduling measured, not guaranteed hard real time or exposure latency. No actual robot or stationary hardware capture.')
    save_json(ROOT/'validation/r2/equal_replay.json',record)
    print(json.dumps({k:record[k] for k in ['historical_span_s','actual_host_span_s','requested_rate','actual_rate','delivered_fps','capture_tick_count','repeated_result_ticks']},indent=2))
    print(metrics['shadow_timing']['capture_tick_interval_ms'])

if __name__=='__main__':main()
