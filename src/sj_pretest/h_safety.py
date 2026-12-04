"""H YZ safety profile; legacy callers retain their original defaults."""
from dataclasses import dataclass
import math,threading
from collections import deque


@dataclass(frozen=True)
class YZSafety:
    plane: str='YZ'
    radius_m: float=.100
    path_margin_m: float=.001
    tcp_ceiling_mm_s: float=150.
    consecutive_samples: int=4
    max_adjacent_gap_s: float=.0121
    max_stale_s: float=.300
    snapshot_retry_s: float=.240
    send_snapshot_retry_s: float=.240
    coverage_window_s: float=.500
    coverage_max_missing_fraction: float=.25
    fast_stop_deceleration_m_s2: float=2.
    normal_displacement_m: float=.001
    maximum_displacement_m: float=.005
    camera_serial: str='DA8770877'


def yz_profile(cfg):return YZSafety() if cfg and cfg.get('experiment_plane')=='YZ' else None

class ConsecutiveTCPSpeed:
    """Unique cabinet samples, 3-D rate. Never differentiate speed for protection."""
    def __init__(self,profile=YZSafety()):
        self.profile=profile;self.lock=threading.Lock();self.last_stamp=None;self.last_new_host=None
        self.count=0;self.events=deque(maxlen=1024);self.last_event=None
        self.unique_samples=0;self.duplicates=0;self.gaps=0;self.evicted_events=0;self.interval_sum=0.;self.interval_min=None;self.interval_max=None
        self.coverage=deque();self.coverage_windows=deque(maxlen=8);self.bad_coverage_windows=0
        self.coverage_warnings=deque(maxlen=128);self.coverage_warning_count=0
    def add(self,state,now_ns):
        p=self.profile;stamp=state.robot_timestamp_s;speed=state.actual_tcp_speed
        with self.lock:
            if stamp is None or not math.isfinite(stamp) or speed is None or len(speed)!=6 or not all(math.isfinite(v) for v in speed):
                raise ValueError(f'柜时戳或TCP速度无效：时戳={stamp} s，TCP速度={speed}')
            if not 0<=now_ns-state.host_ns<=p.max_stale_s*1e9:
                raise ValueError(f'TCP反馈陈旧或来自未来：帧龄{(now_ns-state.host_ns)/1e6:.3f} ms，允许0–{p.max_stale_s*1000:g} ms')
            if self.last_stamp is not None and stamp<self.last_stamp:
                raise ValueError(f'柜时戳倒退：实测{stamp} s，上次{self.last_stamp} s')
            if self.last_new_host is not None and now_ns-self.last_new_host>p.max_stale_s*1e9:
                raise ValueError(f'相邻新柜帧接收间隔{(now_ns-self.last_new_host)/1e6:.3f} ms，超过{p.max_stale_s*1000:g} ms新鲜度上限')
            if stamp==self.last_stamp:
                self.duplicates+=1
                if now_ns-self.last_new_host>p.max_stale_s*1e9:
                    raise ValueError(f'柜时戳{stamp} s未前进：已等待{(now_ns-self.last_new_host)/1e6:.3f} ms，上限{p.max_stale_s*1000:g} ms')
                return False
            gap=None if self.last_stamp is None else stamp-self.last_stamp
            previous_count=self.count
            if gap is not None:
                self.interval_sum+=gap;self.interval_min=gap if self.interval_min is None else min(self.interval_min,gap);self.interval_max=gap if self.interval_max is None else max(self.interval_max,gap)
                if gap>p.max_adjacent_gap_s:self.count=0;self.gaps+=1
            rate=1000*math.hypot(*speed[:3]);self.count=self.count+1 if rate>p.tcp_ceiling_mm_s else 0;self.unique_samples+=1
            self.last_stamp=stamp;self.last_new_host=now_ns
            event=dict(host_ns=state.host_ns,received_ns=now_ns,robot_timestamp_s=stamp,rate_mm_s=rate,count=self.count,
                gap_s=gap,threshold_mm_s=p.tcp_ceiling_mm_s,trigger=self.count>=p.consecutive_samples)
            self.last_event=event
            if gap is not None:
                self.coverage.append((stamp,gap,max(0,round(gap/.008)-1)))
                span=stamp-(self.coverage[0][0]-self.coverage[0][1]);missing=sum(r[2] for r in self.coverage)
                fraction=missing/(missing+len(self.coverage))
                if span>=p.coverage_window_s-1e-9:
                    bad=fraction>p.coverage_max_missing_fraction
                    self.bad_coverage_windows=self.bad_coverage_windows+1 if bad else 0
                    window=dict(start_s=stamp-span,end_s=stamp,span_s=span,missing_samples=missing,
                        received_intervals=len(self.coverage),missing_fraction=fraction,bad=bad,consecutive_bad_windows=self.bad_coverage_windows)
                    self.coverage_windows.append(window);self.coverage.clear()
                    if bad:
                        self.coverage_warning_count+=1
                        self.coverage_warnings.append(dict(window,host_ns=state.host_ns,warning_index=self.coverage_warning_count))
            if rate>p.tcp_ceiling_mm_s or previous_count>0 or gap is not None and gap>p.max_adjacent_gap_s:
                if len(self.events)==self.events.maxlen:self.evicted_events+=1
                self.events.append(event)
            return event['trigger']
    def drain(self):
        with self.lock:rows=list(self.events);self.events.clear();return rows
    def drain_coverage_warnings(self):
        with self.lock:rows=list(self.coverage_warnings);self.coverage_warnings.clear();return rows
    def statistics(self):
        with self.lock:return dict(unique_samples=self.unique_samples,duplicate_reads=self.duplicates,gaps=self.gaps,evicted_diagnostic_events=self.evicted_events,
            cabinet_interval_min_s=self.interval_min,cabinet_interval_max_s=self.interval_max,
            cabinet_interval_mean_s=self.interval_sum/(self.unique_samples-1) if self.unique_samples>1 else None,last_event=self.last_event,
            coverage_windows=list(self.coverage_windows),consecutive_bad_coverage_windows=self.bad_coverage_windows,
            coverage_warning_count=self.coverage_warning_count)
