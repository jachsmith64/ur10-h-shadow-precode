from __future__ import annotations
import bisect,csv,json,math,time
from pathlib import Path
from types import SimpleNamespace
import cv2,numpy as np
from .common import finite,sha_file

class ReplaySource:
    def __init__(self,video,sidecar,*,start_index=0,end_index=None,rate=1.,stop=None):
        self.video=Path(video);self.sidecar=Path(sidecar);self.rate=rate;self.stop=stop
        with self.sidecar.open(encoding='utf-8-sig') as f:all_rows=list(csv.DictReader(f))
        self.start_index=int(start_index);self.rows=all_rows[start_index:end_index]
        if len(self.rows)<2:raise ValueError('回放至少需要两帧及一对一sidecar')
        ids=[int(r['frame_id']) for r in self.rows];hosts=[int(r['host_ns']) for r in self.rows]
        if any(b<=a for a,b in zip(ids,ids[1:])) or any(b<=a for a,b in zip(hosts,hosts[1:])):raise ValueError('回放sidecar帧号/时间不递增')
        self.duration_s=(hosts[-1]-hosts[0])/1e9/rate;self.actual_camera_fps=(ids[-1]-ids[0])/self.duration_s
        self.actual_camera_fps_source='historical_sidecar_frame_span_with_requested_replay_rate';self.cap=None
        self.meta={'kind':'real_MJPG_replay','video':str(self.video),'video_bytes':self.video.stat().st_size,'sidecar':str(self.sidecar),'sidecar_sha256':sha_file(self.sidecar),'source_start_index':start_index,'selected_frame_count':len(self.rows),'rate':rate,'historical_time_units':'host_ns in nanoseconds','frame_host_ns_basis':'new host monotonic publication after video decode, not historical exposure','encoding':'existing MJPG; decoding only, never source recompression'}
    def __enter__(self):
        self.cap=cv2.VideoCapture(str(self.video))
        if not self.cap.isOpened():raise ValueError('录像打不开')
        self.cap.set(cv2.CAP_PROP_POS_FRAMES,self.start_index);return self
    def __exit__(self,*_):
        if self.cap is not None:self.cap.release();self.cap=None
    def __iter__(self):
        base=time.perf_counter_ns()+20_000_000;first=int(self.rows[0]['host_ns'])
        for r in self.rows:
            if self.stop is not None and self.stop.is_set():return
            ok,bgr=self.cap.read()
            if not ok:raise RuntimeError('真实录像解码失败，禁止补造帧')
            image=cv2.cvtColor(bgr,cv2.COLOR_BGR2GRAY)
            due=base+int((int(r['host_ns'])-first)/self.rate)
            while time.perf_counter_ns()<due:
                remain=(due-time.perf_counter_ns())/1e9
                if self.stop is not None and self.stop.wait(min(.005,max(0,remain))):return
                if self.stop is None:time.sleep(min(.005,max(0,remain)))
            raw=r.get('camera_timestamp_raw')
            yield SimpleNamespace(frame=image,frame_id=int(r['frame_id']),host_ns=time.perf_counter_ns(),camera_timestamp_raw=int(raw) if raw and raw.isdigit() else None,source_host_ns=int(r['host_ns']))

class PracticeSource:
    """Small workflow-only checkerboard clip, no noise matrix or physical model."""
    def __init__(self,seconds=2.4,fps=30.,stop=None):
        self.n=max(2,int(seconds*fps));self.fps=fps;self.stop=stop;self.duration_s=(self.n-1)/fps;self.actual_camera_fps=fps;self.actual_camera_fps_source='explicit_simulated_workflow_clock_30Hz'
        self.rows=[None]*self.n;self.meta={'kind':'synthetic_checkerboard_workflow_only','fps':fps,'frames':self.n,'physical_research_result':False,'simulated_rtde_current':True}
        image=np.full((420,560),190,np.uint8)
        for r in range(9):
            for c in range(12):image[70+r*25:70+(r+1)*25,110+c*25:110+(c+1)*25]=20 if (r+c)%2==0 else 235
        self.image=image
    def __enter__(self):return self
    def __exit__(self,*_):pass
    def __iter__(self):
        base=time.perf_counter_ns()+20_000_000
        for i in range(self.n):
            due=base+int(i/self.fps*1e9)
            if self.stop is not None and self.stop.wait(max(0,(due-time.perf_counter_ns())/1e9)):return
            t=i/self.fps;dx=.5*t;dy=.15*math.sin(2*math.pi*.5*t)
            image=cv2.warpAffine(self.image,np.array([[1,0,dx],[0,1,dy]],np.float32),(560,420),borderMode=cv2.BORDER_REPLICATE)
            yield SimpleNamespace(frame=image,frame_id=i+1,host_ns=time.perf_counter_ns(),camera_timestamp_raw=None,source_host_ns=None)

class OfflineRobotFeed:
    def __init__(self,cache,writer,mode,robot_log=None):
        self.cache=cache;self.writer=writer;self.mode=mode;self.records=[];self.times=[];self.last=None
        if robot_log:
            with Path(robot_log).open(encoding='utf-8-sig') as f:
                for line in f:
                    try:r=json.loads(line)
                    except ValueError:continue
                    if r.get('kind')=='ROBOT':self.records.append(r)
            self.records.sort(key=lambda r:r['host_ns']);self.times=[int(r['host_ns']) for r in self.records]
    def frame(self,pkt,phase):
        raw={}
        if self.records and pkt.source_host_ns is not None:
            k=bisect.bisect_left(self.times,pkt.source_host_ns);choices=[i for i in [k-1,k] if 0<=i<len(self.times)];k=min(choices,key=lambda i:abs(self.times[i]-pkt.source_host_ns));raw=self.records[k]
            if abs(int(raw['host_ns'])-pkt.source_host_ns)>20_000_000:raw={}
        sim=self.mode=='practice'
        q=raw.get('actual_q_rad') or ([.2,-2.9,2.5,-2.3,-.3,-1.9] if sim else None)
        speed=raw.get('actual_tcp_speed')
        if sim:
            elapsed=(pkt.frame_id-1)/30.;speed=[.005 if elapsed<1.2 else -.005,0,0,0,0,0]
        row=dict(host_ns=pkt.host_ns,robot_timestamp_s=raw.get('robot_timestamp_s'),event_id='offline_clip',stage=phase,synthetic=int(sim),robot_mode=raw.get('robot_mode'),safety_mode=raw.get('safety_mode'),runtime_state=raw.get('runtime_state'),speed_scaling=raw.get('speed_scaling'),robot_status_bits=raw.get('robot_status_bits'),safety_status_bits=raw.get('safety_status_bits'))
        for i in range(6):
            row[f'actual_q_J{i+1}_deg']=math.degrees(q[i]) if q else None
            row[f'actual_qd_J{i+1}_rad_s']=0. if sim else None
            row[f'actual_current_J{i+1}_a']=float(i+1)*.1 if sim else None
        for i,a in enumerate(['x','y','z','rx','ry','rz']):
            row['actual_tcp_speed_'+a]=speed[i] if speed else None
            for prefix in ['actual_tcp','target_tcp']:
                values=raw.get(prefix+'_pose');row[prefix+'_'+a]=values[i] if values else None
        self.writer.write(row)
        snapshot=dict(row,q_rad=tuple(q) if q else None,tcp_offset=(0.,)*6 if sim else None,
            source='simulated_RTDE_including_current_workflow_only' if sim else 'historical_A_RTDE_no_qd_or_current_fields',source_host_ns=raw.get('host_ns'))
        self.cache.publish(snapshot);self.last=snapshot
