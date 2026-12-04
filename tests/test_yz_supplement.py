"""Recorded-image equivalence and bounded synthetic SDK failure checks."""
from pathlib import Path
from types import SimpleNamespace
import importlib.util,math,subprocess,sys,tempfile,threading,time,unittest
import cv2,numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'tests')]
from h_group.common import StateCache,load_json,save_json,sha_file,clean
from h_group.hardware import HardwareSession,NominalMotionOwner
from h_group.h2_runtime import QueueArtifacts
from h_group.runner import Signals
from h_group.vision_backend.tracker import RetryC
from yz_fixtures import Cabinet
from test_yz_revision import C
OUT=ROOT/'validation/yz_revision';OUT.mkdir(parents=True,exist_ok=True)


class SupplementYZ(unittest.TestCase):
    def test_22_stopL_rejected_timeout_stale_and_known_idle(self):
        receipts=[]
        with tempfile.TemporaryDirectory(dir=OUT) as folder:
            for kind in ('rejected','timeout','stale','idle'):
                art=QueueArtifacts(Path(folder)/kind);signals=Signals();signals.cfg=load_json(ROOT/'configs/h_yz_config.json')
                signals.cfg['motion_evidence'].update(stop_feedback_deadline_s=.15,stop_feedback_poll_s=.008,stop_worker_join_s=.04)
                h=HardwareSession(load_json(ROOT/'configs/h_yz_site.json'),art,signals,StateCache(),lambda *_:None)
                device=Cabinet();owner=NominalMotionOwner(h.cache,signals,robot_factory=lambda:device,synthetic=True);owner.connect(require_control=True);h.robot=owner
                owner.workspace_guard=SimpleNamespace(pose=C,radius_m=.1,check=lambda _:None,close=lambda:None);owner.workspace_guard_healthy=lambda:True
                owner._H_motion_possible=kind!='idle';owner._H_manual_fast_stop=True
                owner.read_state();calls=[];release=threading.Event()
                original=device.control.stopL
                def api(a):
                    calls.append(a)
                    if kind=='rejected':return False
                    if kind=='timeout':release.wait(1.)
                    return original(a)
                device.control.stopL=api
                if kind=='stale':
                    cached=owner.read_state();owner.read_state=lambda:cached
                try:
                    if kind=='timeout':
                        h.start_stop_worker();signals.manual_stop();end=time.monotonic()+.3
                        while not calls and time.monotonic()<end:time.sleep(.001)
                        report=h.finish_stop();self.assertEqual(report['stop_request'],'worker_timeout');self.assertTrue(h._stop_worker.is_alive())
                        self.assertFalse(owner.motion_permitted);release.set();h._stop_worker.join(1.)
                    else:
                        signals.manual_stop();report=h.stop_motion()
                        self.assertEqual(calls,[] if kind=='idle' else [2.])
                        if kind=='rejected':self.assertEqual(report['stop_request'],'error')
                        if kind=='stale':self.assertIsNot(report['observed_stationary'],True)
                    self.assertFalse(owner.motion_permitted);self.assertTrue(signals.stop.is_set())
                    receipts.append(dict(case=kind,calls=calls,report=report,synthetic=True))
                finally:release.set();owner.disconnect()
        save_json(OUT/'stop_failure_receipt.json',receipts)

    def test_23_same_retained_images_E_pixels_validity_relocalization_and_throughput(self):
        name='src/h_group/vision_backend/tracker.py'
        original=subprocess.check_output(['git','show','30dab94958ccd3b4e667e34b5633420ddd90eff9:'+name],cwd=ROOT)
        self.assertEqual(original,(ROOT/name).read_bytes(),'E tracker source must remain unchanged')
        example=load_json(ROOT/'configs/h_replay_example.json');cap=cv2.VideoCapture(example['video']);cap.set(cv2.CAP_PROP_POS_FRAMES,example['start_index']);images=[]
        try:
            for _ in range(20):
                ok,frame=cap.read();self.assertTrue(ok,'retained image missing; no synthetic replacement');images.append(cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY))
        finally:cap.release()
        # A deliberately blank fault frame is labelled as injected, then the
        # same recorded images resume. It is not a scientific measurement.
        stream=images[:8]+[np.zeros_like(images[0])]+images[8:]
        with tempfile.TemporaryDirectory(dir=OUT) as folder:
            path=Path(folder)/'baseline_tracker.py';path.write_bytes(original)
            spec=importlib.util.spec_from_file_location('h_group.vision_backend._baseline_for_test',path);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
            outcomes=[]
            for cls in (module.RetryC,RetryC):
                tracker=cls();rows=[];timing=[]
                for i,frame in enumerate(stream):
                    start=time.perf_counter_ns();value=tracker.process(frame,i/100);timing.append((time.perf_counter_ns()-start)/1e6)
                    rows.append(clean({k:value.get(k) for k in ('valid','reason','marker_px','reference_marker_px','shift_px','relocalized')}))
                outcomes.append(dict(rows=rows,recognition_ms=timing))
            self.assertEqual(outcomes[0]['rows'],outcomes[1]['rows']);self.assertFalse(outcomes[1]['rows'][8]['valid'])
            self.assertTrue(any(r['valid'] for r in outcomes[1]['rows'][9:]))
        save_json(OUT/'E_same_images_receipt.json',dict(source=example['video'],frame_start=example['start_index'],recorded_frames=20,
            injected_blank_at=8,field_throughput='未实测；仅历史图像在本机处理耗时',tracker_sha256=sha_file(ROOT/name),pixel_and_validity_equal=True,baseline=outcomes[0],current=outcomes[1]))


if __name__=='__main__':unittest.main(verbosity=2)
