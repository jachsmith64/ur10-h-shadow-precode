from pathlib import Path
from types import SimpleNamespace
import ast,csv,json,sys,tempfile,threading,time,unittest
from unittest.mock import patch
import cv2,numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src'));sys.path.insert(0,str(ROOT/'tests'))
from test_h_core import FakeUR,DummyArtifacts
from h_group.common import StateCache,load_json,save_json,CsvLog
from h_group.configuration import Request,read_config
from h_group.hardware import NominalMotionOwner,HardwareSession
from h_group.runner import Signals,run_trial
from h_group.streams import LatestResult
from h_group.shadow import ShadowEngine
from sj_pretest.workspace_guard import TCPWorkspaceGuard

class ExtraTests(unittest.TestCase):
    def test_real_E_tracking_source_equivalence_on_real_video(self):
        from h_group.vision_backend import tracker as h
        source=(ROOT/'provenance/E_tracker_original/algorithms.py').read_text(encoding='utf-8-sig');tree=ast.parse(source)
        pieces=[]
        for n in tree.body:
            if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='DEFAULT' for t in n.targets):pieces.append(ast.get_source_segment(source,n))
            if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name in ['ordered','bad','Base','TemplateIC']:pieces.append(ast.get_source_segment(source,n))
        ns={'np':np,'cv2':cv2,'old':h.old};exec('\n\n'.join(pieces),ns)
        retry=(ROOT/'provenance/E_tracker_original/real_v2.py').read_text(encoding='utf-8-sig');node=next(n for n in ast.parse(retry).body if isinstance(n,ast.ClassDef) and n.name=='RetryMixin')
        ns['frozen']=SimpleNamespace(bad=ns['bad']);exec(ast.get_source_segment(retry,node)+'\nclass RetryC(RetryMixin,TemplateIC): pass',ns)
        a=h.RetryC();b=ns['RetryC']();clip=load_json(ROOT/'configs/h_replay_example.json');cap=cv2.VideoCapture(clip['video']);cap.set(cv2.CAP_PROP_POS_FRAMES,clip['start_index']);maxerr=0.;count=0
        try:
            for i in range(12):
                ok,img=cap.read();self.assertTrue(ok);gray=cv2.cvtColor(img,cv2.COLOR_BGR2GRAY)
                aa=a.process(gray,i*.008);bb=b.process(gray,i*.008);self.assertEqual(aa['valid'],bb['valid']);self.assertEqual(aa['reason'],bb['reason']);self.assertEqual(aa.get('relocalized'),bb.get('relocalized'))
                np.testing.assert_allclose(aa['shift_px'],bb['shift_px'],rtol=0,atol=0,equal_nan=True);np.testing.assert_allclose(aa['shift_mm'],bb['shift_mm'],rtol=0,atol=0,equal_nan=True);count+=1
        finally:cap.release()
        save_json(ROOT/'validation/E_tracker_equivalence.json',{'frames':count,'source':'real A B05/E R3 video','exact_equal':True,'scope':'H namespaced extracted TemplateIC+RetryC versus source AST definitions with same isolated detector; no old pipeline imports'})
    def test_C_guard_fault_still_stops_with_empty_vision(self):
        for condition in ['workspace','RTDE']:
            cache=StateCache();signals=Signals();ur=FakeUR();owner=NominalMotionOwner(cache,signals,robot_factory=lambda:ur);owner.connect(require_control=True)
            with tempfile.TemporaryDirectory(dir=ROOT/'validation') as td:
                d=Path(td);save_json(d/'tcp_guard_reference.json',{'robot_ip':'TEST','tcp_pose_m_rotvec_rad':[0,0,.5,0,0,0]})
                guard=TCPWorkspaceGuard(d,robot_ip='TEST');guard.open_trace(d);owner.workspace_guard=guard;guard.on_trip=owner._workspace_trip;owner._guard_on_trip=lambda reason:signals.fail('C_guard',condition,error=reason)
                ShadowEngine(read_config(ROOT/'configs/h_config.json'),LatestResult(),cache,signals,DummyArtifacts()).evaluate(None,{},time.perf_counter_ns());self.assertFalse(signals.stop.is_set())
                if condition=='workspace':
                    old=ur.read_state
                    def outside():r=old();r['actual_tcp_pose'][0]=.03;return r
                    ur.read_state=outside
                else:
                    def disconnected():raise RuntimeError('injected RTDE disconnect')
                    ur.read_state=disconnected
                owner._workspace_monitor();self.assertTrue(signals.stop.is_set());self.assertTrue(guard.latched);self.assertIn('stopL',[x[0] for x in ur.control.calls])
                guard.close()
    def test_stop_API_error_still_records_feedback(self):
        cache=StateCache();signals=Signals();signals.cfg=read_config(ROOT/'configs/h_config.json')
        session=HardwareSession(load_json(ROOT/'configs/h_site.json'),SimpleNamespace(root=ROOT/'validation'),signals,cache,lambda *_:None)
        class BadStop:
            def controller_idle(self):return True
            def workspace_guard_healthy(self):return True
            def stop(self):raise RuntimeError('injected stop API failure')
            def read_state(self):
                stamp=time.perf_counter_ns()
                row={'host_ns':stamp,'robot_timestamp_s':stamp/1e9,'safety_mode':1}
                return SimpleNamespace(**row,actual_tcp_pose=[0,0,.5,0,0,0],actual_q_deg=[0.]*6,actual_tcp_speed=[0.]*6,actual_qd_rad_s=[0.]*6,to_row=lambda:row)
        session.robot=BadStop();r=session.stop_motion();self.assertEqual(r['stop_request'],'error');self.assertTrue(r['observed_stationary']);self.assertIn('injected stop API failure',r['stop_error'])
    def test_transient_tick_write_failure_keeps_first_cause_and_RAW(self):
        path=ROOT/'validation/config_write_failure.json';cfg=load_json(ROOT/'configs/h_config.json');cfg['practice_seconds']=1.5;save_json(path,cfg);original=CsvLog.write;count=[0]
        def write(log,row):
            if log.path.name=='ticks.csv':
                count[0]+=1
                if count[0]==35:raise OSError('injected tick disk write failure')
            return original(log,row)
        with patch.object(CsvLog,'write',write):r=run_trial(Request(config_path=str(path),output_root=str(ROOT/'validation/runs/write_failure')))
        summary=load_json(Path(r['directory'])/'stop_summary.json');self.assertEqual(r['outcome'],'failed');self.assertEqual(summary['first_trigger']['module'],'shadow_clock');self.assertTrue(list(Path(r['directory']).rglob('frames.raw*')));self.assertTrue(r['zip'])
if __name__=='__main__':unittest.main()
