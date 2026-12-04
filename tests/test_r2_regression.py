"""R2 assertions use fake devices; never enable device/network access."""
import csv,json,sys,tempfile,threading,time,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import bootstrap
import test_review_regression as reg
from h_group.artifacts import Artifacts
from h_group.common import ROOT,StateCache,load_json,save_json
from h_group.configuration import read_config
from h_group.hardware import HardwareSession,NominalMotionOwner
from h_group.reporting import peak_window
from h_group.runner import Signals
from h_group.session_gate import CabinetLease,blocked_reason
from sj_pretest.robot_joint import RobotError

OUT=ROOT/'validation/r2';OUT.mkdir(parents=True,exist_ok=True)

class R2Regression(unittest.TestCase):
    def trial(self,scenario,**kw):return reg.ReviewRegression().checked_trial(scenario,**kw)

    def test_01_joint_interface_explicitly_rejected_with_full_signature(self):
        robot=reg.FakeMotion('normal')
        robot.control.moveJ=lambda *a:robot.control.calls.append(('moveJ',)) or True
        owner=NominalMotionOwner(StateCache(),Signals(),robot_factory=lambda:robot)
        owner.connect(require_control=True)
        owner.workspace_guard=SimpleNamespace(pose=reg.START.copy(),check=lambda _:None,close=lambda:None)
        owner.workspace_guard_healthy=lambda:True
        for permitted in (False,True):
            owner.motion_permitted=permitted
            with self.assertRaisesRegex(RobotError,'H一期'):
                owner.move_to_joint([0.]*6,speed_deg_s=.1,accel_deg_s2=.1,event_id='FAKE',label='fake')
        self.assertEqual(robot.control.calls,[])
        owner.disconnect()
        save_json(OUT/'joint_rejection.json',dict(full_parameters=True,H_RobotError=True,fake_joint_dispatches=0))

    def test_02_normal_nominal_and_cleanup(self):
        result,summary,_,root=self.trial('r2_normal')
        self.assertEqual(result['outcome'],'completed',summary)
        self.assertEqual(summary['nominal_motion_timing']['round_trip_evidence']['status'],'completed')
        self.assertEqual(len(result['raw_cleanup']['removed']),3)
        cleanup=load_json(root/'session_cleanup.json')
        self.assertEqual(cleanup['disconnects'],1);self.assertFalse(cleanup['pending'])
        save_json(OUT/'normal.json',dict(result=result,generated_records=summary['generated_records'],cleanup=cleanup))

    def test_03_blocked_old_session_rejects_nominal_and_static_then_recovers(self):
        release=threading.Event();entered=threading.Event();sessions=[];disconnected=[];guards=[];restored=[]
        start=HardwareSession.start_stop_worker;stop=reg.FakeMotion.stop;disconnect=reg.FakeMotion.disconnect
        def remember(s):
            sessions.append(s)
            s.snapshot={'fake_owner':s.robot._robot.scenario}
            # Exercise the actual C monitor shutdown/join path as well.
            guard=threading.Thread(target=s.robot._guard_stop.wait,name='fake-independent-C-monitor')
            s.robot._guard_thread=guard;guards.append(guard);guard.start()
            return start(s)
        def held(robot,accel):
            if robot.scenario=='r2_held':
                entered.set()
                if not release.wait(25):raise RuntimeError('fixture release deadline')
            return stop(robot,accel)
        def count(robot):disconnected.append(robot.scenario);return disconnect(robot)
        with tempfile.TemporaryDirectory(dir=OUT) as gates:
            with patch.object(HardwareSession,'start_stop_worker',remember),patch.object(reg.FakeMotion,'stop',held),patch.object(reg.FakeMotion,'disconnect',count),patch('h_group.hardware.bridge.restore',side_effect=lambda s:restored.append(s['fake_owner'])):
                first=None
                try:
                    r,s,_,root=self.trial('r2_held',gate_root=gates);first=sessions[0]
                    self.assertTrue(entered.is_set());self.assertEqual(r['outcome'],'failed')
                    self.assertEqual(s['controlled_stop_feedback']['stop_request'],'worker_timeout')
                    self.assertEqual(len(r['raw_cleanup']['remaining']),3)
                    self.assertTrue(first._stop_worker.is_alive())
                    denied=[]
                    for static in (False,True):
                        r2,s2,_,_=self.trial('r2_rejected_'+str(static),gate_root=gates,capture_only=static)
                        self.assertEqual(r2['outcome'],'failed')
                        self.assertIn('旧会话待处置',s2['first_trigger']['exception_original'])
                        denied.append(dict(capture_only=static,outcome=r2['outcome'],reason=s2['first_trigger']))
                    self.assertEqual(len(sessions),1,'rejected trial must not connect')
                    self.assertEqual(disconnected,[])
                    self.assertEqual(restored,[],'old owner must retain its configuration while blocked')
                    # Still latched after repeated attempts; there is no time-based unlock.
                    self.assertTrue(blocked_reason(first.config.robot.ip,gates))
                finally:
                    release.set()
                    if first:
                        first._stop_worker.join(4);first._cleanup_worker.join(4)
                self.assertFalse(first._stop_worker.is_alive());self.assertFalse(first._cleanup_worker.is_alive())
                self.assertFalse(guards[0].is_alive());self.assertIsNone(first.robot._robot)
                self.assertEqual(disconnected,['r2_held'])
                self.assertEqual(restored,['r2_held'])
                self.assertFalse(blocked_reason(first.config.robot.ip,gates))
                r3,s3,_,_=self.trial('r2_resumed',gate_root=gates)
                self.assertEqual(r3['outcome'],'completed',s3)
                self.assertEqual(disconnected,['r2_held','r2_resumed'])
                # The original failed trial is immutable after late cleanup.
                self.assertEqual(load_json(root/'stop_summary.json')['controlled_stop_feedback']['observed_stationary'],'unknown')
                save_json(OUT/'session_handoff.json',dict(first_result=r,denied=denied,late_cleanup=load_json(root/'session_cleanup.json'),
                    first_worker_ended=True,first_monitor_ended=True,configuration_restored_after_disconnect=True,
                    first_disconnects=disconnected.count('r2_held'),resumed=r3))

    def test_04_abandoned_or_foreign_marker_is_never_stolen(self):
        with tempfile.TemporaryDirectory(dir=OUT) as folder:
            lease=CabinetLease('192.0.2.1',OUT,folder);lease.acquire();lease.pending('simulated owner lost')
            contender=CabinetLease('192.0.2.1',OUT,folder)
            with self.assertRaisesRegex(RuntimeError,'旧会话待处置'):contender.acquire()
            self.assertTrue(lease.path.exists());lease.release()

    def test_05_each_table_middle_and_tail_loss_retains_three_raw(self):
        records=[]
        for table in ('vision_frames.csv','ticks.csv'):
            for position in ('middle','tail'):
                with self.subTest(table=table,position=position):
                    original=Artifacts.package;diag={}
                    def damage(art,outcome,**kw):
                        if outcome=='completed' and not diag:
                            p=art.root/table
                            with p.open(encoding='utf-8-sig',newline='') as f:
                                reader=csv.DictReader(f);fields=reader.fieldnames;rows=list(reader)
                            eligible=[i for i,r in enumerate(rows) if table=='vision_frames.csv' or r['row_kind']=='tick']
                            i=eligible[len(eligible)//2] if position=='middle' else eligible[-1]
                            diag.update(table=table,position=position,rows_before=len(rows),deleted=rows.pop(i))
                            with p.open('w',encoding='utf-8-sig',newline='') as f:
                                w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)
                        return original(art,outcome,**kw)
                    with patch.object(Artifacts,'package',damage):r,s,_,root=self.trial('r2_loss_'+table+'_'+position)
                    self.assertEqual(r['outcome'],'failed');self.assertTrue(r['zip'])
                    self.assertIn(table,s['first_trigger']['exception_original'])
                    self.assertIn('missing=',s['first_trigger']['exception_original'])
                    self.assertFalse(r['raw_cleanup']['allowed']);self.assertEqual(len(r['raw_cleanup']['remaining']),3)
                    diag.update(result=r,missing_reason=s['first_trigger']['exception_original']);records.append(diag)
        save_json(OUT/'table_loss.json',records)

    def test_06_consumed_result_identity_change_retains_raw(self):
        original=Artifacts.package;done=[]
        def damage(art,outcome,**kw):
            if outcome=='completed' and not done:
                p=art.root/'ticks.csv'
                with p.open(encoding='utf-8-sig',newline='') as f:r=csv.DictReader(f);fields=r.fieldnames;rows=list(r)
                row=next(r for r in rows if r['row_kind']=='tick' and r['result_seq']);row['reference_id']='wrong-reference';done.append(True)
                with p.open('w',encoding='utf-8-sig',newline='') as f:w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)
            return original(art,outcome,**kw)
        with patch.object(Artifacts,'package',damage):r,s,_,_=self.trial('r2_bad_link')
        self.assertEqual(r['outcome'],'failed');self.assertIn('reference_id',s['first_trigger']['exception_original'])
        self.assertEqual(len(r['raw_cleanup']['remaining']),3)
        save_json(OUT/'consumed_link.json',dict(result=r,reason=s['first_trigger']))

    def test_07_reversal_center_missing_is_lower_bound(self):
        c=2_000_000_000;cfg=read_config(ROOT/'configs/h_config.json')['plot']
        def row(i,t,y):return dict(frame_host_ns=str(c+round(t*1e9)),frame_id=str(i),base_y_um=str(y),valid='True')
        rows=[row(1,-1.2,2),row(202,1.10,.8),row(203,1.11,.9),row(250,1.7,1)]
        result=peak_window(rows,c,cfg['window_before_s'],cfg['window_after_s'],cfg['max_join_gap_s'])
        self.assertEqual(result['peak_abs_um'],.9);self.assertEqual(result['status'],'lower_bound')
        self.assertFalse(result['comparison_eligible']);self.assertIsNone(result['coverage']['nearest_valid_before_center_ns'])
        save_json(OUT/'reversal_missing.json',dict(input=rows,actual_parameters=cfg,result=result))

    def test_08_complete_reversal_coverage_is_eligible(self):
        c=2_000_000_000
        rows=[dict(frame_host_ns=str(c-1_000_000_000+i*10_000_000),frame_id=str(i),base_y_um=str(10 if i==100 else 0),valid='True') for i in range(251)]
        result=peak_window(rows,c,1.,1.5,.02)
        self.assertEqual(result['status'],'observed');self.assertTrue(result['comparison_eligible'])
        save_json(OUT/'reversal_covered.json',result)

    def test_09_UI_disables_hardware_start_while_session_pending(self):
        import tkinter as tk
        from h_group.ui import App,MODES
        root=tk.Tk();root.withdraw();called=[]
        app=App(root,task_entry=lambda *a,**kw:called.append(True))
        app.mode.set(next(k for k,v in MODES.items() if v==('hardware',False)))
        try:
            with patch('h_group.ui.blocked_reason',return_value='停止状态未知，旧会话待处置'):
                app.start();app._pump()
                self.assertEqual(str(app.start_button['state']),'disabled')
                self.assertIn('旧会话待处置',app.status.get());self.assertIsNone(app.worker)
                app.mode.set(next(k for k,v in MODES.items() if v==('hardware',True)))
                app.start();self.assertIsNone(app.worker)
            app._pump();self.assertEqual(str(app.start_button['state']),'normal')
            self.assertEqual(called,[])
            save_json(OUT/'UI_session_gate.json',dict(nominal_and_static_rejected=True,worker_not_created=True,start_enabled_after_cleanup=True))
        finally:app._destroy_window()

if __name__=='__main__':unittest.main()
