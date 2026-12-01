import csv,json,os,sys,tempfile,threading,time,unittest,zipfile,subprocess
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'tests'),str(ROOT)]
import test_review_regression as reg
from test_r3_regression import SDKFixture
from h_group.common import load_json,save_json
from h_group.hardware import HardwareSession,NominalMotionOwner
from h_group.artifacts import Artifacts
from h_group.session_gate import CabinetLease,inspect_lock,manual_unlock,recovery_status,gate_path
OUT=ROOT/'validation/r4';OUT.mkdir(parents=True,exist_ok=True)
IP=load_json(ROOT/'configs/h_site.json')['robot']['ip']

def trim(path):
    with path.open(encoding='utf-8-sig',newline='') as f:r=csv.DictReader(f);fields=r.fieldnames;rows=list(r)
    eligible=[i for i,r in enumerate(rows) if path.name!='ticks.csv' or r['row_kind']=='tick']
    rows.pop(eligible[len(eligible)//2])
    with path.open('w',encoding='utf-8-sig',newline='') as f:w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)
    return len(rows)

class R4Regression(unittest.TestCase):
    def trial(self,name,**kw):return reg.ReviewRegression().checked_trial(name,**kw)
    def test_01_new_and_larger_configuration_reaches_real_preflight_and_send(self):
        records=[]
        for wide in (False,True):
            devices=[]
            def config(c):
                if wide:c['motion_evidence'].update(stationary_tcp_linear_m_s=.003,stationary_tcp_angular_rad_s=.04,
                    stationary_joint_rad_s=.04,pose_position_tolerance_m=.008,pose_rotation_tolerance_rad=.08,stop_feedback_max_host_age_ms=500.)
            def setup(s,robot):
                devices.append(robot)
                motion=robot.motion
                robot.receive.getActualTCPSpeed=lambda:[motion()[1] if robot.started is not None and robot.stop_ns is None else (.0025 if wide else .0015),0,0,.03 if wide else .015,0,0]
                robot.receive.getActualQd=lambda:[.025 if wide else .01]*6
            def confirm(robot):robot.pose[1]=.006 if wide else .003;robot.pose[5]=.06 if wide else .03
            r,s,_,root=self.trial('r4_tolerance_'+str(wide),config_update=config,setup=setup,confirm_action=confirm)
            self.assertEqual(r['outcome'],'completed',s)
            self.assertEqual(sum(c[0]=='nominal_moveL' for c in devices[0].control.calls),1)
            self.assertFalse(any(c[0]=='moveJ' for c in devices[0].control.calls))
            report=load_json(root/'trajectory_preflight_before_send.json');self.assertEqual(len(report['H_actual_connection_samples']),29)
            self.assertAlmostEqual(report['H_actual_connection_samples'][0][1],.006 if wide else .003)
            self.assertEqual(s['nominal_motion_timing']['round_trip_evidence']['status'],'completed')
            records.append(dict(wide=wide,result=r,actual_config=load_json(root/'frozen_h_config.json'),preflight=report,stop=s['controlled_stop_feedback']))
        save_json(OUT/'tolerances.json',records)

    def test_02_transient_excess_warns_and_keeps_raw_without_early_stop(self):
        original=NominalMotionOwner.check_start;once=[];devices=[]
        def recovered(owner,*a):
            if once:return original(owner,*a)
            once.append(True);read=owner.read_state;injected=[];caller=threading.get_ident()
            def state(**kw):
                s=read(**kw)
                if threading.get_ident()==caller and not injected:
                    injected.append(True);return replace(s,actual_tcp_speed=(.0021,0,0,0,0,0))
                return s
            with patch.object(owner,'read_state',state):return original(owner,*a)
        with patch.object(NominalMotionOwner,'check_start',recovered):r,s,_,root=self.trial('r4_transient',setup=lambda session,robot:devices.append(robot))
        self.assertEqual(r['outcome'],'completed',s);self.assertIsNone(s['first_trigger'])
        self.assertIn('start_recheck_recovered',[w['code'] for w in s['warnings']]);self.assertEqual(len(r['raw_cleanup']['remaining']),3)
        self.assertEqual(sum(c[0]=='stopL' for c in devices[0].control.calls),1)
        save_json(OUT/'transient.json',dict(result=r,warnings=s['warnings']))

    def test_03_in_flight_and_directional_drift_still_rejected_with_wide_thresholds(self):
        records=[]
        for mode in ('velocity','drift'):
            devices=[]
            def cfg(c):
                c['motion_evidence'].update(stationary_tcp_linear_m_s=.02,stationary_tcp_angular_rad_s=.1,
                    stationary_joint_rad_s=.1,pose_position_tolerance_m=.02,pose_rotation_tolerance_rad=.5,stop_feedback_max_host_age_ms=500.)
            def setup(session,robot):
                devices.append(robot)
                if mode=='velocity':robot.receive.getActualTCPSpeed=lambda:[.005,0,0,0,0,0]
                else:
                    read=robot.read_state;base=time.perf_counter()
                    def moving():
                        row=read();row['actual_tcp_pose'][0]=.005*(time.perf_counter()-base);return row
                    robot.read_state=moving
            r,s,_,_=self.trial('r4_moving_'+mode,config_update=cfg,setup=setup)
            self.assertEqual(r['outcome'],'failed');self.assertFalse(devices[0].received.is_set())
            records.append(dict(mode=mode,result=r,reason=s['first_trigger']))
        save_json(OUT/'moving_rejected.json',records)

    def test_04_manual_recovery_rejects_active_owner_then_isolates_unknown(self):
        with tempfile.TemporaryDirectory(dir=OUT) as folder:
            lease=CabinetLease(IP,OUT/'old',folder);lease.acquire()
            release=threading.Event();worker=threading.Thread(target=release.wait);worker.start()
            session=SimpleNamespace(lease=lease,signals=SimpleNamespace(phase='finished'),_stop_worker=worker,_cleanup_worker=None,
                robot=SimpleNamespace(_guard_thread=None,_robot=object(),motion_permitted=False),cleanup_report={'communications':{'interfaces':{'control':{'connected_after':None}}}})
            lease.attach(session);lease.pending('unknown communication state');snap=inspect_lock(IP,folder)
            try:
                with self.assertRaisesRegex(RuntimeError,'活动试次|线程'):manual_unlock(snap,field_confirmed=True,operator_confirmed=True,reason='fixture confirmation')
            finally:release.set();worker.join()
            session.cleanup_report['communications']['interfaces']['control']['connected_after']=True
            self.assertFalse(recovery_status(snap)[0])
            session.cleanup_report['communications']['interfaces']['control']['connected_after']=None
            with self.assertRaisesRegex(RuntimeError,'两次'):manual_unlock(snap,field_confirmed=True,operator_confirmed=False,reason='fixture')
            receipt=manual_unlock(snap,field_confirmed=True,operator_confirmed=True,reason='fixture operator checked pendant and no sender')
            self.assertIsNone(session.robot._robot)
            new=CabinetLease(IP,OUT/'new',folder);new.acquire();lease.release();lease.pending('late callback')
            self.assertEqual(inspect_lock(IP,folder)['data']['lease_id'],new.data['lease_id'])
            with self.assertRaisesRegex(RuntimeError,'变化|换人'):manual_unlock(snap,field_confirmed=True,operator_confirmed=True,reason='stale dialog')
            new.release();save_json(OUT/'manual_recovery.json',dict(receipt=receipt,active_rejected=True,connected_rejected=True,late_callback_safe=True))

    def test_05_orphan_R3_lock_and_process_exclusion(self):
        with tempfile.TemporaryDirectory(dir=OUT) as folder:
            code="import sys;from h_group.session_gate import CabinetLease;from h_group.common import ROOT;l=CabinetLease(sys.argv[1],ROOT,sys.argv[2]);l.acquire();print('acquired',flush=True);sys.stdin.readline()"
            env=dict(os.environ,PYTHONPATH=str(ROOT/'src'),PYTHONIOENCODING='utf-8',PYTHONDONTWRITEBYTECODE='1')
            child=subprocess.Popen([sys.executable,'-B','-c',code,IP,folder],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,env=env)
            try:
                self.assertEqual(child.stdout.readline().strip(),'acquired')
                with self.assertRaisesRegex(RuntimeError,'旧会话待处置'):CabinetLease(IP,OUT,folder).acquire()
                self.assertFalse(recovery_status(inspect_lock(IP,folder))[0])
            finally:child.communicate('\n',timeout=10)
            receipt=manual_unlock(inspect_lock(IP,folder),field_confirmed=True,operator_confirmed=True,reason='orphan field check')
            legacy=dict(controller=IP,pid=99999999,run_directory=str(OUT/'R3-old'),status='unresolved',reason='R3 old disconnect error')
            save_json(gate_path(IP,folder),legacy)
            legacy_receipt=manual_unlock(inspect_lock(IP,folder),field_confirmed=True,operator_confirmed=True,reason='R3 orphan field check')
            save_json(OUT/'orphan_recovery.json',dict(child_receipt=receipt,R3_receipt=legacy_receipt))

    def test_06_final_zip_checks_runtime_evidence_after_directory_verification(self):
        records=[];original=Artifacts.validate_small_data
        for target in ('robot_states.csv','ticks.csv','vision_frames.csv'):
            done=[]
            def damage(art,outcome):
                result=original(art,outcome)
                if outcome=='completed' and not done:done.append(trim(art.root/target))
                return result
            with patch.object(Artifacts,'validate_small_data',damage):r,s,_,root=self.trial('r4_zip_loss_'+target)
            self.assertEqual(r['outcome'],'failed');self.assertEqual(len(r['raw_cleanup']['remaining']),3)
            self.assertIn(target,s['first_trigger']['exception_original']);self.assertTrue(r['zip'])
            self.assertFalse(list(root.parent.joinpath('packages').glob('*'+r['run_id']+'*completed.zip')))
            with zipfile.ZipFile(r['zip']) as z:
                self.assertEqual(json.loads(z.read('stop_summary.json'))['outcome'],'failed')
                self.assertFalse(json.loads(z.read('zip_runtime_verification.json'))['verified'])
            records.append(dict(table=target,result=r,verification=load_json(root/'zip_runtime_verification.json')))
        normal,s,_,_=self.trial('r4_zip_normal')
        self.assertEqual(normal['outcome'],'completed',s)
        self.assertEqual(normal['raw_cleanup']['allowed'],not bool(s['warnings']))
        save_json(OUT/'zip_runtime_checks.json',dict(losses=records,normal=normal))

    def test_07_disconnected_after_once_error_warns_and_releases(self):
        with tempfile.TemporaryDirectory(dir=OUT) as folder,SDKFixture('control') as sdk:
            def setup(session,robot):
                def failed_but_closed():
                    sdk.links[robot.scenario]['control']['connected']=False;sdk.links[robot.scenario]['control']['disconnect_calls']+=1
                    raise OSError('one-time API error after physical disconnect')
                robot.control.disconnect=failed_but_closed
            r,s,_,root=self.trial('fault_reconfirmed',gate_root=folder,setup=setup)
            self.assertEqual(r['outcome'],'completed',s);self.assertEqual(len(r['raw_cleanup']['remaining']),3)
            self.assertIn('communication_release_reconfirmed',[w['code'] for w in s['warnings']]);self.assertIsNone(inspect_lock(IP,folder))
            next_result,ns,_,_=self.trial('normal_after_reconfirmed',gate_root=folder,capture_only=True)
            self.assertEqual(next_result['outcome'],'completed',ns)
            save_json(OUT/'communication_recovered.json',dict(result=r,warnings=s['warnings'],cleanup=load_json(root/'session_cleanup.json'),following=next_result))

    def test_08_UI_recovery_two_confirmations_without_control(self):
        import tkinter as tk
        from h_group.ui import App
        with tempfile.TemporaryDirectory(dir=OUT) as folder,patch('h_group.session_gate.GATE_ROOT',Path(folder)):
            save_json(gate_path(IP),dict(controller=IP,pid=99999999,run_directory=str(OUT/'old'),status='unresolved',reason='orphan fixture'))
            root=tk.Tk();root.withdraw();app=App(root)
            try:
                with patch('h_group.ui.messagebox.askyesno',side_effect=[True,False]):app.recover_session()
                self.assertIsNotNone(inspect_lock(IP))
                with patch('h_group.ui.messagebox.askyesno',side_effect=[True,True]):app.recover_session()
                self.assertIsNone(inspect_lock(IP));self.assertIn('已解除',app.status.get())
                save_json(OUT/'UI_recovery.json',dict(two_confirmations=True,no_task_worker=app.worker is None))
            finally:app._destroy_window()

    def test_09_ordered_window_short_under_5ms_completes_with_warning_and_raw(self):
        original=HardwareSession.capture;found=None
        def short_capture(session,segment_id,**kw):
            for plan in kw.get('phases') or []:
                if plan.label in ('pre_motion','post_motion'):plan.recorded_span_slack_s=.005
            return original(session,segment_id,**kw)
        for wanted in (.105,.115,.125,.135):
            with patch.object(HardwareSession,'capture',short_capture):
                r,s,_,root=self.trial('r4_short_'+str(wanted),config_update=lambda c:c.update(pre_motion_s=wanted))
            self.assertEqual(r['outcome'],'completed',s)
            warnings=[w for w in s['warnings'] if w['code']=='ordered_window_short']
            if warnings:
                self.assertEqual(len(r['raw_cleanup']['remaining']),3);self.assertIsNone(s['first_trigger'])
                detail=warnings[0]['last_actual'];threshold=warnings[0]['thresholds']
                self.assertGreater(threshold['requested_ms']-detail['actual_ms'],0)
                self.assertLessEqual(threshold['requested_ms']-detail['actual_ms'],5.000001)
                found=dict(result=r,warnings=warnings,actual_parameters=load_json(root/'frozen_h_config.json'));break
        self.assertIsNotNone(found,'fixture did not produce a short window on this scheduler')
        save_json(OUT/'short_window.json',found)

if __name__=='__main__':unittest.main()
