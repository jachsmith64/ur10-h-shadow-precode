"""Independent regression assertions for the nine field-review counterexamples."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import copy,csv,json,math,subprocess,sys,tempfile,threading,time,unittest,uuid
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'tests')]
from h_group.common import load_json,save_json,StateCache,sha_file
from h_group.runner import Signals
from h_group.characteristic_batch import CharacteristicRunner
from h_group.hardware import NominalMotionOwner,HardwareSession
from h_group.h2_runtime import QueueMotionOwner,QueueArtifacts
from h_group.queue_plan import make_plan,QueuePath,DispatchAuthority,admission_errors
from h_group.session_gate import CabinetLease,gate_path,inspect_lock,manual_unlock
from h_group.frame_preflight import evaluate
from sj_pretest.h_safety import ConsecutiveTCPSpeed
from sj_pretest.workspace_guard import TCPWorkspaceGuard
from sj_pretest.robot_joint import RobotError
from yz_fixtures import Fixture,Cabinet
from test_yz_revision import O,C,registration,state
OUT=ROOT/'validation/yz_review_fix';OUT.mkdir(exist_ok=True,parents=True)


def child_acquire(ip,gate,folder):
    code="import sys;sys.path.insert(0,sys.argv[1]);from h_group.session_gate import CabinetLease;CabinetLease(sys.argv[2],sys.argv[4],sys.argv[3]).acquire()"
    result=subprocess.run([sys.executable,'-B','-c',code,str(ROOT/'src'),ip,str(gate),str(folder)],capture_output=True,encoding='utf-8',timeout=8)
    return result.returncode==0


class ReviewFixes(unittest.TestCase):
    def test_R001_rejected_stop_plus_fresh_rest_retains_lock_and_manual_recovery(self):
        with tempfile.TemporaryDirectory(dir=OUT) as folder,Fixture(folder) as f:
            r=CharacteristicRunner(f.context,'B',f.registration('B'),task_entry=f.entry);r.prepare();s=r.session;d=f.devices[-1]
            calls=[];d.control.stopL=lambda a:calls.append(a) or False;s.robot._H_motion_possible=True;r.cancel()
            with self.assertRaises(RobotError):r.close_session()
            self.assertEqual(calls,[2.]);self.assertIs(s.stop_report['observed_stationary'],True)
            self.assertEqual(s.stop_report['request_outcome'],'rejected_or_error');self.assertFalse(s.stop_report['release_allowed'])
            self.assertTrue(s.cleanup_report['pending']);self.assertTrue(gate_path(f.context.ip,f.gate).exists())
            self.assertFalse(child_acquire(f.context.ip,f.gate,Path(folder)/'other'))
            snap=inspect_lock(f.context.ip,f.gate)
            with self.assertRaises(RuntimeError):manual_unlock(snap,field_confirmed=True,operator_confirmed=False,reason='test')
            manual=manual_unlock(snap,field_confirmed=True,operator_confirmed=True,reason='SYNTHETIC: confirmed no live connection/motion')
            lease=CabinetLease(f.context.ip,Path(folder)/'after_manual',f.gate);lease.acquire();lease.release()
            save_json(OUT/'R001_rejected.json',dict(synthetic=True,report=s.stop_report,pending=s.cleanup_report['pending'],second_process_acquired=False,manual_recovery=manual,moveL_calls=len(d.commands)))

    def test_R001_timeout_late_acceptance_does_not_clear_persistent_hold(self):
        with tempfile.TemporaryDirectory(dir=OUT) as folder,Fixture(folder) as f:
            r=CharacteristicRunner(f.context,'B',f.registration('B'),task_entry=f.entry);r.prepare();s=r.session;d=f.devices[-1]
            entered=threading.Event();release=threading.Event();original=d.control.stopL
            def slow(a):entered.set();release.wait(2);return original(a)
            d.control.stopL=slow;s.robot._H_motion_possible=True;s.stop_cfg=dict(s.stop_cfg,stop_worker_join_s=.03)
            try:
                r.cancel();self.assertTrue(entered.wait(1));early=s.finish_stop();self.assertEqual(early['stop_request'],'worker_timeout')
                s.close();release.set();s._cleanup_worker.join(2);self.assertFalse(s._cleanup_worker.is_alive())
                self.assertEqual(s.stop_report['request_outcome'],'accepted');self.assertTrue(s.stop_report['api_returned_after_timeout'])
                self.assertIs(s.stop_report['observed_stationary'],True);self.assertFalse(s.release_allowed());self.assertTrue(s.cleanup_report['pending'])
                self.assertFalse(child_acquire(f.context.ip,f.gate,Path(folder)/'other'))
                with self.assertRaises(RobotError):r.close_session()
                save_json(OUT/'R001_late_return.json',dict(synthetic=True,early=early,late=s.stop_report,pending=s.cleanup_report['pending'],second_process_acquired=False,moveL_calls=len(d.commands)))
            finally:release.set()

    def test_R002_four_samples_isolated_gap_and_sustained_half_rate(self):
        receipts={}
        for mode,times,rates in [('normal',[5+i*.008 for i in range(4)],[160]*4),
                ('one_gap',[5+i*.008+(.008 if i>=20 else 0) for i in range(100)],[0]*100),
                ('isolated_host_pause',[5+i*.008+(.144 if i>=20 else 0) for i in range(250)],[0]*250),
                ('sparse',[5+i*.016 for i in range(126)],[160]*126)]:
            gate=ConsecutiveTCPSpeed();rows=[]
            for t,v in zip(times,rates):
                sample=state(t,v);hit=gate.add(sample,sample.host_ns)
                rows.append(dict(cabinet_s=t,speed_x_mm_s=v,count=gate.count,speed_trigger=hit))
            warnings=gate.drain_coverage_warnings()
            if mode=='normal':self.assertTrue(rows[3]['speed_trigger']);self.assertFalse(warnings)
            elif mode=='one_gap':self.assertFalse(warnings);self.assertEqual(gate.gaps,1)
            elif mode=='isolated_host_pause':
                self.assertEqual(gate.gaps,1)
                self.assertEqual([w['missing_samples'] for w in warnings],[18])
                self.assertFalse(any(x['speed_trigger'] for x in rows))
            else:
                self.assertGreaterEqual(len(warnings),2)
                self.assertTrue(all(w['missing_fraction']==.5 for w in warnings))
                self.assertFalse(any(x['speed_trigger'] for x in rows))
            receipts[mode]=dict(input=rows,statistics=gate.statistics())
        save_json(OUT/'R002_sampling_inputs.json',receipts)

    def test_R002_sparse_stream_only_warns_and_releases_batch(self):
        with tempfile.TemporaryDirectory(dir=OUT) as folder,Fixture(folder) as f:
            r=CharacteristicRunner(f.context,'B',f.registration('B'),task_entry=f.entry);r.prepare();r.approve();r.precheck();s=r.session;d=f.devices[-1]
            def sparse():
                end=time.monotonic()+5
                while not d.commands and time.monotonic()<end:time.sleep(.001)
                while (time.perf_counter_ns()//8_000_000)%2:time.sleep(.0005)
                with d._sample_lock:d.packet_period_ns=16_000_000;d._sample_slot=None
            worker=threading.Thread(target=sparse);worker.start()
            try:
                s.run_h2(r.plan,r.plan.trials[4],r.origin,r.root/'sparse',f.context.calibration)
                worker.join(2);report=s.finish_stop()
                self.assertIsNone(s.signals.causes.first)
                self.assertFalse(s.robot.workspace_guard.latched);self.assertEqual(len(d.commands),2)
                self.assertIn('sampling_coverage_warning',[w['code'] for w in s.signals.warning_rows()])
                r.close_session();r.finish_batch()
                self.assertTrue(report['observed_stationary']);self.assertTrue(s.cleanup_report['communications']['confirmed'])
                self.assertFalse(s.cleanup_report['pending']);self.assertFalse(gate_path(f.context.ip,f.gate).exists())
                self.assertGreater(s.robot.speed_evidence.statistics()['coverage_warning_count'],0)
                save_json(OUT/'R002_production_monitor.json',dict(synthetic=True,first_cause=s.signals.causes.first,report=report,quality=s.robot.speed_evidence.statistics(),commands=d.commands,stops=d.stops,pending=s.cleanup_report['pending']))
            finally:
                worker.join(2);r.cancel()
                try:r.close_session()
                except RobotError:pass

    def test_R002_two_recorded_near_threshold_windows_and_exact_25_percent(self):
        gate=ConsecutiveTCPSpeed()
        t=10.
        s=state(t);gate.add(s,s.host_ns)
        for missing,intervals in ((17,46),(16,47),(16,48)):
            steps=[2]*(missing-1)+[1]*(intervals-missing)+[2]
            for step in steps:
                t+=.008*step
                s=state(t);self.assertFalse(gate.add(s,s.host_ns))
        warnings=gate.drain_coverage_warnings()
        self.assertEqual([w['missing_samples'] for w in warnings],[17,16])
        self.assertAlmostEqual(warnings[0]['span_s'],.504)
        self.assertAlmostEqual(warnings[1]['missing_fraction'],16/63)
        self.assertEqual(gate.statistics()['coverage_windows'][-1]['missing_fraction'],.25)

    def test_R003_second_process_cannot_register_during_A01_handoff_gap(self):
        with tempfile.TemporaryDirectory(dir=OUT) as folder,Fixture(folder) as f:
            f.context.site['robot']['ip']='TEST_YZ';save_json(Path(folder)/'site.json',f.context.site);seen={};before=sha_file(f.guard_dir/'tcp_guard_reference.json')
            child="""import sys,json
sys.path[:0]=[sys.argv[1],sys.argv[2]]
from h_group.guard_registration import GuardRegistration
from test_yz_revision import Receiver,C
from pathlib import Path
p=Path(sys.argv[3])
try:
 t=GuardRegistration('TEST_YZ',json.loads(Path(sys.argv[4]).read_text())['motion_evidence'],directory=p/'fake_guard',gate_root=p/'fake_gate',receiver_factory=lambda _:Receiver(C))
 t.preview();t.commit(first_confirmed=True,second_confirmed=True);t.close();print(json.dumps({'registered':True}))
except RuntimeError:print(json.dumps({'registered':False,'blocked_before_write':True}))
"""
            def notify(kind,value):
                if kind=='phase' and str(value).startswith('A01 趟间'):
                    seen['batch_state']=r.summary['state'];seen['gate_present']=gate_path('TEST_YZ',f.gate).exists()
                    seen['closed_history_rows_retired']=[s.cleanup_report.get('retired_alignment_cache_rows',0) for s in f.sessions]
                    self.assertTrue(all(n>0 for n in seen['closed_history_rows_retired']))
                    self.assertTrue(all(s.cache.latest() and s.cache.nearest(s.cache.latest()['host_ns']) is None for s in f.sessions))
                    proc=subprocess.run([sys.executable,'-B','-c',child,str(ROOT/'src'),str(ROOT/'tests'),folder,str(ROOT/'configs/h_yz_config.json')],capture_output=True,encoding='utf-8',timeout=8)
                    self.assertEqual(proc.returncode,0,proc.stderr);seen.update(json.loads(proc.stdout));r.cancel()
            r=CharacteristicRunner(f.context,'A',f.registration('A'),task_entry=f.entry,notify=notify);r.prepare();r.approve();r.run()
            self.assertIn('gate_present',seen,str(r.summary.get('reason'))+' '+str(r.summary.get('cleanup_error')))
            self.assertTrue(seen['gate_present']);self.assertFalse(seen['registered']);self.assertEqual(sha_file(f.guard_dir/'tcp_guard_reference.json'),before)
            self.assertFalse(any(d.commands for d in f.devices));self.assertEqual(r.summary['state'],'aborted')
            save_json(OUT/'R003_batch_gap.json',dict(synthetic=True,observed=seen,guard_identity=r.guard_identity,commands=0,after_state=r.summary['state']))

    def test_R004_production_UI_rejects_old_profiles_before_worker(self):
        from h_group.ui import App
        def value(v):return SimpleNamespace(get=lambda:v)
        records={}
        with tempfile.TemporaryDirectory(dir=OUT) as folder,Fixture(folder) as f:
            for mode in ('missing','XY','YZ','wrong_axes','wrong_camera'):
                cfg=copy.deepcopy(f.context.cfg);site=copy.deepcopy(f.context.site)
                if mode=='missing':cfg.pop('experiment_plane')
                elif mode=='XY':cfg['experiment_plane']='XY'
                elif mode=='wrong_axes':cfg['base_axes']=['Z','Y']
                elif mode=='wrong_camera':site['camera']['serial']='WRONG'
                sitefile=Path(folder)/(mode+'_site.json');save_json(sitefile,site);cfg['site_file']=str(sitefile)
                cfgfile=Path(folder)/(mode+'.json');save_json(cfgfile,cfg);regfile=Path(folder)/'reg.json';save_json(regfile,f.registration('A'));status=[]
                view=SimpleNamespace(runtime_plane='YZ',busy=False,closing=False,char_registration=value(str(regfile)),config_relative=str(cfgfile),field_calibration=value(f.context.calibration_path),output=value(f.context.output_root),status=SimpleNamespace(set=status.append),queue=SimpleNamespace(put=lambda *_:None),_targets=lambda *_:None,char_progress=SimpleNamespace(configure=lambda **_:None),_set_busy=lambda *_:None,_characteristic_worker=lambda:None)
                with patch('h_group.ui.threading.Thread') as thread:App.start_characteristic(view,'A')
                if mode=='YZ':
                    self.assertTrue(hasattr(view,'characteristic'));self.assertEqual(thread.call_count,1)
                    cmd=QueuePath(view.characteristic.plan,'A04',O).command();offset=[round((cmd[0][i]-O[i])*1000,6) for i in range(3)];self.assertEqual(offset,[0,13,0])
                    records[mode]=dict(offset_mm=offset,first_click_ns=view.characteristic.clicked_ns)
                else:self.assertFalse(hasattr(view,'characteristic'));self.assertEqual(thread.call_count,0);records[mode]=dict(rejected=True,status=status)
            from h_group.runner import run_trial
            from h_group.configuration import Request
            wrong=copy.deepcopy(f.context.calibration);wrong['plane']='XY';wrong['base_axes']=['X','Y']
            calfile=Path(folder)/'old_XY.json';save_json(calfile,wrong)
            with patch.object(HardwareSession,'open') as opened:
                result=run_trial(Request(mode='hardware',config_path=f.context.config_path,calibration_path=str(calfile),output_root=str(Path(folder)/'CLI_capture'),capture_only=True))
                self.assertEqual(opened.call_count,0);self.assertEqual(result['outcome'],'failed');records['CLI_old_calibration']=dict(rejected_before_Control=True)
            from dataclasses import replace
            for plane in (None,'XY'):
                cfg=copy.deepcopy(f.context.cfg)
                if plane is None:cfg.pop('experiment_plane')
                else:cfg['experiment_plane']=plane
                offline=CharacteristicRunner(replace(f.context,cfg=cfg),'A',f.registration('A'))
                with patch.object(HardwareSession,'open') as opened:
                    with self.assertRaises(ValueError):offline.prepare()
                    self.assertEqual(opened.call_count,0)
                records['direct_prepare_'+str(plane)]=dict(rejected_before_Control=True,historical_plan_readable=True)
        save_json(OUT/'R004_UI_profiles.json',records)

    def test_R005_slow_watchdog_does_not_latch_and_pending_stop_wins_handoff(self):
        with tempfile.TemporaryDirectory(dir=OUT) as folder,Fixture(folder) as f:
            r=CharacteristicRunner(f.context,'B',f.registration('B'),task_entry=f.entry);r.prepare();r.approve();r.precheck();s=r.session;d=f.devices[-1]
            entered=threading.Event();release=threading.Event();seen={};original=d.control.kickWatchdog
            def kick():
                if d.commands and not entered.is_set():entered.set();release.wait(1.)
                return original()
            d.control.kickWatchdog=kick
            def cancel():
                if entered.wait(5):
                    seen['click_ns']=time.perf_counter_ns();r.cancel();time.sleep(.180)
                    seen['control_still_active']=s.robot._control_lock.timing_report()['active_call'] is not None
                    seen['release_ns']=time.perf_counter_ns();release.set()
            thread=threading.Thread(target=cancel);thread.start()
            try:
                with self.assertRaises(Exception):s.run_h2(r.plan,r.plan.trials[4],r.origin,r.root/'blocked_watchdog',f.context.calibration)
                thread.join(2);report=s.finish_stop();self.assertTrue(seen['control_still_active']);self.assertEqual([x['a'] for x in d.stops],[2.])
                self.assertEqual(len(d.commands),1);self.assertTrue(report['observed_stationary'])
                self.assertIsNone(getattr(s.robot,'release_hold_reason',None))
                r.close_session()
                self.assertTrue(s.cleanup_report['communications']['confirmed'])
                self.assertFalse(r.batch_lease.lease.path.exists())
                save_json(OUT/'R005_watchdog.json',dict(synthetic=True,injected_delay_s=.180,observed=seen,stop_report=report,pending=s.cleanup_report['pending'],moveL_calls=len(d.commands)))
            finally:
                release.set();thread.join(2);r.cancel()
                try:r.close_session()
                except RobotError:pass

    def test_R005_blocked_IK_cannot_send_and_stop_has_priority(self):
        signals=Signals();signals.cfg=load_json(ROOT/'configs/h_yz_config.json');d=Cabinet();owner=NominalMotionOwner(StateCache(),signals,robot_factory=lambda:d);owner.connect(require_control=True)
        owner._H_motion_possible=True;owner._H_manual_fast_stop=True;entered=threading.Event();release=threading.Event();order=[]
        def ik():
            with owner._control_lock.operation('getInverseKinematics'):entered.set();release.wait(1.)
            order.append('IK_returned')
        def stop():
            with owner._control_lock.priority():owner.stop();order.append('stopL')
        a=threading.Thread(target=ik);a.start();self.assertTrue(entered.wait(1));signals.manual_stop()
        from h_group.control_gate import ControlPendingStop
        cancelled_at=time.perf_counter()
        with self.assertRaises(ControlPendingStop):owner.async_progress()
        self.assertLess(time.perf_counter()-cancelled_at,.05)
        b=threading.Thread(target=stop);b.start()
        time.sleep(.13);self.assertEqual(owner._control_lock.timing_report()['active_call']['operation'],'getInverseKinematics');release.set();a.join(1);b.join(1)
        self.assertEqual([x['a'] for x in d.stops],[2.]);self.assertFalse(d.commands)
        with self.assertRaises(InterruptedError):signals.check()
        self.assertGreaterEqual(owner._control_lock.rows[0]['hold_ms'],120.)
        save_json(OUT/'R005_IK.json',dict(synthetic=True,order=order,control_timing=owner._control_lock.timing_report(),commands=0));owner.disconnect()

    def test_R005_camera_read_block_does_not_delay_stop_dispatch(self):
        from test_h2_pipeline import Camera
        with tempfile.TemporaryDirectory(dir=OUT) as folder,Fixture(folder) as f:
            blocked=threading.Event();resume=threading.Event();seen={}
            class SlowCamera(Camera):
                def __iter__(self):
                    for packet in super().__iter__():
                        if any(d.commands for d in f.devices) and not blocked.is_set():blocked.set();resume.wait(2.)
                        yield packet
            with patch('yz_fixtures.Camera',SlowCamera):
                r=CharacteristicRunner(f.context,'B',f.registration('B'),task_entry=f.entry);r.prepare();r.approve();r.precheck()
            s=r.session;d=f.devices[-1]
            def cancel():
                if blocked.wait(5):
                    before=time.perf_counter_ns();r.cancel();seen['callback_ms']=(time.perf_counter_ns()-before)/1e6
                    end=time.monotonic()+.3
                    while not d.stops and time.monotonic()<end:time.sleep(.001)
                    seen['API_before_camera_unblocked']=bool(d.stops);resume.set()
            worker=threading.Thread(target=cancel);worker.start()
            try:
                with self.assertRaises(Exception):s.run_h2(r.plan,r.plan.trials[4],r.origin,r.root/'camera_block',f.context.calibration)
                worker.join(2);report=s.finish_stop();self.assertTrue(seen['API_before_camera_unblocked']);self.assertEqual([x['a'] for x in d.stops],[2.]);self.assertEqual(len(d.commands),1)
                save_json(OUT/'R005_camera.json',dict(synthetic=True,observed=seen,report=report,commands=1))
            finally:resume.set();worker.join(2);r.cancel();r.close_session()
        # A slow visual history scan must not hold the publisher's lock.
        cache=StateCache();cache.publish(dict(host_ns=100));entered=threading.Event();resume=threading.Event();result=[]
        def slow_finite(value):entered.set();resume.wait(1.);return True
        with patch('h_group.common.finite',slow_finite):
            lookup=threading.Thread(target=lambda:result.append(cache.nearest(100)));lookup.start()
            try:
                self.assertTrue(entered.wait(1.));publish=threading.Thread(target=lambda:cache.publish(dict(host_ns=200)));publish.start();publish.join(.1)
                self.assertFalse(publish.is_alive());self.assertEqual(cache.latest()['host_ns'],200)
            finally:resume.set();lookup.join(1.)
        self.assertEqual(result[0]['host_ns'],100)
        save_json(OUT/'R005_cache_publication.json',dict(synthetic=True,blocked_history_lookup_did_not_block_RTDE_publication=True,nearest_snapshot_unchanged=True))

    def test_R006_final_margin_applies_to_main_and_reset(self):
        records=[]
        with tempfile.TemporaryDirectory(dir=OUT) as folder:
            tx=registration(folder)
            try:tx.preview();tx.commit(first_confirmed=True,second_confirmed=True)
            finally:tx.close()
            for reset in (False,True):
                for final_mm in (98.98,99.,99.02):
                    origin=(C[0],C[1]+math.sqrt(.09895**2-.010**2)-.010,C[2],*C[3:]) if reset else (C[0],C[1]-.09895,C[2],*C[3:])
                    plan=make_plan('B',plane='YZ');path=QueuePath(plan,'B05' if reset else 'B02',origin,reset)
                    signals=Signals();signals.cfg=load_json(ROOT/'configs/h_yz_config.json');d=Cabinet();d.pose=np.array(path.start)
                    owner=QueueMotionOwner(StateCache(),signals,robot_factory=lambda:d);owner.connect(require_control=True);owner.workspace_guard=TCPWorkspaceGuard(Path(folder),robot_ip='TEST_YZ',radius_m=.1);owner.workspace_guard_healthy=lambda:True
                    owner.authority=DispatchAuthority(plan,origin,owner.session_id,signals.stop)
                    if reset:owner.authority.consume(QueuePath(plan,'B05',origin),owner.session_id)
                    original=owner.read_state;injected=[]
                    def read(**kwargs):
                        if kwargs.get('coherence_budget_s') is not None and not injected:
                            p=np.asarray(C[:3])+(np.asarray(path.start[:3])-C[:3])*final_mm/98.95
                            with d._sample_lock:d.pose=np.r_[p,C[3:]];d._sample_slot=None
                            injected.append(True)
                        return original(**kwargs)
                    owner.read_state=read
                    try:
                        owner.prepare_queue_path(path)
                        if final_mm>=99:
                            with self.assertRaisesRegex(RobotError,'99mm'):owner.execute_queue_path(path)
                            self.assertFalse(d.commands)
                        else:owner.execute_queue_path(path);self.assertEqual(len(d.commands),1)
                        records.append(dict(reset=reset,final_mm=final_mm,commands=len(d.commands),first_displacement=owner._yz_first_displacement))
                    finally:owner.disconnect()
        save_json(OUT/'R006_final_margin.json',records)

    def test_R007_finite_readbacks_and_added_mass(self):
        from types import SimpleNamespace
        r=SimpleNamespace(registration={},summary={})
        settings=dict(payload_kg=1.,payload_cog_m=[0.,0.,0.],tcp_offset=[0.]*6)
        for key,bad in [('payload_cog_m',[float('nan'),.5,0]),('payload_cog_m',[0,float('inf'),0]),('tcp_offset',[0]*5),('payload_kg',float('nan'))]:
            CharacteristicRunner.check_tool(r,dict(settings,**{key:bad}))
            self.assertIn(key,r.summary['controller_tool_readbacks'])
        row=dict(robot_model='UR10 CB3',polyscope='auto_default',installation='auto_default',safety_settings='auto_default',
            pose_basis='RTDE',source='test',recorded_at='test',placement_id='P',camera_roi_offset_px=[0,0],
            camera_geometry_source='runtime',loaded=True,field_verified=True,clearance_verified=True,
            clearance_source='confirmed',allowed_command_mm_s=30.,allowed_acceleration_m_s2=1.,total_mass_kg=None)
        plan=make_plan('B',plane='YZ')
        for mass in (float('nan'),float('inf'),0.,-1.):
            self.assertTrue(admission_errors(plan,dict(row,added_mass_kg=mass)))
        self.assertFalse(admission_errors(plan,dict(row,added_mass_kg=3.)))
        CharacteristicRunner.check_tool(r,dict(settings,payload_kg=None))
        self.assertIsNone(r.summary['controller_tool_readbacks']['payload_kg'])

    def test_R008_current_board_and_full_plan_share_FOV_check(self):
        from test_h2_characteristics import cal
        data=cal();data.update(plane='YZ',base_axes=['Y','Z'],camera_serial='DA8770877',G_visual_rows_robot_columns=[[1,0],[0,1]],visual_mm_per_pixel=.3,placement_id='P',image_settings={'resolution_wh':[512,320]})
        obs=dict(valid=True,resolution_wh=[512,320],corners_px=[[24+10*i,80+10*j] for j in range(8) for i in range(11)],horizontal_spacing_px=10.,vertical_spacing_px=10.,visual_mm_per_pixel=.3)
        records=[]
        for scale in (1.,.7):
            for shift in (0.,-.0012):
                p=list(O);p[1]+=shift;r=evaluate(make_plan('B',plane='YZ',scale=scale),obs,data,actual_wh=(512,320),camera_serial='DA8770877',placement_id='P',origin=O,guard_center=O,frame_pose=p)
                self.assertEqual(r['status'],'red');self.assertLessEqual(r['minimum_margin_px'],-1);records.append(r)
            good=copy.deepcopy(obs)
            good['corners_px']=[[u+80,v] for u,v in good['corners_px']]
            self.assertEqual(evaluate(make_plan('B',plane='YZ',scale=scale),good,data,actual_wh=(512,320),camera_serial='DA8770877',placement_id='P',origin=O,guard_center=O)['status'],'green')
        save_json(OUT/'R008_current_frame.json',records)

    def test_R009_first_click_origin_precedes_Control_and_confirmation(self):
        with tempfile.TemporaryDirectory(dir=OUT) as folder,Fixture(folder) as f:
            clicked=time.perf_counter_ns();r=CharacteristicRunner(f.context,'B',f.registration('B'),task_entry=f.entry,clicked_ns=clicked)
            opened=HardwareSession.open;seen={}
            def open_session(s):seen['connect_started_ns']=time.perf_counter_ns();self.assertIsNotNone(r.origin);return opened(s)
            try:
                with patch.object(HardwareSession,'open',open_session):r.prepare()
                r.approve();r.precheck()
                self.assertEqual(r.clicked_ns,clicked);self.assertLessEqual(r.summary['origin_frozen_host_ns'],seen['connect_started_ns'])
                self.assertLess(r.summary['origin_frozen_host_ns'],r.summary['timing']['confirmed_ns'])
                self.assertTrue(r.summary['origin_receive_evidence']['no_control_created']);self.assertEqual(r.origin,O)
                save_json(OUT/'R009_origin_timing.json',dict(synthetic=True,timing=r.summary['timing'],origin_state=r.summary['origin_state'],connection=seen))
            finally:r.cancel();r.close_session()



class YZFinishingHardwareTests(unittest.TestCase):
    def test_connection_rate_and_drop_boundaries(self):
        from unittest.mock import Mock
        from sj_pretest.config import AppConfig
        for fps,drops,accepted in [(125.62,0.,True),(100.,.15,True),(60.,.20,True),(59.99,0.,False),(100.,.20001,False)]:
            with self.subTest(fps=fps,drops=drops):
                session=HardwareSession.__new__(HardwareSession)
                session.config=AppConfig.from_dict(load_json(ROOT/'configs/h_yz_site.json'),allow_no_raw=True)
                session.art=SimpleNamespace(root=ROOT,freeze=Mock())
                session.signals=Signals();session.signals.cfg=load_json(ROOT/'configs/h_yz_config.json')
                session.capture=Mock(return_value=SimpleNamespace(metadata={'delivered_frame_fps':fps,'width':1936,'height':1096},
                    dropped_ratio=drops,actual_camera_fps=132.23))
                with patch('h_group.hardware.shutil.disk_usage',return_value=SimpleNamespace(free=10*1024**3)):
                    if accepted:session.connection_check()
                    else:
                        with self.assertRaises(RobotError):session.connection_check()
                if accepted and fps<125.6185:self.assertIn('C_min_fps',[w['code'] for w in session.signals.warning_rows()])

    def test_H1_pre_post_window_shortfalls_up_to_50ms_warn(self):
        from unittest.mock import Mock
        for phase,need in [('pre_motion',1.5),('post_motion',2.)]:
            for shortage,accepted in [(.005,True),(.025,True),(.050,True),(.051,False)]:
                with self.subTest(phase=phase,shortage=shortage):
                    session=HardwareSession.__new__(HardwareSession);session.check_stop=lambda:None
                    session.art=SimpleNamespace(root=ROOT,event=Mock());session.signals=Signals()
                    session.signals.cfg={'pre_motion_s':1.5,'post_motion_s':2.};session.raw_flush_times=[]
                    result=SimpleNamespace(phases=[SimpleNamespace(label=phase,duration_s=need-shortage)],
                        stopped_early=False,to_dict=lambda:{})
                    session.engine=SimpleNamespace(capture_segment=Mock(return_value=result));session._on_frame=Mock()
                    if accepted:
                        session.capture('test',duration=need)
                        warning=session.signals.warning_rows()[0]
                        self.assertEqual(warning['code'],'ordered_window_short')
                        self.assertEqual(warning['thresholds']['slack_ms'],50)
                    else:
                        with self.assertRaises(RobotError):session.capture('test',duration=need)

    def test_yz_joint_boundaries_and_TCP_four_sample_protection(self):
        from sj_pretest.h_safety import ConsecutiveTCPSpeed
        owner=NominalMotionOwner.__new__(NominalMotionOwner);owner.workspace_guard=object()
        owner.speed_evidence=ConsecutiveTCPSpeed()
        now=time.perf_counter_ns()
        for index,qd in enumerate([(30.,30.,30.,45.,30.,30.),(30.01,0.,0.,0.,0.,0.),(0.,0.,0.,45.01,0.,0.)]):
            sample=SimpleNamespace(host_ns=now+index*8_000_000,robot_timestamp_s=10.+index*.008,
                safety_mode=1,actual_qd_deg_s=qd,actual_tcp_speed=(0.,)*6)
            with patch('h_group.hardware.time.perf_counter_ns',return_value=sample.host_ns):reason=owner.observe_yz_state(sample)
            if index==0:self.assertIsNone(reason)
            else:self.assertIn('关节实测速度超限',reason)
        owner.speed_evidence=ConsecutiveTCPSpeed()
        for index in range(4):
            sample=SimpleNamespace(host_ns=now+index*8_000_000,robot_timestamp_s=20.+index*.008,
                safety_mode=1,actual_qd_deg_s=(0.,)*6,actual_tcp_speed=(.151,0.,0.,0.,0.,0.))
            with patch('h_group.hardware.time.perf_counter_ns',return_value=sample.host_ns):reason=owner.observe_yz_state(sample)
            if index<3:self.assertIsNone(reason)
            else:self.assertIn('连续4个新柜样本',reason)
        with self.assertRaises(ValueError):owner.speed_evidence.add(sample,sample.host_ns+300_000_001)

if __name__=='__main__':unittest.main(verbosity=2)
