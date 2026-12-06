"""YZ revision boundary tests. No device SDK/network is permitted."""
from pathlib import Path
from types import SimpleNamespace
from dataclasses import replace
import csv,json,math,sys,tempfile,threading,time,unittest
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'tests')]
from h_group.common import load_json,save_json,StateCache
from h_group.runner import Signals
from h_group.hardware import NominalMotionOwner,RoundTripEvidence
from h_group.trajectory import NominalYRoundTrip
from h_group.queue_plan import make_plan,QueuePath,DispatchAuthority
from h_group.yz_math import jacobian_z,VirtualZMapper,normal_error_yz
from h_group.guard_registration import GuardRegistration
from h_group.frame_preflight import field_g,evaluate
from h_group.reporting import reversal_marker,peak_window
from h_group.configuration import Calibration,read_config
from sj_pretest.h_safety import ConsecutiveTCPSpeed,YZSafety
from sj_pretest.workspace_guard import TCPWorkspaceGuard,WorkspaceAlarm
from sj_pretest.robot_joint import RobotState,RobotError,MotionRecheck
from sj_pretest.kinematics import forward_kinematics
from test_h_core import FakeUR
OUT=ROOT/'validation/yz_revision';OUT.mkdir(parents=True,exist_ok=True)
O=(.123,-.234,.456,.2,-.3,.4)
C=(.110,-.240,.449,.2,-.3,.4)


def state(t,rate=0.,*,pose=O,axis=0):
    speed=[0.]*6;speed[axis]=rate/1000
    return RobotState(round(t*1e9),None,(10.,-170.,140.,-130.,-20.,-110.),(0.,)*6,tuple(pose),safety_mode=1,robot_mode=7,
        robot_timestamp_s=t,actual_tcp_speed=tuple(speed),actual_qd_rad_s=(0.,)*6,full_precision=True,synthetic=True)


class Receiver:
    def __init__(self,pose=C):self.pose=pose;self.connected=True
    def getTimestamp(self):return math.floor(time.perf_counter()*125)/125
    def getActualTCPPose(self):return self.pose
    def getActualQ(self):return [.2,-2.9,2.5,-2.3,-.3,-1.9]
    def getActualQd(self):return [0.]*6
    def getActualTCPSpeed(self):return [0.]*6
    def getSafetyMode(self):return 1
    def getRobotMode(self):return 7
    def getRuntimeState(self):return 1
    def getRobotStatus(self):return 0
    def disconnect(self):self.connected=False
    def isConnected(self):return self.connected


def registration(directory,*,pose=C):
    cfg=load_json(ROOT/'configs/h_config.json')['motion_evidence']
    return GuardRegistration('TEST_YZ',cfg,directory=Path(directory),gate_root=Path(directory)/'gate',receiver_factory=lambda _:Receiver(pose))


class YZRevision(unittest.TestCase):
    def test_01_queue_maps_relative_Y_Z_without_swapping_absolute_origin(self):
        for scale in (1.,.7):
            for batch,total in [('A',44),('B',7)]:
                plan=make_plan(batch,plane='YZ',scale=scale);self.assertEqual(len(plan.trials),total)
                for row in plan.trials:
                    if row.static or row.family=='H1':continue
                    path=QueuePath(plan,row.trial_id,O);cmd=path.command()
                    for point,w in zip(row.points[1:],cmd):
                        self.assertEqual(w[0],O[0]);self.assertEqual(w[3:6],list(O[3:]));self.assertAlmostEqual(w[1],O[1]+point[0]*scale/1000);self.assertAlmostEqual(w[2],O[2]+point[1]*scale/1000)
                    self.assertEqual(path.limits.observed_mm_s,150.)
        p=NominalYRoundTrip(O);self.assertEqual(p.command(),[list((O[0],O[1]+.013,*O[2:]))+[.005,.1,0.],list(O)+[.005,.1,0.]])
        self.assertEqual(len(QueuePath(make_plan('A',plane='YZ'),'A19',O).command()),4)

    def test_02_150_equality_spikes_resets_and_four_distinct_samples(self):
        for rates,expected in [([150]*6,False),([151]*3,False),([151]*3+[150]+[151]*3,False),([151]*4,True),([149,0,149,0]*3,False)]:
            gate=ConsecutiveTCPSpeed();out=False
            for i,v in enumerate(rates):s=state(1+i*.008,v);out=gate.add(s,s.host_ns) or out
            self.assertEqual(out,expected,rates)
        gate=ConsecutiveTCPSpeed();s=state(1,151)
        for _ in range(20):self.assertFalse(gate.add(s,1_000_000_000))
        self.assertEqual(gate.count,1)
        for i in (1,2,3):s=state(1+i*.008,151);out=gate.add(s,s.host_ns)
        self.assertTrue(out)

    def test_03_speed_gap_reverse_stale_missing_and_X_only(self):
        gate=ConsecutiveTCPSpeed()
        for t in (1.,1.008,1.016):s=state(t,151);self.assertFalse(gate.add(s,s.host_ns))
        s=state(1.04,151);self.assertFalse(gate.add(s,s.host_ns));self.assertEqual(gate.count,1)
        with self.assertRaises(ValueError):gate.add(state(1.03,151),1_050_000_000)
        with self.assertRaises(ValueError):gate.add(state(1.04,151),1_500_000_000)
        bad=replace(state(2),actual_tcp_speed=(float('nan'),0,0,0,0,0))
        with self.assertRaises(ValueError):ConsecutiveTCPSpeed().add(bad,bad.host_ns)
        # Very large offline numeric acceleration never acts as a protection.
        gate=ConsecutiveTCPSpeed()
        for i,v in enumerate((149.,-149.,149.,-149.)):
            s=state(2+i*.008,abs(v));self.assertFalse(gate.add(s,s.host_ns))

    def test_04_receive_only_atomic_center_and_version_match(self):
        with tempfile.TemporaryDirectory(dir=OUT) as folder:
            tx=registration(folder)
            try:
                preview=tx.preview();self.assertEqual(preview['new_center'],C)
                self.assertFalse((Path(folder)/'tcp_guard_reference.json').exists())
                value=tx.commit(first_confirmed=True,second_confirmed=True)
                self.assertEqual(value['tcp_radius_mm'],100.)
            finally:tx.close()
            guard=TCPWorkspaceGuard(Path(folder),robot_ip='TEST_YZ',radius_m=.1);self.assertEqual(guard.pose,C)
            record=load_json(Path(folder)/'guard_updates'/value['version']/'receipt.json')
            self.assertTrue(record['no_control_created']);self.assertEqual(record['motion_sends'],0)

    def test_05_registration_cancel_move_changed_generation_and_latch(self):
        with tempfile.TemporaryDirectory(dir=OUT) as folder:
            tx=registration(folder)
            try:
                tx.preview()
                with self.assertRaises(ValueError):tx.commit(first_confirmed=True,second_confirmed=False)
                self.assertFalse(tx.path.exists())
                tx.receiver_factory=lambda _:Receiver((C[0]+.006,*C[1:]))
                with self.assertRaises(ValueError):tx.commit(first_confirmed=True,second_confirmed=True)
                self.assertFalse(tx.path.exists())
                drifted=(C[0]+.004,C[1],C[2],C[3]+.004,C[4],C[5])
                tx.receiver_factory=lambda _:Receiver(drifted)
                value=tx.commit(first_confirmed=True,second_confirmed=True)
                self.assertEqual(tuple(value['tcp_pose_m_rotvec_rad']),drifted)
            finally:tx.close()
            alarm=Path(folder)/'tcp_guard_alarm.json';save_json(alarm,dict(latched=True,reason='old placement'))
            old_alarm=alarm.read_bytes();tx=registration(folder,pose=(C[0]+.2,*C[1:]))
            try:
                tx.preview();self.assertEqual(alarm.read_bytes(),old_alarm)
                with self.assertRaises(ValueError):tx.commit(first_confirmed=True,second_confirmed=False)
                self.assertEqual(alarm.read_bytes(),old_alarm)
                value=tx.commit(first_confirmed=True,second_confirmed=True)
                self.assertEqual((tx.record_dir/'previous_alarm.json').read_bytes(),old_alarm)
                self.assertFalse(alarm.exists())
                self.assertEqual(TCPWorkspaceGuard(Path(folder),robot_ip='TEST_YZ',radius_m=.1).pose,tuple(value['tcp_pose_m_rotvec_rad']))
            finally:tx.close()

    def test_06_real_100mm_sphere_boundaries_and_X_out_of_plane(self):
        with tempfile.TemporaryDirectory(dir=OUT) as folder:
            tx=registration(folder)
            try:tx.preview();tx.commit(first_confirmed=True,second_confirmed=True)
            finally:tx.close()
            for delta in ((.0999,0,0),(0,0,.0999),(.05,.05,.05)):
                g=TCPWorkspaceGuard(Path(folder),robot_ip='TEST_YZ',radius_m=.1)
                p=np.array(C);p[:3]+=delta;g.check(state(1,pose=p))
            for delta in ((.1000,0,0),(0,0,.1000),(.06,.06,.06)):
                # Each trip persists in its own fake directory; no automatic reset.
                g=TCPWorkspaceGuard(Path(folder),robot_ip='TEST_YZ',radius_m=.1)
                p=np.array(C);p[:3]+=delta
                with self.assertRaises(WorkspaceAlarm):g.check(state(1,pose=p))
                g.close();Path(folder,'tcp_guard_alarm.json').unlink() # test-only fixture isolation

    def test_07_signed_normals_shifted_diagonal(self):
        a=np.array([7.,0.]);b=np.array([11.95,4.95]);mid=(a+b)/2
        self.assertAlmostEqual(normal_error_yz(mid+[.01,.01],a,b)['e_n_um'],0.,places=9)
        self.assertAlmostEqual(normal_error_yz(mid+[-.01,.01],a,b)['e_n_um'],14.1421356237,places=8)
        self.assertEqual(normal_error_yz([2,3],[0,0],[10,0])['n'],[-0.,1.])
        self.assertEqual(normal_error_yz([2,3],[0,0],[0,10])['n'],[-1.,0.])

    def test_08_Jz_independent_central_difference_and_mapping_labels(self):
        for q in ([.2,-2.9,2.5,-2.3,-.3,-1.9],[.5,-1.8,1.2,-.8,.4,-.5],[-.5,-2.1,1.7,-1.5,-.6,.2]):
            q=np.array(q);tcp=np.array([.02,-.01,.03,.1,-.2,.3]);numeric=[]
            def z(qq):T=forward_kinematics(np.rad2deg(qq).tolist());return (T[:3,3]+T[:3,:3]@tcp[:3])[2]
            for i in range(6):d=np.zeros(6);d[i]=1e-6;numeric.append((z(q+d)-z(q-d))/2e-6)
            np.testing.assert_allclose(jacobian_z(q,tcp),numeric,rtol=0,atol=3e-10)
        mapper=VirtualZMapper(load_json(ROOT/'configs/h_config.json')['virtual_mapping']);result=mapper.map('linear',1.,dict(q_rad=q.tolist(),tcp_offset=tcp.tolist()),1)
        self.assertTrue(result['virtual_valid']);self.assertTrue(all(f'JZ_m_rad_J{i}' in result for i in range(1,7)));self.assertFalse(any(k.startswith('JY') for k in result))

    def test_09_final_displacement_099_100_101_500_501(self):
        rows=[]
        for mm in (.99,1.,1.01,5.,5.01):
            cfg=load_json(ROOT/'configs/h_yz_config.json');signals=Signals();signals.cfg=cfg
            device=FakeUR();owner=NominalMotionOwner(StateCache(),signals,robot_factory=lambda:device)
            owner.workspace_guard=SimpleNamespace(pose=O,check=lambda _:None,radius_m=.1);owner.workspace_guard_healthy=lambda:True;owner.controller_idle=lambda:True
            now=time.perf_counter_ns();proof=state(now/1e9,pose=O);p=list(O);p[1]+=mm/1000;current=state((now+1)/1e9,pose=p)
            owner._rest_proof=proof;owner._validated_start=proof;owner._yz_first_displacement=None;owner.read_state=lambda **_:current
            if mm>5:
                with self.assertRaises(RobotError):owner.final_send_yz(O)
            else:
                with self.assertRaises(MotionRecheck):owner.final_send_yz(O)
                owner._rest_proof=current;owner._validated_start=current;owner.final_send_yz(O);owner.warn_after_yz_send()
                self.assertEqual(bool(signals.warning_rows()),mm>1)
            rows.append(dict(mm=mm,first=owner._yz_first_displacement))
        save_json(OUT/'instant_displacement_boundaries.json',rows)

    def test_10_Y_reversal_and_Z_peak_no_X_speed(self):
        rows=[dict(host_ns=str(1_000_000_000+i*8_000_000),robot_timestamp_s=str(1+i*.008),stage='nominal_round_trip',actual_tcp_speed_x='0',actual_tcp_speed_y=str(v)) for i,v in enumerate((.005,.005,0,-.005,-.005))]
        marker=reversal_marker(rows,.0001,axis='y',hardware=True);self.assertEqual(marker['status'],'observed')
        vision=[dict(frame_host_ns=str(1_000_000_000+i*8_000_000),frame_id=str(i),valid='True',base_z_um=str(v)) for i,v in enumerate((0,1,20,2,0))]
        peak=peak_window(vision,marker['host_ns'],.02,.02,.05,'base_z_um');self.assertEqual(peak['peak_z_um'],20)

    def test_11_YZ_G_signs_and_plane_binding(self):
        from test_h2_characteristics import cal,observation
        data=cal();data.update(plane='YZ',base_axes=['Y','Z'],camera_serial='DA8770877',G_visual_rows_robot_columns=[[1,.2],[.1,-1]])
        g,inv,s,_=field_g(data,observation(),'YZ')
        np.testing.assert_allclose(g@[1,0]/s,[20,2]);np.testing.assert_allclose(g@[0,1]/s,[4,-20])
        np.testing.assert_allclose(inv@(s*np.array([4,-20])),[0,1],atol=1e-15)
        with self.assertRaises(ValueError):Calibration(cal()).require_field('YZ')

    def test_24_mixed_snapshot_retries_do_not_count_as_new_cabinet_samples(self):
        signals=Signals();signals.cfg=load_json(ROOT/'configs/h_yz_config.json');owner=NominalMotionOwner(StateCache(),signals)
        timestamps=iter([1.,1.008]*4+[1.04,1.04]);owner._robot=SimpleNamespace(receive=SimpleNamespace(getTimestamp=lambda:next(timestamps)))
        sample=state(time.perf_counter());sample.robot_timestamp_s=1.04
        owner._read_state_once=lambda **_:sample
        self.assertIs(owner.read_state(),sample);self.assertEqual(owner._H_receive_statistics['discarded_mixed_snapshots'],4)
        self.assertEqual(owner._H_receive_statistics['coherent_reads'],1)



class IdleGuardOriginTests(unittest.TestCase):
    def setUp(self):
        from unittest.mock import patch
        self.temp=tempfile.TemporaryDirectory(dir=OUT);self.addCleanup(self.temp.cleanup)
        self.folder=Path(self.temp.name);self.directory=self.folder/'configs';self.directory.mkdir()
        self.cfg=load_json(ROOT/'configs/h_yz_config.json')['motion_evidence']
        self.addCleanup(patch.stopall)
        patch('h_group.guard_registration.ROOT',self.folder).start()
        patch('h_group.session_gate.GATE_ROOT',self.folder/'gate').start()
        tx=GuardRegistration('TEST_YZ',self.cfg,directory=self.directory,receiver_factory=lambda _:Receiver(C))
        try:tx.preview();self.previous=tx.commit(first_confirmed=True,second_confirmed=True)
        finally:tx.close()
        self.path=self.directory/'tcp_guard_reference.json';self.alarm=self.directory/'tcp_guard_alarm.json'
        save_json(self.alarm,dict(latched=True,reason='old placement'))
        self.old_alarm=self.alarm.read_bytes();self.new_pose=(C[0]+.2,*C[1:])

    def origin(self):
        from h_group.guard_registration import stationary_samples
        evidence=[]
        class Paused(Receiver):
            def getRuntimeState(self):return 4
        rows=stationary_samples('TEST_YZ',self.cfg,threading.Event(),receiver_factory=lambda _:Paused(self.new_pose),
            diagnostic=evidence.append,require_program_stopped=False)
        current=rows[-1];current.synthetic=True
        current.origin_receive_evidence=dict(evidence[-1],synthetic=True)
        return current

    def lease(self):
        from h_group.session_gate import BatchLeaseState
        batch=BatchLeaseState('TEST_YZ',self.folder/'task')
        self.addCleanup(batch.finish)
        return batch

    def sync(self,batch,current=None,stop=None):
        from h_group.guard_registration import register_idle_origin
        return register_idle_origin('TEST_YZ',self.cfg,current or self.origin(),stop or threading.Event(),batch_lease=batch)

    def test_new_task_archives_alarm_and_previous_center_without_releasing_parent(self):
        batch=self.lease();registered=self.sync(batch)
        guard=TCPWorkspaceGuard(self.directory,robot_ip='TEST_YZ',radius_m=.1)
        self.assertEqual(guard.pose,self.new_pose);self.assertFalse(guard.latched)
        record=Path(registered['record_directory'])
        self.assertEqual((record/'previous_alarm.json').read_bytes(),self.old_alarm)
        self.assertEqual(load_json(record/'previous_reference.json'),self.previous)
        receipt=load_json(record/'receipt.json')
        self.assertEqual(receipt['status'],'committed');self.assertTrue(receipt['automatic'])
        self.assertFalse(receipt['first_confirmed']);self.assertFalse(receipt['second_confirmed'])
        self.assertEqual(load_json(record/'receive_evidence.json')[0]['status'],'stationary_proven')
        self.assertTrue(batch.lease.owned);self.assertTrue(batch.lease._matches())
        with self.assertRaises(RuntimeError):
            GuardRegistration('TEST_YZ',self.cfg,directory=self.directory,receiver_factory=lambda _:Receiver(C))
        with self.assertRaises(ValueError):self.sync(batch)

    def test_invalid_cancelled_or_unreleased_origin_keeps_old_alarm_and_reference(self):
        batch=self.lease();old=self.path.read_bytes()
        for kind in ('cancelled','unreleased','stale','moving'):
            with self.subTest(kind=kind):
                current=self.origin();stop=threading.Event()
                if kind=='cancelled':stop.set()
                if kind=='unreleased':current.origin_receive_evidence['receive_closed']=False
                if kind=='stale':current.host_ns-=400_000_000
                if kind=='moving':current.actual_tcp_speed=(.01,0,0,0,0,0)
                with self.assertRaises(ValueError):self.sync(batch,current,stop)
                self.assertEqual(self.path.read_bytes(),old);self.assertEqual(self.alarm.read_bytes(),self.old_alarm)

    def test_active_or_finished_batch_cannot_recenter_or_clear_alarm(self):
        batch=self.lease();old=self.path.read_bytes()
        batch.children.append(SimpleNamespace())
        with self.assertRaises(ValueError):self.sync(batch)
        batch.children.clear();batch.finish()
        with self.assertRaises(ValueError):self.sync(batch)
        self.assertEqual(self.path.read_bytes(),old);self.assertEqual(self.alarm.read_bytes(),self.old_alarm)

    def test_alarm_archive_failure_leaves_latch_and_uncommitted_reference(self):
        from unittest.mock import patch
        import h_group.guard_registration as module
        batch=self.lease();current=self.origin();real_replace=module.os.replace
        def fail_alarm(source,target):
            if Path(source)==self.alarm:raise OSError('injected archive failure')
            return real_replace(source,target)
        with patch.object(module.os,'replace',side_effect=fail_alarm):
            with self.assertRaisesRegex(OSError,'archive failure'):self.sync(batch,current)
        self.assertEqual(self.alarm.read_bytes(),self.old_alarm)
        reference=load_json(self.path);record=self.directory/'guard_updates'/reference['registration_id']
        self.assertEqual(load_json(record/'receipt.json')['status'],'prepared')
        with self.assertRaises(WorkspaceAlarm):TCPWorkspaceGuard(self.directory,robot_ip='TEST_YZ',radius_m=.1)

    def make_runner(self):
        from h_group.characteristic_batch import CharacteristicRunner
        runner=object.__new__(CharacteristicRunner)
        runner.context=SimpleNamespace(ip='TEST_YZ',cfg={'motion_evidence':self.cfg})
        runner.plan=SimpleNamespace(plane='YZ');runner.root=self.folder/'batch';runner.root.mkdir()
        runner.summary={'timing':{}};runner.batch_lease=None;runner.origin=None;runner.guard_center=None;runner.guard_identity=None
        runner.cancelled=threading.Event();runner.validate_runtime_binding=lambda:None
        runner.notify=lambda *_:None;runner.admission_errors=lambda:[]
        runner.save=lambda:save_json(runner.root/'batch_summary.json',runner.summary)
        def opened():
            guard=TCPWorkspaceGuard(self.directory,robot_ip='TEST_YZ',radius_m=.1)
            if runner.guard_center is None:runner.guard_center=guard.pose
            self.assertEqual(guard.pose,runner.guard_center)
            runner.check_guard_identity(guard);guard.check(state(time.perf_counter(),pose=self.new_pose))
            return guard
        runner.open_session=opened
        self.addCleanup(lambda:runner.finish_batch())
        return runner

    def test_prepare_recenter_once_and_runtime_latch_survives_reprepare(self):
        from unittest.mock import patch
        runner=self.make_runner()
        with patch('h_group.characteristic_batch.read_batch_origin',side_effect=lambda *_:self.origin()) as reader:
            runner.prepare();identity=dict(runner.guard_identity);runner.prepare()
            self.assertEqual(reader.call_count,1);self.assertEqual(runner.guard_identity,identity)
            self.assertEqual(load_json(runner.root/'fixed_guard_identity.json'),identity)
            guard=TCPWorkspaceGuard(self.directory,robot_ip='TEST_YZ',radius_m=.1)
            with self.assertRaises(WorkspaceAlarm):guard.trip('runtime breach',state(time.perf_counter(),pose=self.new_pose))
            guard._alarm_thread.join(timeout=2.)
            self.assertFalse(guard._alarm_thread.is_alive())
            runtime_alarm=self.alarm.read_bytes()
            with self.assertRaises(WorkspaceAlarm):runner.prepare()
            self.assertEqual(self.alarm.read_bytes(),runtime_alarm);self.assertEqual(runner.guard_identity,identity)
            self.assertEqual(reader.call_count,1)

    def test_handoff_still_rejects_changed_guard_generation(self):
        from unittest.mock import patch
        runner=self.make_runner()
        with patch('h_group.characteristic_batch.read_batch_origin',side_effect=lambda *_:self.origin()):runner.prepare()
        changed=load_json(self.path);changed['version']='changed during batch';save_json(self.path,changed)
        guard=SimpleNamespace(reference_path=self.path,reference=changed)
        with self.assertRaisesRegex(RobotError,'批次中改变'):runner.check_guard_identity(guard)
        self.assertTrue(load_json(runner.batch_lease.lease.path)['manual_recovery_required'])

    def test_calibration_registers_before_camera_or_device_and_cannot_restart(self):
        from unittest.mock import Mock,patch
        from h_group.automatic_calibration import AutomaticCalibration
        runner=object.__new__(AutomaticCalibration)
        runner.site={'robot':{'ip':'TEST_YZ'}};runner.cfg={'motion_evidence':self.cfg}
        runner.root=self.folder/'auto';runner.root.mkdir();runner.result={'state':'created'};runner.data={}
        runner.cancelled=threading.Event();runner.signals=Signals();runner.signals.cfg=runner.cfg
        runner.batch_lease=None;runner.session=None;runner.origin_reader=lambda *_:self.origin()
        runner.progress=lambda *_,**__:None;runner.session_factory=Mock()
        def camera(*_):
            guard=TCPWorkspaceGuard(self.directory,robot_ip='TEST_YZ',radius_m=.1)
            self.assertEqual(guard.pose,self.new_pose);self.assertFalse(guard.latched)
            self.assertIn('guard_registration',load_json(runner.root/'result.json'))
            raise RuntimeError('probe stops before device session')
        runner.camera_check=camera
        with patch('h_group.automatic_calibration.report_fault',return_value=True):result=runner.run()
        self.assertIn('probe stops',result['reason']);runner.session_factory.assert_not_called()
        self.assertFalse(runner.batch_lease.lease.owned)
        old=self.path.read_bytes();save_json(self.alarm,dict(latched=True,reason='runtime alarm'))
        with self.assertRaisesRegex(RobotError,'不可重复启动'):runner.run()
        self.assertEqual(self.path.read_bytes(),old);self.assertTrue(load_json(self.alarm)['latched'])

    def test_recovery_refreshes_home_on_busy_cancel_missing_lock_success_or_error(self):
        from unittest.mock import Mock,patch
        from h_group.ui import App
        for branch in ('busy','missing','cancel_first','cancel_second','success','error'):
            with self.subTest(branch=branch):
                app=SimpleNamespace(busy=branch=='busy',status=Mock(),operator_home=Mock(),config_relative='unused.json',root=None,log=Mock())
                snapshot={'data':{'run_directory':'test','reason':'test'}}
                answers=[False] if branch=='cancel_first' else [True,False] if branch=='cancel_second' else [True,True]
                with patch('h_group.ui.load_json',side_effect=[{'site_file':'unused'},{'robot':{'ip':'TEST_YZ'}}]), \
                     patch('h_group.ui.inspect_lock',return_value=None if branch=='missing' else snapshot), \
                     patch('h_group.ui.messagebox.askyesno',side_effect=answers), \
                     patch('h_group.ui.recovery_status',return_value=(True,'verified')), \
                     patch('h_group.ui.manual_unlock',side_effect=RuntimeError('failed') if branch=='error' else None,return_value={}), \
                     patch('h_group.ui.report_fault'):
                    App.recover_session(app)
                app.operator_home.refresh.assert_called_once_with()

if __name__=='__main__':unittest.main(verbosity=2)
