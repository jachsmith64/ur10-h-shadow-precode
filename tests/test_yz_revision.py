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
                tx.receiver_factory=lambda _:Receiver((C[0]+.001,*C[1:]))
                with self.assertRaises(ValueError):tx.commit(first_confirmed=True,second_confirmed=True)
                self.assertFalse(tx.path.exists())
            finally:tx.close()
            save_json(Path(folder)/'tcp_guard_alarm.json',dict(latched=True))
            with self.assertRaises(ValueError):registration(folder)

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


if __name__=='__main__':unittest.main(verbosity=2)
