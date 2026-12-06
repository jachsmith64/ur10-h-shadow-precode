"""Targeted offline tests; no robot SDK, hash manifest or package creation."""
import math,threading,time,unittest
from types import SimpleNamespace
from unittest.mock import Mock
from h_group.common import ROOT,load_json
from h_group.h2_runtime import BoundedRest,SegmentEvidence
from sj_pretest.robot_joint import RobotError
from sj_pretest.workspace_guard import TCPWorkspaceGuard,WorkspaceAlarm
import test_h_fault_diagnostics as diagnostics
from test_yz_revision import O,state

CFG=load_json(ROOT/'configs/h_yz_config.json')['motion_evidence']

class RuntimeRelaxationTests(unittest.TestCase):
    def test_bounded_rest_allows_300um_range_100um_net_without_reversals(self):
        proof=BoundedRest(CFG);proof.short=SimpleNamespace(add=lambda *_:False)
        for i in range(61):
            x=.0003*i/30 if i<=30 else .0003-(.0002*(i-30)/30)
            sample=state(10.+i*.02,pose=(O[0]+x,*O[1:3],.005*i/60,0.,0.))
            sample.actual_q_deg=tuple(q+math.degrees(.005*i/60) for q in sample.actual_q_deg)
            accepted=proof.add(sample,True,True,sample.host_ns)
        self.assertTrue(accepted);self.assertEqual(proof.kind,'bounded_RTDE_readout_window')

    def test_bounded_rest_still_rejects_changes_beyond_requested_ranges(self):
        for kind in ('position','net','joint','orientation'):
            with self.subTest(kind=kind):
                proof=BoundedRest(CFG);proof.short=SimpleNamespace(add=lambda *_:False)
                for i in range(61):
                    x=(.00031 if i==30 else 0.) if kind=='position' else (.000101*i/60 if kind=='net' else 0.)
                    sample=state(10.+i*.02,pose=(O[0]+x,*O[1:3],.0051*i/60 if kind=='orientation' else 0.,0.,0.))
                    if kind=='joint':sample.actual_q_deg=tuple(q+math.degrees(.0051*i/60) for q in sample.actual_q_deg)
                    accepted=proof.add(sample,True,True,sample.host_ns)
                self.assertFalse(accepted)

    def test_validated_start_1_to_5mm_warns_and_above_5mm_rejects(self):
        for mm in (.99,1.,1.01,5.,5.01):
            with self.subTest(mm=mm):
                owner=diagnostics.FaultDiagnosticsTests().owner();now=time.perf_counter()
                current=state(now-.01,pose=(O[0],O[1]+mm/1000,*O[2:]))
                owner._rest_proof=current;owner._validated_start=state(now-.05)
                owner.read_state=lambda **_:current
                if mm>5.:
                    with self.assertRaises(RobotError):owner.final_send_yz(O)
                else:
                    owner.final_send_yz(O);owner.warn_after_yz_send()
                    self.assertEqual(bool(owner.signals.warning_rows()),mm>1.)

    def test_existing_yz_sender_dispatches_once_after_connection_warning(self):
        owner=diagnostics.FaultDiagnosticsTests().owner();now=time.perf_counter()
        current=state(now-.01,pose=(O[0],O[1]+.003,*O[2:]))
        owner._rest_proof=current;owner._validated_start=state(now-.05);owner.read_state=lambda **_:current
        owner._H_prepare_send=lambda _:None;owner._H_refresh_rest_before_lock=lambda _:None
        owner.validate_cartesian_path=Mock(side_effect=AssertionError('unexpected connection retry'))
        control=SimpleNamespace(isPoseWithinSafetyLimits=lambda _:True,moveL=Mock(return_value=True))
        owner._robot=SimpleNamespace(control=control)
        owner._execute_yz_path(SimpleNamespace(start=O,bound_vertices=lambda:[O]),[list(O)+[.005,.1,0.]],'offline')
        control.moveL.assert_called_once();owner.validate_cartesian_path.assert_not_called()
        self.assertIn('validated_connection_1_to_5mm',[w['code'] for w in owner.signals.warning_rows()])

    def path(self,blend=False):
        path=SimpleNamespace(axes=(1,2),xy=((0.,0.),(10.,0.),(0.,0.)),is_reset=False,row=SimpleNamespace(blend_middle=blend))
        path.pose=lambda xy:(0.,xy[0]/1000,.5+xy[1]/1000,0.,0.,0.)
        path.end=path.pose(path.xy[-1]);return path

    def test_segment_250ms_age_2mm_waypoints_and_2mm_final_tolerance(self):
        path=self.path();proof=SegmentEvidence(path,900_000_000,.9,cfg=CFG)
        sample=state(1.,rate=10.,pose=path.pose((8.5,1.)),axis=1)
        self.assertFalse(proof.update(sample,1,sample.host_ns+250_000_000));self.assertEqual(proof.segment,1)
        sample=state(1.02,rate=10.,pose=path.pose((1.5,0.)),axis=1);sample.actual_tcp_speed=(0.,-.01,0.,0.,0.,0.)
        self.assertFalse(proof.update(sample,1,sample.host_ns));self.assertEqual(proof.segment,2)
        sample=state(1.04,pose=path.pose((1.5,0.)))
        self.assertTrue(proof.update(sample,-1,sample.host_ns));self.assertEqual(proof.warnings,[])

    def test_blend_and_3mm_overshoot_are_shape_tolerances(self):
        for blend,xy in ((True,(8.5,3.4)),(False,(12.9,0.))):
            path=self.path(blend);proof=SegmentEvidence(path,900_000_000,.9)
            sample=state(1.,rate=10.,pose=path.pose(xy),axis=1)
            proof.update(sample,1,sample.host_ns);self.assertEqual(proof.segment,1)

    def test_stationary_normal_end_warns_without_inventing_waypoint_events(self):
        path=self.path();proof=SegmentEvidence(path,900_000_000,.9,cfg=CFG)
        sample=state(1.,rate=10.,pose=path.pose((6.,0.)),axis=1)
        self.assertFalse(proof.update(sample,1,sample.host_ns))
        sample=state(1.02,pose=path.pose((2.5,0.)))
        self.assertTrue(proof.update(sample,-1,sample.host_ns));self.assertEqual(proof.events,[])
        self.assertAlmostEqual(proof.warnings[0]['endpoint_error_mm'],2.5)

    def test_fake_idle_motion_and_stale_feedback_cannot_use_quality_fallback(self):
        for kind in ('never_active','moving','unsafe','stale'):
            path=self.path();proof=SegmentEvidence(path,900_000_000,.9,cfg=CFG)
            proof.active_observed=kind!='never_active'
            sample=state(1.,pose=path.pose((2.5,0.)),rate=3. if kind=='moving' else 0.,axis=1)
            if kind=='unsafe':sample.safety_mode=3
            self.assertFalse(proof.update(sample,-1,sample.host_ns+(301_000_000 if kind=='stale' else 0)))
            self.assertEqual(proof.warnings,[])

    def test_100mm_trip_and_99mm_plan_boundary_are_unchanged(self):
        guard=object.__new__(TCPWorkspaceGuard)
        guard.radius_m=.1;guard.effective_radius_mm=100.;guard.pose=O;guard.alarm=None
        guard._lock=threading.RLock();guard._writer=None
        guard.trip=Mock(side_effect=WorkspaceAlarm('100 mm'))
        guard.check(state(1.,pose=(O[0]+.0999,*O[1:])))
        with self.assertRaises(WorkspaceAlarm):guard.check(state(1.02,pose=(O[0]+.1,*O[1:])))
        owner=diagnostics.FaultDiagnosticsTests().owner();owner._robot=SimpleNamespace(control=Mock())
        owner._H_prepare_send=Mock()
        path=SimpleNamespace(start=O,bound_vertices=lambda:[(O[0]+.099,*O[1:])])
        with self.assertRaisesRegex(RobotError,'99mm'):owner._execute_yz_path(path,[],'offline')
        owner._H_prepare_send.assert_not_called();owner._robot.control.moveL.assert_not_called()

    def test_yz_joint_speed_limits_are_unchanged(self):
        owner=diagnostics.FaultDiagnosticsTests().owner()
        owner.speed_evidence=SimpleNamespace(last_stamp=None,add=lambda *_:False)
        for axis,limit in enumerate((30.,30.,30.,45.,30.,30.)):
            sample=state(1.);speeds=[0.]*6;speeds[axis]=limit;sample.actual_qd_deg_s=tuple(speeds)
            self.assertIsNone(owner.observe_yz_state(sample))
            speeds[axis]=limit+.01;sample.actual_qd_deg_s=tuple(speeds)
            self.assertIn('关节实测速度超限',owner.observe_yz_state(sample))
