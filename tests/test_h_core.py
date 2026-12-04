import ast,csv,importlib.util,math,sys,tempfile,time,unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src'));sys.path.insert(0,str(ROOT))
from h_group.common import load_json,StateCache
from h_group.configuration import Calibration,read_config
from h_group.control_math import Controllers,VirtualMapper,jacobian_y,integrated_shear
from h_group.streams import LatestFrameSlot,LatestResult
from h_group.shadow import ShadowEngine
from h_group.runner import Signals
from h_group.trajectory import NominalXRoundTrip
from h_group.hardware import NominalMotionOwner
from h_group.locked_math import B,MU,N,TOP
from sj_pretest.kinematics import forward_kinematics

class DummyArtifacts:
    run_id='UNIT';mode='practice';started_ns=0
class FakeReceive:
    def getActualQd(self):return [.01,.02,.03,.04,.05,.06]
    def getActualCurrent(self):return [1.,2.,3.,4.,5.,6.]
    def getTargetQ(self):return [.2,-2.9,2.5,-2.3,-.3,-1.9]
    def getTargetTCPPose(self):return [0,0,.5,0,0,0]
    def getActualTCPSpeed(self):return [0.]*6
    def getTargetTCPSpeed(self):return [0.]*6
class FakeControl:
    def __init__(self):self.calls=[]
    def moveL(self,path,asynchronous):self.calls.append(('nominal_moveL',path,asynchronous));return True
    def isPoseWithinSafetyLimits(self,p):return True
    def getInverseKinematics(self,p,q):return q
    def isJointsWithinSafetyLimits(self,q):return True
    def stopL(self,a):self.calls.append(('stopL',a));return True
    def triggerProtectiveStop(self):self.calls.append(('protective_stop',));return True
    def getAsyncOperationProgress(self):return -1
class FakeUR:
    def __init__(self):self.receive=FakeReceive();self.control=FakeControl();self.dashboard_info={'safety_status':'NORMAL'};self.motion_command_time=None
    def connect(self,**kw):pass
    def read_state(self):return {'host_ns':time.perf_counter_ns(),'robot_timestamp_s':time.perf_counter(),'actual_q_rad':self.receive.getTargetQ(),'actual_tcp_pose':[0,0,.5,0,0,0],'actual_tcp_speed':[0]*6,'safety_mode':1,'robot_mode':7,'runtime_state':2,'speed_scaling':1.,'robot_status_bits':3,'safety_status_bits':1}
    def stop_motion(self):self.control.stopL(1.)

class CoreTests(unittest.TestCase):
    def setUp(self):self.cfg=read_config(ROOT/'configs/h_config.json');self.cal=Calibration(load_json(ROOT/'configs/h_offline_calibration.json'))
    def test_cross_term_matrix_direction_and_single_unit_conversion(self):
        g=np.array(self.cal.data['G_visual_rows_robot_columns']);base=np.array([125.,-37.]);visual_mm=g@base/1000
        np.testing.assert_allclose(self.cal.convert(visual_mm),base,rtol=0,atol=1e-12)
    def test_empty_singular_bad_units_rejected(self):
        self.assertFalse(Calibration(load_json(ROOT/'configs/h_xy_calibration.json')).valid)
        for patch in [{'G_visual_rows_robot_columns':[[1,1],[1,1]]},{'input_units':'mm'}]:
            data=dict(self.cal.data,**patch);self.assertFalse(Calibration(data).valid)
        # R4.2 explicitly removes H shadow-only accuracy/condition hard locks.
        poor=Calibration(dict(self.cal.data,G_visual_rows_robot_columns=[[1,0],[0,1e-9]]))
        self.assertTrue(poor.valid);self.assertTrue(np.isfinite(poor.convert([1e-9,1e-9])).all())
        with self.assertRaises(ValueError):self.cal.require_field()
    def test_calibration_fit_uses_both_known_axes(self):
        from calibrate_xy import fit
        G=np.array([[1.2,.3],[-.2,.9]]);pts=[[100,0],[-100,0],[0,100],[0,-100],[50,70]]
        data=dict(calibration_id='UNIT',date='2026-11-27',camera_serial='TEST',placement_id='TEST',samples=[{'base_um':b,'visual_shift_mm':(G@b/1000).tolist()} for b in pts])
        np.testing.assert_allclose(fit(data)['G_visual_rows_robot_columns'],G,atol=1e-14)
    def test_owned_single_slot_and_overwrite_count(self):
        slot=LatestFrameSlot();image=np.ones((10,10),np.uint8);p=SimpleNamespace(frame=image,frame_id=1,host_ns=100,camera_timestamp_raw=7)
        slot.publish(p,'a');image[:]=0;p.frame_id=3;slot.publish(p,'a');image[:]=255
        item=slot.take();self.assertEqual(item.image[0,0],0);self.assertFalse(item.image.flags.writeable);self.assertEqual(slot.overwrites,1);self.assertEqual(slot.missing,1)
    def make_engine(self):return ShadowEngine(self.cfg,LatestResult(),StateCache(),Signals(),DummyArtifacts())
    def result(self,seq=1,fid=1,t=1_000_000_000,e_um=10.,**kw):
        return dict(run_id='UNIT',result_seq=seq,frame_id=fid,frame_host_ns=t,result_ready_ns=t+1_000_000,reference_id='r1',valid=True,reason='',calibration_id='UNIT',base_y_um=e_um,base_x_um=0.,relocalized=False,capture_missing_total=0,slot_overwrites_total=0,**kw)
    def state(self,t):return dict(host_ns=t,q_rad=(.2,-2.9,2.5,-2.3,-.3,-1.9),tcp_offset=(0.,)*6,**{f'actual_current_J{i}_a':.1 for i in range(1,7)})
    def test_distinct_pair_repeat_no_redifference(self):
        eng=self.make_engine();r1=self.result();r2=self.result(seq=2,fid=2,t=1_010_000_000,e_um=20.)
        self.assertFalse(eng.evaluate(r1,self.state(1_002_000_000),1_002_000_000)['math_update'])
        row=eng.evaluate(r2,self.state(1_012_000_000),1_012_000_000);self.assertTrue(row['math_update']);self.assertAlmostEqual(row['v_raw_m_s'],.001)
        repeat=eng.evaluate(r2,self.state(1_020_000_000),1_020_000_000);self.assertTrue(repeat['repeat_frame']);self.assertEqual(repeat['v_raw_m_s'],row['v_raw_m_s']);self.assertFalse(repeat['correction_sent'])
    def test_invalid_old_relocalized_order_break_chain(self):
        for kind in ['invalid','old','relocalized','backward_time','backward_id']:
            e=self.make_engine();e.evaluate(self.result(),self.state(1_002_000_000),1_002_000_000)
            bad=self.result(seq=2,fid=2,t=1_010_000_000)
            if kind=='invalid':bad.update(valid=False,reason='occluded',base_y_um=None)
            if kind=='relocalized':bad['relocalized']=True
            if kind=='backward_time':bad['frame_host_ns']=999_000_000
            if kind=='backward_id':bad['frame_id']=0
            now=1_500_000_000 if kind=='old' else 1_012_000_000
            row=e.evaluate(bad,self.state(now),now);self.assertFalse(row['math_update'],kind);self.assertTrue(row['would_inhibit'],kind)
            recovery=e.evaluate(self.result(seq=3,fid=3,t=2_000_000_000),self.state(2_002_000_000),2_002_000_000)
            self.assertFalse(recovery['math_update'])
            row=e.evaluate(self.result(seq=4,fid=4,t=2_010_000_000),self.state(2_012_000_000),2_012_000_000);self.assertTrue(row['math_update']);self.assertTrue(row['chain_restart'] if kind!='relocalized' else row['math_update'])
    def test_latest_invalid_replaces_valid(self):
        latest=LatestResult();latest.publish(self.result());latest.publish(dict(self.result(seq=2),valid=False));self.assertFalse(latest.latest()['valid'])
        with self.assertRaises(TypeError):latest.latest()['valid']=True
    def test_deadzone_disabled_and_enabled_recorded(self):
        e=self.make_engine();e.evaluate(self.result(),self.state(1_002_000_000),1_002_000_000)
        row=e.evaluate(self.result(seq=2,fid=2,t=1_010_000_000,e_um=10.001),self.state(1_012_000_000),1_012_000_000);self.assertFalse(row['deadzone_enabled']);self.assertEqual(row['v_raw_m_s'],row['v_used_m_s'])
        e.cfg=dict(self.cfg,deadzone_m_s=1.);row=e.evaluate(self.result(seq=3,fid=3,t=1_020_000_000,e_um=10.002),self.state(1_022_000_000),1_022_000_000);self.assertTrue(row['deadzone_hit']);self.assertEqual(row['v_used_m_s'],0.)
    def test_locked_csv_per_policy(self):
        from validate_locked_reference import validate
        receipt=validate();self.assertTrue(receipt['all_passed']);self.assertEqual([x['rows'] for x in receipt['policies']],[971,971])
    def test_integrated_tangent_cap_not_direct_force_clip(self):
        vc=((TOP-B)/(MU*N))**(1/(N-1));v=2*vc;expected=MU*vc**N+(TOP-B)*(v-vc)
        self.assertAlmostEqual(integrated_shear(v,B,MU,N,TOP),expected);self.assertNotAlmostEqual(expected,min(MU*v**N,TOP))
    def test_virtual_step_and_net_limits_and_no_integration(self):
        m=VirtualMapper(self.cfg['virtual_mapping']);state=self.state(0);rows=[m.map('linear',1e6,state,i) for i in range(30)]
        self.assertTrue(any(r['step_limit_hit'] for r in rows));self.assertTrue(any(r['net_limit_hit'] for r in rows))
        final=rows[-1];again=m.map('linear',1e6,state,31)
        self.assertEqual([final[f'offset_final_rad_J{i}'] for i in range(1,7)],[again[f'offset_final_rad_J{i}'] for i in range(1,7)])
        self.assertFalse(m.map('linear',1.,{},32)['virtual_valid'])
    def test_CB3_jacobian_with_measured_tool_translation(self):
        q=np.array([.2,-2.9,2.5,-2.3,-.3,-1.9]);tcp=[.01,-.02,.03,0,0,0];j=jacobian_y(q,tcp);numeric=[]
        def y(q):T=forward_kinematics(np.rad2deg(q).tolist());return (T[:3,3]+T[:3,:3]@tcp[:3])[1]
        for i in range(6):d=np.zeros(6);d[i]=1e-6;numeric.append((y(q+d)-y(q-d))/2e-6)
        np.testing.assert_allclose(j,numeric,atol=2e-10,rtol=0)
    def test_two_bands_change_submitted_entire_path_accel_only(self):
        a=NominalXRoundTrip([0,0,.5,0,0,0],'standard');b=NominalXRoundTrip([0,0,.5,0,0,0],'gentle')
        aa=np.array(a.command());bb=np.array(b.command());np.testing.assert_array_equal(aa[:,:7],bb[:,:7]);np.testing.assert_array_equal(aa[:,8],bb[:,8]);np.testing.assert_array_equal(aa[:,7]/2,bb[:,7]);self.assertAlmostEqual(aa[0,0],.013)
    def test_fake_hardware_only_one_nominal_path_no_moveJ_or_shadow_writes(self):
        cache=StateCache();signals=Signals();ur=FakeUR();owner=NominalMotionOwner(cache,signals,robot_factory=lambda:ur);owner.connect(require_control=True)
        owner.workspace_guard=SimpleNamespace(pose=(0,0,.5,0,0,0),check=lambda _:None,alarm=None)
        owner.workspace_guard_healthy=lambda:True;owner.tcp_offset=(0.,)*6
        ur.receive.getActualQd=lambda:[0.]*6
        path=NominalXRoundTrip([0,0,.5,0,0,0]);owner.validate_cartesian_path(path,max_speed_mm_s=5.);owner.execute_nominal(path)
        self.assertEqual(len(ur.control.calls),1)
        with self.assertRaises(Exception):owner.execute_nominal(path)
        with self.assertRaises(Exception):owner.move_to_joint([0]*6)
        eng=self.make_engine();state=dict(cache.latest());state['q_rad']=ur.receive.getTargetQ()
        for i in range(30):eng.evaluate(self.result(seq=i+1,fid=i+1,t=1_000_000_000+i*8_000_000,e_um=float(i)),dict(state,host_ns=1_000_000_000+i*8_000_000),1_002_000_000+i*8_000_000)
        self.assertEqual(len(ur.control.calls),1,'shadow writes to robot must remain zero')
        owner._workspace_trip('injected guard alarm');self.assertIn('stopL',[c[0] for c in ur.control.calls]);self.assertIn('protective_stop',[c[0] for c in ur.control.calls])
    def test_qd_rad_and_current_six_checked_without_substitution(self):
        ur=FakeUR();owner=NominalMotionOwner(StateCache(),Signals(),robot_factory=lambda:ur);owner.connect(require_control=True)
        state=owner.read_state();np.testing.assert_array_equal(state.actual_qd_rad_s,[.01,.02,.03,.04,.05,.06]);np.testing.assert_array_equal(state.actual_current_a,[1,2,3,4,5,6]);self.assertEqual(state.to_row()['actual_current_J6_a'],'6.0')
        ur.receive.getActualCurrent=lambda:[1,2];state=owner.read_state();self.assertIsNone(state.actual_current_a);self.assertEqual(state.to_row()['actual_current_J1_a'],'')
    def test_visual_and_capture_configs_namespace_isolated(self):
        from sj_pretest.vendor_shim import vendor_module
        before=dict(vars(vendor_module('config')))
        from h_group.vision_backend import tracker
        self.assertIsNot(vendor_module('config'),tracker.oldconfig)
        for k in ['HIK_EXPOSURE_US','HIK_CAMERA_SERIAL','ROBOT_HOST','ROBOT_POSES_CONFIRMED','VISION_ROI']:self.assertEqual(getattr(vendor_module('config'),k),before[k])
        self.assertTrue(Path(tracker.old.__file__).resolve().is_relative_to(ROOT/'src/h_group/vision_backend/vendor'))
        self.assertFalse(any('baseline_source' in p for p in sys.path))
    def test_no_servo_or_speed_sender_or_unlock_in_H_entry_modules(self):
        for p in (ROOT/'src/h_group').glob('*.py'):
            tree=ast.parse(p.read_text(encoding='utf-8-sig'))
            forbidden=[n.attr for n in ast.walk(tree) if isinstance(n,ast.Attribute) and n.attr in ['servoJ','servoL','speedJ','speedL']]
            self.assertEqual(forbidden,[],str(p))
        self.assertEqual(set(__import__('h_group.locked_math',fromlist=['POLICIES']).POLICIES),{'L3400','Szero'})
if __name__=='__main__':unittest.main()
