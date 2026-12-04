"""Independent H2 contracts. Only fake endpoints and retained local images."""
import copy,csv,math,sys,tempfile,threading,time,unittest,zipfile
from dataclasses import replace,asdict
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import cv2,numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'tests'),str(ROOT)]
from h_group.common import StateCache,load_json,save_json
from h_group.queue_plan import *
from h_group.frame_preflight import *
from h_group.h2_runtime import QueueMotionOwner,SegmentEvidence,BoundedRest,LightCapture,H2Session
from h_group.hardware import NominalMotionOwner
from h_group.runner import Signals
from h_group.trajectory import NominalXRoundTrip
from h_group.characteristic_batch import review_zip
from h_group.plane_calibration import fit_model,MARKER,COORDINATES
from h_group.calibration_capture import ordered_corner_observation
from sj_pretest.robot_joint import HardwareJointRobot,RobotError
from test_h_core import FakeUR
OUT=ROOT/'validation/h2';OUT.mkdir(parents=True,exist_ok=True)
ORIGIN=(0.,0.,.5,0.,0.,0.)


def state(t,pose=ORIGIN,speed=(0.,)*6,stamp=None):
    return SimpleNamespace(host_ns=int(t*1e9),robot_timestamp_s=t if stamp is None else stamp,
        actual_tcp_pose=tuple(pose),actual_tcp_speed=tuple(speed),actual_qd_rad_s=(0.,)*6,
        actual_qd_deg_s=(0.,)*6,actual_q_deg=(0.,)*6,safety_mode=1)


def cal():
    return dict(valid=True,calibration_id='TEST_FIELD',kind='field',date='2026-12-02',camera_serial='FAKE',placement_id='P',
        model='G',input_units='visual_um',output_units='base_um',board_inner_corners=[11,8],square_mm=3.,
        G_visual_rows_robot_columns=[[1.,0.],[0.,1.]],visual_mm_per_pixel=.05,
        marker_definition=MARKER,pixel_coordinate_system=COORDINATES,image_settings=dict(resolution_wh=[1936,1464],roi=None))


def observation(x=500,y=400,spacing=20):
    points=[[x+c*spacing,y+r*spacing] for r in range(8) for c in range(11)]
    return dict(valid=True,corners_px=points,resolution_wh=[1936,1464],horizontal_spacing_px=spacing,vertical_spacing_px=spacing,
        d_px=spacing,visual_mm_per_pixel=.05)


def evaluate_at(plan,obs=None,data=None,wh=(1936,1464),origin=ORIGIN,guard=ORIGIN):
    return evaluate(plan,obs or observation(),data or cal(),actual_wh=wh,camera_serial='FAKE',placement_id='P',origin=origin,guard_center=guard)


def owner_for(cls=QueueMotionOwner,pose=ORIGIN):
    signals=Signals();signals.cfg=load_json(ROOT/'configs/h_config.json')
    device=FakeUR();device.pose=list(pose);device.receive.getActualQd=lambda:[0.]*6
    old=device.read_state
    def read():
        row=old();row['actual_tcp_pose']=device.pose.copy();return row
    device.read_state=read
    owner=cls(StateCache(),signals,robot_factory=lambda:device);owner.connect(require_control=True)
    owner.workspace_guard=SimpleNamespace(pose=ORIGIN,check=lambda _:None)
    owner.workspace_guard_healthy=lambda:True
    return owner,device,signals


class H2Contracts(unittest.TestCase):
    def test_01_actual_C_sender_entire_A_B_and_scaled(self):
        records=[]
        for scale in (1.,.7):
            totals=[]
            for batch in ('A','B'):
                plan=make_plan(batch,scale=scale);commands=[];resets=0
                for row in plan.trials:
                    if row.static:continue
                    owner,device,s=owner_for(NominalMotionOwner if row.family=='H1' else QueueMotionOwner)
                    if row.family=='H1':
                        path=NominalXRoundTrip(ORIGIN,row.name);owner.validate_cartesian_path(path,max_speed_mm_s=5.);owner.execute_nominal(path)
                    else:
                        owner.authority=DispatchAuthority(plan,ORIGIN,owner.session_id,threading.Event())
                        path=QueuePath(plan,row.trial_id,ORIGIN);owner.prepare_queue_path(path);owner.execute_queue_path(path)
                    submitted=device.control.calls[-1]
                    self.assertEqual(submitted[0],'nominal_moveL');self.assertIs(submitted[2],True)
                    commands.append(dict(trial_id=row.trial_id,kind='main',actual_submitted=submitted[1]))
                    for w in submitted[1]:self.assertEqual(w[2:6],list(ORIGIN[2:]));self.assertLessEqual(w[6],.05)
                    if row.reset:
                        device.pose=list(path.end);reset=QueuePath(plan,row.trial_id,ORIGIN,True)
                        owner.prepare_queue_path(reset);owner.execute_queue_path(reset);resets+=1
                        cmd=device.control.calls[-1][1];self.assertEqual(cmd,[list(ORIGIN)+[.005,.1,0.]])
                        commands.append(dict(trial_id=row.trial_id,kind='reset',actual_submitted=cmd))
                self.assertEqual((len(commands)-resets,resets),(43,20) if batch=='A' else (6,3))
                totals.append(len(commands));save_json(OUT/f'fake_actual_commands_{batch}_{scale}.json',commands)
            self.assertEqual(sum(totals),72);records.append(dict(scale=scale,moveL_count=sum(totals)))
        save_json(OUT/'actual_dispatch_counts.json',records)

    def test_02_table_independent_critical_coordinates_parameters(self):
        p=make_plan('A');self.assertEqual([r.trial_id for r in p.trials],[f'A{i:02}' for i in range(1,45)])
        expected={'A10':(.030,1.),'A13':(.050,1.8),'A21':(.015,.4),'A24':(.030,1.),'A33':(.015,.4),'A36':(.030,1.)}
        for trial_id,(v,a) in expected.items():
            cmd=QueuePath(p,trial_id,ORIGIN).command();self.assertTrue(all(w[6:8]==[v,a] for w in cmd))
        mixed=QueuePath(p,'A41',ORIGIN).command();self.assertEqual([w[6:8] for w in mixed],[[.005,.1],[.015,.4],[.03,1.],[.03,1.]])
        for row in p.trials[3:]:
            cmd=QueuePath(p,row.trial_id,ORIGIN).command()
            self.assertEqual([w[8] for w in cmd],[.002,0.] if row.trial_id in ('A39','A40') else [0.]*len(cmd))
        self.assertEqual(QueuePath(p,'A19',ORIGIN).xy,((0.,0.),(10.,0.),(0.,0.),(10.,0.),(0.,0.)))
        self.assertEqual(QueuePath(p,'A33',ORIGIN).xy[-1],(2.93,7.07))
        self.assertAlmostEqual(QueuePath(p,'A27',ORIGIN).end[0],.01)
        self.assertEqual(make_plan('A',probe_acceleration=2.).trials[12:15][0].limits.acceleration_m_s2,2.)

    def test_03_speed_margin_C_monitor_old_H1_and_joint_protections(self):
        old,_,_=owner_for(NominalMotionOwner)
        self.assertEqual(old.cartesian_speed_limits()[0],20.)
        self.assertFalse(old.cartesian_observation_safe(state(1,speed=(.03,0,0,0,0,0))))
        owner,_,_=owner_for();plan=make_plan('A')
        for trial_id,v,ceiling in [('A07',15,22.5),('A10',30,45),('A13',50,75)]:
            owner.active_path=QueuePath(plan,trial_id,ORIGIN)
            self.assertEqual(owner.cartesian_speed_limits()[0],ceiling);self.assertGreaterEqual(ceiling,1.4*v)
            self.assertTrue(owner.cartesian_observation_safe(state(1,speed=(v*1.4/1000,0,0,0,0,0))))
            self.assertFalse(owner.cartesian_observation_safe(state(1,speed=((ceiling+.1)/1000,0,0,0,0,0))))
        bad=state(1);bad.actual_qd_deg_s=(11.,0,0,0,0,0);self.assertFalse(owner.cartesian_observation_safe(bad))
        with self.assertRaises(ValueError):NominalXRoundTrip(ORIGIN).command(30.)

    def test_04_scope_duplicates_cancellation_reset_and_origin(self):
        p=make_plan('A');path=QueuePath(p,'A27',ORIGIN);event=threading.Event();a=DispatchAuthority(p,ORIGIN,'s',event)
        with self.assertRaises(ValueError):a.consume(QueuePath(p,'A27',ORIGIN,True),'s')
        a.consume(path,'s')
        for obj,sid in [(path,'s'),(QueuePath(p.scaled(),'A27',ORIGIN),'s'),(path,'new')]:
            with self.assertRaises(ValueError):a.consume(obj,sid)
        event.set()
        with self.assertRaises(ValueError):a.consume(QueuePath(p,'A30',ORIGIN),'s')
        with self.assertRaises(ValueError):QueuePath(replace(p,trials=p.trials[:-1]),'A27',ORIGIN)
        with self.assertRaises(ValueError):QueuePath(p,'A01',ORIGIN)
        owner,device,_=owner_for();owner.workspace_guard.pose=(.015,0,.5,0,0,0)
        path=QueuePath(p,'A16',ORIGIN)
        with self.assertRaises(RobotError):owner.prepare_queue_path(path)
        self.assertFalse(device.control.calls)

    def test_05_G_convention_swapped_signs_scale_roundtrip(self):
        data=cal();data['G_visual_rows_robot_columns']=[[0.,1.],[-1.,0.]]
        g,inv,s,_=field_g(data,observation());np.testing.assert_allclose(g@[1.,0.]/s,[0.,-20.])
        for xy in ([1,0],[-3,2],[4,-5]):np.testing.assert_allclose(inv@(s*(g@xy/s)),xy)
        result=evaluate_at(make_plan('B'),data=data);self.assertEqual(result['status'],'green')

    def test_06_preflight_green_red_scaled_H1_never_scaled(self):
        p=make_plan('A');self.assertEqual(evaluate_at(p)['status'],'green')
        # Y extent of 200px fails, 140px passes while H1 remains clear.
        obs=observation(y=1090)
        self.assertEqual(evaluate_at(p,obs)['status'],'red')
        self.assertEqual(evaluate_at(p.scaled(),obs)['status'],'green')
        self.assertEqual(p.scaled().sha256,p.scaled().scaled().sha256)
        result=evaluate_at(p.scaled(),observation(x=1520,y=400))
        self.assertEqual(result['status'],'red');self.assertIn(result['limiting_trial'],('A02','A03'))

    def test_07_actual_1096_height_rejects_1464_declaration(self):
        result=evaluate_at(make_plan('A'),wh=(1936,1096));self.assertEqual(result['status'],'unverified')
        data=cal();data['image_settings']['resolution_wh']=[1936,1096];obs=observation(y=1000);obs['resolution_wh']=[1936,1096]
        self.assertEqual(evaluate_at(make_plan('A'),obs,data,(1936,1096))['status'],'red')

    def test_08_translation_sign_and_impossible_and_fixed_guard(self):
        p=make_plan('B');result=evaluate_at(p,observation(x=1510))
        self.assertEqual(result['status'],'red');self.assertLess(result['suggested_base_move_mm'][0],0.)
        data=cal();data['image_settings']['resolution_wh']=[300,300];obs=observation(x=50,y=50);obs['resolution_wh']=[300,300]
        result=evaluate_at(p,obs,data,(300,300));self.assertFalse(result['translation_feasible'])
        self.assertIsNone(result['suggested_base_move_mm'])
        # A mathematically feasible pixel shift may still violate the fixed sphere.
        result=evaluate_at(p,observation(x=1900));self.assertFalse(result['suggestion_guard_compatible'])

    def test_09_missing_singular_high_residual_G_and_roi(self):
        data=cal();data['G_visual_rows_robot_columns']=[[1,1],[1,1]]
        self.assertEqual(evaluate_at(make_plan('A'),data=data)['status'],'unverified')
        data=cal();data['accuracy']={'rms_um':10000}
        self.assertEqual(evaluate_at(make_plan('A'),data=data)['status'],'green')
        data['image_settings']['roi']=[0,0,400,300]
        self.assertEqual(evaluate_at(make_plan('A'),data=data)['status'],'red')
        self.assertEqual(evaluate_at(make_plan('A'),{'valid':False,'reason':'missing'})['status'],'unverified')

    def test_10_stale_green_B_separate_new_context(self):
        p=make_plan('A');token=GreenToken(p.sha256,digest({'site':1}),1000,ORIGIN,ORIGIN)
        self.assertTrue(token.valid_for(p,{'site':1},ORIGIN,ORIGIN,2000))
        for other,ctx,pose,now in [(p.scaled(),{'site':1},ORIGIN,2000),(make_plan('B'),{'site':1},ORIGIN,2000),(p,{'site':2},ORIGIN,2000),(p,{'site':1},(.001,0,.5,0,0,0),2000),(p,{'site':1},ORIGIN,3_000_000_000)]:
            self.assertFalse(token.valid_for(other,ctx,pose,ORIGIN,now))

    def test_11_admission_blocks_site_unknown_high_probe_no_silent_downgrade(self):
        p=make_plan('A');self.assertTrue(admission_errors(p,{}))
        registration=dict(robot_model='UR10 CB3',polyscope='3.15 TEST',installation='fixture',safety_settings='fixture',pose_basis='fixture',active_tcp=[0]*6,total_mass_kg=1.,cog_m=[0]*3,camera_roi_offset_px=[0,0],camera_geometry_source='FAKE',
            source='FAKE ONLY',recorded_at='2026-12-02',placement_id='P',loaded=False,field_verified=True,allowed_command_mm_s=50.,allowed_acceleration_m_s2=1.8,allowed_observed_mm_s=75.)
        self.assertFalse(admission_errors(p,registration))
        self.assertTrue(any('A13' in e for e in admission_errors(p,dict(registration,allowed_acceleration_m_s2=1.2))))
        self.assertTrue(admission_errors(make_plan('B'),registration))
        self.assertTrue(admission_errors(make_plan('A',probe_acceleration=2.),registration))

    def test_12_ordered_segments_Y_V_reversals_blend_fake_idle(self):
        reports=[]
        for trial_id in ('A16','A19','A21','A27','A33','A39','A41'):
            path=QueuePath(make_plan('A'),trial_id,ORIGIN);proof=SegmentEvidence(path,1_000_000_000,1.);t=1.;done=False
            for a,b in zip(path.xy,path.xy[1:]):
                d=(np.array(b)-a)/1000
                for u in np.linspace(.05,1.,21):
                    t+=.008;xy=(np.array(a)+(np.array(b)-a)*u)/1000
                    st=state(t,(xy[0],xy[1],.5,0,0,0),tuple(np.r_[d/max(np.linalg.norm(d),1e-9)*.005,0,0,0,0]))
                    done=proof.update(st,1,int(t*1e9))
            t+=.008;done=proof.update(state(t,path.end),-1,int(t*1e9))
            self.assertTrue(done,(trial_id,proof.events));self.assertEqual(len(proof.events),len(path.xy)-1)
            reports.append(dict(trial_id=trial_id,events=proof.events))
            fake=SegmentEvidence(path,1_000_000_000,1.)
            self.assertFalse(fake.update(state(2,path.end),-1,2_000_000_000))
        save_json(OUT/'segment_evidence.json',reports)

    def test_13_stale_backward_feedback_never_confirms(self):
        path=QueuePath(make_plan('B'),'B02',ORIGIN);p=SegmentEvidence(path,1_000_000_000,1.)
        self.assertFalse(p.update(state(.9,path.end),-1,1_100_000_000))
        self.assertFalse(p.update(state(1.1,path.end,stamp=.5),-1,1_100_000_000))
        self.assertFalse(p.update(state(1.1,path.end),-1,2_000_000_000))

    def test_14_bounded_ring_vs_drift_multiple_phases_idle(self):
        cfg=load_json(ROOT/'configs/h_config.json')['motion_evidence'];report=[]
        for phase in np.linspace(0,2*math.pi,8,endpoint=False):
            for mode in ('ring','drift','stale'):
                proof=BoundedRest(cfg);passed=False;rows=[]
                for i in range(151):
                    t=i*.02;x=20e-6*math.exp(-t/2)*math.sin(4*math.pi*t+phase) if mode=='ring' else .00025*t
                    st=state(10+t,(x,0,.5,0,0,0),stamp=10. if mode=='stale' else 10+t)
                    yes=proof.add(st,True,True,st.host_ns);rows.append(dict(t=t,x_m=x,accepted=yes))
                    # A single short window near a turning point is original RestEvidence.
                    # Persistent motion must never pass, across every starting phase.
                    if yes:passed=True;break
                self.assertEqual(passed,mode=='ring',(phase,mode,proof.kind))
                report.append(dict(phase=float(phase),mode=mode,passed=passed,kind=proof.kind,raw_samples=rows))
        save_json(OUT/'bounded_ring_vs_drift.json',report)

    def test_15_strict_collinear_rejected_near_collinear_kept(self):
        b=np.array([[0,0],[1,0],[0,1],[1,1]],float);p=np.c_[b[:,0]+b[:,1],2*(b[:,0]+b[:,1])]
        with self.assertRaises(ValueError):fit_model('G',p,b,.05)
        p=np.c_[b[:,0],b[:,1]*1e-8];self.assertIsNotNone(fit_model('G',p,b,.05))

    def test_16_camera_new_frame_timeout_has_zero_sends(self):
        signals=Signals();session=SimpleNamespace(signals=signals)
        light=LightCapture(session)
        with self.assertRaises(TimeoutError):light.fresh(time.perf_counter_ns(),.01)
        old=SimpleNamespace(host_ns=10);light.latest=old
        with self.assertRaises(TimeoutError):light.fresh(20,.01)

    def test_17_light_review_zip_CRC_index_and_no_raw(self):
        with tempfile.TemporaryDirectory(dir=OUT) as folder:
            root=Path(folder);save_json(root/'batch_summary.json',dict(state='aborted',correction_sent=False))
            (root/'frames.raw').write_bytes(b'not included');(root/'small.csv').write_text('x,y\n1,\n',encoding='utf-8')
            out=review_zip(root,{})
            with zipfile.ZipFile(out) as z:
                self.assertIsNone(z.testzip());self.assertNotIn('frames.raw',z.namelist());self.assertIn('review_index.json',z.namelist())

    def test_18_real_retained_board_detection_and_roi_coordinates(self):
        example=load_json(ROOT/'configs/h_replay_example.json');cap=cv2.VideoCapture(example['video']);cap.set(cv2.CAP_PROP_POS_FRAMES,example['start_index'])
        ok,image=cap.read();cap.release();self.assertTrue(ok,'historical image missing; no synthetic substitution')
        measurements=[]
        for i in range(3):
            start=time.perf_counter_ns();obs=ordered_corner_observation(image,{})
            elapsed=(time.perf_counter_ns()-start)/1e6;self.assertTrue(obs['valid']);self.assertEqual(len(obs['corners_px']),88)
            measurements.append(elapsed)
        save_json(OUT/'retained_image_preflight_timing.json',dict(source=example['video'],frame_index=example['start_index'],actual_wh=list(image.shape[1::-1]),
            recognition_ms=measurements,observation=obs,device_connections=0,synthetic=False,field_preflight='未实测'))



class YZFinishingPreflightTests(unittest.TestCase):
    def evaluate_yz(self,obs=None,roi=None,matrix=None):
        data=cal();data.update(plane='YZ',base_axes=['Y','Z'],camera_serial='DA8770877')
        data['image_settings'].update(roi=roi,camera_matrix=matrix,distortion=[0.]*5)
        return evaluate(make_plan('A',plane='YZ'),obs or observation(),data,actual_wh=(1936,1464),
            camera_serial='DA8770877',placement_id='P',origin=ORIGIN,guard_center=ORIGIN)

    def test_legacy_mask_warns_but_real_frame_and_roi_still_reject(self):
        matrix=[[1000.,0.,968.],[0.,1000.,732.],[0.,0.,1.]]
        invalid=np.full((1464,1936),-1.,np.float32)
        with patch('h_group.frame_preflight.cv2.initUndistortRectifyMap',return_value=(invalid,invalid)):
            result=self.evaluate_yz(matrix=matrix)
            self.assertEqual(result['status'],'green',result)
            self.assertTrue(result['warnings'])
            self.assertEqual(self.evaluate_yz(observation(x=40),matrix=matrix)['status'],'red')
            self.assertEqual(self.evaluate_yz(roi=[450,350,300,300],matrix=matrix)['status'],'red')
        result=self.evaluate_yz(matrix=[[1.,0.],[0.,1.]])
        self.assertEqual(result['status'],'green');self.assertTrue(result['warnings'])

    def test_yz_limits_and_actual_ik_use_new_joint_ceiling_only_in_yz(self):
        from sj_pretest.h_safety import YZSafety
        owner=HardwareJointRobot.__new__(HardwareJointRobot);owner._h_safety_profile=YZSafety()
        self.assertEqual(owner.cartesian_speed_limits(),(150.,(30.,30.,30.,45.,30.,30.)))
        self.assertEqual(QueuePath(make_plan('A',plane='YZ'),'A13',ORIGIN).limits.joint_deg_s,(30.,30.,30.,45.,30.,30.))
        self.assertEqual(QueuePath(make_plan('A'),'A13',ORIGIN).limits.joint_deg_s,(10.,10.,10.,20.,10.,10.))
        owner._abort=None;owner.synthetic=True;owner.robot_factory=None
        owner.workspace_guard=SimpleNamespace(radius_m=.1,pose=ORIGIN,check=lambda _:None)
        owner.workspace_guard_healthy=lambda:True
        owner.read_state=lambda:state(1.)
        owner._H_validate_start=lambda _: (state(1.),[])
        owner._control_lock=threading.RLock()
        owner.cartesian_speed_limits=lambda:(150.,(10.,10.,10.,20.,10.,10.))
        end=(.001,0.,.5,0.,0.,0.)
        control=SimpleNamespace(moveL=lambda *_:True,getAsyncOperationProgress=lambda:-1,
            getInverseKinematics=lambda pose,qnear: [math.radians(.4) if pose[0] else 0.]+[0.]*5,
            isPoseWithinSafetyLimits=lambda _:True,isJointsWithinSafetyLimits=lambda _:True)
        owner._robot=SimpleNamespace(control=control)
        path=SimpleNamespace(command=lambda *_:[],bound_vertices=lambda:[ORIGIN,end],corner=end,samples=lambda:[ORIGIN,end])
        owner.validate_cartesian_path(path,max_speed_mm_s=50.)
        self.assertAlmostEqual(owner._path_preflight_report['samples'][-1]['predicted_joint_speed_deg_s'][0],20.)
        self.assertEqual(owner._path_preflight_report['joint_speed_limits_deg_s'],[30.,30.,30.,45.,30.,30.])

if __name__=='__main__':unittest.main(verbosity=2)
