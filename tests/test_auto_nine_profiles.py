from pathlib import Path
import copy,threading,unittest,uuid
from h_group.common import save_json,load_json
from h_group.field_profiles import FieldProfiles
from h_group.guard_registration import stationary_samples
from test_yz_revision import Receiver,O
from test_auto_nine_core import OUT
from yz_fixtures import Fixture

class ProfileTests(unittest.TestCase):
    def test_11_profiles_reuse_only_necessary_facts_and_invalidate_changes(self):
        with Fixture(OUT/('profiles_'+uuid.uuid4().hex[:8])) as f:
            profiles=FieldProfiles(f.root,f.context.site);missing=profiles.missing(profiles.load('A'))
            self.assertNotIn('allowed_command_mm_s',missing);self.assertNotIn('total_mass_kg',missing);self.assertIn('clearance_verified',missing)
            row=profiles.save(dict(f.registration('A'),lens=None,synthetic=True))
            self.assertEqual(profiles.missing(profiles.load('A')),[]);self.assertIsNone(row['lens'])
            profiles.change_placement();changed=profiles.load('A');self.assertFalse(changed['clearance_verified']);self.assertEqual(changed['active_tcp'],row['active_tcp'])
            self.assertEqual(profiles.missing(changed),['clearance_verified'])
            profiles.invalidate_physical();changed=profiles.load('A');self.assertIsNone(changed['active_tcp']);self.assertFalse(changed['field_verified'])
            b=dict(f.registration('B'),weight_id='SIMULATED_WEIGHT_1',synthetic=True);profiles.save(b,'B')
            self.assertEqual(profiles.missing(profiles.load('B'),'B'),[])
            self.assertIn('allowed_command_mm_s',profiles.missing(profiles.load('B'),'B',speed=60))
            save_json(OUT/'profile_reuse_and_invalidation.json',dict(synthetic=True,normal_reuse_missing=[],unknown_lens_does_not_block=True,placement_invalidates_clearance=True,tool_change_invalidates_old_TCP_mass_CoG=True,known_weight_reused=True))
    def test_12_stationary_standby_allowed_for_guard_registration_and_origin(self):
        with Fixture(OUT/('running_script_'+uuid.uuid4().hex[:8])) as f:
            class Standby(Receiver):
                def getRuntimeState(self):return runtime
                def getRobotStatus(self):return 3
            stop=threading.Event();cfg=f.context.cfg['motion_evidence'];diagnostics=[]
            for runtime in (0,1,2,4):
                for require_stopped in (True,False):
                    with self.subTest(runtime=runtime,require_program_stopped=require_stopped):
                        states=stationary_samples('TEST_YZ',cfg,stop,receiver_factory=lambda _:Standby(O),
                            require_program_stopped=require_stopped,diagnostic=diagnostics.append)
                        self.assertGreaterEqual(len(states),6)
                        self.assertEqual({state.runtime_state for state in states},{runtime})
                        self.assertEqual(diagnostics[-1]['require_program_stopped'],require_stopped)
                        self.assertTrue(diagnostics[-1]['receive_closed'])
            self.assertIn('independently prove idle',diagnostics[-1]['purpose'])
            save_json(OUT/'running_script_stationary_origin.json',dict(synthetic=True,guard_registration_rejected=False,
                accepted_runtime_states=[0,1,2,4],origin_receive_only_passed=True,evidence=diagnostics[-1]))

class YZFinishingProfileTests(unittest.TestCase):
    def registration(self,batch='A'):
        from h_group.queue_plan import registration_defaults,make_plan
        return registration_defaults(make_plan(batch,plane='YZ'),dict(robot_model='UR10 CB3',loaded=batch=='B',
            pose_basis='RTDE',source='test',recorded_at='test',placement_id='P',camera_geometry_source='runtime',
            active_tcp=None,total_mass_kg=None,cog_m=None,field_verified=True,clearance_verified=True,
            clearance_source='A clearance confirmation',added_mass_kg=2. if batch=='B' else 0.))

    def test_defaults_and_admission_need_no_manual_tool_entries(self):
        from h_group.queue_plan import make_plan,admission_errors
        profiles=FieldProfiles.__new__(FieldProfiles)
        for batch,speed,accel in [('A',50.,1.8),('B',30.,1.)]:
            row=self.registration(batch)
            self.assertEqual([row[k] for k in ('polyscope','installation','safety_settings')],['auto_default']*3)
            self.assertEqual((row['allowed_command_mm_s'],row['allowed_acceleration_m_s2']),(speed,accel))
            self.assertEqual(row['camera_roi_offset_px'],[0,0]);self.assertIsNone(row['total_mass_kg'])
            self.assertEqual(profiles.missing(row,batch),[])
            self.assertEqual(admission_errors(make_plan(batch,plane='YZ'),row),[])
        row=self.registration('B');row['added_mass_kg']=0.
        self.assertIn('added_mass_kg',profiles.missing(row,'B'))
        self.assertTrue(admission_errors(make_plan('B',plane='YZ'),row))

    def test_check_tool_records_cabinet_values_without_comparing_old_manual_values(self):
        from h_group.characteristic_batch import CharacteristicRunner
        from types import SimpleNamespace
        row=SimpleNamespace(registration={'active_tcp':[99.]*6,'total_mass_kg':99.,'cog_m':[99.]*3},summary={})
        settings=dict(tcp_offset=[.02,0.,0.,0.,0.,0.],payload_kg=1.,payload_cog_m=[0.,0.,0.])
        CharacteristicRunner.check_tool(row,settings)
        self.assertEqual(row.summary['controller_tool_readbacks'],settings)
        settings['tcp_offset'][0]=7.
        self.assertEqual(row.summary['controller_tool_readbacks']['tcp_offset'][0],.02)

    def test_headless_A_clearance_and_B_weight_are_the_only_prompts(self):
        from h_group.operator_home import OperatorHome
        from types import SimpleNamespace
        from unittest.mock import Mock,patch
        home=SimpleNamespace(app=SimpleNamespace(root=None),profiles=SimpleNamespace(save=Mock()),
            refresh=Mock(),clearance_confirmed=False,awaiting_weight=False)
        with patch('h_group.operator_home.messagebox.askyesno',return_value=True) as confirm, \
             patch('h_group.operator_home.simpledialog.askfloat',return_value=2.5) as weight:
            self.assertTrue(OperatorHome.facts_dialog(home,'A',self.registration(),{}))
            self.assertEqual(confirm.call_count,1);weight.assert_not_called()
            self.assertTrue(home.clearance_confirmed)
            self.assertTrue(OperatorHome.facts_dialog(home,'B',self.registration('B'),{}))
            self.assertEqual(confirm.call_count,1);self.assertEqual(weight.call_count,1)
            self.assertEqual(home.profiles.save.call_args.args[0]['added_mass_kg'],2.5)
            self.assertTrue(home.awaiting_weight)

