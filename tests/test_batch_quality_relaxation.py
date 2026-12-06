"""Offline quality/recovery tests; archive and hash generation are mocked."""
import csv,io,json,os,tempfile,threading,time,unittest
from queue import Queue
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock,patch
from h_group.artifacts import Artifacts,IncompleteEvidence
from h_group.characteristic_batch import CharacteristicRunner
from h_group.common import ROOT,save_json,load_json
from h_group.runner import Signals
from h_group.ui import App
from h_group.operator_home import OperatorHome
from sj_pretest.recorder import ROBOT_STATE_COLUMNS
from sj_pretest.workspace_guard import WorkspaceAlarm

class FastEvent(threading.Event):
    def wait(self,seconds=None):return self.is_set()

class BatchQualityTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(dir=ROOT/'validation');self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name)

    def runner(self,batch,fail_kind='software'):
        r=object.__new__(CharacteristicRunner)
        count=44 if batch=='A' else 7
        rows=[SimpleNamespace(trial_id=f'{batch}{i+1:02}',name='standard',repeat=1,family='H1',static=True) for i in range(count)]
        r.plan=SimpleNamespace(trials=rows,plane='YZ',batch=batch,scale=1.,probe_acceleration=1.8)
        r.root=self.root/(batch+'_'+fail_kind);r.root.mkdir();r.lock=threading.RLock();r.cancelled=FastEvent()
        r.summary={'state':'ready','trials':[{'trial_id':row.trial_id,'status':'not_started'} for row in rows],
            'timing':{'created_ns':time.perf_counter_ns(),'created_at':'2026-12-05T00:00:00+08:00'}}
        r.approved=True;r.grouped=False;r.group_gate=None;r.session=None;r.active=None;r.green=None
        r.registration={};r.session_roots=[];r.h1_roots=[];r._in_batch_loop=False
        r.batch_lease=SimpleNamespace(lease=SimpleNamespace(owned=True,data={'status':'active'}),children=[],finish=Mock())
        r.precheck=lambda **_:{'status':'green'};r.notify=lambda *_:None;r.calls=[];r.saved_states=[]
        def save():
            r.summary['counts']={kind:sum(item['status']==kind for item in r.summary['trials']) for kind in ('completed','failed','not_started','aborted')}
            r.saved_states.append(r.summary['state'])
            save_json(r.root/'batch_summary.json',r.summary)
        r.save=save
        def trial(row):
            r.calls.append(row.trial_id);signals=Signals();r.active=signals
            child=SimpleNamespace(signals=signals,cleanup_report={'pending':False})
            r.batch_lease.children.append(child)
            if len(r.calls)==1 and fail_kind!='none':
                if fail_kind=='software':signals.fail('report','processing_failed',error='readable data quality defect')
                if fail_kind=='safety':signals.fail('C_guard','workspace_or_watchdog_or_RTDE',error='actual safety trip')
                if fail_kind=='operator':r.cancel();raise InterruptedError('operator stopped')
                if fail_kind=='pending':child.cleanup_report['pending']=True;r.batch_lease.lease.data['status']='unresolved'
                if fail_kind=='connection':raise ConnectionError('disconnect not confirmed')
                if fail_kind=='cleanup_alarm':
                    signals.fail('H2_trial','execution_failure',error='data quality')
                    child.robot=SimpleNamespace(last_yz_send_diagnostic=None,abort_reason=lambda:None)
                    child.art=SimpleNamespace(root=r.root/'session');child.close=lambda:[]
                    def finish():
                        signals.fail('C_guard','workspace_or_watchdog_or_RTDE',error='alarm during stop cleanup')
                        return {'observed_stationary':True}
                    child.finish_stop=finish;r.session=child
                raise IncompleteEvidence('non-safety data problem')
            folder=r.root/'H1'/row.trial_id;folder.mkdir(parents=True);save_json(folder/'metrics.json',{})
            r.active=None;return {'directory':str(folder),'outcome':'completed','warnings':[]}
        r.h1_trial=trial
        return r

    def execute(self,r):
        with patch('h_group.characteristic_batch.review_zip',side_effect=OSError('archive intentionally not executed')), \
             patch('h_group.characteristic_batch.report_fault',return_value=True):
            r.run()

    def test_A44_B7_continue_after_non_safety_trial_failure(self):
        for batch,count in (('A',44),('B',7)):
            r=self.runner(batch);self.execute(r)
            self.assertEqual(len(r.calls),count);self.assertFalse(r.cancelled.is_set())
            self.assertEqual(r.summary['trials'][0]['status'],'failed')
            self.assertTrue(r.summary['trials'][0]['continued_after_cleanup'])
            self.assertEqual(sum(item['status']=='completed' for item in r.summary['trials']),count-1)
            self.assertTrue(r.summary['completed_with_non_safety_failures']);self.assertIn('completed',r.saved_states)
            self.assertEqual(len(load_json(r.root/'batch_summary.json')['non_safety_failures']),1)

    def test_safety_operator_connection_and_pending_abort_remaining_queue(self):
        for kind in ('safety','operator','connection','pending'):
            with self.subTest(kind=kind):
                r=self.runner('B',kind);self.execute(r)
                self.assertEqual(len(r.calls),1);self.assertTrue(r.cancelled.is_set())
                self.assertTrue(all(item['status']=='not_started' for item in r.summary['trials'][1:]))
                if kind=='pending':self.assertEqual(r.batch_lease.lease.data['status'],'unresolved')

    def test_alarm_during_non_safety_cleanup_still_aborts_next_trial(self):
        r=self.runner('B','cleanup_alarm');self.execute(r)
        self.assertEqual(len(r.calls),1);self.assertTrue(r.cancelled.is_set())
        self.assertTrue(any(cause['module']=='C_guard' for cause in r.batch_lease.children[0].signals.causes.others))

    def test_oversize_archive_warns_and_batch_stays_completed_without_zip_or_hash(self):
        r=self.runner('B','none');payload=r.root/'H1/B01/metrics.json'
        original_stat=Path.stat
        def oversized(path,*args,**kwargs):
            stat=original_stat(path,*args,**kwargs)
            return SimpleNamespace(st_mode=stat.st_mode,st_size=191*1024**2) if path==payload else stat
        with patch.object(Path,'stat',oversized), \
             patch('h_group.characteristic_batch.sha_file') as hash_file, \
             patch('h_group.characteristic_batch.zipfile.ZipFile') as archive:
            r.run()
        self.assertEqual(r.summary['state'],'completed');self.assertEqual(len(r.calls),7)
        self.assertIsNone(r.summary['review_zip']);self.assertNotIn('archive_error',r.summary)
        self.assertEqual([w['code'] for w in r.summary['warnings']],['review_zip_budget_exceeded'])
        self.assertEqual(load_json(r.root/'batch_summary.json')['state'],'completed')
        self.assertEqual(load_json(payload),{});self.assertFalse(r.cancelled.is_set())
        hash_file.assert_not_called();archive.assert_not_called()
        self.assertFalse(list(r.root.rglob('*.zip')));self.assertFalse(list(r.root.glob('review_index*.json')))

    def test_manual_B_selection_uses_weight_dialog_without_A_completion(self):
        home=object.__new__(OperatorHome)
        home.app=SimpleNamespace(busy=False,closing=False,root=Mock(),field_calibration=Mock())
        home.site={'robot':{'ip':'127.0.0.1'}};home.profiles=Mock()
        home.profiles.load.return_value={'clearance_verified':True};home.profiles.missing.return_value=[]
        home.scale=Mock();home.scale.get.return_value=1.;home.batch='A'
        home.A_complete=False;home.B_complete=True;home.awaiting_weight=False;home.clearance_confirmed=False
        home.pending_tool=False;home.pending_placement=False
        home.action=Mock();home.heading=Mock();home.detail=Mock();home.message_label=Mock()
        home.message=Mock();home.message.get.return_value=''
        home.guard_ready=Mock(return_value=True);home.selected=Mock(return_value='selected.json')
        with patch('h_group.operator_home.blocked_reason',return_value=None):
            home.switch_batch('B')
            self.assertEqual(home.action.configure.call_args.kwargs['text'],'开始批次 B（7 趟）')
            with patch('h_group.operator_home.simpledialog.askfloat',return_value=2.5) as weight,                  patch('h_group.operator_home.messagebox.askyesno') as clearance:
                self.assertTrue(home.facts_dialog('B',home.profiles.load('B'),{}))
            weight.assert_called_once();clearance.assert_not_called()
        self.assertEqual(home.profiles.save.call_args.args[0]['added_mass_kg'],2.5)
        self.assertTrue(home.awaiting_weight);self.assertFalse(home.A_complete)
        home.app.busy=True;home.switch_batch('A');self.assertEqual(home.batch,'B')

    def test_export_defaults_latest_and_runs_outside_experiment_worker(self):
        old=self.root/'results/hardware/old';latest=old.with_name('latest')
        for folder in (old,latest):save_json(folder/'batch_summary.json',{})
        os.utime(old,(1,1));os.utime(latest,(2,2))
        app=object.__new__(App);experiment_worker=Mock()
        app.root=Mock();app.operator_home=SimpleNamespace(storage_root=self.root)
        app.export_worker=None;app.worker=experiment_worker;app.queue=Queue();app.status=Mock()
        app.busy=False;app.closing=False;app._returned_pending=False;app._last_refresh=time.monotonic()
        started=threading.Event();release=threading.Event()
        def export(*args,**kwargs):
            started.set();release.wait(2.)
            return SimpleNamespace(returncode=0,stdout='',stderr='')
        with patch('h_group.ui.filedialog.askdirectory',return_value=str(latest)) as picker, \
             patch('h_group.ui.subprocess.run',side_effect=export) as process:
            try:
                app.export_batch_tables();self.assertTrue(started.wait(1.))
                self.assertFalse(app.busy);self.assertIs(app.worker,experiment_worker)
                self.assertTrue(app.queue.empty());self.assertEqual(picker.call_args.kwargs['initialdir'],str(latest))
            finally:
                release.set()
                if app.export_worker is not None:app.export_worker.join(3.)
        self.assertFalse(app.export_worker.is_alive())
        command=process.call_args.args[0]
        self.assertEqual(command[1:3],['-B',str(ROOT/'tools/export_batch_tables.py')])
        self.assertEqual(command[3],str(latest));output=Path(command[-1])
        self.assertEqual(output.parent,self.root/'results/analysis')
        app.busy=True
        with patch('h_group.ui.messagebox.showinfo') as popup,patch('h_group.ui.locate_in_explorer') as explorer:
            app._pump()
        popup.assert_called_once();explorer.assert_called_once_with(str(output/'all_trials_metrics.csv'))
        app.queue.put(('tables_exported',{'error':'script failed'}))
        with patch('h_group.ui.messagebox.showerror') as popup,patch('h_group.ui.locate_in_explorer') as explorer:
            app._pump()
        popup.assert_called_once();explorer.assert_not_called()

    def artifact(self):
        art=object.__new__(Artifacts);art.root=self.root/'artifact';art.root.mkdir()
        art.mode='hardware';art.run_id='UNIT';art.lightweight_capture=True;art.warn=Mock()
        art.ticks=SimpleNamespace(fields=('tick_no',));art.vision=SimpleNamespace(fields=('result_seq',))
        return art

    def csv_bytes(self,fields,rows):
        stream=io.StringIO(newline='');writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader();writer.writerows(rows)
        return stream.getvalue().encode('utf-8')

    def test_readable_archived_reconciliation_differences_warn_without_zip_or_hash(self):
        art=self.artifact()
        data={
            'robot_states.csv':self.csv_bytes(ROBOT_STATE_COLUMNS,[dict.fromkeys(ROBOT_STATE_COLUMNS,'0')]),
            'ticks.csv':self.csv_bytes(('tick_no',),[{'tick_no':'1'}]),
            'vision_frames.csv':self.csv_bytes(('result_seq',),[{'result_seq':'1'}]),
        }
        art.runtime_evidence={name:{'rows':2,'fields':list(ROBOT_STATE_COLUMNS) if name=='robot_states.csv' else list(art.ticks.fields if name=='ticks.csv' else art.vision.fields),
            'sha256_file':'old','sha256_cells':'old'} for name in data}
        with patch('hashlib.sha256',return_value=SimpleNamespace(update=lambda *_:None,hexdigest=lambda:'stub')):
            art.validate_archived_records(SimpleNamespace(read=lambda name:data[name]))
        self.assertTrue(art.quality_warnings);art.warn.assert_called()
        self.assertFalse(load_json(art.root/'zip_runtime_verification.json')['verified'])
        self.assertFalse(list(self.root.rglob('*.zip')))

    def test_missing_or_unreadable_core_data_still_fails(self):
        art=self.artifact()
        for kind in ('missing','encoding','header'):
            def read(_):
                if kind=='missing':raise KeyError('robot_states.csv')
                return b'\xff' if kind=='encoding' else b'wrong_header\n0\n'
            with self.subTest(kind=kind):
                with self.assertRaises(IncompleteEvidence):art.validate_archived_records(SimpleNamespace(read=read))
        with self.assertRaises(FileNotFoundError):art.validate_small_data('completed')

    def test_zero_correction_invariant_remains_hard(self):
        art=self.artifact();art.ticks.fields=('correction_sent',)
        (art.root/'ticks.csv').write_text('correction_sent\nTrue\n',encoding='utf-8')
        with self.assertRaisesRegex(ValueError,'correction_sent invariant'):art.validate_small_data('completed')

    def test_short_H1_windows_and_recomputed_marker_differences_are_warnings(self):
        art=self.artifact();captured=[];next_id=1
        motion={'round_trip_evidence':{'status':'completed'},'motion_start_ns':250,'motion_end_ns':450,'pre_window_fresh_after_ns':50}
        cfg={'experiment_plane':'YZ','pre_motion_s':1.5,'post_motion_s':2.,'motion_evidence':{'stop_stationary_samples':2},
             'plot':{'x_sign_threshold_m_s':.0001,'rtde_max_join_gap_s':.3}}
        for name,hosts,phases in (
            ('camera_check',[10,20],[('static',2,'duration')]),
            ('static_reference_baseline',[30,40],[('static',2,'duration')]),
            ('nominal_trial',[100,200,300,400,500,600],[('pre_motion',2,'duration'),('nominal_round_trip',2,'settled'),('post_motion',2,'duration')])):
            folder=art.root/'segments'/name;folder.mkdir(parents=True);rows=[];labels=[]
            for label,count,ended in phases:
                labels.extend([label]*count)
            for index,(host,label) in enumerate(zip(hosts,labels)):
                phase=label if name=='nominal_trial' else name
                captured.append(dict(run_id='UNIT',segment_id=name,phase=phase,frame_id=str(next_id),frame_host_ns=str(host),camera_ts_raw='',source_frame_host_ns=''))
                rows.append(dict(capture_index=index,frame_id=next_id,host_ns=host,analysis_time_s=host/1e9));next_id+=1
            (folder/'frame_timestamps.csv').write_bytes(self.csv_bytes(('capture_index','frame_id','host_ns','analysis_time_s'),rows))
            save_json(folder/'capture_metadata.json',dict(segment_id=name,frame_count=len(rows),first_frame_id=rows[0]['frame_id'],first_host_ns=hosts[0],
                last_frame_id=rows[-1]['frame_id'],last_host_ns=hosts[-1],stopped_early=False,aborted_by_timeout=False,
                phases=[dict(label=label,frames=count,ended_by=ended) for label,count,ended in phases],phase_count=len(phases),
                width=2,height=2,dtype='uint8',channels=1,frame_bytes=4,storage_mode='frame_index_only',raw_file=None))
            (folder/'missing_frames.csv').write_text('frame_id\n',encoding='utf-8');(folder/'capture_summary.txt').write_text('SYNTHETIC TEST',encoding='utf-8')
        vision=dict(run_id='UNIT',mode='hardware',reference_id='UNIT:ref1',frame_id='1',frame_host_ns='10',camera_ts_raw='',source_frame_host_ns='',
                    result_seq='1',result_ready_ns='12',calibration_id='C',valid='True')
        tick=dict(run_id='UNIT',mode='hardware',reference_id='UNIT:ref1',frame_id='1',frame_host_ns='10',camera_ts_raw='',
                  result_seq='1',result_ready_ns='12',calibration_id='C',vision_valid='True',math_update='True',tick_no='1',row_kind='tick')
        partial=dict(tick,row_kind='completed_partial',result_seq='',frame_id='',math_update='False',velocity_valid='False')
        save_json(art.root/'request.json',dict(mode='hardware',capture_only=False,synthetic=True))
        samples=[dict(host_ns=3000,robot_timestamp_s=3.),dict(host_ns=4000,robot_timestamp_s=4.)]
        save_json(art.root/'stop_summary.json',dict(mode='hardware',run_id='UNIT',outcome='completed',first_trigger=None,cleanup_errors=[],io_errors=[],correction_sent=False,
            generated_records={'ordinary_ticks':1,'vision_results':1,'logs':{'ticks.csv':{'rows':2,'sha256_cells':'stub'},'vision_frames.csv':{'rows':1,'sha256_cells':'stub'}},
                'rtde_recording':{'thread_ended':True,'rows':3,'sha256_file':'stub'}},nominal_motion_timing=motion,
            controlled_stop_feedback={'stop_request':'returned_without_exception','observed_stationary':True,'stationary_samples':samples,'stop_return_ns':2500}))
        save_json(art.root/'frozen_h_config.json',cfg);save_json(art.root/'nominal_timing.json',motion)
        save_json(art.root/'metrics.json',dict(actual_reversal={'status':'cached marker differs'},nominal_reversal=motion))
        robot=[]
        for i,stage in enumerate(('pre_motion','nominal_round_trip','post_motion')):
            row=dict.fromkeys(ROBOT_STATE_COLUMNS,'0');row.update(host_ns=str(i+1),robot_timestamp_s=str(i+1),safety_mode='1',stage=stage);robot.append(row)
        (art.root/'robot_states.csv').write_bytes(self.csv_bytes(ROBOT_STATE_COLUMNS,robot))
        (art.root/'events.jsonl').write_text(json.dumps({'event':'rtde_recorder_stopped','rows':3})+'\n',encoding='utf-8')
        with patch('hashlib.sha256',return_value=SimpleNamespace(update=lambda *_:None,hexdigest=lambda:'stub')), \
             patch('h_group.artifacts.sha_file',return_value='stub'), \
             patch('h_group.reporting.reversal_marker',return_value={'status':'unknown'}):
            self.assertEqual(art.validate_completed(captured,[tick,partial],[vision]),set())
        reasons=[row['reason'] for row in art.quality_warnings]
        self.assertTrue(any('窗口不足' in reason for reason in reasons));self.assertTrue(any('复算不符' in reason for reason in reasons))
        (art.root/'metrics.json').unlink()
        with patch('hashlib.sha256',return_value=SimpleNamespace(update=lambda *_:None,hexdigest=lambda:'stub')), \
             patch('h_group.artifacts.sha_file',return_value='stub'), \
             patch('h_group.reporting.reversal_marker',return_value={'status':'unknown'}):
            with self.assertRaises(IncompleteEvidence):art.validate_completed(captured,[tick,partial],[vision])
