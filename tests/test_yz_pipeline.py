"""Formal C owner, real guard and recorder; endpoints are synthetic only."""
from pathlib import Path
import csv,json,threading,time,unittest,uuid,zipfile
from h_group.common import ROOT,load_json,save_json
from h_group.characteristic_batch import CharacteristicRunner
from yz_fixtures import Fixture,O,C

OUT=ROOT/'validation/yz_revision/pipeline';OUT.mkdir(parents=True,exist_ok=True)


class YZPipeline(unittest.TestCase):
    def test_12_one_H2_V_and_reference_normals_with_real_sampling_monitor(self):
        with Fixture(OUT/('single_'+uuid.uuid4().hex)) as f:
            runner=CharacteristicRunner(f.context,'B',f.registration('B'),task_entry=f.entry)
            try:
                runner.prepare();self.assertEqual(runner.summary['state'],'ready',runner.summary.get('admission_errors'));runner.approve();runner.precheck()
                row=runner.plan.trials[4];directory=runner.root/'trials'/row.trial_id;directory.parent.mkdir()
                result=runner.session.run_h2(runner.plan,row,runner.origin,directory,f.context.calibration)
                self.assertEqual(len(f.devices[-1].commands),2);self.assertEqual(runner.origin,O);self.assertEqual(runner.guard_center,C)
                self.assertEqual(result['metadata']['main']['waypoints_si'][0][0],O[0])
                self.assertGreaterEqual(result['timing']['post_motion']['span_s'],2.)
                with (directory/'vision_frames.csv').open(encoding='utf-8-sig') as stream:
                    data=csv.DictReader(stream);self.assertNotIn('base_x_um',data.fieldnames);rows=list(data)
                self.assertTrue(any(r['reference_tcp_z_m'] for r in rows));self.assertFalse(list(directory.rglob('*.raw')))
                save_json(OUT/'single_receipt.json',dict(synthetic=True,root=str(directory),commands=f.devices[-1].commands,timing=result['timing']))
            finally:runner.cancel();runner.close_session()

    def test_13_active_manual_stop_is_stopL_2_once_no_reset(self):
        with Fixture(OUT/('stop_'+uuid.uuid4().hex)) as f:
            runner=CharacteristicRunner(f.context,'B',f.registration('B'),task_entry=f.entry);runner.prepare();runner.approve();runner.precheck()
            session=runner.session;row=runner.plan.trials[4];folder=runner.root/'stopped'
            def stop():
                end=time.monotonic()+8
                while time.monotonic()<end:
                    if f.devices[-1].commands:runner.cancel();runner.cancel();return
                    time.sleep(.002)
            worker=threading.Thread(target=stop);worker.start()
            try:
                with self.assertRaises(Exception):session.run_h2(runner.plan,row,runner.origin,folder,f.context.calibration)
                worker.join(2.);report=session.finish_stop()
                self.assertEqual([r['a'] for r in f.devices[-1].stops],[2.]);self.assertEqual(len(f.devices[-1].commands),1)
                self.assertTrue(report['button_request_ns']);self.assertTrue(report['stop_thread_woke_ns'])
                self.assertFalse((folder/'reset_intent.json').exists());self.assertTrue(load_json(folder/'capture_health.json')['abnormal_coverage'])
                self.assertLessEqual(len(list(folder.glob('*.png'))),3)
                save_json(OUT/'manual_stop_receipt.json',dict(synthetic=True,root=str(folder),commands=f.devices[-1].commands,stops=f.devices[-1].stops,stop_report=report))
            finally:runner.cancel();worker.join(2.);runner.close_session()

    def test_14_full_A_B_real_windows_actual_72_YZ_commands(self):
        receipts=[]
        for batch,expected in (('A',63),('B',9)):
            with Fixture(OUT/(batch+'_'+uuid.uuid4().hex)) as f:
                runner=CharacteristicRunner(f.context,batch,f.registration(batch),task_entry=f.entry)
                runner.prepare();self.assertEqual(runner.summary['state'],'ready',runner.summary.get('reason'));self.assertEqual(sum(len(d.commands) for d in f.devices),0)
                runner.approve();runner.run()
                self.assertEqual(runner.summary['state'],'completed',(runner.summary.get('reason'),runner.summary.get('archive_error')))
                if batch=='A':
                    for record in runner.summary['trials'][1:3]:
                        directory=Path(record['directory'])
                        self.assertTrue(load_json(directory/'trajectory_preflight.json')['synthetic'])
                        with (directory/'robot_states.csv').open(encoding='utf-8-sig') as stream:
                            ids={r['event_id'] for r in csv.DictReader(stream) if r['stage']=='nominal_round_trip'}
                        self.assertEqual(ids,{'H_nominal_Y_round_trip'})
                commands=[v for d in f.devices for v in d.commands];self.assertEqual(len(commands),expected)
                for item in commands:
                    for waypoint in item['command']:self.assertEqual(waypoint[0],O[0]);self.assertEqual(waypoint[3:6],list(O[3:]))
                receipts.append(dict(batch=batch,synthetic=True,summary=runner.summary,actual_commands=commands))
        save_json(OUT/'full_YZ_A_B_receipt.json',receipts)

    def test_20_reset_fast_stop_with_blocked_event_writer(self):
        with Fixture(OUT/('reset_stop_'+uuid.uuid4().hex)) as f:
            runner=CharacteristicRunner(f.context,'B',f.registration('B'),task_entry=f.entry);runner.prepare();runner.approve();runner.precheck()
            session=runner.session;device=f.devices[-1];observed={}
            def stop_reset():
                deadline=time.monotonic()+12
                while len(device.commands)<2 and time.monotonic()<deadline:time.sleep(.002)
                if len(device.commands)<2:return
                # Block the real JSONL event writer. The stop worker must still
                # reach the sole SDK Control before this lock is released.
                with session.art.events._lock:
                    t=time.perf_counter_ns();runner.cancel();runner.cancel();observed['callback_ms']=(time.perf_counter_ns()-t)/1e6
                    end=time.monotonic()+.5
                    while not device.stops and time.monotonic()<end:time.sleep(.001)
                    observed['API_before_log_unblocked']=bool(device.stops)
            worker=threading.Thread(target=stop_reset);worker.start()
            try:
                with self.assertRaises(Exception):session.run_h2(runner.plan,runner.plan.trials[4],runner.origin,runner.root/'reset_stop',f.context.calibration)
                worker.join(2);report=session.finish_stop()
                self.assertEqual(len(device.commands),2);self.assertEqual([r['a'] for r in device.stops],[2.])
                self.assertTrue(observed['API_before_log_unblocked']);self.assertLess(observed['callback_ms'],100)
                save_json(OUT/'reset_stop_blocked_IO_receipt.json',dict(synthetic=True,observed=observed,stops=device.stops,report=report))
            finally:runner.cancel();worker.join(2);runner.close_session()

    def test_21_C_receive_observer_trips_on_four_fresh_X_only_speed_samples(self):
        with Fixture(OUT/('overspeed_'+uuid.uuid4().hex)) as f:
            runner=CharacteristicRunner(f.context,'B',f.registration('B'),task_entry=f.entry);runner.prepare()
            session=runner.session;device=f.devices[-1];device.speed_override=[.151,0,0,0,0,0]
            end=time.monotonic()+1.5
            while not runner.active.stop.is_set() and time.monotonic()<end:time.sleep(.002)
            try:
                self.assertTrue(runner.active.stop.is_set());self.assertTrue(session.robot.workspace_guard.latched)
                rows=session.robot.speed_evidence.drain();trigger=next(r for r in rows if r['trigger'])
                self.assertEqual(trigger['count'],4);self.assertGreater(trigger['rate_mm_s'],150.)
                self.assertFalse(device.commands)
                save_json(OUT/'four_fresh_sample_C_trip_receipt.json',dict(synthetic=True,samples=rows,trigger=trigger,first_cause=runner.active.causes.first))
            finally:
                device.speed_override=None;runner.cancel()
                try:runner.close_session()
                except Exception:pass # Persisted real guard latch deliberately prevents "clean" handoff.


if __name__=='__main__':unittest.main(verbosity=2)
