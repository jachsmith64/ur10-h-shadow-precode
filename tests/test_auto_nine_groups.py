from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import copy,threading,time,unittest,uuid
import numpy as np
from h_group.common import load_json,save_json
from h_group.grouped_runs import GroupGate,groups_for
from h_group.queue_plan import make_plan,QueuePath
from h_group.characteristic_batch import CharacteristicRunner,read_batch_origin
from h_group.session_gate import gate_path
from yz_fixtures import Fixture
from auto_group_fixture import make_fast_runner
from test_auto_nine_core import OUT

class GroupedTests(unittest.TestCase):
    def test_08_group_partition_and_single_use_click_tokens(self):
        for batch,count,total in [('A',15,44),('B',2,7)]:
            plan=make_plan(batch,plane='YZ');groups=groups_for(plan);self.assertEqual(len(groups),count)
            self.assertEqual([i for g in groups for i in g.trial_ids],[r.trial_id for r in plan.trials]);self.assertEqual(sum(len(g.trial_ids) for g in groups),total)
            gate=GroupGate(groups,threading.Event());old=gate.token;self.assertTrue(gate.grant(0,old));self.assertFalse(gate.grant(0,old));gate.wait(0)
            new=gate.arm_next(1);self.assertFalse(gate.grant(1,old));self.assertTrue(gate.grant(1,new));self.assertFalse(gate.grant(1,new))
    def test_09_same_runner_waits_keeps_lease_and_actual_72_both_scales(self):
        receipts=[]
        for scale in (1.,.7):
            all_calls=[];batch_counts=[]
            for batch in ('A','B'):
                with Fixture(OUT/f'groups_{scale}_{batch}_{uuid.uuid4().hex[:8]}') as f:
                    import h_group.characteristic_batch as coordinator
                    origin_patch=patch.object(coordinator,'read_batch_origin',wraps=coordinator.read_batch_origin);origin_spy=origin_patch.start()
                    runner=make_fast_runner(f,f.context,batch,f.registration(batch),grouped=True,scale=scale)
                    runner.authorize_group(0,runner.group_gate.token);runner.prepare();runner.approve();original=runner.origin
                    worker=threading.Thread(target=runner.run);worker.start();waits=[];stale=[];deadline=time.monotonic()+60
                    try:
                        next_index=1
                        while worker.is_alive():
                            if time.monotonic()>deadline:raise AssertionError('group contract timed out')
                            if runner.summary['state']=='group_wait' and runner.group_gate.index==next_index:
                                before=sum(len(d.commands) for d in f.devices);token=runner.group_gate.token
                                # First wait is a real quiet interval; other waits remain finite and explicit.
                                time.sleep(.25 if next_index==1 else .01)
                                self.assertEqual(before,sum(len(d.commands) for d in f.devices));self.assertTrue(runner.batch_lease.lease.path.exists())
                                self.assertFalse(runner.cancelled.is_set());self.assertEqual(runner.origin,original)
                                if stale:self.assertFalse(runner.authorize_group(next_index,stale[-1]))
                                self.assertTrue(runner.authorize_group(next_index,token));self.assertFalse(runner.authorize_group(next_index,token))
                                stale.append(token);waits.append(dict(index=next_index,no_sends=before,quiet_s=.25 if next_index==1 else .01));next_index+=1
                            time.sleep(.002)
                        worker.join();self.assertEqual(runner.summary['state'],'completed',runner.summary.get('reason'))
                        self.assertEqual(len(runner.summary['completed_groups']),15 if batch=='A' else 2)
                        calls=[v for d in f.devices for v in d.commands];all_calls.extend(calls);self.assertEqual(len(calls),63 if batch=='A' else 9)
                        self.assertEqual(runner.origin,original);self.assertFalse(runner.batch_lease.lease.path.exists())
                        self.assertEqual(origin_spy.call_count,1)
                        batch_counts.append(dict(batch=batch,calls=len(calls),completed_groups=runner.summary['completed_groups'],waits=waits,clicks=runner.summary['group_clicks'],origin=runner.origin,origin_freezes=origin_spy.call_count))
                    finally:
                        if worker.is_alive():runner.cancel();worker.join(3)
                        origin_patch.stop()
            self.assertEqual(len(all_calls),72)
            receipts.append(dict(synthetic=True,scale=scale,calls=all_calls,batches=batch_counts,simulated_packet_period_s=.008,scope='real C sender and group sequencing; explicit perfect 8ms simulated packet clock and time-compressed fake arrival; NOT wall-clock sampling/throughput or science-window acceptance'))
        save_json(OUT/'grouped_72_both_scales.json',receipts)
    def test_10_manual_reposition_during_group_wait_cancels_no_auto_return(self):
        with Fixture(OUT/('reposition_'+uuid.uuid4().hex[:8])) as f:
            runner=make_fast_runner(f,f.context,'B',f.registration('B'),grouped=True)
            runner.authorize_group(0,runner.group_gate.token);runner.prepare();runner.approve();worker=threading.Thread(target=runner.run);worker.start()
            deadline=time.monotonic()+15
            while runner.summary['state']!='group_wait' and worker.is_alive() and time.monotonic()<deadline:time.sleep(.005)
            self.assertEqual(runner.summary['state'],'group_wait',runner.summary.get('reason'));sent=sum(len(d.commands) for d in f.devices)
            # A real displacement beyond the new 1 mm tolerance must still cancel.
            original_open=runner.open_session
            def changed():
                session=original_open();d=f.devices[-1]
                with d.lock:d.pose[1]+=.0012
                with d._sample_lock:d._sample_slot=None
                return session
            runner.open_session=changed;runner.authorize_group(1,runner.group_gate.token);worker.join(4)
            self.assertFalse(worker.is_alive());self.assertNotEqual(runner.summary['state'],'completed');self.assertEqual(sent,sum(len(d.commands) for d in f.devices))
            self.assertTrue(runner.cancelled.is_set());save_json(OUT/'group_reposition_cancels.json',dict(synthetic=True,state=runner.summary['state'],reason=runner.summary.get('reason'),commands_before=sent,commands_after=sum(len(d.commands) for d in f.devices)))

    def test_concurrent_click_and_cancel_can_finish_without_granting_motion(self):
        with Fixture(OUT / ('click_cancel_' + uuid.uuid4().hex[:8])) as f:
            runner = CharacteristicRunner(f.context, 'B', f.registration('B'), task_entry=f.entry, grouped=True)
            clicked = threading.Event()
            stop = threading.Event()
            runner.active = SimpleNamespace(stop=stop, manual_stop=stop.set)
            gate = runner.group_gate
            grant = gate.grant
            results = []
            errors = []

            def hold_grant(index, token):
                clicked.set()
                if not stop.wait(1):
                    raise AssertionError('取消被正在处理的点击锁住')
                return grant(index, token)

            def click():
                try:
                    results.append(runner.authorize_group(0, token))
                except BaseException as exc:
                    errors.append(exc)

            token = gate.token
            with patch.object(gate, 'grant', side_effect=hold_grant):
                clicker = threading.Thread(target=click, daemon=True)
                canceller = threading.Thread(target=runner.cancel, daemon=True)
                clicker.start()
                self.assertTrue(clicked.wait(1))
                canceller.start()
                clicker.join(2)
                canceller.join(2)
            self.assertFalse(clicker.is_alive() or canceller.is_alive())
            self.assertEqual(errors, [])
            self.assertEqual(results, [False])
            self.assertIsNone(gate.token)
            self.assertFalse(gate.granted)
            with self.assertRaises(InterruptedError):
                gate.wait(0)
            self.assertEqual(f.devices, [])
