import socket,threading,time,unittest,uuid
from unittest.mock import patch
from types import SimpleNamespace
from h_group.receive_connection import open_receive_only,ReceiveCleanupUnknown
from h_group.guard_registration import stationary_samples
from h_group.common import ROOT,load_json
from test_yz_revision import Receiver,O


class Stop:
    def __init__(self):self.cancelled=False;self.waits=[]
    def is_set(self):return self.cancelled
    def wait(self,seconds):self.waits.append(seconds);return self.cancelled


class ReceiveConnectionTests(unittest.TestCase):
    def test_01_A_C_two_argument_default_recipe_and_automatic_frequency(self):
        calls=[];reports=[];closed=[];receive=Receiver(O)
        def probe(address,timeout):
            self.assertEqual(address,('TEST_YZ',30004));self.assertEqual(timeout,5.)
            return SimpleNamespace(close=lambda:closed.append(True))
        def factory(*args):calls.append(args);return receive
        result=open_receive_only('TEST_YZ',Stop(),receiver_factory=factory,tcp_probe=probe,diagnostic=reports.append)
        self.assertIs(result,receive);self.assertEqual(calls,[('TEST_YZ',-1.)]);self.assertEqual(closed,[True])
        self.assertEqual(reports[0]['maximum_attempts'],3);self.assertTrue(reports[0]['no_control_created']);receive.disconnect()

    def test_02_three_pre_motion_attempts_and_two_interruptible_delays(self):
        stop=Stop();calls=[];receive=Receiver(O);reports=[]
        def factory(*args):
            calls.append(args)
            if len(calls)<3:raise RuntimeError('simulated startup rejection')
            return receive
        result=open_receive_only('TEST_YZ',stop,receiver_factory=factory,tcp_probe=lambda *_a,**_kw:SimpleNamespace(close=lambda:None),diagnostic=reports.append)
        self.assertIs(result,receive);self.assertEqual(len(calls),3);self.assertEqual(stop.waits,[1.,1.]);self.assertEqual(len(reports[0]['attempts']),3);receive.disconnect()

    def test_03_unreachable_TCP_never_constructs_native_interface(self):
        calls=[];reports=[]
        def probe(*_a,**_kw):raise TimeoutError('simulated TCP timeout')
        with self.assertRaisesRegex(ConnectionError,'TEST_YZ:30004'):
            open_receive_only('TEST_YZ',Stop(),receiver_factory=lambda *args:calls.append(args),tcp_probe=probe,diagnostic=reports.append)
        self.assertEqual(calls,[]);self.assertFalse(reports[0]['TCP_reachable']);self.assertEqual(reports[0]['attempts'],[])

    def test_04_stop_during_retry_prevents_next_connection(self):
        stop=Stop();calls=[]
        def factory(*args):calls.append(args);stop.cancelled=True;raise RuntimeError('rejected')
        with self.assertRaises(InterruptedError):open_receive_only('TEST_YZ',stop,receiver_factory=factory,tcp_probe=lambda *_a,**_kw:SimpleNamespace(close=lambda:None))
        self.assertEqual(len(calls),1)

    def test_05_unproven_cleanup_keeps_owner_and_aborts_retry(self):
        receive=Receiver(O);receive.connected=False
        def bad_cleanup():raise RuntimeError('cleanup unknown')
        receive.disconnect=bad_cleanup;calls=[]
        def factory(*args):calls.append(args);return receive
        with self.assertRaises(ReceiveCleanupUnknown) as context:
            open_receive_only('TEST_YZ',Stop(),receiver_factory=factory,tcp_probe=lambda *_a,**_kw:SimpleNamespace(close=lambda:None))
        self.assertIs(context.exception.receiver,receive);self.assertEqual(len(calls),1)

    def test_06_slow_connect_gets_full_stationary_window_and_releases(self):
        receive=Receiver(O);returned=[];reports=[]
        def slow(*_a,**_kw):time.sleep(1.6);returned.append(time.perf_counter_ns());return receive
        with patch('h_group.guard_registration.open_receive_only',side_effect=slow):
            states=stationary_samples('TEST_YZ',load_json(ROOT/'configs/h_yz_config.json')['motion_evidence'],threading.Event(),diagnostic=reports.append)
        self.assertGreaterEqual(len(states),6);self.assertGreaterEqual(reports[0]['sampling_started_host_ns'],returned[0]);self.assertFalse(receive.isConnected())

    def test_07_cleanup_unknown_remains_visible_to_guard_registration(self):
        receive=Receiver(O)
        def bad_cleanup():raise RuntimeError('still unknown')
        receive.disconnect=bad_cleanup;reports=[]
        with patch('h_group.guard_registration.open_receive_only',side_effect=ReceiveCleanupUnknown('cleanup unknown',receive)):
            with self.assertRaisesRegex(RuntimeError,'still unknown'):
                stationary_samples('TEST_YZ',load_json(ROOT/'configs/h_yz_config.json')['motion_evidence'],threading.Event(),diagnostic=reports.append)
        self.assertFalse(reports[0]['receive_closed']);self.assertEqual(reports[0]['status'],'receive_cleanup_unknown')

    def test_08_facts_TCP_failure_with_closed_receive_releases_lease(self):
        from h_group.field_profiles import inspect_receive_facts
        from h_group.session_gate import gate_path
        directory=ROOT/'validation/receive_connection'/('facts_'+uuid.uuid4().hex);gate=directory/'gate'
        def failed(*_a,**kw):kw['diagnostic'](dict(receive_closed=True));raise ConnectionError('simulated TCP failure')
        with patch('h_group.guard_registration.stationary_samples',side_effect=failed):
            with self.assertRaises(ConnectionError):inspect_receive_facts('TEST_YZ',{},threading.Event(),directory,receiver_factory=lambda _:Receiver(O),gate_root=gate)
        self.assertFalse(gate_path('TEST_YZ',gate).exists())

    def test_09_facts_unproven_release_keeps_sticky_lease(self):
        from h_group.field_profiles import inspect_receive_facts
        from h_group.session_gate import gate_path
        directory=ROOT/'validation/receive_connection'/('facts_'+uuid.uuid4().hex);gate=directory/'gate'
        def failed(*_a,**kw):kw['diagnostic'](dict(receive_closed=False));raise RuntimeError('cleanup unknown')
        with patch('h_group.guard_registration.stationary_samples',side_effect=failed):
            with self.assertRaises(RuntimeError):inspect_receive_facts('TEST_YZ',{},threading.Event(),directory,receiver_factory=lambda _:Receiver(O),gate_root=gate)
        self.assertTrue(gate_path('TEST_YZ',gate).exists())
