"""Formal C adapter + fake SDK; final RTDE evidence reconciled before RAW release."""
import csv,json,sys,tempfile,threading,time,unittest,zipfile
from contextlib import ExitStack
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT),str(ROOT/'tests')]
import test_review_regression as reg
from h_group.artifacts import Artifacts
from h_group.common import load_json,save_json
from h_group.hardware import HardwareSession
from h_group.session_gate import blocked_reason
from sj_pretest.robot_joint import vendor_module
OUT=ROOT/'validation/r3';OUT.mkdir(parents=True,exist_ok=True)
CABINET=load_json(ROOT/'configs/h_site.json')['robot']['ip']

def csv_rows(path):
    with path.open(encoding='utf-8-sig',newline='') as f:r=csv.DictReader(f);return r.fieldnames,list(r)
def write_rows(path,fields,rows):
    with path.open('w',encoding='utf-8-sig',newline='') as f:w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)

class SDKFixture:
    """Use the real C disconnect implementation; replace only endpoint responses."""
    def __init__(self,fault=None,unknown=False):self.fault=fault;self.unknown=unknown;self.links={};self.devices={}
    def __enter__(self):
        original_init=reg.FakeMotion.__init__;original_connect=reg.FakeMotion.connect
        def initialize(device,scenario):
            original_init(device,scenario);self.devices[scenario]=device
            states={k:dict(connected=False,disconnect_calls=0,connect_calls=0) for k in ('receive','control')};self.links[scenario]=states
            for kind in states:
                interface=getattr(device,kind)
                def disconnect(k=kind):
                    entry=states[k];entry['disconnect_calls']+=1
                    if scenario.startswith('fault_') and k==self.fault and not self.unknown:
                        raise OSError('FAKE SDK '+k+' disconnect failed; handle retained')
                    entry['connected']=False
                def connected(k=kind):
                    if scenario.startswith('fault_') and k==self.fault and self.unknown:
                        raise OSError('FAKE SDK '+k+' connection state unknown')
                    return states[k]['connected']
                interface.disconnect=disconnect;interface.isConnected=connected
            device.control.stopScript=lambda:True
        def connect(device,**kw):
            for entry in self.links[device.scenario].values():entry['connected']=True;entry['connect_calls']+=1
            return original_connect(device,**kw)
        self.stack=ExitStack()
        self.stack.enter_context(patch.object(reg.FakeMotion,'__init__',initialize))
        self.stack.enter_context(patch.object(reg.FakeMotion,'connect',connect))
        self.stack.enter_context(patch.object(reg.FakeMotion,'disconnect',vendor_module('robot').URRobot.disconnect))
        # The fake object uses the formal adapter's strict helper as well.
        self.stack.enter_context(patch.object(reg.FakeMotion,'_disconnect_confirmed',vendor_module('robot').URRobot._disconnect_confirmed,create=True))
        return self
    def __exit__(self,*args):return self.stack.__exit__(*args)

class R3Regression(unittest.TestCase):
    def trial(self,name,**kw):return reg.ReviewRegression().checked_trial(name,**kw)
    def verify_failed(self,result,summary,root,raw_count=3):
        self.assertEqual(result['outcome'],'failed',summary);self.assertTrue(result['zip'])
        self.assertFalse(result['raw_cleanup']['allowed']);self.assertEqual(len(result['raw_cleanup']['remaining']),raw_count)
        with zipfile.ZipFile(result['zip']) as z:
            self.assertIsNone(z.testzip());self.assertEqual(json.loads(z.read('stop_summary.json'))['outcome'],'failed')

    def test_01_formal_adapter_normal_static_and_nominal_can_handoff(self):
        records=[]
        for static in (True,False):
            with tempfile.TemporaryDirectory(dir=OUT) as gates,SDKFixture() as sdk:
                for index,mode in enumerate((static,not static)):
                    name=f'normal_{static}_{index}'
                    r,s,_,root=self.trial(name,gate_root=gates,capture_only=mode)
                    self.assertEqual(r['outcome'],'completed',s)
                    self.assertEqual(len(r['raw_cleanup']['removed']),0 if s.get('warnings') else (2 if mode else 3))
                    if s.get('warnings'):self.assertEqual(len(r['raw_cleanup']['remaining']),2 if mode else 3)
                    self.assertFalse(blocked_reason(CABINET,gates))
                    receipt=load_json(root/'session_cleanup.json');self.assertTrue(receipt['communications']['confirmed'])
                    self.assertEqual(receipt['disconnects'],1)
                    self.assertTrue(all(not x['connected'] and x['disconnect_calls']==1 for x in sdk.links[name].values()))
                    v=load_json(root/'rtde_verification.json');self.assertTrue(v['verified']);self.assertEqual(v['final_rows'],v['recorder_event_rows'])
                    records.append(dict(result=r,capture_only=mode,SDK=sdk.links[name],cleanup=receipt,rtde=v))
        save_json(OUT/'normal_handoffs.json',records)

    def test_02_each_channel_error_latches_both_hardware_entries(self):
        records=[]
        for channel in ('control','receive'):
            for static in (True,False):
                with self.subTest(channel=channel,capture_only=static),tempfile.TemporaryDirectory(dir=OUT) as gates,SDKFixture(channel) as sdk:
                    name=f'fault_{channel}_{static}'
                    r,s,_,root=self.trial(name,gate_root=gates,capture_only=static)
                    self.verify_failed(r,s,root,2 if static else 3)
                    self.assertTrue(s['controlled_stop_feedback']['observed_stationary'])
                    self.assertEqual(s['first_trigger']['condition_code'],'close_failure')
                    receipt=load_json(root/'session_cleanup.json');self.assertTrue(receipt['pending']);self.assertEqual(receipt['disconnects'],0)
                    self.assertFalse(receipt['communications']['confirmed']);self.assertTrue(sdk.links[name][channel]['connected'])
                    self.assertIsNotNone(getattr(sdk.devices[name],channel))
                    self.assertTrue(all(x['disconnect_calls']==1 for x in sdk.links[name].values()))
                    self.assertTrue(blocked_reason(CABINET,gates))
                    denied=[]
                    for following_static in (True,False):
                        next_name=f'blocked_{channel}_{static}_{following_static}'
                        nr,ns,_,_=self.trial(next_name,gate_root=gates,capture_only=following_static)
                        self.assertEqual(nr['outcome'],'failed');self.assertIn('旧会话待处置',ns['first_trigger']['exception_original'])
                        self.assertTrue(all(x['connect_calls']==0 for x in sdk.links[next_name].values()))
                        denied.append(dict(capture_only=following_static,result=nr,reason=ns['first_trigger']))
                    records.append(dict(channel=channel,capture_only=static,result=r,SDK=sdk.links[name],cleanup=receipt,denied=denied,gate_latched=True))
        save_json(OUT/'channel_failures.json',records)

    def test_03_unknown_channel_state_also_latches(self):
        with tempfile.TemporaryDirectory(dir=OUT) as gates,SDKFixture('control',unknown=True) as sdk:
            r,s,_,root=self.trial('fault_state_unknown',gate_root=gates,capture_only=True)
            self.verify_failed(r,s,root,2)
            self.assertTrue(blocked_reason(CABINET,gates));self.assertIsNotNone(sdk.devices['fault_state_unknown'].control)
            nr,ns,_,_=self.trial('after_unknown',gate_root=gates)
            self.assertEqual(nr['outcome'],'failed');self.assertIn('旧会话待处置',ns['first_trigger']['exception_original'])
            save_json(OUT/'unknown_channel.json',dict(result=r,cleanup=load_json(root/'session_cleanup.json'),following=nr))

    def test_04_rtde_contiguous_inbound_loss_retains_raw_and_reports_mismatch(self):
        original=Artifacts.package;diag={}
        def damage(art,outcome,**kw):
            if outcome=='completed' and not diag:
                p=art.root/'robot_states.csv';fields,rows=csv_rows(p)
                negative=[i for i,r in enumerate(rows) if r['stage']=='nominal_round_trip' and float(r['actual_tcp_speed_x'] or 0)<-.0001]
                self.assertTrue(negative)
                kept=rows[:negative[0]]+rows[negative[-1]+1:]
                diag.update(before=len(rows),after=len(kept),removed=rows[negative[0]:negative[-1]+1])
                write_rows(p,fields,kept)
            return original(art,outcome,**kw)
        with patch.object(Artifacts,'package',damage):r,s,_,root=self.trial('rtde_inbound_loss')
        self.verify_failed(r,s,root)
        v=load_json(root/'rtde_verification.json');self.assertFalse(v['verified'])
        self.assertEqual(v['reported_reversal']['status'],'observed');self.assertEqual(v['recomputed_reversal']['status'],'unknown')
        self.assertIn('robot_states.csv 行数不符',s['first_trigger']['exception_original'])
        self.assertIn('actual_reversal',s['first_trigger']['exception_original'])
        save_json(OUT/'inbound_loss.json',dict(diag,result=r,verification=v,first_cause=s['first_trigger']))

    def test_05_rtde_middle_and_tail_one_row_loss_is_detected(self):
        records=[]
        for where in ('middle','tail'):
            original=Artifacts.package;diag={}
            def damage(art,outcome,**kw):
                if outcome=='completed' and not diag:
                    p=art.root/'robot_states.csv';fields,rows=csv_rows(p);index=len(rows)//2 if where=='middle' else len(rows)-1
                    diag.update(before=len(rows),removed=rows.pop(index));write_rows(p,fields,rows)
                return original(art,outcome,**kw)
            with patch.object(Artifacts,'package',damage):r,s,_,root=self.trial('rtde_'+where+'_loss')
            self.verify_failed(r,s,root);self.assertIn('robot_states.csv 行数不符',s['first_trigger']['exception_original'])
            records.append(dict(diag,result=r,verification=load_json(root/'rtde_verification.json')))
        save_json(OUT/'row_losses.json',records)

    def test_06_reversal_summary_or_same_count_table_tampering_is_detected(self):
        records=[]
        for target in ('metrics','same_count_table','event_count'):
            original=Artifacts.package;done=[]
            def damage(art,outcome,**kw):
                if outcome=='completed' and not done:
                    if target=='metrics':
                        p=art.root/'metrics.json';m=load_json(p);m['actual_reversal']['host_ns']+=1;save_json(p,m)
                    elif target=='same_count_table':
                        p=art.root/'robot_states.csv';fields,rows=csv_rows(p)
                        for row in rows:
                            if row['stage']=='nominal_round_trip' and float(row['actual_tcp_speed_x'])<0:row['actual_tcp_speed_x']='0'
                        write_rows(p,fields,rows)
                    else:
                        p=art.root/'events.jsonl';events=[json.loads(line) for line in p.read_text(encoding='utf-8').splitlines()]
                        next(e for e in events if e['event']=='rtde_recorder_stopped')['rows']+=1
                        p.write_text(''.join(json.dumps(e,ensure_ascii=False)+'\n' for e in events),encoding='utf-8')
                    done.append(True)
                return original(art,outcome,**kw)
            with patch.object(Artifacts,'package',damage):r,s,_,root=self.trial('changed_'+target)
            self.verify_failed(r,s,root)
            v=load_json(root/'rtde_verification.json');self.assertFalse(v['verified'])
            if target=='metrics':self.assertIn('actual_reversal',s['first_trigger']['exception_original'])
            elif target=='same_count_table':self.assertEqual(v['final_rows'],v['writer']['rows']);self.assertIn('文件摘要',s['first_trigger']['exception_original'])
            else:self.assertIn('行数不符',s['first_trigger']['exception_original'])
            records.append(dict(target=target,result=r,verification=v))
        save_json(OUT/'inconsistencies.json',records)

    def test_07_documented_acquisition_gap_is_honest_unknown_positive(self):
        original=HardwareSession.nominal_run;errors=[]
        def with_gap(session,*a,**kw):
            def pause():
                try:
                    self.assertTrue(session.robot._robot.received.wait(5))
                    time.sleep(.17);session.recorder.pause(reason='FAKE documented acquisition gap across reversal')
                    time.sleep(.18);session.recorder.resume(reason='FAKE documented gap ended')
                except BaseException as exc:errors.append(repr(exc))
            helper=threading.Thread(target=pause);helper.start()
            try:return original(session,*a,**kw)
            finally:helper.join(5)
        with patch.object(HardwareSession,'nominal_run',with_gap):r,s,_,root=self.trial('documented_rtde_gap')
        self.assertFalse(errors,errors);self.assertEqual(r['outcome'],'completed',s)
        v=load_json(root/'rtde_verification.json');self.assertTrue(v['verified'])
        self.assertEqual(v['recomputed_reversal']['status'],'unknown');self.assertEqual(v['final_rows'],v['recorder_event_rows'])
        self.assertEqual(len(v['documented_gaps']),2)
        self.assertEqual(load_json(root/'metrics.json')['reversal_window_y']['status'],'unknown')
        self.assertEqual(len(r['raw_cleanup']['removed']),3)
        save_json(OUT/'documented_gap.json',dict(result=r,verification=v))

if __name__=='__main__':unittest.main()
