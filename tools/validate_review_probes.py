"""Assert review observations explicitly; probe exit status alone is not acceptance."""
from pathlib import Path
import json,sys
ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'validation/yz_review_fix'
def read(folder,name):return json.loads((folder/name).read_text(encoding='utf-8'))
def validate(folder):
    folder=Path(folder);observed=read(folder,'independent_probes.json');checks={}
    stopped=observed['rejected'];checks['R001']=(stopped['stop_request']=='error' and stopped['stationary'] is True and stopped['cleanup_pending'] is True and stopped['old_lock_present'] and not stopped['second_owner_acquired'] and stopped['moveL_calls']==0)
    sparse=observed['sparse'];checks['R002']=(sparse['0.008']['triggers']==[4] and not sparse['0.008']['coverage_faults'] and len(sparse['0.016']['coverage_faults'])==1 and sparse['0.016']['coverage_faults'][0]['type']=='FeedbackCoverageError' and 1.<=sparse['0.016']['coverage_faults'][0]['cabinet_s']-5<=1.04 and not sparse['0.016']['triggers'])
    gap=observed['gap'];checks['R003']=gap['same_cabinet_gate_exists'] and gap['child_exit']!=0 and gap['calls']==0
    ui=read(folder,'ui_profile_probe.json');checks['R004']=all(ui[k].get('rejected') is True for k in ('missing','XY')) and ui['YZ']['first_A04_offset_mm']==[0,13,0]
    slow=read(folder,'slow_control_probe.json');checks['R005']=bool(slow['ordinary_control_overruns']) and slow['cleanup_pending'] and slow['lock_present'] and not slow['release_allowed'] and not slow['second_owner_acquired'] and slow['command_count']==1
    checks['R006']=observed['margin']['moveL_calls']==0 and '99mm' in observed['margin']['error']
    checks['R007']=observed['tool']['tool_check_error'] is not None and all(observed['tool']['batch_B_admission_errors'].values())
    fov=read(folder,'frame_probe.json');checks['R008']=all(v['status']=='red' and v['minimum_margin_px']<=-1 for v in fov.values())
    counts=read(folder,'verified_counts.json');checks['commands_unchanged']=counts=={'1.0':{'main':49,'reset':23},'0.7':{'main':49,'reset':23},'full_flow_A':{'main':43,'reset':20},'full_flow_B':{'main':6,'reset':3}}
    receipt=dict(passed=all(checks.values()),checks=checks,R009='covered by production first-click/origin test and full H1 Y-event/synthetic assertions',real_hardware=False,
        SDK_limitation='An in-flight synchronous SDK call cannot be preempted; overrun is fault-latched, stop wins next handoff. Fake 180ms delay is not a physical stop measurement.')
    (folder/'explicit_acceptance.json').write_text(json.dumps(receipt,ensure_ascii=False,indent=2),encoding='utf-8')
    if not receipt['passed']:raise AssertionError(checks)
    print(json.dumps(receipt,ensure_ascii=False,indent=2));return receipt
if __name__=='__main__':validate(sys.argv[1] if len(sys.argv)>1 else OUT/'after_probes')
