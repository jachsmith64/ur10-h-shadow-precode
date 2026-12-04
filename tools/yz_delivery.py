"""Build/verify the YZ development delivery. No hardware, commit, tag or freeze."""
from pathlib import Path
from dataclasses import asdict
import csv,hashlib,io,json,re,subprocess,sys,tempfile,zipfile
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'tests')]
from h_group.common import load_json,save_json,sha_file
from h_group.queue_plan import make_plan,QueuePath
from h_group.trajectory import NominalYRoundTrip
BASE='30dab94958ccd3b4e667e34b5633420ddd90eff9'
OUT=ROOT/'validation/yz_revision';EVIDENCE=OUT/'delivery';EVIDENCE.mkdir(parents=True,exist_ok=True)
EXCLUDE={'configs/tcp_guard_reference.json','configs/tcp_guard_alarm.json','calibrations/selected.json'}


def git(*args):return subprocess.check_output(['git',*args],cwd=ROOT)


def original_checks(directory):
    cases={}
    for case in ('locked','original','regressions','r2','r3','r4','r41','r42','practice_0','replay_0','practice_1'):
        path=Path(directory)/(case+'.log');text=path.read_text(encoding='utf-8');n=re.search(r'Ran (\d+) tests?',text)
        passed=('\nOK\n' in text or case=='locked' and text.count('971, True')==2 or case in ('practice_0','practice_1','replay_0') and 'Blocked device or network attempts: []' in text)
        cases[case]=dict(tests=int(n[1]) if n else None,passed=passed,sha256=sha_file(path),log=str(path))
    if not all(v['passed'] for v in cases.values()) or sum(v['tests'] or 0 for v in cases.values())!=104:raise RuntimeError('Original 104 + 3 Tk + 2x971 incomplete')
    return cases


def audit(*,short_only=False):
    if git('rev-parse','HEAD').decode().strip()!=BASE:raise RuntimeError('Unexpected source HEAD')
    names=git('ls-tree','-r','--name-only',BASE).decode().splitlines()
    protected=[]
    for name in names:
        if name.startswith('tests/') or name in ('src/h_group/control_math.py','src/h_group/locked_math.py') or name.startswith('src/h_group/vision_backend/'):
            old=hashlib.sha256(git('show',BASE+':'+name)).hexdigest();now=sha_file(ROOT/name)
            protected.append(dict(file=name,baseline_sha256=old,current_sha256=now,identical=old==now))
    if not all(p['identical'] for p in protected):raise RuntimeError('Original test/math/E source changed')
    yz=load_json(OUT/('review_acceptance.json' if short_only else 'acceptance.json'))
    if not yz['passed'] or yz['tests']<(13 if short_only else 37) or not yz['source_unchanged_during_run'] or yz['SDK_network_attempts']:raise RuntimeError('Final YZ/review acceptance not passed/coherent')
    for name,sha in yz['source_manifest'].items():
        if sha_file(ROOT/name)!=sha:raise RuntimeError('Current source differs from tested YZ source: '+name)
    if not yz.get('tests_unchanged_during_run'):raise RuntimeError('YZ test files changed during final acceptance')
    for name,sha in yz['test_manifest'].items():
        if sha_file(ROOT/name)!=sha:raise RuntimeError('Current YZ tests differ from final tested assertions')
    legacy=load_json(ROOT/'validation/h2/acceptance.json')
    if not legacy['passed'] or legacy['tests']!=29 or legacy['device_network_attempts']:raise RuntimeError('Inherited 29 H2 tests incomplete')
    legacy_delta=[name for name,sha in legacy['source_manifest'].items() if sha_file(ROOT/name)!=sha]
    if legacy_delta:raise RuntimeError('Legacy H2 source is not the final reviewed source')
    versions=[]
    for folder,head in [('H_UR10_CB3_SHADOW_V1_R4','b1a9165ff3441f8c8b320a3781928d5a1a64d1c3'),('H_UR10_CB3_SHADOW_V1_R4_1','20f14867f78506f04c4826e0a4da579e5a920dc7'),('H_UR10_CB3_SHADOW_V1_R4_2',BASE)]:
        actual=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT.parent/folder).decode().strip()
        if actual!=head:raise RuntimeError('Historical directory HEAD changed')
        versions.append(dict(directory=str(ROOT.parent/folder),HEAD=actual))
    tracked=git('ls-files','-z').decode().split('\0');untracked=git('ls-files','--others','--exclude-standard','-z').decode().split('\0')
    files=sorted({n for n in tracked+untracked if n and n not in EXCLUDE and (ROOT/n).is_file() and not n.startswith(('calibrations/','configs/guard_updates/'))})
    manifest=[dict(file=n,sha256=sha_file(ROOT/n),bytes=(ROOT/n).stat().st_size) for n in files]
    if git('show',BASE+':configs/tcp_guard_reference.json')!=(ROOT/'configs/tcp_guard_reference.json').read_bytes():raise RuntimeError('Development modified active field guard')
    return files,manifest,dict(cwd=str(ROOT),branch=git('branch','--show-current').decode().strip(),HEAD=BASE,
        dirty_status=git('status','--short').decode(),historical_directories=versions,protected_hashes=protected,
        original_before=original_checks(ROOT/'validation/h2/baseline_before/r42_acceptance'),original_after=original_checks(ROOT/'validation/r42_acceptance'),
        YZ=yz,YZ_long=load_json(OUT/'acceptance.json'),long_flow_required=not short_only,legacy_H2=legacy,source_manifest=manifest,SDK_network_connections=0,hardware_tests_performed=False,formal_scientific_freeze=False,
        legacy_source_differences_validated_by_final_YZ_and_original_suites=legacy_delta,
        test_protocol=('User stopped further long-flow acceptance; final short R001-R009 13 passed. Full 37 has one A38 sampling-coverage failure and is NOT passed. Original 104+3Tk and legacy H2 29 passed; source/test hashes verified; SDK/network blocked.' if short_only else 'Original 104+3Tk and legacy H2 29 rerun; final YZ includes the R001-R009 assertions, with source and test hashes identical at start/end. SDK/network imports blocked.'),
        review_input=load_json(ROOT/'validation/yz_review_fix/starting_state.json'),
        predecessor_zip_sha256=sha_file(ROOT.parent/'H1_H2_YZ_开发审核_20261203.zip'),
        commits_tags_pushes_performed=False,active_guard_path=str(ROOT/'configs/tcp_guard_reference.json'),active_guard_sha256=sha_file(ROOT/'configs/tcp_guard_reference.json'),
        active_guard_unchanged_from_BASE=git('show',BASE+':configs/tcp_guard_reference.json')==(ROOT/'configs/tcp_guard_reference.json').read_bytes(),
        excluded_active_files=sorted(EXCLUDE),parameter_basis='YZ revision 2026-12-03 supersedes original task where changed')


def commands_and_plans():
    rows=[];flattened=[]
    intercepted=load_json(OUT/'actual_72_commands_both_scales.json')
    for result in intercepted:
        if len(result['actual_commands'])!=72:raise RuntimeError('Expected actual 72 calls per scale')
        for item in result['actual_commands']:
            plan=make_plan(item['batch'],plane='YZ',scale=result['scale']);trial=next(r for r in plan.trials if r.trial_id==item['trial_id'])
            path=NominalYRoundTrip(tuple(result['origin']),trial.name) if trial.family=='H1' else QueuePath(plan,trial.trial_id,tuple(result['origin']),item['phase']=='reset')
            if item['command']!=path.command() or item['async_'] is not True:raise RuntimeError('Actual command mismatch')
            for i,w in enumerate(item['command']):flattened.append(dict(scale=result['scale'],batch=item['batch'],trial_id=item['trial_id'],phase=item['phase'],destination=i+1,**dict(zip(('X_m','Y_m','Z_m','Rx_rad','Ry_rad','Rz_rad','v_m_s','a_m_s2','r_m'),w))))
    full=load_json(OUT/'pipeline/full_YZ_A_B_receipt.json')
    for run in full:
        if run['summary']['state']!='completed':raise RuntimeError('Final full A/B not complete')
        origin=tuple(run['summary']['origin']);plan=make_plan(run['batch'],plane='YZ');expected=[]
        for trial in plan.trials:
            rows.append(dict(batch=plan.batch,trial_id=trial.trial_id,family=trial.family,name=trial.name,repeat=trial.repeat,
                points_YZ_mm=json.dumps(trial.points),bands_mm_s_m_s2=json.dumps(trial.bands),blend_middle=trial.blend_middle,reset=trial.reset))
            if trial.static:continue
            expected.append((NominalYRoundTrip(origin,trial.name) if trial.family=='H1' else QueuePath(plan,trial.trial_id,origin)).command())
            if trial.reset:expected.append(QueuePath(plan,trial.trial_id,origin,True).command())
        if [v['command'] for v in run['actual_commands']]!=expected:raise RuntimeError('Full flow command sequence mismatch')
    for name,data in [('plan_51_rows.csv',rows),('actual_72_commands_both_scales.csv',flattened)]:
        with (EVIDENCE/name).open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(data[0]));w.writeheader();w.writerows(data)
    save_json(EVIDENCE/'command_validation.json',dict(full_flow_main=49,full_flow_reset=23,full_flow_calls=72,scale_intercepts=[dict(scale=x['scale'],calls=len(x['actual_commands'])) for x in intercepted],points_and_order_match=True,synthetic=True))
    save_json(EVIDENCE/'parameter_changes.json',dict(plane=dict(old='XY',current='YZ'),camera_serial='DA8770877',radius_mm=dict(old=20,current=100),preflight_reject_at_mm=dict(old=19,current=99),
        observed_tcp_mm_s=dict(old='H1 20; H2 max(20,1.5*command), single sample',current='3D >150, four fresh adjacent distinct increasing cabinet samples; equality resets'),
        acceleration=dict(current='command validation only; probe fixed 1.80; no online finite difference trip'),instant_displacement_mm=dict(old='.1 reject',current='<=1 normal; (1,5] warning after independent checks; >5 reject; first preserved'),
        manual_stop_deceleration_m_s2=dict(old='.10/1.0/stopJ branches',current='manual active/possibly inflight stopL(2.0) once; idle no Control creation'),
        sampling=dict(target_hz=125,stale_s=.300,snapshot_retry_s=.240,send_lock_snapshot_retry_s=.010,mixed_samples='discard, no count; locked retry releases Control before revalidation',
            coverage_window_s=.500,coverage_max_missing_fraction=.25,coverage_bad_nonoverlapping_windows_required=2,
            half_rate_detection_s_from_window_start=1.024,half_rate_confirmation_upper_bound_s=1.54,
            coverage_missing_estimator='max(0, round(delta_cabinet_s/.008)-1)',coverage_action='independent persistent feedback quality fault; controlled stop; manual recovery latch',
            confirmation_change_basis='single-window bursts correlated with measured Python GC scheduling pauses; two independent windows distinguish persistent undersampling; original 300ms stale bound and speed rule retained'),
        control_arbitration=dict(ordinary_budget_s=.100,basis='existing 100ms watchdog feed scheduling cycle; application budget, not vendor API bound',
            pending_stop_priority='next Control handoff',opaque_synchronous_SDK_preemption=False,overrun_action='flag fault while blocked, retain lock after return',native_watchdog_preserved=True),
        batch_ownership=dict(scope='whole A/B including H1/H2 handoffs, gaps and cleanup',guard_identity=['coordinates','path','version','registration_id','sha256']),
        profile_binding=dict(plane='YZ',base_axes=['Y','Z'],camera_serial='DA8770877',historical_offline=True,validated_before_Control=True),
        origin_timing=dict(first_click_immutable=True,O_receive_before_Control=True,confirmation_and_new_frame_separate=True),
        stop_release=dict(request_result_rest_and_release_separate=True,rejection_or_timeout_sticky=True,late_success_cannot_release=True),
        alignment_cache=dict(nearest_selection='unchanged nearest row from a locked immutable snapshot; scan outside publication lock',
            retired_history='after proven normal stop, confirmed disconnect and data workers ended; latest value retained',
            archived_CSV_RAW_stop_evidence='not modified',GC_disabled=False),
        H1=dict(motion='Y',error='fixed base +Z',jacobian='Jz real row 2 outside protected math',length_mm=13),legacy_configuration_preserved=True,
        planned_values_not_measurements=True,field_actuals_pending=['stop latency/distance','new cabinet sample interval and gaps','physical clearance','allowed nominal ranges/payload/pose','camera throughput','hot preflight <1s','total field <=3h']))
    return full


def guard_example():
    from test_yz_revision import registration,C
    target=EVIDENCE/'guard_update_example';target.mkdir(exist_ok=True)
    # Regenerate only this isolated synthetic example; never the active config.
    guard_dir=Path(tempfile.mkdtemp(prefix='guard-example-',dir=OUT))
    before=dict(robot_ip='TEST_YZ',tcp_pose_m_rotvec_rad=[C[0]-.01,*C[1:]],tcp_radius_mm=20.,coordinate_frame='robot_base',synthetic=True)
    save_json(guard_dir/'tcp_guard_reference.json',before);tx=registration(guard_dir)
    try:preview=tx.preview();after=tx.commit(first_confirmed=True,second_confirmed=True)
    finally:tx.close()
    (target/'before_reference.json').write_bytes((tx.record_dir/'previous_reference.json').read_bytes())
    (target/'after_reference.json').write_bytes((guard_dir/'tcp_guard_reference.json').read_bytes())
    (target/'receipt.json').write_bytes((tx.record_dir/'receipt.json').read_bytes())
    confirm=load_json(target/'receipt.json')
    if confirm['old_sha256']!=sha_file(target/'before_reference.json') or confirm['new_sha256']!=sha_file(target/'after_reference.json'):raise RuntimeError('Guard example receipt mismatch')
    save_json(target/'preview.json',dict(preview,synthetic=True))
    save_json(target/'README.json',dict(synthetic=True,real_field_data=False,no_real_robot=True,no_control_created=True,motion_sends=0,active_project_guard_not_modified=True))


def add_light_example(entries,label,root):
    root=Path(root)
    for p in root.rglob('*'):
        if p.is_file() and p.suffix.lower() in ('.csv','.json','.jsonl','.png','.md') and p.stat().st_size<8*1024**2:
            entries['样例/'+label+'/'+p.relative_to(root).as_posix()]=p.read_bytes()


def build(*,probe_candidate=False):
    files,manifest,receipt=audit();full=commands_and_plans();guard_example()
    entries={'工程/'+n:(ROOT/n).read_bytes() for n in files}
    entries['工程/delivery_source_manifest.json']=json.dumps(manifest,ensure_ascii=False,indent=2).encode('utf-8')
    entries['重建/H_R42_review.bundle']=(ROOT.parent/'H_R42_review.bundle').read_bytes()
    entries['重建/changes.patch']=git('diff','--binary',BASE)
    entries['重建/changes_readable.patch']=git('diff','--ignore-space-at-eol',BASE)
    for n in ('H_GROUP_GUIDE.md','configs/tcp_guard_reference.json','configs/tcp_guard_alarm.json'):
        entries['历史R42_勿安装到现场/'+n]=git('show',BASE+':'+n)
    evidence_names={'acceptance.json','final_acceptance.log','final_source_start.json','original_final.log','legacy_h2_final.log','short_lock_recheck_receipt.json',
        'actual_72_commands_both_scales.json','instant_displacement_boundaries.json','YZ_calibration_receipt.json','guard_failure_receipt.json',
        'independent_boundaries_receipt.json','E_same_images_receipt.json','stop_failure_receipt.json','starting_state.json'}
    for p in OUT.iterdir():
        if p.is_file() and p.name in evidence_names:entries['审核证据/YZ/'+p.name]=p.read_bytes()
    for label,folder in [('原基准_改前',ROOT/'validation/h2/baseline_before/r42_acceptance'),('原基准_改后',ROOT/'validation/r42_acceptance')]:
        for p in folder.glob('*.log'):entries['审核证据/'+label+'/'+p.name]=p.read_bytes()
    entries['审核证据/旧H2_29项.json']=(ROOT/'validation/h2/acceptance.json').read_bytes()
    for n in ('full_YZ_A_B_receipt.json','single_receipt.json','manual_stop_receipt.json','reset_stop_blocked_IO_receipt.json','four_fresh_sample_C_trip_receipt.json'):
        entries['审核证据/YZ/流程/'+n]=(OUT/'pipeline'/n).read_bytes()
    successes=[]
    for run in full:
        batch_root=Path(run['summary']['summary_path']).parent
        for name in ('source_runtime_manifest.json','frozen_context.json','timing_receipt.json'):
            p=batch_root/name
            if p.exists():entries['审核证据/YZ/流程/'+run['batch']+'/'+name]=p.read_bytes()
        for session in run['summary'].get('session_cleanup',[]):
            session_root=Path(session['root'])
            for name in ('runtime_safety_sampling.json','effective_guard.json','session_cleanup.json','camera_geometry.json'):
                p=session_root/name
                if p.exists():entries['审核证据/YZ/流程/'+run['batch']+'/'+session_root.name+'/'+name]=p.read_bytes()
        row=next(r for r in run['summary']['trials'] if r['planned']['family']=='H2' and r['sent_reset'])
        successes.append(row);add_light_example(entries,'正常_'+run['batch']+'_'+row['trial_id'],row['directory'])
        # Compact H1 report/figure/archived recomputation; exclude its RAW.
        if run['batch']=='A':
            h1=run['summary']['trials'][1]
            for name in ('metrics.json','reversal.png','rtde_verification.json','stop_summary.json','zip_runtime_verification.json','trajectory.json'):
                p=Path(h1['directory'])/name
                if p.exists():entries['样例/H1_Y运动_Z误差/'+name]=p.read_bytes()
    stop=load_json(OUT/'pipeline/manual_stop_receipt.json');add_light_example(entries,'人工快停_合成',stop['root'])
    save_json(EVIDENCE/'timing_and_storage.json',dict(synthetic=True,real_field_measurements=False,
        full_batches=[dict(batch=r['batch'],timing=r['summary']['timing'],counts=r['summary']['counts']) for r in full],
        stops=[dict(case=n,report=load_json(OUT/'pipeline'/n).get('stop_report',load_json(OUT/'pipeline'/n).get('report'))) for n in ('manual_stop_receipt.json','reset_stop_blocked_IO_receipt.json')],
        note='Fake endpoints use actual recording windows; SDK/network attempts zero. Real stop/sample/clearance/throughput are pending.'))
    for p in EVIDENCE.rglob('*'):
        if p.is_file():entries['审核证据/YZ/交付/'+p.relative_to(EVIDENCE).as_posix()]=p.read_bytes()
    review_root=ROOT/'validation/yz_review_fix'
    for p in review_root.rglob('*'):
        if p.is_file() and p.suffix in ('.json','.log','.md') and p.stat().st_size<5*1024**2:
            entries['复核修正证据/'+p.relative_to(review_root).as_posix()]=p.read_bytes()
    if not probe_candidate:
        explicit=load_json(review_root/'after_probes/explicit_acceptance.json')
        if not explicit['passed']:raise RuntimeError('Independent migrated review probes failed')
        identity=load_json(review_root/'after_probes/archive_identity.json')
        if identity['source_manifest_sha256']!=hashlib.sha256(entries['工程/delivery_source_manifest.json']).hexdigest():raise RuntimeError('Final source differs from independently probed candidate')
    guide='''解压到新目录，不覆盖现场活动参考。工程内完整源码可直接用于检查；设备由现场人员另行启动。
升级既有工程：从解压出的工程/tools运行 install_yz.ps1 -Target 原工程绝对路径。脚本校验来源并保留已有护栏/报警/selected及现场配置，不删除文件或发运动。配置保留后请核对YZ场次实际设置。
重建Git历史：git clone 重建/H_R42_review.bundle 一个全新目录，再叠加工程目录源码。不要在现场目录clone/checkout历史参考；历史20mm文件仅供追溯，YZ运行须先通过只读双确认按钮登记100mm中心。
完整必要源码覆盖了未提交新增文件，changes.patch仅记录已跟踪文件差异，不能单独代替完整工程。delivery_source_manifest.json逐文件校验来源。旧构建清单为历史材料，当前实际源码见交付回执及运行时快照。
先读工程/H_GROUP_GUIDE.md与H2_REVIEW.md。模板不授权运动。缺历史回放录像/SDK时如实列未执行，不使用合成数据替代实测。
本包为离线开发候选：未连接实机、未正式科研冻结、未提交/推送。停止延迟/距离、采样间隔、净空、吞吐和现场允许范围待现场测量。
'''
    entries['先读我_部署与重建.txt']=guide.encode('utf-8-sig')
    save_json(OUT/'delivery_receipt.json',receipt);entries['审核证据/YZ/delivery_receipt.json']=(OUT/'delivery_receipt.json').read_bytes()
    index=[dict(file=n,sha256=hashlib.sha256(b).hexdigest(),bytes=len(b)) for n,b in sorted(entries.items())]
    entries['delivery_index.json']=json.dumps(index,ensure_ascii=False,indent=2).encode('utf-8')
    out=review_root/'review_probe_candidate.zip' if probe_candidate else ROOT.parent/'H1_H2_YZ_复核修正版_20261203.zip'
    with zipfile.ZipFile(out,'w',compression=zipfile.ZIP_DEFLATED) as z:
        for name,value in entries.items():z.writestr(name,value)
    if out.stat().st_size>=200*1024**2:raise RuntimeError('Delivery exceeds 200MB')
    with zipfile.ZipFile(out) as z:
        if z.testzip() is not None:raise RuntimeError('ZIP CRC failure')
        for row in index:
            if hashlib.sha256(z.read(row['file'])).hexdigest()!=row['sha256']:raise RuntimeError('ZIP hash mismatch')
        if any('工程/'+n in z.namelist() for n in EXCLUDE):raise RuntimeError('Active field state would be overwritten')
        with tempfile.TemporaryDirectory(prefix='delivery-reconstruct-',dir=OUT) as folder:
            extract=Path(folder)/'unpacked';z.extractall(extract);target=Path(folder)/'target';(target/'configs').mkdir(parents=True)
            sentinel=b'FIELD_REFERENCE_PRESERVE_TEST\n';(target/'configs/tcp_guard_reference.json').write_bytes(sentinel)
            (target/'configs/tcp_guard_alarm.json').write_bytes(b'FIELD_ALARM_PRESERVE_TEST\n')
            (target/'calibrations').mkdir();selected=b'FIELD_SELECTED_PRESERVE_TEST\n';(target/'calibrations/selected.json').write_bytes(selected)
            installed=subprocess.run(['powershell','-NoProfile','-ExecutionPolicy','Bypass','-File',str(extract/'工程/tools/install_yz.ps1'),'-Target',str(target)],capture_output=True,timeout=60)
            if installed.returncode:raise RuntimeError('Installer test failed: '+installed.stderr.decode('utf-8',errors='replace'))
            if (target/'configs/tcp_guard_reference.json').read_bytes()!=sentinel:raise RuntimeError('Installer overwrote field reference')
            if (target/'configs/tcp_guard_alarm.json').read_bytes()!=b'FIELD_ALARM_PRESERVE_TEST\n':raise RuntimeError('Installer overwrote field alarm')
            if (target/'calibrations/selected.json').read_bytes()!=selected:raise RuntimeError('Installer overwrote selected calibration')
            if not load_json(target/'yz_install_receipt.json')['yz_profile_valid']:raise RuntimeError('Fresh YZ install profile invalid')
            compile_result=subprocess.run([sys.executable,'-B','-c',"import sys;sys.path.insert(0,sys.argv[1]);from h_group.queue_plan import make_plan;from sj_pretest.h_safety import YZSafety;assert len(make_plan('A',plane='YZ').trials)==44;assert YZSafety().tcp_ceiling_mm_s==150",str(target/'src')],capture_output=True,timeout=30)
            if compile_result.returncode:raise RuntimeError('Reconstructed source import failed')
            old_cfg=load_json(target/'configs/h_yz_config.json');old_cfg['experiment_plane']='XY';old_cfg.pop('base_axes',None)
            save_json(target/'configs/h_yz_config.json',old_cfg);preserved_sha=sha_file(target/'configs/h_yz_config.json')
            reinstall=subprocess.run(['powershell','-NoProfile','-ExecutionPolicy','Bypass','-File',str(extract/'工程/tools/install_yz.ps1'),'-Target',str(target)],capture_output=True,timeout=60)
            invalid=load_json(target/'yz_install_receipt.json')
            if reinstall.returncode or sha_file(target/'configs/h_yz_config.json')!=preserved_sha or invalid['yz_profile_valid'] or not invalid['profile_errors']:raise RuntimeError('Existing XY config not preserved and explicitly blocked')
            install_receipt=dict(isolated_install_and_import_passed=True,field_reference_and_alarm_preserved=True,
                selected_calibration_preserved=True,existing_XY_config_preserved_and_profile_invalid=True,
                source_files=len(files),no_hardware_SDK=True,guard_before_sha256=hashlib.sha256(sentinel).hexdigest(),
                guard_after_sha256=sha_file(target/'configs/tcp_guard_reference.json'))
    entries['审核证据/YZ/交付/isolated_install_receipt.json']=json.dumps(install_receipt,ensure_ascii=False,indent=2).encode('utf-8')
    del entries['delivery_index.json']
    index=[dict(file=n,sha256=hashlib.sha256(b).hexdigest(),bytes=len(b)) for n,b in sorted(entries.items())]
    entries['delivery_index.json']=json.dumps(index,ensure_ascii=False,indent=2).encode('utf-8')
    with zipfile.ZipFile(out,'w',compression=zipfile.ZIP_DEFLATED) as z:
        for name,value in entries.items():z.writestr(name,value)
    with zipfile.ZipFile(out) as z:
        if z.testzip() is not None:raise RuntimeError('Final ZIP CRC failure')
        for row in index:
            if hashlib.sha256(z.read(row['file'])).hexdigest()!=row['sha256']:raise RuntimeError('Final ZIP index mismatch')
    final=dict(zip=str(out),bytes=out.stat().st_size,sha256=sha_file(out),source_files=len(files),entries=len(entries),CRC=True,all_index_hashes_match=True,isolated_install_and_import_passed=True,field_reference_and_alarm_preserved=True,
        actual_project_guard_still_unchanged=sha_file(ROOT/'configs/tcp_guard_reference.json')==receipt['active_guard_sha256'])
    if out.stat().st_size>=200*1024**2:raise RuntimeError('Final delivery exceeds budget')
    save_json(OUT/'delivery_zip_verification.json',final);print(json.dumps(final,ensure_ascii=False,indent=2))


if __name__=='__main__':build(probe_candidate='--candidate' in sys.argv)
