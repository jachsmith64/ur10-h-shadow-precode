"""User-requested short-acceptance handoff. Never labels long flow passed."""
from pathlib import Path
import hashlib,json,subprocess,sys,tempfile,zipfile
from yz_delivery import ROOT,OUT,audit,git,EXCLUDE
from h_group.common import load_json,save_json,sha_file

def build():
    files,manifest,receipt=audit(short_only=True)
    review=ROOT/'validation/yz_review_fix'
    full=receipt['YZ_long']
    if full['passed'] or full['failures']!=1 or full['tests']!=37:raise RuntimeError('Unexpected long-flow result; reassess scope')
    for name,sha in full['source_manifest'].items():
        if sha_file(ROOT/name)!=sha:raise RuntimeError('Long-flow failure is not from the delivered source')
    inputs=load_json(OUT/'actual_72_commands_both_scales.json')
    counts={}
    for run in inputs:
        calls=run['actual_commands'];counts[str(run['scale'])]=dict(main=sum(r['phase']=='main' for r in calls),reset=sum(r['phase']=='reset' for r in calls))
        if len(calls)!=72 or counts[str(run['scale'])]!=dict(main=49,reset=23):raise RuntimeError('Actual two-scale sender receipts incomplete')
    log=(review/'yz_final.log').read_text(encoding='utf-8-sig')
    if 'test_17_actual_C_sender_both_scales_all_72_commands' not in log or 'test_14_full_A_B_real_windows_actual_72_YZ_commands' not in log:raise RuntimeError('Missing current partial run log')
    candidates=[p for p in (OUT/'pipeline').rglob('batch_summary.json') if p.relative_to(OUT/'pipeline').parts[0].startswith('A_')]
    failure=max(candidates,key=lambda p:p.stat().st_mtime);summary=load_json(failure)
    scope=dict(user_instruction='长流程验收不太需要了；结束当前代码验收后先实机测试，遇到问题再回看',
        short_acceptance=dict(passed=True,tests=13),long_acceptance=dict(passed=False,total=37,passed_cases=36,failed_cases=1,batch='A',failed_trial='A38',reason=summary.get('reason')),
        normal_two_scale_actual_sender_counts=counts,original_104_and_3_UI_passed=True,legacy_H2_29_passed=True,
        real_hardware_tests=False,formal_freeze=False,auto_hardware_release=False,
        known_issue='Long A stopped at A38: two consecutive sampling-coverage windows exceeded missing-data threshold. Do not claim 44/7 whole-batch acceptance.',
        first_field_step='After field calibration/payload/clearance checks, supervised H1 standard single trial: +Y 13mm and back, 5mm/s, 0.10m/s2. Review its actual sampling/stop evidence before higher speed or full batches.')
    receipt.update(scope=scope);save_json(review/'用户缩减验收范围.json',scope)
    entries={'工程/'+n:(ROOT/n).read_bytes() for n in files}
    entries['工程/delivery_source_manifest.json']=json.dumps(manifest,ensure_ascii=False,indent=2).encode('utf-8')
    entries['审核证据/本次源码与验收.json']=json.dumps(receipt,ensure_ascii=False,indent=2).encode('utf-8')
    entries['审核证据/验收范围_长流程未通过.json']=json.dumps(scope,ensure_ascii=False,indent=2).encode('utf-8')
    entries['审核证据/两个尺寸_当前源码各72次实际假柜发送.json']=(OUT/'actual_72_commands_both_scales.json').read_bytes()
    for name in ('review_tests.log','original_final.log','legacy_h2_final.log','yz_final.log','starting_state.json','final_GC_observation.json'):
        entries['审核证据/'+name]=(review/name).read_bytes()
    for p in review.glob('R*.json'):entries['审核证据/逐项故障回归/'+p.name]=p.read_bytes()
    for p in failure.parent.rglob('first_trigger.json'):entries['审核证据/本次长流程失败/'+p.relative_to(failure.parent).as_posix()]=p.read_bytes()
    for p in failure.parent.rglob('runtime_safety_sampling.json'):entries['审核证据/本次长流程失败/'+p.relative_to(failure.parent).as_posix()]=p.read_bytes()
    entries['审核证据/本次长流程失败/batch_summary.json']=failure.read_bytes()
    entries['重建/changes.patch']=git('diff','--binary','30dab94958ccd3b4e667e34b5633420ddd90eff9')
    entries['重建/H_R42_review.bundle']=(ROOT.parent/'H_R42_review.bundle').read_bytes()
    for folder in ('validation/r42_acceptance','validation/h2/baseline_before/r42_acceptance'):
        for p in (ROOT/folder).glob('*.log'):entries['审核证据/'+folder+'/'+p.name]=p.read_bytes()
    readme='''本包按用户最新要求结束长流程重跑，回交当前修正源码。先读工程/YZ_复核修正说明.md和H_GROUP_GUIDE.md。
13项故障/边界短回归通过；原104项、3个界面场景、两套971拍及旧H2 29项通过。两尺寸各72次发送入口拦截已完成。
37项整套中36项通过，完整A/B项目未通过：A38因持续采样覆盖不足中止；没有完成本版44/7连跑，不作整批放行结论。原失败回执如实保留。
高速保护仍为三维TCP严格>150mm/s连续4个相邻新柜样本；相对最高50mm/s指令有3倍余量。反馈覆盖为两个不重叠0.5秒窗口均缺失>=25%，300ms陈旧保护独立保留。
同步SDK已占用唯一Control时不能抢占；100ms应用超预算会锁存故障，接口交还时停止优先。没有实机停止延迟/距离保证。
工作区源码已修改。安装到另一目录时运行工程/tools/install_yz.ps1 -Target 目标绝对路径，保留已有活动护栏、报警、标定选择和现场配置；旧/缺失YZ绑定会阻塞运动。
现场完成当前摆位标定、TCP/质量/重心和实体净空核查后，先做有人监护的H1标准单趟：+Y13mm往返、5mm/s、0.10m/s²；检查实际采样与停止证据后再考虑高速/整批。
未连接实机、未正式冻结、未提交/推送。旧开发ZIP保持原样。'''
    entries['先读我_验收范围与实机起步.txt']=readme.encode('utf-8-sig')
    with tempfile.TemporaryDirectory(prefix='short-install-',dir=OUT) as folder:
        workspace=Path(folder);assert workspace.resolve().is_relative_to(OUT.resolve())
        source=workspace/'source';target=workspace/'target';(target/'configs').mkdir(parents=True)
        sentinels={'configs/tcp_guard_reference.json':b'FIELD_GUARD\n','configs/tcp_guard_alarm.json':b'FIELD_ALARM\n','calibrations/selected.json':b'FIELD_SELECTION\n'}
        for name,data in sentinels.items():p=target/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_bytes(data)
        for name,data in entries.items():
            if name.startswith('工程/'):
                path=source/name[len('工程/'):];path.parent.mkdir(parents=True,exist_ok=True);path.write_bytes(data)
        args=['powershell','-NoProfile','-ExecutionPolicy','Bypass','-File',str(source/'tools/install_yz.ps1'),'-Target',str(target)]
        result=subprocess.run(args,capture_output=True,timeout=60)
        if result.returncode:raise RuntimeError(result.stderr.decode('utf-8',errors='replace'))
        assert all((target/n).read_bytes()==b for n,b in sentinels.items())
        assert load_json(target/'yz_install_receipt.json')['yz_profile_valid']
        cfg=load_json(target/'configs/h_yz_config.json');cfg['experiment_plane']='XY';cfg.pop('base_axes',None);save_json(target/'configs/h_yz_config.json',cfg);old=sha_file(target/'configs/h_yz_config.json')
        result=subprocess.run(args,capture_output=True,timeout=60)
        assert result.returncode==0 and sha_file(target/'configs/h_yz_config.json')==old and not load_json(target/'yz_install_receipt.json')['yz_profile_valid']
        entries['审核证据/安装核验.json']=json.dumps(dict(passed=True,active_guard_alarm_selected_preserved=True,existing_XY_config_preserved_and_blocked=True,real_hardware=False),ensure_ascii=False,indent=2).encode('utf-8')
    index=[dict(file=n,bytes=len(b),sha256=hashlib.sha256(b).hexdigest()) for n,b in sorted(entries.items())]
    entries['delivery_index.json']=json.dumps(index,ensure_ascii=False,indent=2).encode('utf-8')
    archive=ROOT.parent/'H1_H2_YZ_复核修正版_20261203.zip'
    with zipfile.ZipFile(archive,'w',compression=zipfile.ZIP_DEFLATED) as z:
        for n,b in entries.items():z.writestr(n,b)
    with zipfile.ZipFile(archive) as z:
        assert z.testzip() is None
        assert all(hashlib.sha256(z.read(r['file'])).hexdigest()==r['sha256'] for r in index)
        assert not any('工程/'+name in z.namelist() for name in EXCLUDE)
    result=dict(zip=str(archive),bytes=archive.stat().st_size,sha256=sha_file(archive),source_files=len(files),entries=len(entries),CRC=True,all_index_hashes_match=True,scope=scope,
        active_guard_unchanged=sha_file(ROOT/'configs/tcp_guard_reference.json')==receipt['active_guard_sha256'])
    save_json(review/'最终交付核验.json',result);print(json.dumps(result,ensure_ascii=False,indent=2))
if __name__=='__main__':build()
