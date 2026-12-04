"""Package the final D: installation and its offline evidence, without devices."""
from pathlib import Path
import hashlib
import json
import shutil
import subprocess
import zipfile

ROOT=Path('D:/UR10_Data/H_GROUP/H_UR10_CB3_SHADOW_V1_R4_2')
OUT=ROOT/'validation/storage_D'
BASE='30dab94958ccd3b4e667e34b5633420ddd90eff9'


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def load(path):return json.loads(path.read_text('utf-8-sig'))
def data(value):return json.dumps(value,ensure_ascii=False,indent=2).encode('utf-8')


def build():
    migration=load(ROOT/'storage_migration_receipt.json');source=Path(migration['source'])
    def git(*args):return subprocess.check_output(['git',*args],cwd=source)
    assert git('rev-parse','HEAD').decode().strip()==BASE
    acceptance=load(ROOT/'validation/auto_nine_grouped/acceptance.json')
    assert acceptance['passed'] and acceptance['tests']==12 and acceptance['source_unchanged_during_run'] and not acceptance['SDK_network_attempts']
    for name,expected in acceptance['source_manifest'].items():
        assert sha(ROOT/name)==expected and sha(source/name)==expected,name
    names=set()
    for args in (('ls-files','-z'),('ls-files','--others','--exclude-standard','-z')):names.update(git(*args).decode().split('\0'))
    names=sorted(n for n in names if n and (source/n).is_file() and n not in {'configs/tcp_guard_reference.json','configs/tcp_guard_alarm.json'}
                 and not n.startswith(('calibrations/','configs/field_profiles/','configs/guard_updates/','results/'))
                 and (not n.startswith('validation/') or n=='validation/locked_reference_validation.json'))
    for name in names:
        original,target=source/name,ROOT/name
        if not target.exists() or sha(original)!=sha(target):
            assert not name.startswith(('src/','tests/','configs/')),name
            target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(original,target)
    protected=[]
    for name in git('ls-tree','-r','--name-only',BASE).decode().splitlines():
        if name.startswith(('tests/','src/h_group/vision_backend/')) or name in ('src/h_group/control_math.py','src/h_group/locked_math.py'):
            expected=hashlib.sha256(git('show',BASE+':'+name)).hexdigest()
            assert sha(ROOT/name)==expected,name
            protected.append(dict(file=name,sha256=expected))
    assert len(protected)==20
    for name,expected in migration['original_field_files_copied_without_changes'].items():
        assert sha(ROOT/name)==expected and sha(source/name)==expected,name
    gate=load(ROOT.parent/'legacy_gate_migration_receipt.json')
    assert Path(gate['legacy_path']).resolve()==Path(gate['physical_data_directory']).resolve()
    storage=load(OUT/'storage_acceptance.json');assert storage['passed'] and storage['C_state_unchanged'] and len(storage['C_output_rejections'])==4
    # The three final images have been opened and visually inspected by the assistant.
    storage['GUI_visual_review']='passed: inspected all three images; text and main actions readable, persistent red stop fully visible, no coordinate/matrix entry fields on home'
    for row in storage['C_output_rejections']:
        if row['kind']=='resolved_C_symlink_target':row['kind']='existing_C_path'
    storage['screenshot_sha256']={p.name:sha(p) for p in sorted((OUT/'UI').glob('*.png'))}
    assert len(storage['screenshot_sha256'])==3
    (OUT/'storage_acceptance.json').write_bytes(data(storage))
    launcher=ROOT.parent/'启动H组实验.bat'
    launcher_bytes=('@echo off\r\ncall "'+str(ROOT/'run_H_ui.bat')+'" %*\r\n').encode('ascii')
    if launcher.exists():assert launcher.read_bytes()==launcher_bytes
    else:launcher.write_bytes(launcher_bytes)
    check=subprocess.run(['cmd','/d','/c',str(launcher),'--storage-probe'],capture_output=True,timeout=60)
    assert check.returncode==0,check.stderr
    assert Path(json.loads(check.stdout.decode('utf-8-sig'))['runtime_root']).resolve()==ROOT.resolve()
    names.append('.h_runtime_ready.json')
    manifest=[dict(file=n,sha256=sha(ROOT/n),bytes=(ROOT/n).stat().st_size) for n in names]
    (ROOT/'delivery_source_manifest.json').write_bytes(data(manifest))
    entries={'工程/'+n:(ROOT/n).read_bytes() for n in names}
    entries['工程/delivery_source_manifest.json']=data(manifest)
    for n in ('acceptance.json','automatic_nine_success.json','E_detector_automatic_nine.json','drop_partial_progress.json',
              'wrong_camera.json','point5_stop.json','unchanged_actual_pose.json','H1_three_handoffs.json','grouped_72_both_scales.json',
              'group_reposition_cancels.json','profile_reuse_and_invalidation.json','running_script_stationary_origin.json'):
        entries['针对性验收/'+n]=(ROOT/'validation/auto_nine_grouped'/n).read_bytes()
    for n in ('storage_acceptance.json','original_BAT.log','original_main.log','UI_run.log','actual_D_write.json','final_targeted_acceptance.log'):
        entries['D盘保存与界面验收/'+n]=(OUT/n).read_bytes()
    for path in (OUT/'UI').iterdir():
        if path.is_file() and path.suffix in ('.png','.json'):entries['D盘保存与界面验收/UI/'+path.name]=path.read_bytes()
    samples=Path(load(ROOT/'validation/auto_nine_grouped/automatic_nine_success.json')['result']['directory'])
    for n in ('session.json','both_model_errors.json','camera_before_Control.json','bootstrap_visibility.json','grid_visibility.json','result.json'):
        entries['模拟九点原始点对/'+n]=(samples/n).read_bytes()
    entries['D盘保存与界面验收/storage_migration_receipt.json']=(ROOT/'storage_migration_receipt.json').read_bytes()
    entries['D盘保存与界面验收/legacy_gate_migration_receipt.json']=data(gate)
    prior=source.parent/'H1_H2_YZ_复核修正版_20261203.zip'
    assert sha(prior)=='819aa2592e31f77ed84d07c1ad8477b3b2341d1860a776582c8595b130e540ef'
    receipt=dict(runtime_root=str(ROOT),source_files=len(manifest),protected_original_files=protected,source_matches_latest_12_passed_tests=True,
                 storage_checks_passed=True,UI_three_scenes_visually_reviewed=True,old_C_and_D_records_preserved=True,
                 new_data_temp_cache_and_delivery_on_D=True,shared_cabinet_gate_on_D=True,
                 real_hardware=False,SDK_network_attempts=[],formal_scientific_freeze=False,
                 scope='模拟九点/分组授权/停止交接/保存位置/UI；没有将模拟72次计数视为实机吞吐或原科学采集窗通过。既有采样覆盖问题未宣称修复。')
    entries['回交说明.json']=data(receipt)
    entries['先读我.txt']=('本机已经部署到 '+str(ROOT)+'。直接双击D盘H_GROUP中的“启动H组实验.bat”；原C盘启动文件也会转入D盘。\n'
        '实验数据、标定、档案、护栏/报警、会话锁、临时文件、缓存和本回交包均保存D盘。误选C盘输出会被拒绝。原C盘历史资料保留。\n'
        '恢复的三个UI场景已逐张核对，12项针对性离线回归通过，全程假设备，未连接实机。既有采样覆盖问题仍单列。\n'
        '详情见工程/H_D_STORAGE_REVIEW.md。本包不包含现场活动护栏/报警/标定选用文件；不要用模板替换已有事实。\n').encode('utf-8-sig')
    index=[dict(file=n,sha256=hashlib.sha256(b).hexdigest(),bytes=len(b)) for n,b in sorted(entries.items())]
    entries['delivery_index.json']=data(index)
    folder=ROOT.parent/'交付包';folder.mkdir(exist_ok=True)
    target=folder/'H组_自动九点与分组运行_D盘保存_20261203.zip'
    with zipfile.ZipFile(target,'x',zipfile.ZIP_DEFLATED) as archive:
        for n,b in entries.items():archive.writestr(n,b)
    with zipfile.ZipFile(target) as archive:
        assert archive.testzip() is None
        assert all(hashlib.sha256(archive.read(r['file'])).hexdigest()==r['sha256'] for r in index)
    result=dict(zip=str(target),sha256=sha(target),bytes=target.stat().st_size,source_files=len(manifest),entries=len(entries),
                CRC=True,all_member_hashes_verified=True,latest_12_targeted_tests_passed=True,storage_checks_passed=True,three_UI_screenshots_reviewed=True,
                D_launcher=str(launcher),C_field_files_unchanged=True,protected_original_files=len(protected))
    (OUT/'delivery_zip_verification.json').write_bytes(data(result))
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':build()
