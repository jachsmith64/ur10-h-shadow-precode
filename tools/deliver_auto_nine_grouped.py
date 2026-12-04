"""Package the targeted offline result; never open devices or replace field state."""
from pathlib import Path
import difflib
import hashlib
import json
import subprocess
import sys
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'validation/auto_nine_grouped'
PREVIOUS = ROOT.parent / 'H1_H2_YZ_复核修正版_20261203.zip'
EXPECTED = '819aa2592e31f77ed84d07c1ad8477b3b2341d1860a776582c8595b130e540ef'
DEST = ROOT.parent / 'H组_自动九点与分组运行_20261203.zip'
BASE = '30dab94958ccd3b4e667e34b5633420ddd90eff9'


def sha(data):
    return hashlib.sha256(data).hexdigest()


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def encode(value):
    return json.dumps(value, ensure_ascii=False, indent=2).encode('utf-8')


def git(*args):
    return subprocess.check_output(['git', *args], cwd=ROOT)


def build():
    if DEST.exists():
        raise RuntimeError('Refusing to replace an existing delivery')
    assert sha(PREVIOUS.read_bytes()) == EXPECTED
    assert git('rev-parse', 'HEAD').decode().strip() == BASE
    acceptance = read_json(OUT / 'acceptance.json')
    assert acceptance['passed'] and acceptance['tests'] == 12
    assert acceptance['source_unchanged_during_run'] and not acceptance['SDK_network_attempts']
    for name, digest in acceptance['source_manifest'].items():
        assert sha((ROOT / name).read_bytes()) == digest, name
    starting = read_json(OUT / 'starting_state.json')
    field = []
    for name, digest in starting['field_files_before'].items():
        actual = sha((ROOT / name).read_bytes())
        field.append(dict(file=name, before_sha256=digest, current_sha256=actual, identical=digest == actual))
    assert all(row['identical'] for row in field)
    protected = []
    for name in git('ls-tree', '-r', '--name-only', BASE).decode().splitlines():
        if name.startswith(('tests/', 'src/h_group/vision_backend/')) or name in ('src/h_group/control_math.py', 'src/h_group/locked_math.py'):
            before = sha(git('show', BASE + ':' + name))
            now = sha((ROOT / name).read_bytes())
            protected.append(dict(file=name, before_sha256=before, current_sha256=now, identical=before == now))
    assert len(protected) == 20 and all(row['identical'] for row in protected)
    excluded = {'configs/tcp_guard_reference.json', 'configs/tcp_guard_alarm.json'}
    names = set(git('ls-files', '-z').decode().split('\0')) | set(git('ls-files', '--others', '--exclude-standard', '-z').decode().split('\0'))
    files = sorted(n for n in names if n and (ROOT / n).is_file() and n not in excluded
                   and not n.startswith(('calibrations/', 'configs/guard_updates/', 'configs/field_profiles/'))
                   and (not n.startswith('validation/') or n == 'validation/locked_reference_validation.json'))
    manifest = [dict(file=n, sha256=sha((ROOT / n).read_bytes()), bytes=(ROOT / n).stat().st_size) for n in files]
    entries = {'工程/' + n: (ROOT / n).read_bytes() for n in files}
    entries['工程/delivery_source_manifest.json'] = encode(manifest)
    changes, patch = [], []
    with zipfile.ZipFile(PREVIOUS) as previous:
        old_manifest = {row['file']: row for row in json.loads(previous.read('工程/delivery_source_manifest.json'))}
        for row in manifest:
            name = row['file']
            old = old_manifest.get(name)
            if old and old['sha256'] == row['sha256']:
                continue
            changes.append(dict(file=name, change='modified' if old else 'added', before_sha256=old['sha256'] if old else None, current_sha256=row['sha256']))
            prior = previous.read('工程/' + name) if old else b''
            try:
                patch.extend(difflib.unified_diff(prior.decode('utf-8-sig').splitlines(True), entries['工程/' + name].decode('utf-8-sig').splitlines(True), fromfile='before/' + name, tofile='after/' + name))
            except UnicodeDecodeError:
                patch.append('\nBinary change: ' + name + '\n')
        removed = sorted(set(old_manifest) - set(files))
    assert not removed, removed
    entries['差异/source_changes.json'] = encode(changes)
    entries['差异/source_changes.patch'] = ''.join(patch).encode('utf-8')
    evidence = ('starting_state.json', 'acceptance.json', 'final_acceptance.log', 'automatic_nine_success.json',
                'E_detector_automatic_nine.json', 'drop_partial_progress.json', 'wrong_camera.json',
                'point5_stop.json', 'unchanged_actual_pose.json', 'H1_three_handoffs.json',
                'grouped_72_both_scales.json', 'group_reposition_cancels.json',
                'profile_reuse_and_invalidation.json', 'running_script_stationary_origin.json')
    for name in evidence:
        entries['审核证据/' + name] = (OUT / name).read_bytes()
    success = read_json(OUT / 'automatic_nine_success.json')
    sample_root = Path(success['result']['directory'])
    for name in ('session.json', 'both_model_errors.json', 'camera_before_Control.json', 'bootstrap_visibility.json', 'grid_visibility.json', 'result.json'):
        entries['模拟九点原始点对与拟合/' + name] = (sample_root / name).read_bytes()
    receipt = dict(project=str(ROOT), HEAD=BASE, predecessor_sha256=EXPECTED, source_files=len(files),
                   tested_runtime_hashes_identical=True, targeted_tests=12, targeted_passed=True,
                   field_files=field, protected_original_files=protected, source_changes=changes,
                   UI_acceptance='用户要求停止截图与后续UI检查，界面由用户现场人工确认；不交付截图。',
                   group_test_scope='完美模拟8ms包时钟、时间压缩假到位，只验权限/序列/参数/计数；不代表墙钟吞吐或原科学采集窗验收。',
                   known_issue='既有长流程采样覆盖问题仍单列，阈值未放宽，未宣称修复。',
                   hardware_tests_performed=False, SDK_network_connections=0, synthetic_test_data=True,
                   commits_tags_pushes_performed=False, formal_scientific_freeze=False)
    entries['审核证据/delivery_receipt.json'] = encode(receipt)
    guide = '''现用工程已更新，仍从原 run_H_ui.bat 启动。
首次按首页提示核实必要现场事实，开始自动九点；成功后点当前A组，每组结束等待下一次点击。B组按提示核对配重。
每次只授权当前一组；按停、故障或人工移位后不自动继续。详细说明见 工程/H_AUTO_NINE_GROUPED_REVIEW.md。
12项针对性离线回归通过；全部新验收数据为模拟数据，未连接实机。UI按用户安排由现场人工确认，不交付截图。
既有长流程采样覆盖问题仍单列；模拟72次计数不代表实机吞吐、停车距离或原科学采集窗已验收。
本包是开发回交，未执行正式科研冻结。现有配置、标定、护栏、报警及数据保留，前一版回交ZIP不覆盖。
如需部署到另一既有工程：先解压新目录，再用工程/tools/install_yz.ps1 -Target 目标绝对路径。脚本校验摘要并保留已有现场配置及选用文件，不发运动。
旧历史审核脚本与证据仍仅对应其原版本，本轮最终验收以审核证据/acceptance.json和delivery_receipt.json为准。
'''
    entries['先读我.txt'] = guide.encode('utf-8-sig')
    # Isolated installer verification touches only this disposable workspace child.
    with tempfile.TemporaryDirectory(prefix='auto-nine-install-', dir=OUT) as temp:
        folder = Path(temp).resolve()
        assert folder.is_relative_to(OUT.resolve())
        source, target = folder / 'source', folder / 'target'
        for name, data in entries.items():
            if name.startswith('工程/'):
                path = source / name[len('工程/'):]
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(data)
        sentinels = {'configs/tcp_guard_reference.json': b'KEEP_FIELD_CENTER\n', 'configs/tcp_guard_alarm.json': b'KEEP_FIELD_ALARM\n', 'calibrations/selected.json': b'KEEP_FIELD_SELECTED\n'}
        for name, data in sentinels.items():
            path = target / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
        installed = subprocess.run(['powershell', '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', str(source / 'tools/install_yz.ps1'), '-Target', str(target)], capture_output=True, timeout=60)
        assert installed.returncode == 0, installed.stderr
        assert all((target / name).read_bytes() == data for name, data in sentinels.items())
        install = read_json(target / 'yz_install_receipt.json')
        assert install['yz_profile_valid'], install
        smoke = subprocess.run([sys.executable, '-B', '-c', 'import sys;sys.path.insert(0,sys.argv[1]);from h_group.grouped_runs import groups_for;from h_group.queue_plan import make_plan;assert len(groups_for(make_plan("A",plane="YZ")))==15;assert len(groups_for(make_plan("B",plane="YZ")))==2', str(target / 'src')], capture_output=True, timeout=20)
        assert smoke.returncode == 0, smoke.stderr
    entries['审核证据/isolated_install.json'] = encode(dict(passed=True, guard_alarm_selected_preserved=True, fresh_YZ_profile_valid=True, source_import_passed=True, SDK_connections=0, motion_sends=0))
    index = [dict(file=n, sha256=sha(data), bytes=len(data)) for n, data in sorted(entries.items())]
    entries['delivery_index.json'] = encode(index)
    with zipfile.ZipFile(DEST, 'x', zipfile.ZIP_DEFLATED) as archive:
        for name, data in entries.items():
            archive.writestr(name, data)
    with zipfile.ZipFile(DEST) as archive:
        assert archive.testzip() is None
        assert all(sha(archive.read(row['file'])) == row['sha256'] for row in index)
        assert not any(n.startswith(('工程/calibrations/', '工程/configs/field_profiles/')) for n in archive.namelist())
    assert sha(PREVIOUS.read_bytes()) == EXPECTED
    assert all(sha((ROOT / name).read_bytes()) == digest for name, digest in acceptance['source_manifest'].items())
    assert all(sha((ROOT / name).read_bytes()) == digest for name, digest in starting['field_files_before'].items())
    final = dict(zip=str(DEST), bytes=DEST.stat().st_size, sha256=sha(DEST.read_bytes()), source_files=len(files), entries=len(entries), CRC=True, all_index_hashes_match=True, isolated_install_passed=True, field_files_preserved=True, protected_original_files=len(protected), runtime_matches_12_passed_tests=True, predecessor_unchanged=True)
    (OUT / 'delivery_zip_verification.json').write_bytes(encode(final))
    print(json.dumps(final, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    build()
