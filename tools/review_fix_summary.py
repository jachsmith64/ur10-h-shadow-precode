"""Compact same-input comparison; all observations are synthetic/offline."""
from pathlib import Path
import hashlib,json,sys,zipfile
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src'))
from h_group.common import load_json,save_json,sha_file
from yz_delivery import audit

def summarize():
    out=ROOT/'validation/yz_review_fix';before=out/'before_probes';after=out/'after_probes'
    old=load_json(before/'independent_probes.json');new=load_json(after/'independent_probes.json')
    accepted=load_json(after/'explicit_acceptance.json');assert accepted['passed']
    comparison={
        'R001':dict(before=old['rejected'],after=new['rejected'],additional=['R001_late_return.json']),
        'R002':dict(before=old['sparse'],after=new['sparse'],additional=['R002_sampling_inputs.json','R002_production_monitor.json']),
        'R003':dict(before=old['gap'],after=new['gap'],additional=['R003_batch_gap.json']),
        'R004':dict(before=load_json(before/'ui_profile_probe.json'),after=load_json(after/'ui_profile_probe.json'),additional=['R004_UI_profiles.json']),
        'R005':dict(before=load_json(before/'slow_control_probe.json'),after=load_json(after/'slow_control_probe.json'),additional=['R005_watchdog.json','R005_IK.json','R005_camera.json','R005_cache_publication.json']),
        'R006':dict(before=old['margin'],after=new['margin'],additional=['R006_final_margin.json']),
        'R007':dict(before=old['tool'],after=new['tool'],additional=['R007_tools.json']),
        'R008':dict(before=load_json(before/'frame_probe.json'),after=load_json(after/'frame_probe.json'),additional=['R008_current_frame.json']),
        'R009':dict(before='Previous archive had X event label / synthetic:false IK / click reset after approval; see supplied review report.',after=load_json(out/'R009_origin_timing.json'),additional=['Full A/B asserts both moving H1 trials: H_nominal_Y_round_trip and synthetic:true IK.']),
    }
    files,manifest,receipt=audit();changes=[]
    predecessor=ROOT.parent/'H1_H2_YZ_开发审核_20261203.zip'
    with zipfile.ZipFile(predecessor) as archive:
        names=set(archive.namelist())
        for row in manifest:
            name='工程/'+row['file'];old_sha=hashlib.sha256(archive.read(name)).hexdigest() if name in names else None
            if old_sha!=row['sha256']:changes.append(dict(file=row['file'],before_sha256=old_sha,after_sha256=row['sha256'],status='added' if old_sha is None else 'modified'))
        for name in ('src/h_group/control_math.py','src/h_group/locked_math.py'):
            assert archive.read('工程/'+name)==(ROOT/name).read_bytes()
    result=dict(synthetic=True,hardware_tests_performed=False,formal_freeze=False,
        predecessor_zip_sha256=sha_file(predecessor),probed_candidate=load_json(after/'archive_identity.json'),
        explicit_acceptance=accepted,comparisons=comparison,source_changes=changes,
        normal_command_counts=load_json(after/'verified_counts.json'),YZ=receipt['YZ'],legacy_H2=receipt['legacy_H2'],
        protected_hashes=receipt['protected_hashes'],original_after=receipt['original_after'],
        actual_measurement_status='No hardware measurements performed. Physical stop latency/displacement, RTDE output coverage, payload/TCP/clearance, calibration and camera throughput remain pending.',
        SDK_limitation='A synchronous call already in the sole Control cannot be preempted. 100ms is an application fault budget; the injected 180ms delay remains visible, with fault latch and stop priority at handoff.')
    save_json(out/'修复前后对照.json',result)
    slow_old=comparison['R005']['before'];slow_new=comparison['R005']['after']
    quality=new['sparse']['0.016']['coverage_faults'][0]['cabinet_s']-5
    lines=[
        '# 同输入复核摘要（全部为离线/假柜证据）','',
        '修复前使用上一开发审核ZIP；修复后使用已完成最终回归的候选ZIP。候选与最终交付的工程清单摘要必须一致。脚本退出0不代表验收，以下结果均另作显式断言。','',
        '| 项目 | 修复前 | 修复后 |','|---|---|---|',
        '| R-001 拒停＋新鲜静止 | pending=false，第二所有者可取锁 | pending=true，第二所有者取锁失败；迟到接受也不解锁 |',
        f'| R-002 126个16ms超限样本 | 2秒内速度四拍零触发，无独立质量故障 | 速度四拍规则不变；约{quality:.3f}秒确认持续覆盖故障 |',
        '| R-003 A01趟间 | 第二进程可重登记同中心的新版本 | 整批权属仍在，第二进程写入前失败；零运动 |',
        '| R-004 缺平面/旧XY | YZ按钮可生成+X13mm | 线程和Control之前拒绝；合法配置仍为+Y13mm |',
        f"| R-005 注入180ms普通SDK占用 | 按键至stopL约{slow_old['button_to_stopL_ms']:.2f}ms | 实际等待仍为{slow_new['button_to_stopL_ms']:.2f}ms；100ms超预算被锁存，接口交还时停止优先，禁止新所有者 |",
        '| R-006 最新TCP99.02mm | 假柜收到1次moveL | 0次发送；主运动/复位的99.00mm边界另有回归 |',
        '| R-007 NaN重心/附加质量 | 坏值可通过 | 维数/有限性及质量关系检查拒绝 |',
        '| R-008 当前棋盘边界−1px | 偏离O的测量姿态可绿灯 | 两个输入均红灯，保留−1px余量 |',
        '| R-009 标签/起点计时 | X事件、假IK标实、确认后重置点击 | Y事件、synthetic=true；首次点击/O/连接/确认/新帧分别记时 |','',
        f"最终YZ {receipt['YZ']['tests']}项、旧H2 {receipt['legacy_H2']['tests']}项通过；源码/测试摘要见JSON和delivery_receipt。正常两尺寸各49主运动＋23复位，完整A为43＋20，B为6＋3。原控制律两套各971拍及104项/3个界面场景另附原日志。",'',
        '反馈质量采用两个不重叠0.5秒窗口连续超25%，正常窗口清零；300ms陈旧保护独立保留。单次152ms主机暂停后恢复只留痕。此次明确增加故障确认窗口，不能引用较早0.512秒回执作为最终值。','',
        'SDK同步调用已进入唯一Control时不能抢占；180ms是人为注入的等待，不是UR实际停机测量。尚未实机验证净空、标定、配重/TCP、输出覆盖、吞吐和停止端到端延迟/位移。未正式冻结。','']
    (out/'修复前后摘要.md').write_text('\n'.join(lines),encoding='utf-8')
    print(json.dumps(dict(passed=True,source_changes=len(changes),same_input_cases=9,protected_files=len(receipt['protected_hashes']),normal_command_counts=result['normal_command_counts']),ensure_ascii=False,indent=2))
if __name__=='__main__':summarize()
