# H1/H2 YZ 开发候选（2026-12-03）

**当前入口已更新为自动九点标定与分组点击运行。** 仍用`run_H_ui.bat`：无标定时按一次自动走九点、返回并选用；实验每次只运行首页显示的一组，组末停稳等待。当前12项针对性回归通过；UI按用户最新安排现场人工确认，不继续截图或长流程验收。详见 [H_AUTO_NINE_GROUPED_REVIEW.md](H_AUTO_NINE_GROUPED_REVIEW.md)。下面保留上一复核修正版的历史范围，不能当作本轮功能说明。

最终回交按用户最新要求结束长流程重跑：13项修正回归通过，37项整套中36项通过、完整A/B项失败（A38采样覆盖不足中止）。本包不标记44/7整批验收通过。先做本次摆位核查及有人监护的H1标准单趟；详见回交包的验收范围与失败证据。

本轮按实机前复核包修正R-001至R-009，详见 [YZ_复核修正说明.md](YZ_复核修正说明.md)。交付中的假柜结果均为离线证据；停止超时、拒绝或Control调用超预算后保留同柜锁，须按既有人工恢复流程处置。

当前 `run_H_ui.bat` 启动 YZ 44/7趟界面。现场步骤、100mm护栏、150mm/s四拍保护与受控快停见 [H_GROUP_GUIDE.md](H_GROUP_GUIDE.md)，改动/证据与待现场项目见 [H2_REVIEW.md](H2_REVIEW.md)。只完成离线开发验收，尚未连接实机或正式科研冻结。下面保留R4历史说明，其中X/Y及20mm等参数不能解释当前YZ运行。

# H 组 R4：实验前预代码版本（历史）

双击 `run_H_ui.bat`；完整现场流程和人工会话恢复步骤见 `H_GROUP_GUIDE.md`。

仅一次原名义 X 往返；L3400/Szero 均只计算，`correction_sent=false`。R4 放宽实验容差、记录质量 warning 并保留 RAW，保留原控制柜/工作区/速度保护及独立停止。

A 电脑已有依赖由启动器自动发现。其他电脑用 Python 3.12 或兼容版本建立 `.venv`，安装 `requirements.txt`；可参照 `requirements_verified.txt` 的本次实际版本。硬件还需现场安装 ur_rtde 与相机 SDK，仓库不附设备 SDK、虚拟环境、RAW 或录像。

```text
python -B tests/run_offline_acceptance.py
```

原真实录像测试需配置 `configs/h_replay_example.json` 中本地 AVI、sidecar 和历史 RTDE 路径。仅本轮回归可用 `python -B tests/run_offline_acceptance.py r4`，使用假设备并阻断设备 SDK 与网络。

本地 Git 中文附注标签为“实验前预代码版本”，实际提交、验收及本地回取核验见交付 ZIP 回执。GitHub 按用户最新要求暂缓，尚未推送。此软件封版不代表实机验收或新科研基准冻结。
# 本机保存位置（2026-12-03）

本机运行目录为 `D:\UR10_Data\H_GROUP\H_UR10_CB3_SHADOW_V1_R4_2`。原C盘 `run_H_ui.bat` 和 `main.py` 会转到该目录；标定、现场档案、护栏、点击记录、离线结果、会话锁以及临时文件/缓存均写D盘。D盘部署缺失时停止启动，不退回C盘保存。原C盘开发和历史验收材料保留；它们不再是现场运行目录。可运行 `run_H_ui.bat --storage-probe` 只读核对当前保存目录，不开界面或连接设备。

