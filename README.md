# H 组 R4：实验前预代码版本

双击 `run_H_ui.bat`；完整现场流程和人工会话恢复步骤见 `H_GROUP_GUIDE.md`。

仅一次原名义 X 往返；L3400/Szero 均只计算，`correction_sent=false`。R4 放宽实验容差、记录质量 warning 并保留 RAW，保留原控制柜/工作区/速度保护及独立停止。

A 电脑已有依赖由启动器自动发现。其他电脑用 Python 3.12 或兼容版本建立 `.venv`，安装 `requirements.txt`；可参照 `requirements_verified.txt` 的本次实际版本。硬件还需现场安装 ur_rtde 与相机 SDK，仓库不附设备 SDK、虚拟环境、RAW 或录像。

```text
python -B tests/run_offline_acceptance.py
```

原真实录像测试需配置 `configs/h_replay_example.json` 中本地 AVI、sidecar 和历史 RTDE 路径。仅本轮回归可用 `python -B tests/run_offline_acceptance.py r4`，使用假设备并阻断设备 SDK 与网络。

本地 Git 中文附注标签为“实验前预代码版本”，实际提交、验收及本地回取核验见交付 ZIP 回执。GitHub 按用户最新要求暂缓，尚未推送。此软件封版不代表实机验收或新科研基准冻结。
