# H V1 来源与实际变化（2026-11-27）

本文件记录独立H工程的移植和新实现，不是正式科研冻结审批。恢复轮保留全部运行源码、配置及历史结果，只修正source_manifest.json的哈希与改动记账。完整逐行对照见validation/resume_audit_20261127/source_to_H.patch。

| 来源/模块 | 实际变化与原因 | 范围/验证 |
|---|---|---|
| C工作副本21f6498 | 只拷贝到H；原C仓库和a857ce8稳定标签保留 | 原仓库status、暂存及未暂存diff均为空 |
| C acquisition.py | 离线已知帧数的录像EOF确认；硬件模式拒绝使用该豁免 | 回放全链路与故障保留测试 |
| C recorder.py、robot_joint.py | 补六轴rad/s、电流A和状态位；不改变原deg/s列；名义发送前补H停止检查 | 六轴缺测不补造；假硬件/停止测试 |
| C bridge、vendor及包初始化 | 用相对导入隔离C/E的camera/config命名空间 | 配置隔离测试 |
| C位置/速度、独立监控 | H通过NominalMotionOwner复用C连接与检查；不自动到旧姿态 | 假硬件工作区及RTDE故障仍停机；待现场验证 |
| E TemplateIC、RetryC | AST摘录跟踪定义，隔离sys.path与进程级设置；保留检测器及质量规则 | 真A录像12帧与原定义逐值一致；回放371帧输入 |
| A二维G与CB3数学 | 纯数学摘录；视觉mm只转一次µm；JY转虚拟rad偏置 | 交叉项、Jacobian、两类限幅测试 |
| 用户锁定数学参考包 | 只实现L3400/Szero状态与积分封顶幂律 | 两份独立CSV各971行；状态严格相同，数值容差1e-12 |
| H新模块 | UI、单槽串行视觉、8ms影子钟、名义X构造器、日志、回读和封包 | 本轮28项测试及3个真实Tk任务场景通过 |

source_manifest.json中的group是最初的来源标签；当前实际Git HEAD另列于审计source_git_before/after.json。尤其E标签E_b7681e4不能冒充当前HEAD：本机归档实际为6e0e9e19e812340cd2fcc5a61056d78eacfc10b3，所引用原文件SHA全部与先前记录相符。A为0039dd7，C为21f6498。

恢复前acquisition.py和robot_joint.py的目标哈希已过期；recorder.py等的modified_in_H标志未反映后续移植。现在按实际文件更新。source_manifest_before.json保留旧记账，manifest_corrections.json给出逐项变化。换行/BOM差异和正文变化分别记录，未把来源原件改动记为H改动。

本轮保留buildPROVENANCE_DUMMY.txt第1行placeholder；它由异常输出前最后一次文件操作创建，无调用引用，未收入审查包。未发现异常长文本进入既有源码或文档。未重置、清理或初始化Git仓库，未改变任何真实数据、实验参数或控制律，未执行正式冻结。

全套源码直接随包提供。build_tools中的setup_sources.py/install_locked_reference.py是开发期来源摘录工具，会重建文件；日常运行不需要执行，启动用run_H_ui.bat。真实回放素材按configs/h_replay_example.json定位本机原件，包内仅放小规模运行证据，不含原录像或SDK。
