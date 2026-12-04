# A/C 连接方式对照与只读入口修正（2026-12-03）

对照了用户保存的两张A组通信摘图、原A工程`UR10_vibration_pretest`，以及C组`UR10_CB3_single_joint_pretest_local_acceptance`（HEAD `21f64981133a8f63ffdb45a7ccb105ba63b7abdb`）和`Documents/ChatGPT/UR10_CB3_single_joint_pretest`。三者保存的控制柜IP均为`192.168.125.12`；A/C参数均为RTDE频率`-1.0`自动选择、3次连接尝试、重试间隔1秒。Dashboard端口为29999，RTDE端口为30004。

H组原有运动建连`URRobot.connect`与C组21f6498版本的方法文本一致，运动流程仍按原有授权创建Control，再建立Receive。本次不修改运动发送者或运动参数。

本次修改针对新首页的设中心/读取现场事实：

- 原设中心入口直接创建`RTDEReceiveInterface(ip,125.0,自选字段列表)`且只尝试一次；现统一使用A/C同样的`RTDEReceiveInterface(ip,-1.0)`及默认输出字段，最多3次RTDE尝试，间隔可取消。
- 建连前先用5秒TCP检查确认30004端口可达；不可达直接显示目标IP/端口和网络排查提示，不进入原生SDK的长时间重试。该检查不创建Control。
- 停稳采样的1.5秒窗口从建连成功后开始，建连/重试耗时不再占用采样窗口。原连续停稳、柜状态和时戳校验均保留。
- 失败但已证明Receive关闭时释放只读事实读取的柜锁，可再次尝试；关闭不明仍锁定待现场核查。设中心双确认、100mm边界和所有运动保护保持原实现。

最终13项离线短回归通过，覆盖A/C构造参数、三次重试、取消、不可达时零SDK创建、释放不明保留所有者、慢建连后的完整停稳窗口，以及原设中心/代际/报警和档案回归。运行源码摘要前后一致，真实SDK和网络尝试被阻止。证据在`validation/receive_connection/acceptance.json`及`final_acceptance.log`。

另做过一次实际只读连接探测，目标`192.168.125.12:30004`，结果TCP仍超时，尚未取得柜端数据；Control创建、运动发送和护栏改写均为零。排查时电脑USB有线网卡“以太网2”是`169.254.81.82/16`，目标路由经Wi-Fi。代码对齐不代表当前物理网络已经接通。实际探测回执在`results/connection_checks/AC_compare_20261203_185323_6731b6/result.json`。

已同步D盘现用程序，需关闭并重新打开H界面才加载补丁。保存位置继续使用D盘；原A/C工程与历史回交包没有改写，未执行正式科研冻结。
