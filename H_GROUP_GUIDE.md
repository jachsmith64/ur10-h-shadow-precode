# H组一期集中指南：UR10 CB3 影子模式 R4

2026-12-01 R4：实验前预代码版本。仅离线测通的软件封版；不是新科研基准或实机验收。现场先静止联调，核实相机、标定、工具/TCP、原保护、停止和会话释放，再由现场人员安排两档名义往返。

2026-11-27，A电脑独立工程。下周由人员在现场运行。本次开发只做离线验证，没有连接机器人、相机或发送实机运动。C 的 `a857ce8` 稳定标签保留；H参考工作副本`21f6498`，没有冻结为新科研基线。

## 启动、按钮和实际动作

双击工程根目录的 **`run_H_ui.bat`**。BAT先切换到自身目录，从其他当前目录启动也有效。依赖依次查找`H_PYTHON`、本工程`.venv`、`configs/h_local_paths.json`登记的A电脑既有环境、系统Python。A电脑当前可复用原C工程Python 3.12环境。复制到其他设备时可配置`H_PYTHON`或建立本工程`.venv`并安装`requirements.txt`；硬件另外需要已安装的ur_rtde、Hik MVS及本机MvImport路径。没有把SDK或环境打入审查包。

窗口打开、读取标定状态、打开指南都不会连接设备或运动。窗口中的模式明确分开：

| 选项/按钮 | 实际行为 |
|---|---|
| 离线演练（模拟图像/模拟RTDE） | 小规模30Hz棋盘格流程演练。图像、姿态、速度和六轴电流均明确标为模拟；不是科研噪声矩阵或物理模型结果。 |
| 真实录像回放（无设备） | 解码已有A/B05录像，用原sidecar帧号/时间安排回放；当前主机时钟另记。历史RTDE有啥读啥，缺少的关节速度和电流留空。 |
| 硬件影子（只发名义X往返） | 经C原保护检查后，真实发送一次名义`+X→原点`轨迹。线性/SFC及关节微偏置只计算、写日志。 |
| 硬件静止标定采集（不运动） | 连接并启用C监控、采集静止参考，保存像素/图像位移；不发送名义轨迹，不自动到旧C姿态。保护停机仍有效。 |
| 标准 / 偏缓 | 标准整段加速度`0.1 m/s²`；偏缓`0.05 m/s²`。两者5mm/s、单程名义13mm、姿态保持、路点过渡半径0，没有另设换向停顿。偏缓是待现场验证设定。 |
| 保存诊断参数 | 保存下一趟的六项 H 实验容差、主机帧龄阈值和速度死区。默认100ms（H影子诊断设定，待现场核对）、0m/s（死区禁用）。不改变C硬保护。 |
| 开始一趟 | 一次只跑一趟；忙时禁止第二次开始。运行请求在点击时固定，之后修改界面不会改变本趟。 |
| 停止并保存 | 立即锁存人工停止请求。后台请求受控停止、退出worker、保留故障RAW、写黑匣子并封包。 |
| 关闭窗口 | 忙时先请求停止，等工作线程完成finally和封包才销毁窗口。不要用任务管理器代替正常停止。 |
| 打开结果目录 / 打开本趟ZIP | 打开本趟真实目录或已经回读校验的ZIP。封包失败时显示目录和错误，不显示虚假的成功包路径。 |
| 打开标定文件 / 选择… | 查看或选择JSON、录像、sidecar和历史RTDE文本。回放默认选择E索引R3的真实换向片段。 |

硬件影子的一键顺序：建独立目录并保存配置/来源哈希→校验现场标定→连接C会话（不moveJ到旧姿态）→3秒排空预热→5秒静止采集/磁盘检查→重建跟踪实例和静止参考→3秒静止基线→原控制器IK、关节速度和固定参考点检查→人员确认摆位及名义运动→1秒运动前记录→一次异步moveL完整X往返→2秒运动后记录→受控停止和有限反馈检查→退出线程、生成图/统计→回读CSV和ZIP→符合条件才释放RAW。

连接检查沿用C的帧率、缺帧和写盘余量要求。检查RAW也保留到全趟封包成功后。轨迹不适配原20mm参考点或IK/速度保护时，保存`trajectory_preflight*.json`并停止，不自动缩短轨迹、改参考点或放宽保护。1mm包络余量也保留。标准条件来自`provenance/A_B05_X_P05_R01_META.json`及`..._COMMAND.json`，历史原点只供追溯；本趟从当前实测TCP起点构造轨迹。两档修改的是**整个往返加速度**，没有宣称只改换向瞬间。

## 现场标定：文件、方向与更换

A电脑准确位置为：

`C:\Users\kinli\Documents\ChatGPT\机械臂阻抗控制\H_UR10_CB3_SHADOW_V1_R4\configs\h_xy_calibration.json`

工程移动后，以`run_H_ui.bat`同目录下的`configs/h_xy_calibration.json`为准。默认`valid=false`、G为空；空模板不是单位阵，也没有旧探针系数。正式硬件影子会拒绝空模板；未标定可做硬件静止标定采集，看像素、图像位移和有效性，基座位移、误差速度及力留空。

定义只有一种：

```text
[visual_x_um, visual_y_um]^T = G @ [base_X_um, base_Y_um]^T
[base_X_um, base_Y_um]^T = inverse(G) @ [visual_x_um, visual_y_um]^T
```

G的行是视觉x/y，列是机器人X/Y。图像+x向右、+y向下。E的`shift_mm`先乘1000转成视觉µm，随后A的完整二维G逆矩阵输出基座µm；只做这一处单位换算。相对参考是每次运行静止建立的图像参考，名义X路径的基座Y相对参考为0。E内部窗口预测速度不作为控制速度。

填写标定ID、日期、相机实际序列号、摆位ID、11×8内角点和3mm方格。用同一摆位、同一参考下独立已知的X/Y正负位移建立G，检查图像轴符号、尺度和交叉项。H一期不自动发送Y标定运动。用于标定的已知位移须由人员安排的独立受控方法取得；RTDE不能自动当微米真值。

可把至少四份、覆盖独立X/Y方向的已知数据写入JSON：

```json
{"calibration_id":"现场自定义","date":"实际日期","camera_serial":"实际序列号","placement_id":"实际摆位",
 "samples":[{"base_um":[100,0],"visual_shift_mm":[0.12,-0.02]},
            {"base_um":[-100,0],"visual_shift_mm":[-0.12,0.02]},
            {"base_um":[0,100],"visual_shift_mm":[0.03,0.09]},
            {"base_um":[0,-100],"visual_shift_mm":[-0.03,-0.09]}]}
```

上面数值仅演示格式，**不得当现场系数使用**。用既有Python运行`calibrate_xy.py 样本.json --output 新标定.json`，核对拟合残差、已知位移反算、符号和条件数后再由人员替换现场文件。脚本拒绝覆盖已有输出。矩阵必须有限、非奇异，条件数不超过10。新相机/新摆位要另存新ID并重标，不能沿用旧G。

正式运动前还会比较实际枚举相机序列号；序列号未知或不匹配会拒绝运动。摆位无法由软件自动识别，人员须在名义运动确认框核对摆位ID。每趟保存完整标定副本和SHA。`configs/h_offline_calibration.json`是带交叉项的**离线测试矩阵**，硬件正式试次拒绝它；回放图中的µm不是B05现场计量真值。

## 影子控制与停止的边界

`src/h_group/hardware.py:NominalMotionOwner.execute_nominal`是本期唯一名义运动所有者，最多提交一次完整名义路径。影子时钟仅持有数值快照和记录器，没有RTDE Control句柄。没有servoJ、servoL、speed或第二个moveL微补偿发送实现。`correction_sent`全程false；`virtual_mapping.enabled`仅影响计算，不能打开真实补偿。

以后若接真实闭环，应在上述同一所有者和原控制锁边界扩展/替换命令接口，接入经核验的时序/标定/限幅结果；不能另开一个sender与当前名义moveL并行。需另行实施并验证发送周期、命令类型、名义与补偿合成、真实限位/停止优先级、时间戳与帧龄、掉线及硬件验收。改一个布尔值不能启用补偿。

8 ms 是影子名义周期。每拍记录实际开始时间、计划时间、漏拍和上一拍 CSV 写入耗时。跳过已过期的拍。速度取不同有效帧之间的 `Δe/Δframe_host_time`。失效和重定位使视觉端递增 `vision_chain_epoch`，即使影子跳过该帧也会重建有效帧对，随后在 `chain_restart` 拍重新开始计算。过龄、未来或缺少时间戳的 RTDE 快照不参与虚拟映射。请求力仍可单独记录，虚拟限幅的上一有效值停在原拍。

同拍同e/v并列计算L3400与Szero。K=5000N/m；线性B=3400N·s/m；SFC B0=2474.341204290723、µ=22135.731570061642、n=1.5、γ=1。切线总封顶7500，参考线3400。使用用户提供锁定源码的纯数学摘录：严格大于参考线才arm，首次|v|回落进入low并清非线性项，连续8拍不高于参考线复位，B0保留；封顶是积分后的幂律，不是直接截力。`validate_locked_reference.py`分别按L3400、Szero各自971行参考CSV核对状态→B/µ→分项/总力。

虚拟偏置为名义CB3 DH、实测关节姿态及可读取TCP偏置下的`J_YᵀF/Ks`。Ks六轴10000是**软件影子诊断换算量**，不是实机辨识刚度。诊断限值为每轴相邻有效拍变化1e-5rad、相对名义净偏置1e-4rad。对绝对偏置先限制相对上个有效输出的变化，再限制净偏置；不把绝对偏置逐拍积分。输入/映射缺失时偏置字段空，视觉和请求力仍可独立记录。离线演练中的姿态、TCP偏置和电流是明确的模拟输入；真实A录像没有TCP偏置、qd和电流时不补造这些量。

| 情况 | H一期实际响应 |
|---|---|
| 视觉失效、帧龄过限、缺标定或映射、无有效帧对 | `would_inhibit=true`及原因，只观察；相应虚拟拍/输出不可用，旧力不冒充新值。视觉失效不会自动切换到真实抑振。 |
| 相机采集超时/崩溃、视觉消费者异常 | 真实试次失败，经原会话请求停止，保留RAW和临时RAW。跟踪返回valid=false与消费者程序崩溃分开。 |
| C工作区、RTDE、速度、安全状态或看门狗异常 | 原独立监控照常停机/锁存，不被影子观察模式屏蔽。不自动回位。 |
| 人工停止/关闭窗口 | 停止新名义发送，后台受控停止与收尾；不因窗口销毁跳过finally。 |
| 写盘、处理或封包失败 | 保留目录与RAW，记录首次原因和后续清理错误。ZIP失败不显示成功。恢复工具不删RAW。 |

C 通信看门狗沿用原保护。H 主机帧龄定义为 SDK 返回帧到影子拍读取的时间。人工停止、名义运动超时或采集异常由独立线程经原控制锁请求停止。查看 `first_trigger`、`controlled_stop_feedback` 与 `raw_flush_times` 对齐请求、停止调用、刷盘和反馈。默认反馈轮询窗口 1.5 秒，须有两条主机时间和柜时间均推进的停止后静止样本。停止报错或停稳未确认时试次标记失败并保留 RAW。驱动或操作系统阻塞仍待现场验证。

确认后先复做完整路径预检，再清除预取帧并采集满配置的运动前窗口。发送前在原控制锁内核对冻结起点的位置、相对旋转角、静止和 RTDE 新鲜度。完成证据包含正向出发、到折返点、反向运动及回到起点停稳，另记录异步进度。缺任一证据则保留该段 RAW。各段实际边界和帧间隙见 `metrics.json` 的 `capture_phase_timing`。

## 结果目录、自动ZIP与追溯

硬件默认`D:\UR10_Data\H_GROUP`；回放默认工程`results/replay`；演练默认`results/practice`。窗口可指定新的结果根目录。每趟用北京时间日期时间和UUID建立独立目录，不覆盖旧试次。

运行包在该模式根目录的`packages/`，名为`H_CB3_<日期时间>_<唯一试次ID>_<standard或gentle>_<SHADOW或REPLAY>_<completed或aborted或failed>.zip`。以下文件按实际阶段生成；预检失败没有采集/轨迹也属真实情况，表头和原因仍保留。

| 文件 | 用途 |
|---|---|
| RUN_README.md、request.json | 本趟模式、请求和阅读入口。 |
| stop_summary.json | 结局、首次触发、同拍/后续原因、停止反馈、状态新鲜度、计数、配置哈希和RAW定位。正常首次触发为null、结局completed。 |
| blackbox_ticks.csv | 触发时立即固定的前3秒控制拍，正常为末3秒；另有标明类型的停止边界部分记录。 |
| ticks.csv | 全程拍记录。`row_kind=tick`是真实时钟拍；`trigger_partial/completed_partial`是回顾边界记录，不当作额外数学拍或用于周期统计。 |
| vision_frames.csv | 所有实际处理结果，包括无效、原帧号、参考ID、处理和就绪时刻、标定和位移。 |
| capture_frames.csv | 实际交给H分支的采集帧索引、分段/相位和原始定位。 |
| robot_states.csv | C状态记录扩展六轴rad/s和电流A；演练是模拟，真实回放按历史字段，缺测留空。 |
| events.jsonl | 相位、采集、名义发送和实际停止触发。触发对象中的host_ns是原触发时刻，外层日志时刻可能是后续落盘时刻。 |
| source_versions.json、environment.json | A/C/E/H来源、锁定参考哈希、Python/CPU/依赖/回放倍率。 |
| frozen_h_config.json、frozen_calibration.json | 本次真实采用的H参数与标定。 |
| frozen_site_source.json、frozen_effective_site.json | 原现场配置来源与H实际模式/路径/采集设置。前者仅硬件需要。 |
| locked_reference_validation.json | 锁定控制律逐拍核对范围和数值差。 |
| connection_check.json、tool_settings.json、camera_identity.json | 硬件采集/磁盘检查、读得到的工具设置和实际相机身份；读不到明确unknown。 |
| trajectory.json、nominal_start_state.json、trajectory_preflight*.json、nominal_timing.json | 实际名义路点、起点状态、IK/保护检查、发送时刻和名义换向估计。 |
| input_source.json | 离线素材、原录像和sidecar、帧区间及倍率；不把回放时刻冒充历史曝光时刻。 |
| segments/*/capture_metadata.json、frame_timestamps.csv、missing_frames.csv、capture_summary.txt | C采集格式：实际尺寸、原帧号/设备时间、相位、缺帧与写盘。异常可能只留下部分表及临时RAW。 |
| segments/*/timing_diagnostics.* | 相关读取路径产生时才存在；不是统一硬件同步误差。 |
| tcp_guard_reference.json、tcp_guard_startup.json、tcp_guard_trace.csv | 硬件会话中的C原保护证据。持久报警还在本工程configs中，不自动清除。 |
| metrics.json、reversal.png | 全窗统计、换向和原始误差/实际X速度图。缺口不连线；缺测标出。 |
| reference_sample.png、last_sample.png | 有有效参考时保存当前参考样帧，另存最后处理样帧；图像不作为独立位移真值。 |
| data_verification.json、checksums.json | CSV表头/帧号/长度、时间次序核验及ZIP成员SHA。 |
| raw_manifest.json | **封包时**真实存在的RAW/临时RAW清单、字节与释放条件；不提前写“已删除”。 |

`archive_receipt.json`和`raw_cleanup_receipt.json`是封包后本机回执，不塞回旧ZIP重写证据。仅completed、没有 warnings、必要表/时间戳/相位完整、数据可回读、最终 ZIP 三表与独立内存摘要一致、CRC及成员SHA通过，且配置允许，才释放本趟RAW。异常、校验/封包失败保留全部RAW。清理失败的剩余路径在本机回执和UI提示。巨大RAW不进入小ZIP。

核心字段分组如下；空字符串/null表示缺测或不适用，不能当0。

| 字段 | 单位/解释 |
|---|---|
| run_id、phase、reference_id、calibration_id | 一趟、相位、图像参考和标定身份。 |
| tick_no、row_kind、tick_start_ns/read_ns/end_ns、dt_s、missed_ticks | 拍号、行类型、主机单调ns、实际秒、调度漏拍。边界部分记录不参与周期计算。 |
| frame_id、previous_consumed_frame_id、result_seq | 原硬件帧号、此前消费帧号、处理结果序号；不因缺帧重编号。 |
| camera_ts_raw、source_frame_host_ns | 设备原始计数单位未确认，不用于速度；回放另存历史主机ns。 |
| frame_host_ns、result_ready_ns、tick_read_ns、frame_age_ms | SDK取帧返回后的当前主机ns、结果就绪、拍读取及`(读取−收帧)/1e6`。回放frame_host是当前解码发布时刻。 |
| recognition_ms、stage、valid、reason、quality、relocalized | 识别用时和初始化/正常/失效/重定位状态；初始化独立统计。 |
| shift_*_px、shift_*_mm、base_*_um、e_um/e_m、nominal_y_um | 原图相对位移、E图像尺度、G换算的基座位移和误差；名义X直线Y=0。 |
| v_raw_m_s、v_used_m_s、velocity_pair_dt_s、velocity_reason | 两个不同有效帧的实际时间差分及可选死区后速度；不取E内部预测。 |
| deadzone_enabled/hit、would_inhibit、inhibit_reasons、math_update、chain_restart | 死区、假设闭环应停发的原因、是否真正更新数学和差分链恢复。 |
| capture_missing_total、vision_slot_overwrites_total、repeat_frame、control_skipped_results、control_frame_id_gap | 分别为采集帧号间隙、单槽覆盖、控制重复消费、跳过已处理结果、消费帧号间隔。不能相加当同一个丢帧数，也不能据此确定USB根因。 |
| linear_*/sfc_* spring_n、linear_damping_n、shear_n、request_force_n | 带符号的三项及总请求力，N；两控制器同拍同e/v。 |
| *_B_ns_m、*_mu_eff、sfc_arm/release/reset/state、*_low、sfc_reset_count、*_tangent_ns_m/cap_hit | 当拍系数、严格越线arm、首次回落off、low及连续8拍复位、切线封顶。低档仅非线性项关闭，B0保留。 |
| *_offset_raw_rad_J1…J6、*_step_raw/clipped_rad_J*、*_offset_after_step/final_rad_J* | 请求、相邻有效拍变化及限幅后绝对虚拟偏置，rad；不是关节目标或已发送命令。 |
| *_step_limit_hit/net_limit_hit、*_hit_axes、*_virtual_valid/reason | 两类诊断限幅、命中轴和缺映射原因。 |
| rtde_host_ns、robot_timestamp_s、rtde_age_ms、safety_mode、状态位 | 主机读取ns、控制柜秒和快照年龄；失联保留最近快照并报年龄或unknown。 |
| actual_qd_J1…J6_rad_s、actual_current_J1…J6_a、actual_tcp_speed_x_m_s | 六轴实际速度rad/s、六轴电流A、实际X速度m/s。速度在SDK边界保留rad/s；C原deg/s列同时保留供原监控，不二次换算成“实测值”。 |
| correction_sent、controller_baseline_verified | 补偿永远false；后者仅表示数学参考核对通过，不表示硬件闭环通过。 |

异常追溯：先看`stop_summary.first_trigger`的模块/条件/原文/host_ns/拍号/帧号；在blackbox找到对应普通拍及边界记录；按frame_id/result_seq连接全程ticks与vision_frames，再用capture_frames和分段时间戳找到RAW位置；用RTDE主机时间及柜时间核对状态和速度/电流；最后看events及受控停止反馈。`would_inhibit`与实际停止源分别看，不能把视觉观察标志写成机器人实际保护停机。

全窗 RMS 和绝对峰值仍按最后参考、`math_update=True` 的全程 ticks 原始 e 计算，单位 µm。`reversal_window_y` 在观测换向前 1.0 s 到后 1.5 s 范围内，从同一条末参考原始 Y 曲线取绝对峰值、峰时刻和半峰持续时间。采样断点或窗边界会标记截断。硬件观测换向需要已确认的名义往返，并用该段内连续 RTDE 样本确认正负跨越，默认最大间隙 50 ms。证据不能判定时返回 `unknown`。全程图继续保留。`shadow_timing` 另列采集期拍间隔、写入耗时、漏拍、有效帧龄和已观察的 SFC 八拍复位时长。

封包失败或上次异常中断后，目录通常已有stop_summary/CSV/RAW。先保留原件，再用既有Python运行`recover_package.py 试次目录`。它只生成标为`recovered_incomplete`的诊断包，不删除RAW、不改成completed；已有有效恢复回执会复用，避免反复封包。硬杀时未刷出的内存无法由此恢复。

## 十分钟首日操作卡

| 时间 | 人员操作和要看什么 |
|---|---|
| 0–3分钟 | 核对现场相机/摆位、G、标定ID、3mm/11×8；检查H现场配置和C固定参考点/报警。确认完整13mm X轨迹能落在原20mm保护包络内。范围不适配就停，不放宽保护。 |
| 3–5分钟 | 打开BAT。必要时先用硬件静止标定采集查看像素/有效性。正式影子选择有效现场标定，开始标准档；完成静止预热/参考及采集检查后，核对确认框再允许名义X往返。 |
| 5–7分钟 | 等标准包路径显示；查看completed/异常、帧龄、失效和RAW回执。随后手动选择偏缓档再点一次开始。两趟参考各自建立，不把未重新零点对齐的绝对偏移直接相减。 |
| 7–10分钟 | 打开两趟ZIP，看reversal.png与metrics：短促峰、持续偏移和回弹；同时看缺口/有效性和实际X速度换向。异常先按stop_summary追溯，不把缺测或不同参考当改善。 |

十分钟是人员查看目标，不是绕过预检的时间上限。现场首次要确认工具/负载/TCP、相机与标定、原参考点适配、实际电流字段、真实节拍/帧龄/RAW写盘、受控停止、完整两档往返。离线已经验证的是源码逐拍一致、矩阵方向、CB3名义Jacobian数值、假硬件名义发送边界、回放/演练/UI收尾和证据封包；离线没有证明实机抑振效果、碰撞安全或曝光至执行延迟。

## 开发审查入口

交给 GPT 的复审文件为 `H_V1_R4_封版.zip`。其中包括修订源码、可复跑测试、Windows 验收、一个关键异常样包和真实录像时序对照。SDK、虚拟环境、完整录像和 RAW 留在 A 电脑。

## R4 实验门槛与 warning

六项起始值在 `configs/h_config.json / motion_evidence`，也显示在窗口中，保存后下一趟生效：

| 字段 | R4 起始值 | 单位 |
|---|---:|---|
| stationary_tcp_linear_m_s | 0.002 | m/s |
| stationary_tcp_angular_rad_s | 0.02 | rad/s |
| stationary_joint_rad_s | 0.02 | rad/s |
| pose_position_tolerance_m | 0.005 | m |
| pose_rotation_tolerance_rad | 0.05 | rad |
| stop_feedback_max_host_age_ms | 300 | ms |

六项可以继续调大，但须有限正数；计数至少两条及原时序关系仍验证。视觉帧龄100ms、虚拟姿态龄250ms、C柜时间冻结/通信看门狗和换向统计阈值各自独立。配置数值不能单独证明停稳。独立位姿核查至少采用3条连续样本，停后仍至少要求配置规定的两条新鲜反馈；持续同向位移另外辨认。发送前及停后还核对控制器 idle、推进的柜时间/主机时间、稳定的实测位姿和关节位置；5mm/s在途运动、持续定向位移仍拒绝。起始旋转差超过0.1rad作为明显姿态改变退回现场确认，包括原0.30rad反例，不随容差调宽而忽略。

预检、二次预检和发送准备由同一 H 检查统一处理，去掉 H 继承的重复0.5mm/s及1mm门槛，其他 C 调用者维持原行为。实测点偏移时用原固定参考、1mm余量、控制器位姿安全、IK、关节限位和预测速度，检查从实测点到冻结首个路点的实际连接段及原往返路径；不改路点或重置原点。锁内只作快速核对，不睡眠或扫IK。

轻微超线先短暂重读；仅在新鲜、idle、原保护健康和独立位姿静止证据同时成立时，允许不超过相应容差1.2倍的小偏差作为 warning（实际值及因子记录）。原正常采集仍以完整窗口为目标；有序 pre/post 实录窗口短不超过5ms时可完成并 warning；超出、顺序错误或已写数据丢失仍失败。折点/终点的X区间另限制为单程的四分之一以内，且必须按出发、折点、返程和最终静止顺序，不允许同一位置被宽容差同时当作折点和终点。

`events.jsonl` 中 `quality_warning` 为首次告警，`stop_summary.json.warnings` 保存每类/每阶段次数、首次/末次时间、实际值、阈值和单位。短暂识别失效和明显漏拍是质量信息，不触发额外stopL或覆盖真实首因。`completed` 可以带 warnings；只要有 warning 就保留全部 RAW。人工停止、运动总超时、采集真正崩溃、持续失联、在途或原保护触发继续走原停机/拒发路径。

## 通信、RTDE 和最终 ZIP 的读法

- `session_cleanup.json`：先看 `stop_feedback.observed_stationary`，再看 `communications.confirmed` 与 `interfaces.control/receive` 的 `disconnect_returned`、`connected_after`、`error/state_error`。尝试数与完整释放成功数分列，线程为回执时刻快照。一次API报错后若在原会话确认两通道均已释放且停稳/监控退出，则保留原诊断和 warning/RAW，再允许下一趟。仍不明时显示“连接待现场核查”。
- `rtde_verification.json`：看 writer实际行数、recorder_event_rows、final_rows、reported_reversal 与 recomputed_reversal、同窗边界和 problems。缺行或矛盾为 failed，保留 RAW。
- 最终ZIP内 robot_states.csv 对比记录器关闭时独立字节SHA和行数；ticks/vision对比已关闭写入器的字段顺序、行数、sha256_cells。演练/回放状态表来自已关闭离线写入器。目录重新生成的checksums仅证明包内一致，不能替代这些内存依据。最终三表不符不发布completed，失败包中的 `zip_runtime_verification.json` 写出具体表名、期望及实有摘要/数量。
- `metrics.reversal_window_y.status=lower_bound`：数值只是可见样本给出的峰值下界，缺测期间的真实峰值无法确认。`comparison_eligible=false`：该窗不可用于标准/偏缓两档峰值比较。`unknown` 也不能当0或改善。8ms为设定，实际拍间隔和回放速度另外读取；历史R2回放明确是历史测值。
- `raw_manifest.json` 是封包时状态；`raw_cleanup_receipt.json` 是封包后本机实际释放/剩余回执。带warnings的completed、failed/aborted、封包失败均保留RAW，不把本机回执塞回旧包改写证据。

## 核查并解除上次 H 会话锁

1. 点击“核查并解除上次 H 会话锁”，对照显示的控制柜IP、旧run_id/目录、锁原因和 `session_cleanup.json`。
2. 在示教器确认机械臂已停、旧运动及外部控制程序结束，现场确认无其他发送者；真实保护报警按原现场流程查因处置。完成第一次确认。
3. 程序核对同柜试次已结束、停止/清理/监控/记录线程已退出。仍确认连接的旧所有者不能强清。断后状态持续未知的已结束本地会话可在确认后隔离旧句柄；原所有者不再持有发送接口。外来仍存活进程不能直接清除。重启后的孤儿锁以PID和进程启动身份识别，兼容可识别的R3旧锁。
4. 第二次确认只解除所显示的旧锁。柜互斥、唯一lease_id和文件快照在跨进程锁内复核，若锁已变化或换人就取消；旧回调不能删新锁。
5. 操作只处理本地 H 标记，不连接Control、不发运动、不自动复位控制柜。持久处置记录在锁目录的 `manual_recovery.jsonl`，含时间、柜标识、旧试次、原原因及确认理由。随后必须手动开始，完整预检照常进行。未知状态不得靠超时、重启或批量删除锁目录自动放行。

离线演练、查看指南、打开结果始终可用。仍存活且确认连接的故障会话，应先按现场流程处置原会话；必要时在现场确认后安全结束旧程序，再在新窗口按以上流程核查孤儿锁，不能以按钮代替处置。

## R4 本地 Git 归档

交付文件为 `H_V1_R4_封版.zip`。本地提交和中文附注标签“实验前预代码版本”以交付回执所列 SHA 为准。GitHub 按用户后续指令暂缓，不将本地提交称为远端上传。代码归档排除 RAW、全长录像、SDK、虚拟环境、临时锁和凭据；现场数据原件留在 A 电脑。
