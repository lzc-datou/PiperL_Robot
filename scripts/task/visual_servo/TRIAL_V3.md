# 移动目标跟踪 v3 执行清单

以下保留历史实验和当时的滚转验收条件。2026-12-20 起，五维控制采用[自由滚转](../../../docs/视觉伺服任务进展与实时控制方案.md#自由滚转验证)，新试验记录相对滚转角，不再以 ±15° 判定通过。

## 统一关节约束仿真复核

[最新消融和验收记录](QP_SIM.md)保留原 25 ms 零阶保持测试，另测连续曝光轨迹。下方历史迁移数据使用旧控制器。统一 QP 已接入独立实机配置 `combined_qp_real.yaml`，待人工验收。2026-12-12 同进程 RGB-D 版本在 50% 倍率、带 RViz 的动态板演示下，五轮位置峰值为 0.641–0.955 mm。阶梯联合运动和连续 0.5 Hz 联合运动仍不满足 1 mm 峰值要求，P8 保持未通过。启动与复现方式见 [README](README.md)。

## 预测控制实验 P0–P8

纯仿真和历史记录核查见下表。新增 D405 预测实机入口见[人工验收命令](README.md)。入口仅用于人工复测，仿真结果不代表实机精度。下方 A/B 原有对照流程独立保留。

人工记录按静止、缓慢横移、连续换向、平移叠加倾斜、停止保持分段。核对同一会话的 `configuration.json`、`control.yaml` 和 `control_ticks.jsonl`。出现保护时停止本轮，保留 `stack.log` 及对应时刻的 `servo_code`、间距、制动原因和实际关节角。记录型 MIT 的 `execution_endpoint.jsonl` 采用 `control/mit_reference`。实际跟踪误差需与同刻独立真值比较，单列 P95、峰值及换向过冲。

| 阶段 | 要核查的行为 | 证据 |
| --- | --- | --- |
| P0 | 保留原始对照，分清曝光、审批、命令和反馈 | `response_report.py` 及逐周期日志 |
| P1 | 换向前预测，跳变、失配及过期时撤销旧外推 | `tests/test_task_priority.py` 和历史预测回放 |
| P2 | 参考加速度与反馈共享预算，保留原有关节限制 | `feedback_share`、`acceleration_limited` |
| P3 | 平移及角度分别对移动目标制动 | 分量制动测试、目标速度与实际速度 |
| P4 | 位置优先、法向对齐、可选零空间避限 | 分层求解器及 J4 短路径回放 |
| P5 | 无视觉测试起步、巡航、停车及变幅换向 | [servo_tracking 命令](../servo_tracking/README.md) |
| P6 | 从连续工作点和法向估计速度，严格匹配审批版本 | `approved_revision`、`linear_feedforward_mps`、`estimated_acceleration_mps2` |
| P7 | 图像闭环、视野复核和历史样本离线比较 | `combined.json`、`combined_error.csv` 及回放结果 |
| P8 | 复核所有工况、异常退出和重复性，再决定是否提交人工实机验收 | 目前未通过 |

从仓库根目录串行执行，每组运行四个周期。纯平移取 0.125、0.25、0.5 Hz。去掉 `--lateral-only` 即同步倾斜 ±12°。该仿真输入不向控制器提供频率或未来轨迹。

```bash
PIPERL_ROS_DOMAIN_ID=92 bash scripts/piperl/run.sh python -m tests.visual_combined_follow \
  --velocity-servo --predictive --input image --smooth-start --lateral-only --frequency 0.25
PIPERL_ROS_DOMAIN_ID=92 bash scripts/piperl/run.sh python -m tests.visual_combined_follow \
  --velocity-servo --predictive --input image --smooth-start --frequency 0.25
bash scripts/piperl/run.sh python -m tests.visual_prediction_replay outputs/tasks/visual_servo/20261211_234159_real_d43_1919127
bash scripts/piperl/run.sh python -m tests.visual_roll_replay --predictive outputs/tasks/visual_servo/20261211_233308_real_d43_1917705
```

视觉误差以实际发布且保持的参考为准，按 10 ms 网格对齐 FK，不按最佳时移修正。报告给出全程峰值、RMS、基频滞后、换向后四分之一周期内的横向超调和三维误差。参考跳变超过 2 mm 时，连续 TCP 无法同时在跳变前后保持 1 mm 内。实际验收保留原门槛，不能用平均值或移除起步来替代。

实验通过需满足全程位置 1 mm 以内、换向超调小于 1 mm、法向峰值不超过 2°、滚转不超过 ±15°、求解 P99 小于 2 ms，且信号完整、无求解回退、冻结或保护中断。重复运行五次需逐次检查。原 `position_pass` 的 10 mm 仅用于历史比较。J4 回放用实测起点配合合成短路径，历史预测回放比较下一帧逆解前工作点，两者都不能证明实际闭环精度。

## 2026-12-12 迁移复测

**未通过 P8。** 以下为相同控制逻辑的四周期图像仿真，含完整起步和收尾，速度倍率 50%。板中心沿横向 ±25 mm，联合工况同时绕板面横轴转动 ±12°，TCP 停距 150 mm。每行链接到该次 `combined.json`。Domain 94 的复测还将 OpenBLAS、OMP 和 MKL 线程数限制为 1，此设置未写入实机启动脚本。

| 工况及会话 | 时序完整 | 位置 P95 / 峰值 (mm) | 换向超调 (mm) | 法向峰值 (°) | 最大反馈间隔 (ms) |
| --- | --- | ---: | ---: | ---: | ---: |
| [横移 0.25 Hz · 15:51:09](../../../outputs/tasks/visual_servo/20261212_155109_sim_d92_33/combined.json) | 是 | 1.40 / 2.41 | 1.51 | 0.30 | 30.07 |
| [横移 0.25 Hz · 15:54:21](../../../outputs/tasks/visual_servo/20261212_155421_sim_d94_284/combined.json) | 是 | 1.10 / 1.50 | 1.37 | 0.29 | 30.01 |
| [联合 0.25 Hz · 15:50:25](../../../outputs/tasks/visual_servo/20261212_155025_sim_d92_33/combined.json) | 是 | 4.78 / 7.10 | 6.08 | 8.05 | 40.04 |
| [联合 0.25 Hz · 15:51:42](../../../outputs/tasks/visual_servo/20261212_155142_sim_d92_282/combined.json) | 否 | 70.76 / 82.90 | 5.84 | 14.14 | 90.13 |
| [联合 0.25 Hz · 15:53:46](../../../outputs/tasks/visual_servo/20261212_155346_sim_d94_33/combined.json) | 否 | 65.57 / 84.39 | 5.12 | 13.75 | 74.87 |
| [联合 0.25 Hz · 15:55:02](../../../outputs/tasks/visual_servo/20261212_155502_sim_d94_33/combined.json) | 否 | 21.95 / 37.05 | 3.87 | 12.26 | 99.98 |
| [联合 0.125 Hz · 15:52:17](../../../outputs/tasks/visual_servo/20261212_155217_sim_d92_533/combined.json) | 否 | 62.48 / 74.79 | 0.29 | 21.26 | 95.09 |

- 完整性同时检查反馈、命令与参考的时间覆盖。15:53:46 的运行段命令最大间隔达到 77.25 ms。时序不完整的行仍保留观测到的最大偏差，不能当作完整周期精度。完整的联合工况也未达到精度要求。
- `guard_or_frozen_ticks` 包含等待观测等情况，不能直接换算成保护次数。七次记录中可读的 `servo_code` 均为 0。15:52:17 记录出现丢板保持及重新确认。后续应同时检查曝光到命令的延迟、反馈及命令最大间隔和 `waiting_ticks`，保持原有超时判定。
- [历史 J4 回放](../../../outputs/tasks/visual_servo/migration_20261212/roll.json) 以八个受限姿态为起点。七条合成短路径获得约 0.03°–5.97° 的额外 J4 余量，另一条未触发避限。该回放使用模拟光学参数，不能推断实机能消除几次保护。
- [专项回归](../../../outputs/tasks/visual_servo/migration_20261212/focused.log) 包括对实机启动参数、URDF、标定 TCP、碰撞体和保护分支的离线检查。专项测试 250 项通过。[扩展回归](../../../outputs/tasks/visual_servo/migration_20261212/final.log) 555 项通过、17 项失败，失败用例名单与[迁移前记录](../../../outputs/servo_tracking/avoidance_20261212/final.log)一致，涉及关节边界、回零、重置及轨迹跟踪等。未连接实机、相机或 CAN。实际执行、起步保持及工况覆盖仍需验证。

## 原有 A/B 对照试验

适用范围为固定工具姿态、单轴平移、自由空间和非接触跟踪。A 验证无相机输入的控制及执行响应，B 验证腕部 D405 闭环，D 验证静态四板身份与访问交接。当前交付不含新采摘精度结论。

## 1. 启动与退出

从仓库根目录执行。每次启动只点一次 RViz 的“开启跟踪”，每组试验用一个独立会话。选取远离关节边界、工具和相机能在整个行程内保持净空的起始位姿。三档固定朝向与倍率 50%，同一组比较使用相同起点、TCP、末端模型和基座轴。下例选择基座 Y。A 的原点取本次启动后的第一份新鲜实测 TCP，Guard 进入 running 后开始计时；1 个预热周期、5 个评价周期。六周期结束自动请求停止，面板停止仍可随时使用。退出任务以刷完缓冲日志。

以下 Bash 数组供同一终端的 A/B 试验复用。启动器会打印本次日志目录。

```bash
runner=(bash scripts/piperl/run.sh python scripts/task/visual_servo/run.py)
tool=(--effector-type d405_connector
     --tcp-file scripts/tools/tcp_calibration/results/cam_connector_002/20261204_112604_757246_b61085/profile.yaml)
eye=(--handeye-dir scripts/tools/handeye_calibration/results/20261206_210625_540379)
PIPERL_ROS_DOMAIN_ID=91 "${runner[@]}" --mode sim "${tool[@]}" --trial-trajectory low --trial-axis y
```

只在指定 `--trial-trajectory low|medium|high` 时创建确定性输入后端。普通跟踪不订阅任何轨迹注入话题。A 沿用 VisualBackend 的观测连续性、目标批准、视觉 Guard 开门、MoveIt Servo 与反馈；需要保持面板在线。B 依照任务 README 启动 D405 及对应板的检测。

| 档位 | 单边振幅 | 频率 | 峰值速度 | 峰值加速度 |
|---|---:|---:|---:|---:|
| low | 30 mm | 0.25 Hz | 47.1 mm/s | 0.074 m/s² |
| medium | 30 mm | 0.50 Hz | 94.2 mm/s | 0.296 m/s² |
| high | 20 mm | 0.80 Hz | 100.5 mm/s | 0.505 m/s² |

1. **A-sim**。每档运行一次当前配置。另开独立低、中档会话，固定零前馈，对比 `0.16` 与 `0`。核查换向过冲与完整周期。高动态只在实际发生斜率限幅且同周期无速度封顶、关节减速、视野和工作空间约束时用于单项归因。
2. **A-real**。先完成相应 A-sim 并核对路径。按实机任务 README 完成反馈与使能检查，再运行默认前瞻基线。低／中档默认前瞻完整且仿真过冲在现场预留净空内，才做零前馈的前瞻对照。轨迹从实测位置出发，实际起点须与配对会话核对。
3. **B**。按 README 打开相机，将板的运动方向与试验轴对齐。只用 `--record-trial` 获取证据，旧版与候选版使用相同配置和输入条件，一次只改一项。记录实际板轨迹、独立位置参考的时钟同步和基座配准方法，以及板到期望 TCP 的固定几何偏移。

```bash
# A-sim 零前馈前瞻对照，两条命令分别启动一个会话
PIPERL_ROS_DOMAIN_ID=91 "${runner[@]}" --mode sim "${tool[@]}" --trial-trajectory low --trial-zero-feedforward --trial-braking-delay 0.16
PIPERL_ROS_DOMAIN_ID=91 "${runner[@]}" --mode sim "${tool[@]}" --trial-trajectory low --trial-zero-feedforward --trial-braking-delay 0

# A-real 默认基线；零前馈对照仍须显式添加上述两项参数
PIPERL_ROS_DOMAIN_ID=43 "${runner[@]}" --mode real "${tool[@]}" "${eye[@]}" --trial-trajectory low --trial-axis y

# B 使用真实相机和正常前馈
PIPERL_ROS_DOMAIN_ID=43 "${runner[@]}" --mode real "${tool[@]}" "${eye[@]}" --record-trial
```

## 2. 验证执行路径与报告

设 `session` 为启动时打印的会话目录。在关闭该次进程后读取：

```bash
bash scripts/piperl/run.sh python -m scripts.task.visual_servo.trial_report "$session" > "$session/cycles.json"
```

B 须另传 `--reference <独立参考.csv> --start <预热周期开始的ROS秒> --axis y --profile low`。CSV 表头为 `stamp,x,y,z`，使用同步 ROS 秒和基座系期望 TCP 的米坐标，覆盖整个评价窗口，当前评分器允许的最大插值间隔为 50 ms。试验前确定周期起点。实测输入的波形、换向停顿和各档运动幅度须随报告保留。单次运行一次试验；重复试验分别归档。

| 文件 | 核对内容 |
|---|---|
| configuration.json、control.yaml | 目标来源、档位、有效前瞻、实机或仿真、TCP、配置上限。收到 Guard 状态后记录运行态 guard_visual_mode 和 guard_mode；两者缺失则路径未证实。逐拍倍率用于发现操作中改变设置。 |
| tracking.jsonl | trial_start、trial_end；源时间与观测；按代次和目标版本查 target_approved、tracked_command。vision_motion 的 commit、success 与 epoch 标识视觉开门许可。普通 B 使用独立参考确定周期。 |
| control_ticks.jsonl | 期望／限幅后速度、已批准目标、关节命令、反馈时间、TCP、实际前馈、制动分支与有效距离、速度封顶、斜率限幅、关节／视野约束。空 PBVS 表示本拍没有相应控制计算。 |
| execution_endpoint.jsonl | 实机为 Guard 发布的 control/joint_states；仿真为 commanded_joint_states。保留消息时间和本节点接收时间。 |
| cycles.json | 五个预定周期逐项状态、相位、幅值比、同刻三维误差 P95、过冲、各类组合限幅拍数及时长。实机充分激励的关节另给驱动入口到反馈的相位与幅值比。 |

每种运行至少选一个有非零运动的目标更新核对 **批准→有效许可→控制拍→执行端变化**。报告中的 path_trace_candidate 是按时间、代次和许可 epoch 找到的候选；下游标准 ROS 消息没有目标版本号，须结合同窗位置／速度波形确认运动方向及发布源。运行态模式、路径、波形任一缺失，保留“未核验”。曝光到命令 P95 与往返相位为不同测量，禁止相减推算电机延迟。

自由空间周期要求反馈连续、关节受限占比 0%，同时检查总周期数与遗漏。时序中断、混入关节／视野约束、冻结、换代或中止应列出原因。高动态若未形成预期机制，记录观测结果，调整激励后另开会话。

## 3. 验收和下一项改动

- **定量 B**。采用可重复装置及同步独立位置参考，低、中档各自判定。先逐周期配对；本执行清单采用五个完整周期的中位滞后与中位周期误差 P95 进行版本比较，另取五周期最大过冲。相位滞后和误差 P95 均下降至少 25%，最大过冲增量 ≤2 mm，且完成率不因冻结、提前退出而降低。若基线相位接近测量分辨率、出现负相位或相位绕回，先查波形，比例结论记为不可判定。
- **手持 B**。每档至少三次，报告每次实测摆幅、周期、速度分布、换向停顿与覆盖。没有可重复输入或独立参考时只评趋势，单列“D405 动态闭环 ≥25% 改善待验证”。
- **C**。固定板连续 10 s，计算 TCP 到本段中心距离 P95，候选版增量 ≤1 mm。验证无板启动、短时遮挡、切换 ID 首帧不沿用旧速度、J4 受限后向内恢复，记录是否越界。
- **D**。用四板 README 的实机命令和固定布局，连续 3 轮各 4/4，以 summary.json、queue_events.jsonl、observations.jsonl、motion.jsonl 对照串板、静止确认及每块板的结果。local_command 中含基座系 observation、批准位姿、实测 TCP、PBVS 分支。移动板末段和花苞采摘另行验证。
- **选改单项**。制动前瞻若同时解释追赶与过冲变化，优先比较移动目标制动策略；单独斜率限幅且驱动能跟随时再比较加速度。A-real 良好而 B 估速归零则分析估速与前馈门控；Guard 已跟上但反馈落后则查下游。约束周期单独分析。候选参数仅在配对闭环验证后进入正常配置。

## 4. 历史同段回放

```bash
bash scripts/piperl/run.sh python -m scripts.task.visual_servo.trial_replay \
  outputs/tasks/visual_servo/20261207_204949_real_d43_1077397 \
  --start 1796647908.386043 --duration 14.603
```

两次控制器均使用相同历史批准目标、实测反馈、倍率和零前馈；遇到无效控制段即重置。使用第一拍起的重新初始化状态和记录到的命令时间近似调用时间。输出量是距离扣减与请求速度差。候选命令不会生成新的机械臂反馈或曝光，因此无法据此计算物理闭环改善量。

### 无窗口批量仿真

在仓库根目录运行下列命令。程序使用独立 Domain 92 和模拟面板心跳，逐组启动仿真、申请跟踪、等待自动停止、退出并生成各会话的 cycles.json。可用 `--delays 0` 单独补跑零前瞻组。该入口固定使用 sim。

```bash
PIPERL_ROS_DOMAIN_ID=92 bash scripts/piperl/run.sh python -m tests.visual_trial_batch --profile medium
```

验证中心跟踪的速度前馈时，使用同一低档、50% 倍率与 0.16 s 制动前瞻，仅在批量入口添加 `--use-feedforward`。每个连续有效中心观测参与估速，5 mm 位置防抖仍用于生成位置目标。用 control_ticks.jsonl 的 linear_feedforward_mps 复核实际采用值。

### 自由摆板 Y 向速度上限对照（仅仿真）

```bash
PIPERL_ROS_DOMAIN_ID=92 bash scripts/piperl/run.sh python -m tests.visual_trial_batch \
  --freehand-session outputs/tasks/visual_servo/20261207_223550_real_d43_1099266
```

两次从仿真初始 TCP 开始，按原记录曝光时间线性插值回放目标 Y 位移，保留原摆幅和停顿。X、Z 与姿态固定。两档有效平移上限为 150 和 180 mm/s，均使用正常前馈、0.16 s 制动前瞻和 50% 倍率。程序保存输入摘要，核验 Guard 运行模式、批准记录、运动许可和输出命令的时间关联。

评分区间为首条 tracking_sample 后第 12–40 秒。快速段按平滑参考的 |Vy| >150 mm/s 选取，避开换向附近 0.30 s 及超过 100 ms 的相机间隙。比较同刻 Y 误差 P95；每个主要换向点另计算前后 0.80 s 内 TCP 超出参考极值的距离。快速段误差下降且最差过冲增量 ≤2 mm 时记为 candidate。路径证据不足、控制/反馈中断或评分段触发关节等约束时结果为 inconclusive。每组指标保存在对应仿真目录的 freehand.json，总比较保存在第二组的 freehand_comparison.json。本项用于筛选候选参数，D405 视觉闭环另行验证。

## 平移与板面姿态联合跟踪

候选配置 `config/combined_follow.yaml` 对齐 TCP 的 +Z 与板的接近方向，滚转自由。工作点位于板中心前方 150 mm。板的平移速度和倾斜引起的工作点切向速度共同进入控制器。该配置采用 50% 倍率，有效平移速度上限 150 mm/s。真实速度能力由闭环测试确定。码板边长应与 board_config.yaml 一致。

在仓库根目录运行联合仿真。测试默认使用合成 RGB-D 图像、指定手眼和工作 TCP，板中心平移 ±25 mm 并同时倾斜 ±12°，四个完整周期。加上 `--smooth-start` 后首尾各半周期平滑起停，仍计入误差。

```bash
PIPERL_ROS_DOMAIN_ID=92 bash scripts/piperl/run.sh python -m tests.visual_combined_follow --frequency .25 --smooth-start
```

测试 MIT 候选算法时只在上面的仿真命令中追加 `--velocity-servo`。用 `--lateral-only --frequency .125` 单独复测慢速横移，再分别运行 .25 和 .5 Hz。以 `combined.json` 的 `position_1mm_pass` 判断全程 1 mm 指标。`position_pass` 使用历史 10 mm 标准。下面的实机命令沿用 DirectPBVS，无法验收 MIT 候选算法。

先在终端 1 启动 D405（已在 Domain 43 运行可直接使用）。

```bash
PIPERL_ROS_DOMAIN_ID=43 bash scripts/tools/handeye_calibration/run.sh camera --camera-options scripts/task/aruco_board_visit/config/camera_options.yaml
```

在终端 2 启动实机任务，在面板中选择目标板，再开始跟踪。先保持板静止至对齐，再同时平移、倾斜并换向。记录开始时的初始对准误差；每段可独立记录。

```bash
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh python scripts/task/visual_servo/run.py \
  --mode real --effector-type d405_connector --record-trial \
  --config scripts/task/visual_servo/config/combined_follow.yaml \
  --handeye-dir scripts/tools/handeye_calibration/results/20261206_210625_540379 \
  --tcp-file scripts/tools/tcp_calibration/results/cam_connector_002/20261204_112604_757246_b61085/profile.yaml
```

用启动时打印的会话目录运行 `bash scripts/piperl/run.sh python -m scripts.task.visual_servo.combined_report <会话目录>`。报告使用曝光时刻的原始基座系板中心、单位接近方向和插值 TCP 位姿，计算工作点三维误差与轴夹角，输出观测覆盖、受限和冻结记录。超过 10 mm 的单帧也反映在最大值中。相机估计存在偏差且失去观测期间没有板真值，实机硬验收需要同步独立板位姿参考，覆盖起步、换向、掉帧和结束时段。

联合跟踪对突变法向做跨曝光确认，同时保留新鲜板中心。连续倾斜时，参考方向可按测得的运动速度加快更新，实际输出仍受有效速度和加速度上限约束。复核日志应区分未来观测工作点的预测误差、同刻 TCP 跟随误差、观测中断与关节受限时长。离线同段回放只用于选择估计器，动态验收使用闭环反馈。
