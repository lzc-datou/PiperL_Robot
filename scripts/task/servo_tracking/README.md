# RViz 六轴伺服与单点控制

## 预测跟踪与五维零空间仿真

本节用姿态球测试五维分层控制和关节约束求解。图像闭环使用独立的 [D405 视觉伺服命令](../visual_servo/README.md)。两种任务的 D405 纯仿真默认使用相同的前端圆孔与 J6 零位，输入和验收轨迹不同，结果分别统计。

在仓库根目录执行以下命令，保留 RViz 窗口。开启跟踪后拖动前端圆孔处的绿色目标球。此命令使用 D405 模型孔心，不要附加旧的标定文件。

```bash
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh python scripts/task/servo_tracking/run.py \
  --mode sim --velocity-servo --predictive --task-space position-normal --nullspace \
  --effector-type d405_connector
```

独立 `servo_tracking` 仿真选择 D405 后，默认用驱动坐标表示 J6，固定装配体包含安装角。初始姿态沿用原准备位，J6 为 0°。六轴全零时沿 J6 观察，相机连接杆朝上。仿真仍为纯软件运行。默认工作点为 CAD 前端孔口中心，法兰坐标 (0, −60, 82) mm，姿态沿用法兰轴，球直径 14 mm。目标球随交互目标移动，跟踪中允许与实际孔心分离。

显式指定 `--tcp-file` 会覆盖孔心。自定义非零 `tcp_offset` 也会保留。自定义旧坐标配置 `simulation_joint_coordinates: calibrated` 继续采用原仿真关节及工具坐标。其他任务、裸法兰和实机不随此独立演示改动。

- `--predictive` 启用速度前馈、加速度预测、分量制动和分层逆解。只加此开关时保留完整姿态。保持原有默认启动方式即可对照旧控制器。
- `--task-space position-normal` 允许自由滚转，仅对齐 TCP +Z。它单独启用分层逆解和分量制动。纯滚转输入不改变法向目标。姿态锁定任务使用默认 `pose`。
- `--nullspace` 需要五维模式。拖动期间已有主任务运动且零空间方向可用时，可以同时优化关节余量和 D405 连接件间隙。普通位形不会为了展示效果主动自转。法兰中心的效果与偏置 TCP 不同。
- 先在关节速度、制动余量和单步加速度边界内最小化平移残差，再沿位置雅可比的零空间求姿态速度。五维交互模式以已审批目标为滚转参考，按下鼠标和进入保持时不重新取零。预测模式下，如果位置优先解引起过大的自转，或滚转已偏离参考超过 3°，用 [关节 QP](joint_qp.py) 在本周期速度、加速度和滚转边界内协调平移与工具轴方向，减少腕部饱和对平移制动的牵制。主任务和额外避限速度合并后按 ±15° 的剩余滚转余量限速。松手后回正，滚转偏差不超过 0.5° 才允许进入到位保持。此限制作用于指令，执行偏差仍须查看反馈。最后由 Guard 处理关节加速度和 jerk。主任务不可行时保留残差，求解失败时请求制动。
- 独立 `servo_tracking` 的预测和五维开关仅供纯仿真。D405 实机预测跟踪请使用[视觉任务入口](../visual_servo/README.md)，指定实测 TCP、手眼结果及联合配置。视觉任务按观测状态启用五维求解和零空间避让，无需传入独立姿态球的 `--task-space` 或 `--nullspace`。可在状态消息查看 `task_priority`、`motion_diagnostics`，其中 `achieved` 是求解器输出经雅可比映射的速度，后级缩放及实际执行请查看 jog 和 FK。

### D405 连接件与前臂避碰

本工作区已构建距离计算模块。首次在其他 Ubuntu 工作区部署需安装 `pybind11-dev` 和 MoveIt Core 开发包，在仓库根目录执行 `bash scripts/piperl/build.sh`。重新启动上面的仿真命令即可加载。

- 独立 D405 分层 MIT 仿真按当前 URDF 和 SRDF 计算 `link3` 与 `terminal_connector_link` 的距离和关节梯度。该预测仅覆盖这对部件。MoveIt 继续独立检查全臂与场景，自碰撞减速阈值仍为 10 mm。
- 距离进入 24 mm 以内，拖动中的五维零空间控制会在关节速度、加速度和滚转约束内优先增大间隙。没有可用零空间时仍按闭合速度、滤波延迟及六轴停车时间提前减速。约 12 mm 是控制器的缓冲目标，实际最小距离受运动、离散采样和局部线性估计影响。
- 出现“请反向拖动”时，向上一次间隙较大的姿态拖回。受限目标允许保留位置或姿态误差，不会仅因停滞而自动切换到关节重规划。
- 若初始姿态已在减速区，Servo 4 表示接近碰撞。此独立仿真仅在确认连接件距离接近阈值且仍为正时，允许经 Servo 缩放、增大间隙的低速退让，每轴上限 0.10 rad/s。方向不利时保持，滤波后仍在靠近或速度过大时停止。不能确认原因时停止。Servo 5 碰撞停止、Servo 6 关节边界暂停仍独立处理。实机、手柄和视觉任务不启用这条退让路径。
- 查看 `/piper_servo/status` 的 `task_priority.connector_gap_mm`、`task_priority.clearance_scale` 和 `roll_relief_state`。距离为局部估计值，速度比例小于 1 表示预测减速，`avoiding` 表示零空间正在避碰。保持时求解器指标可能为空。原生状态码见 `/piper_servo/guard/status` 的 `servo_code`。

### 拖动、预测与制动

空闲时收到新的五维拖动目标，后端立即提交带碰撞检查的 IK。已有请求在途时保留正在核验的快照。控制器只读取通过关节边界和 FK 复核的目标。状态中的 `marker_dragging` 表示是否已收到按下事件，`target_revision` 为输入版本，`approved_revision` 为控制批准版本。漏掉按下事件时，请松开鼠标重新拖动。

D405 五维预测模式使用最近 5 个同向区间的 6 个已验证位置做二次拟合，时间取原始采样时间。最新两段给出的加速度与长窗口拟合偏离过大时，切换到短时预测，避免在刚减速时沿用巡航速度。法向角速度和角加速度按最近 2–4 个区间的中点时间估计。采样异常、突变或明显换向时放弃不可靠拟合。松手清除前馈，缺样时保留原有衰减和失效时间。

**100% 倍率与制动**。上述分层 MIT 仿真保留 300 mm/s 和 1.5 rad/s 的笛卡尔速度上限。五维预测拖动时，分别提取平移和法向请求中与前馈同向的部分，保留量不超过请求本身。仅对剩余追赶速度按预测误差联合制动。用五维雅可比估计匹配运动的制动行程，超过平移或角度预算后平滑减小前馈保留量，达到两倍预算、五维降秩或前馈消失时，恢复按最后批准的目标制动。松手时若仍有速度，滤波和关节制动需要额外行程，急停目标的瞬时误差可能超过 1 mm。

关节边界按六轴共用的 MIT 停车时间提前限速，计入 100 ms 指令失效时间、速度滤波窗口、两个控制周期和其他轴继续加速的余量。Guard 仍对滤波后的指令独立校验。出现“速度制动距离到达关节边界”时，查看同一行的关节号、沿运动方向更靠外的关节角、速度、共用制动时间及预计越界角。该报警表示预测停车点越界。

复测时将面板倍率调到 100%，分别做单轴拖动、快速换向、平移与倾斜同时变化。记录沿运动方向越过终点的最大距离、运动中同一时刻三维误差、松手停稳误差和 Guard 报警次数。只看保持时的面板误差会漏掉超调。

### 如何看 RViz

五维仿真的绿色球可直接拖动。黄色机械臂在每次绘制时，用最新收到的目标位置和 +Z 方向求解，原色机械臂用同一帧携带的关节反馈。反馈只为黄模选择附近的逆解分支和自由滚转角。黄模不等待运动审批，也不使用预测位置。若已拒绝目标或本帧预览无解，黄模隐藏。请以面板可达性和 Guard 状态判断能否运动。单点模式仍显示经过验证的规划构型。保留完整网格，五维仿真默认关闭近似可达范围，可手动打开。

- 面板的同帧位置误差比较最新收到的目标球和本帧工具口。鼠标输入是离散的，控制器在两次采样间仍会预测运动。例如 30 Hz、60 mm/s 时，每次采样间隔目标走过约 2 mm。
- 自动试验另按每条关节反馈的原时间戳插值输入，计算连续轨迹误差。拟合滞后只用于诊断，评分不平移时间轴。黄模 FK 对输入的绘制误差、面板同帧误差、连续轨迹误差分别统计。
- `/piper_servo/sim/tracking_reference` 只用于仿真显示，`/piper_servo/sim/displayed_tracking` 返回 RViz 已采用的关节对。`target_robot_state` 和 `ghost_revision` 仍对应已验证的关节预览，五维仿真不再用它们驱动黄模。
- 自动复测同时核对黄模目标与输入样本的顺序、原色关节角与同时间戳反馈的一致性。试验沿用 80 ms 输入缺口判据检查目标与反馈的时间差。详细结果见[五维拖动仿真记录](VALIDATION.md#2026-12-12-五维拖动仿真)。
- 更新了 `SimTrackingFrame.msg` 和面板插件。首次同步至另一工作区后执行 `bash scripts/piperl/build.sh` 并重启任务。当前工作区已构建。

**自动复测**。各组串行运行，避免多套仿真争用控制周期。低频平滑起停时 `--drag-scale` 取 0.428571、0.714286、1，分别对应 30、50、70 mm/s。复测默认孔心时传入 `--effector-type d405_connector`。下列前两条命令启动带 RViz 的独立姿态球仿真，按 30 Hz 输入相同的联合轨迹。第一条含末段 1 秒减速，第二条在第 16 秒直接松手。结果在 `outputs/servo_tracking/marker_trial_*/result.json`，`pass_1mm` 包含运动与松手峰值，`display_pass` 单独验证显示。第三条测 70 mm/s 直线平滑启停。

```bash
PIPERL_ROS_DOMAIN_ID=94 bash scripts/piperl/run.sh python -m tests.servo_marker_trial --speed-scale 1.0
PIPERL_ROS_DOMAIN_ID=94 bash scripts/piperl/run.sh python -m tests.servo_marker_trial --speed-scale 1.0 --abrupt
PIPERL_ROS_DOMAIN_ID=93 bash scripts/piperl/run.sh python -m tests.servo_position_trial \
  --motion smooth_stop --profiles low --algorithms normal --speed-scale 1.0 --effector-type d405_connector
```

其他控制模式的对照命令如下。

```bash
PIPERL_ROS_DOMAIN_ID=93 bash scripts/piperl/run.sh python -m tests.servo_position_trial \
  --motion smooth_stop --profiles low --algorithms predictive --drag-scale 1
PIPERL_ROS_DOMAIN_ID=93 bash scripts/piperl/run.sh python -m tests.servo_position_trial \
  --motion variable --profiles low --algorithms normal
PIPERL_ROS_DOMAIN_ID=93 bash scripts/piperl/run.sh python -m tests.servo_position_trial \
  --motion translation --profiles low medium --algorithms predictive
```

`result.json` 的 `full_peak_mm`、`rms_mm` 使用全部运动段的 FK 样本与同时刻目标插值，包括起步和换向。单看巡航及停车的 `acceptance_1mm` 会漏掉加速段。求解耗时和加速度受限占比由状态抽样，不能当作逐周期实时测量。历史验证与完整门槛见 [联合验收清单](../visual_servo/TRIAL_V3.md)。

## 快速测试 · MIT 跟踪与位置保持

加上 `--velocity-servo` 后，连续跟踪和正常停止均使用 MIT。Guard 从实测关节角起步，生成连续的位置与速度参考。停止时驱动平滑减速，随后以固定位置和零目标速度持续保持。实机预设需要与当前负载配套的六轴 `mit_kp`、`mit_kd`（J1 至 J6 顺序）；缺失时启动报错。以下命令用于仿真。

**交互仿真**。

```bash
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh python scripts/task/servo_tracking/run.py \
  --mode sim --effector-type d405_connector --velocity-servo
```

**自动测匀速误差与停车超调**。以下仿真使用 70 mm/s 巡航和两端各 0.4 s 的加减速，结果写入 `outputs/servo_tracking/position_trial_*/`。

```bash
PIPERL_ROS_DOMAIN_ID=93 bash scripts/piperl/run.sh python -m tests.servo_position_trial \
  --motion smooth_stop --profiles low --algorithms velocity --speed-scale 0.5
```

在静止位置按下目标球时，只有与已验证目标重合的按下事件才能建立起步时间。首次小幅纯平移的采样间隔在 15–55 ms 之间时，允许短时估计起步速度，最多 12 mm/s。过期、松手或中断后不延续该估计。

将上面命令中的 `smooth_stop` 换成 `variable`，可复测固定随机种子的六次变幅往返。每次单程 20–45 mm，采用五次曲线，在两端停顿。验收看 `tracking_1mm_pass`，包含首周期、后续周期、松手、运行状态及采样间隔检查。使用相同种子便于比较版本，不能代表所有手动拖动轨迹。

纯平移往返测试使用 30 mm 振幅，`low` 为 0.25 Hz，`medium` 为 0.5 Hz。每档运行六个周期，首周期用于建立运动状态。结果中的 `tracking_peak_mm` 逐个比较后五个周期的 FK 反馈和同一时刻的目标插值。`steady_tracking_1mm_pass` 同时检查这五个周期、松手位置和 Guard 状态。`first_cycle_peak_mm` 单列启动周期，`tracking_1mm_pass` 要求连同启动周期也通过。正弦轨迹从最大速度开始，控制器事先无法得知方向。`acceptance_1mm` 仍按原试验分别统计转向超调或匀速及停车指标。

```bash
PIPERL_ROS_DOMAIN_ID=94 bash scripts/piperl/run.sh python -m tests.servo_position_trial \
  --motion translation --profiles low medium --algorithms velocity
```

[移动目标跟踪 v3 执行清单](../visual_servo/TRIAL_V3.md) 包含无视觉基线、D405 闭环与静态四板回归的运行命令和判定标准。

在 RViz 中用鼠标拖动末端目标球（平移 + 旋转）进行六轴连续伺服，或在同一界面内切换为关节空间单点规划与回零。（手柄控制见 [手柄控制工具](../../tools/gamepad_control/README.md)，算法公式与调参见 [Servo 控制接口](../../../docs/Servo控制接口.md)）。

## 六轴速度控制的工作方式

`--velocity-servo` 选择共享的 [control_velocity.yaml](config/control_velocity.yaml)。本预设使用目标速度前馈和位姿比例反馈，平移、转动增益分别为 8 和 5，位置容差为 0.25 mm。容差是控制器参数，动态误差由轨迹试验测量。关节单点规划与回零沿用位置执行链。每次速度试验在会话目录保存实际使用的 `control.yaml`。

- **位置与速度预测**。控制器只使用已通过 IK 的目标。相邻两个区间的平均速度对应各自的时间中点，两者之差除以中点间隔可估计加速度。连续三个区间变化一致时，进一步估计加速度趋势。位置预测到当前控制时刻，速度再向前预测 `tracking_response_s`，补偿 Guard 的速度平滑和执行延迟。
- **相对速度反馈**。平移指令包含预测速度、位置误差乘以位置增益，以及预测速度与实测速度之差乘以 `relative_velocity_gain`。位置与速度的外推都受新鲜度、速度上限和运动连续性约束。重复位置、松手或过期会清除相应前馈。角速度继续使用 `velocity_lookahead_s` 提前制动。
- **制动**。逆解后分别处理目标运动和追赶误差。预估制动行程超过 `linear_braking_distance` 或 `angular_braking_distance` 时，逐渐改用已验证位姿限制整体速度，达到两倍时完全按已验证位姿制动。当前平移过渡距离为 17 mm，原值为 9 mm。未提前给出终点的快速拖动仍有制动行程。
- MoveIt Servo 输出六轴速度。Guard 检查限速、加速度、jerk、关节边界和剩余制动距离，积分生成与速度配套的关节位置。
- 仿真控制器和实机驱动使用同一组关节参考。实机通过 `control/mit_reference` 接收 J1 至 J6 的位置（rad）与速度（rad/s），逐轴调用 `move_mit`。命令超时、电机就绪过期和控制许可失效分别记录。故障时驱动请求阻尼急停并锁定。仿真不模拟负载保持力矩和固件响应。
- **复测**使用与 RViz 相同的交互目标入口。以下命令比较三轴拖动的最终速度预设与原前馈 P，输出位置及姿态误差、松手误差，以及速度源和指令 jerk。两个方案的 jerk 分别取自 Guard 的 MIT 指令与 JTC 的速度参考。

```bash
PIPERL_ROS_DOMAIN_ID=93 bash scripts/piperl/run.sh python -m tests.servo_position_trial --profiles medium --motion drag --algorithms velocity feedforward_p
```

100% 倍率大幅换向复测可在上述仿真试验命令末尾加 `--speed-scale 1 --drag-scale 2.5`。独立阶跃试验使用 `--motion step --profiles low --algorithms velocity --speed-scale 1`。

匀速与停车复测使用 `--profiles low --motion cruise --algorithms velocity --speed-scale 1`，目标以 50 mm/s 移动 70 mm 后瞬时停住。将轨迹换为 `--motion smooth_stop` 可测 70 mm/s 匀速、两端各 0.4 s 加减速的情况。两者均记录匀速段三维误差 P95、匀速稳定窗口内逐帧三维误差峰值和停车越过端点的最大距离。连续位置与姿态换向使用 `--motion combined --profiles medium`。

### 末端选择

默认裸法兰；加载 D405 连接件在命令末尾加 `--effector-type d405_connector`（仿真含碰撞体，实机仅显示装配、碰撞检查针对本体；切换末端或改配置后须重启，详见 [D405 末端模型](../../../config/terminal_connector/README.md)）。

## 面板操作

任务运行在独立命名空间 `/piper_servo`，界面顶部固定 **标题 + 两行状态（点击看全文）+ 停止按钮**：


| 控件                             | 功能                                                                                          |
| ---------------------------------- | ----------------------------------------------------------------------------------------------- |
| **控制：伺服 / 单点**            | 会话内无缝切换（自动先停机并取消旧计划）；实机/仿真切换须重启                                 |
| **开启跟踪**                     | 目标验证通过、同步真实反馈后开启连续六轴伺服                                                  |
| **规划 / 执行（单点）**          | 关节空间规划到黄色虚影；目标、速度或起点变化后须重规划                                        |
| **交互目标球**                   | 左键拖球在视平面平移，箭头沿基座 XYZ 平移，圆环绕基座轴旋转；绿=可达、黄=检查中、红=不可达    |
| **松开鼠标**                     | 立即关闭目标前馈，继续到位并停稳保持（保持区 `3 mm / 0.02 rad`、连续 `0.30 s`），无需重开会话 |
| **停止 / 重置目标 / 机械臂回零** | 停止并关门；重置仅将目标对齐实测末端；回零按 MoveIt 关节规划回到六轴零角（**非零点标定**）    |
| **速度（10%–100%）**            | 默认 50%（对应 `150 mm/s`、`43°/s`，满量程 `300 mm/s`、`1.50 rad/s`）                        |
| **显示可达范围**                 | 开关绿色半透明位置工作空间近似曲面（262,144 点 Sobol 采样，仅作位置参考，不代替碰撞感知 IK）  |

**停滞自动关节调整**：伺服中若遇关节边界暂停或松手后 1.5 s 无进展，系统会闭门并自动用多初值碰撞感知 IK 做一次 MoveIt 关节规划到位，完成后恢复待命；调整期间再次拖动会自动取消并跟新目标。

## 核心参数与安全边界

- **命令行参数**：`--mode sim|real`（默认 `sim`）、`--velocity-servo`（MIT 跟踪预设）、`--effector-type none|d405_connector`、`--config <任务 YAML>`、`--control-config <控制 YAML>`、`--no-rviz`（仅仿真）。
- **配置文件**：[config/config.yaml](config/config.yaml)（`tcp_offset`、`joint_velocity_limits`、`initial_joints`、`ready_joints`、`zero_feedback_tolerance`、`effector_type` 等）与 [config/control.yaml](config/control.yaml)（当前算法 `pi`、`linear_speed`、`angular_speed`、增益与抗饱和）。
- **关节软件上限**：任务标称 `2.40 rad/s`、加速度 `1.50 rad/s²`（不超过 PiPER-L 官方上限：J1/J3 `3.14`、J2 `3.40`、J4–J6 `3.93 rad/s`）；伺服周期 100 Hz，反馈/控制器 200 Hz。
- **实机安全**：`guard.py` 独立进程校验短 Servo 轨迹与长单点计划，默认位置执行链使用 `fast_mode=false`（`move_j`），MIT 连续跟踪使用 `move_mit`，驱动 `hold_position` 确认保持；`zero_feedback_tolerance`（最大 0.1°）仅允许 real 模式 J2 下零/J3 上零微小读取偏差；软件停止与 `/emergency_stop` 均不能替代物理急停。
- **运行日志**：`outputs/servo_tracking/<时间>_<模式>_d<Domain>_<PID>/`。

## 依赖与验证

MoveIt Servo 可使用系统包 `ros-jazzy-moveit-servo` 或项目私有依赖 `.deps/servo`：

```bash
bash scripts/task/servo_tracking/prepare_dependency.sh
bash scripts/piperl/build.sh
```

验证矩阵见 [VALIDATION.md](VALIDATION.md)，回归与隔离仿真入口见 [tests/README.md](../../../tests/README.md)。

### 视觉任务的笛卡尔速度生成

四板访问与视觉跟踪默认使用 `DirectPBVS`（`cartesian_control.py`），从基座系 TCP 误差计算平动和转速，分别按增益、速度上限、制动距离和逐拍加速度约束。移动目标可传入按曝光时间估计的线速度；四板为静态目标。执行链沿用 JointJog、MoveIt Servo 与 Guard。两者显式选择 `--velocity-servo` 时改用共享速度控制器。视觉任务对已批准的动态工作点估速，四板局部接近将已校验步进点作为静态目标并关闭前馈。手动拖动由 `CartesianController` 执行所选 P/PI/PD 与松手停稳。

### 独立姿态反步对照

在位置执行模式的控制配置中设置 `attitude_backstepping: true` 可启用四元数姿态反步控制。平移使用所选的笛卡尔反馈算法。以下命令比较组合运动下的 PI、速度前馈 P 和 PI 平移配姿态反步。

```bash
PIPERL_ROS_DOMAIN_ID=93 bash scripts/piperl/run.sh python -m tests.servo_position_trial --motion combined --profiles medium --algorithms pi feedforward_p bs
```
