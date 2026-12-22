# 棋盘格与 ArUco 视觉伺服

点击“开启跟踪”后清除上一次的视觉目标，等待新的观测通过校验。首次接管从实测关节姿态开始。没有可用目标时不发起新的跟踪运动。

**MIT 实机出现反复下坠，暂停运动验收。** 默认 `real-pnp` 只接管已处于 CAN MIT 的机械臂，禁止从 MoveJ 自动切入。正常停止时用 MIT 制动并持续发送固定的位置参考和零速度。同一驱动会话内再次跟踪，沿用驱动锁存的参考，避免把保持期间的下沉累加到目标中。首次接管前、故障及进程退出后不能依靠该任务承托负载。详见[实测偏移和保持边界](PNP.md#mit-保持与恢复)。

## 异频视觉与 MoveJ 候选

[目标与进度](../../../docs/MoveJ视觉伺服Goal方案.md) · [十二组仿真与墙钟实测](../../../docs/视觉伺服任务进展与实时控制方案.md#异频视觉验证) · [操作员响应试验和闭环验收](../../../docs/MoveJ实机验收.md)

保留原 RViz 黄色目标和原色反馈。下面是从模型孔心出发的纯仿真，不加载实机手眼档案。默认显示窗口，`--headless` 关闭窗口。把 `sampled` 改成 `rgb` 会从模拟图像检出 60 mm 单码并进行 PnP。同步图像计算可能拖慢显示。只比较无处理延迟的精度时用无窗口批处理。

```bash
PIPERL_ROS_DOMAIN_ID=96 bash scripts/task/visual_servo/run_local.sh ideal-movej \
  --source sampled --sim-path combined --target-speed-mm-s 150 --cycles 10
PIPERL_ROS_DOMAIN_ID=96 bash scripts/task/visual_servo/run_local.sh ideal-movej \
  --headless --source rgb --realtime --async-rgb --cycles 10
```

第二条将仿真图像交给独立线程。首帧在启动计时前取好，之后只消费已完成的观测。曝光间的关节姿态按理想保持模型恢复。观测超过 50 ms 或处理跨越下一帧时中止该轮。查看 `summary.json` 的 `age_max_ms`、`exposure_to_ready_ms_p50_p99_max` 和 `timing.response`，失败查看 `failure.json`。墙钟实验包括渲染开销，不能代表 D405 实测延迟。

独立的 `real-movej` 使用 [movej_real.yaml](config/movej_real.yaml) 和现有 ROS 视觉链，显式设置 MoveJ、200 Hz、10% 起始倍率。启动脚本和启动图均核对模式。手眼样本与 CameraInfo 不一致时禁止启动跟踪或停止当前跟踪。默认使用 `FrameMotion`，可在实机命令末尾加 `--predictor metric` 对照原预测器。切换只在启动时生效。参数、分段纠倾原因和对照结果见[实机验收记录](../../../docs/MoveJ实机验收.md)。实机操作和验收留给操作员。

实机 MoveJ 跟踪中，唯一锁定目标位姿无效时会撤销运动授权，持续发零速请求，由 Guard 限制减速度和加加速度。在原审批期限内获得有效新观测时需重新审批。超期后按参考和实测关节速度完成减速再请求保持。失联、状态异常、目标歧义及安全保护优先处理。默认不设额外 TCP 包围盒，启动前确认现场允许的运动范围和减速净空。详见[保持逻辑与验证](../../../docs/MoveJ实机验收.md#1122-视觉保持与-movej-减速)。

实机 MoveJ 短曝光跟踪启用 [局部搜索与全图复核](../../../docs/视觉感知延迟优化_20261222.md)。RViz 预览独立绘制，目标 30 Hz。运行目录中 `pnp_timing.jsonl` 按识别和预览分组，每 150 条汇总一次。详见[日志字段](PNP_FRONTEND.md#实机跟踪计时)。

### D405 曝光和增益

先停止跟踪并退出旧相机进程，再从仓库根目录启动彩色流。下面的示例请求 6 ms 曝光、增益 64。加 `--dry-run` 可只打印配置，不访问设备。

```bash
PIPERL_ROS_DOMAIN_ID=43 bash scripts/task/visual_servo/run_local.sh camera-pnp --exposure-ms 6 --gain 64
```

不传参数时使用自动曝光。设置 `--exposure-ms` 后关闭自动曝光，允许能换算为整数微秒的小数，例如 `4.5`。手动增益 `--gain` 为整数，默认为 64，需同时指定曝光。原有 `--exposure-2ms`、`--exposure-4ms`、`--short-exposure` 分别对应 2、4、8 ms，均可配合 `--gain`。每次手动启动的请求配置保存在 `outputs/tasks/visual_servo/camera_options/`，原配置文件保持不变。

取值范围与实际生效值受设备和当前档位影响。跟踪端每 150 帧打印曝光中位数和有效位姿数，实机日志 `pnp_frames.jsonl` 的 `exposure_us` 和 `gain` 可用于逐帧核对，详见[实机两轮对照](../../../docs/MoveJ实机验收.md#1138-和-1141-的跟踪卡顿)。

## MoveJ 200 Hz 理想位置执行

五维跟踪只要求工作点与法向对齐，工具绕 +Z 的角度自由优化。相机视野仍按板角点预测和复核，关节、制动和碰撞约束继续生效。滚转峰值保留在日志中。转动范围增大后，实机前须独立确认线缆余量。详见[自由滚转验证](../../../docs/视觉伺服任务进展与实时控制方案.md#自由滚转验证)。

`--sim-path combined|sweep` 切换轨迹。`--source camera` 为默认，使用当前精确相对位姿。`--source marker` 将同一工作点和法向按 200 Hz 送入鼠标适配器作对照，使用相同的视野约束。两者均保留板面显示。需要在 RViz 中拖动时运行[鼠标仿真入口](../servo_tracking/README.md#鼠标控制入口)。参见[整合验收](../../../docs/视觉伺服任务进展与实时控制方案.md#五维伺服整合验收)。

在仓库根目录运行以下离线仿真。板中心峰速可选 50～150 mm/s，默认 150。起步后执行两个完整的 `combined` 周期，`--cycles` 可调整周期数。加 `--baseline` 关闭半拍修正。

```bash
PIPERL_ROS_DOMAIN_ID=95 bash scripts/task/visual_servo/run_local.sh ideal-movej --target-speed-mm-s 150 --cycles 10
```

启动后自动打开原视觉伺服 RViz 面板。**黄色半透明机械臂**表示当前目标，原色机械臂表示同一仿真时刻执行后的关节位置。绿框标记板面，黄环中心表示沿板法向退回 150 mm 的目标工作点，蓝点表示实际 TCP。跟踪误差很小时，两台机械臂会接近重合。面板显示同帧位置和法向误差，终端给出完整验收结果。

仿真等 RViz 首次成功解算黄模后自动起步。点击“停止”暂停仿真时钟，“开启跟踪”继续。“重置目标”暂停并清除目标显示，继续后恢复。速度滑块只改变仿真时钟倍率，原始板速和 200 Hz 逻辑步长保持不变。完成后保留最终画面，关闭 RViz 退出。中途关闭会停止本次仿真。

复用 `SimTrackingDisplay` 和原视角。黄模逆解只用于绘制，不参与控制。显示端刷新时取最新一对关节反馈和板位姿，验收仍使用全部 5 ms 控制采样。理想模式没有 RGB 识别预览。使用独立 ROS 域，默认 95。加 `--headless` 可关闭窗口并取消墙钟等待。

要测本机能否赶上每拍 5 ms 截止时间，使用下方命令。改为 `--source marker` 可测程序化鼠标输入。窗口模式自动计时，测量时保持 100% 倍率。

```bash
PIPERL_ROS_DOMAIN_ID=95 bash scripts/task/visual_servo/run_local.sh ideal-movej \
  --headless --realtime --sim-path combined --source camera --target-speed-mm-s 150 --cycles 10
```

`summary.json` 的 `timing.cycle` 包含场景、目标、控制、命令检查与视野复核，`timing.response` 再包含唤醒推迟和前拍积压。旧版顶层 `over_5ms` 只统计 `control` 段。显式指定 `--realtime` 时，只要有一拍错过截止时间，返回码为 2。精度由 `meets_goal` 单独判定。未按墙钟调度时 `meets_5ms` 为空。详见[自由滚转与实时性复测](../../../docs/视觉伺服任务进展与实时控制方案.md#自由滚转验证)。

观测和关节位置每 5 ms 同步更新，使用精确相对位姿、模型孔口 TCP 与 150 mm 停距，无 RGB、ROS 控制栈、人工延迟、固件重规划和 CAN。运行结束后检查全程位置与法向误差上界，结果保存在 `outputs/tasks/visual_servo/ideal_200hz/`。详见[任务进展、验收结果和厂家答复](../../../docs/视觉伺服任务进展与实时控制方案.md)。

## 高速板跟踪对照

在独立 ROS 域运行，使用模型孔口中心、30 Hz RGB PnP、逐轴延迟和 150 mm 停距。以下命令均只运行仿真，同一时间启动一条。

```bash
# 原组合轨迹。峰速可在 50～150 mm/s 之间选择。
PIPERL_ROS_DOMAIN_ID=92 bash scripts/task/visual_servo/run_local.sh sim-pnp --executor movej --target-speed-mm-s 100 --sim-path combined

# 宽幅往返。将 movej 换成 mit 可运行原算法对照。
PIPERL_ROS_DOMAIN_ID=92 bash scripts/task/visual_servo/run_local.sh sim-pnp --executor movej --target-speed-mm-s 150 --sim-path sweep

# 两个周期的无界面复现，包含起步和换向
PIPERL_ROS_DOMAIN_ID=92 bash scripts/task/visual_servo/run_local.sh check-pnp --executor movej --cases combined sweep --sources rgb --speed-scale 1 --target-speed-mm-s 150 --cycles 2 --seed 1217
```

`--target-speed-mm-s` 设置板中心平移合速度的峰值。三个平移轴是同相起始的正弦曲线，峰值由各轴的振幅与频率求得。按同一倍率缩放六个分量的时间轴，保留空间路径。目标板有起步和换向，速度会变化。TCP 目标随板面法向转动，因此其峰速与板中心不同。两条路径见 [sim_trajectory.yaml](config/sim_trajectory.yaml)。

指定峰速时，交互仿真的机械臂初始倍率为 100%。MoveJ 高速仿真从曝光历史估计运动，对快速转弯采用较短的有效观测窗口，并按剩余加速度预算压低追赶修正。位置和法向仍由同一个 QP 求解，滚转优化保留。运动跟踪指令在 QP 中按各关节角速度限制，不再额外裁剪 TCP 速度和每拍速度变化。关节加速度和 Jerk、关节制动、观测有效期、碰撞和视野约束仍生效。配置里的 TCP 加速度仍用于预测和制动预算。MIT、实机和实景预演沿用原配置。

批量命令可加 `--baseline` 对照旧 MoveJ，或加 `--tcp-limits` 单独恢复 TCP 指令限幅。后者可配合 `--linear-acceleration-mps2 0.9` 做平动加速度对照。普通高速批次以原时间轴上的 3 mm 验收为退出条件，同时记录 1 mm 指标。启用下方运动预测实验时按 1 mm 验收。更改目标轨迹或控制参数时应重新比较。仿真执行器使用 ROS 关节轨迹控制器与逐轴延迟，无法验证真实固件的限速、跟随或换向特性。

### MoveJ 运动预测实验

仅在纯仿真中显式加 `--motion-preview`。默认入口和原有 `sweep` 命令不受影响。交互入口会单独生成本次的 12 rad/s²、180 rad/s³ 配置，批量测试在命令行指定两项值。运动预测与高加速度组合尚未通过 150 mm/s 的全程 1 mm 验收。

```bash
# RViz 观察，模型孔口 TCP
PIPERL_ROS_DOMAIN_ID=92 bash scripts/task/visual_servo/run_local.sh sim-pnp \
  --executor movej --target-speed-mm-s 150 --sim-path combined --motion-preview

# 独立 FK 评分，三个噪声种子，包含起步
PIPERL_ROS_DOMAIN_ID=94 bash scripts/task/visual_servo/run_local.sh check-pnp \
  --executor movej --sources rgb --cases combined --target-speed-mm-s 150 \
  --cycles 2 --seed 1217 --repeats 3 --joint-acceleration 12 --joint-jerk 180 --motion-preview
```

预测器只使用已观测的板中心和停距向量，按曝光时间做正则化核回归。在预计执行时刻同时计算工作点、法向及其速度，结合已发出的关节速度对应的 TCP 位移做反馈。响应时间取 60 ms，法向增益取 8，联合 QP 的倾斜权重取 0.12 m/rad。保留滚转优化、Guard、碰撞和关节约束。历史过短、近期位移不足或观测不再新鲜时停用新预测，原来的过期和制动处理继续生效。算法不接收场景时钟或未来轨迹。

带 `--motion-preview` 的批次检查 `pass_1mm`，任一用例未通过即返回非零。单独排查图像等待时，可在 RGB 批次加 `--replay-trim-ms 45`，最多扣除 45 ms 模拟等待，保留渲染、识别和执行延迟。该对照不能代替原时延验收。

### 关节角加速度对照

无界面 `check-pnp` 可将关节角加速度和 Jerk 写入本次仿真的独立配置。两项单位分别为 rad/s²、rad/s³。省略参数时沿用项目配置。每次运行核对实际加载值，记录在批次的 `summary.json` 和会话的 `configuration.json`。示例只测仿真，不改变 SDK、控制器或共享配置。

```bash
PIPERL_ROS_DOMAIN_ID=94 bash scripts/task/visual_servo/run_local.sh check-pnp \
  --executor movej --sources rgb --cases combined --speed-scale 1 \
  --target-speed-mm-s 150 --cycles 2 --seed 1217 \
  --joint-acceleration 12 --joint-jerk 45
```

单独改变角加速度时固定 Jerk，比较 `acceleration_limited_fraction`、位置峰值、法向峰值及是否制动。控制链中的制动前瞻也使用角加速度与 Jerk 的比值，调高角加速度不保证误差单调降低。

## MoveJ 和 MIT 仿真对照

使用 `--executor movej` 选择连续关节位置跟踪。省略参数或指定 `--executor mit` 保留原 MIT 对照。任务不会在运行时切换这两种模式。以下命令只启动模拟机械臂，不连接 CAN。运行前先退出同域旧仿真。

```bash
# 交互演示，控制倍率 10%，目标速度为原速的 15%
PIPERL_ROS_DOMAIN_ID=92 bash scripts/task/visual_servo/run_local.sh sim-pnp-slow \
  --executor movej

# 无界面六项验收，分别保存两次批量结果
PIPERL_ROS_DOMAIN_ID=92 bash scripts/task/visual_servo/run_local.sh check-pnp \
  --executor movej --sources rgb --cases combined translate reversal tilt micro still \
  --speed-scale 0.1 --target-rate 0.15 --seed 1217
PIPERL_ROS_DOMAIN_ID=94 bash scripts/task/visual_servo/run_local.sh check-pnp \
  --executor mit --sources rgb --cases combined translate reversal tilt micro still \
  --speed-scale 0.1 --target-rate 0.15 --seed 1217
```

纯仿真直接使用模型前端孔口中心，法兰系坐标为 (0, −60, 82) mm，工具 +Z 沿孔口轴线。D405 外壳前表面中心近似虚拟光心，光轴沿外壳 +Z。渲染、控制和验收从同一份 URDF 取几何信息，不读取手眼目录或实测 TCP 档案。

两种执行方式共用曝光时间对齐、目标预测、位置与法向统一 QP、滚转优化、连接件避碰、速度滤波及加速度和 Jerk 约束。MoveJ 保留高精度关节积分状态，按 SDK 的 0.001° 网格量化输出，限位处向内取整。速度只用于内部预测、约束和制动。仿真记录 `control/movej_reference` 的位置和空速度，MIT 记录 `control/mit_reference` 的位置与速度。参见 [Guard](../servo_tracking/guard.py) 和 [批处理验收](../../../tests/visual_pnp_batch.py)。

仿真共用 ROS 关节轨迹控制器和逐轴延迟模型。每次更新用最新位置目标替换上个目标。没有模拟 MoveJ 固件内部重规划或 MIT 力矩环。批处理可增加 `--movej-lag-ms 20` 让 MoveJ 反馈额外延迟 20 ms，仅作压力测试。结果位于 `outputs/tasks/visual_servo/pnp/<时间>/summary.json`。查看 `probe_position_max_mm`、`probe_angle_max_deg`、`pass_1mm` 和会话中的 `execution_endpoint.jsonl`。原速对照改用 `--speed-scale 0.5 --target-rate 1`，单独记录。

完整 ROS 入口显式选 `--executor movej` 后可加 `--movej-rate-hz 200`，将后端和 Servo 发布周期设为 5 ms，不改变相机帧率、实机加速度或控制器固件。未指定时沿用伺服配置的 100 Hz。仅以离线假驱动测试过此选项，实际命令间隔需实测。

**实机尚未验收。** MoveJ 实机分支要求 `fast_mode=false`，运动前必须确认 CAN MoveJ。示教结束仍停留在 `ctrl_mode=2`、`teach_status=2` 时，按[示教后接管与面板使能](../../../docs/MoveJ实机验收.md#示教后接管与面板使能)处理。任务不自动使能、不从 MIT 接管。运行中通过 `control/joint_states` 传递六轴位置。继续保留原有反馈时效、跟随偏差、限位、预测制动、碰撞及停止检查。实机跟随延迟、制动距离、失联保持以及运动中的目标替换仍需独立验证。以下旧章节中的 MIT 接管和恢复说明仅适用于 MIT。

## 60 mm 单码 RGB PnP

**采集丢码样本，只开一个终端。** 先退出原相机、仿真和实机任务，保持机械臂与相机静止。新命令自行打开 D405 和实时彩色窗口，不需要另开 RViz。看到完整黑框和白边后，点击「开始采集」或按空格。按中文倒计时只移动手中的板子。20 秒后自动保存并退出，Esc 提前结束。详见[操作步骤、逐帧诊断与回放](PNP_FRONTEND.md)。

```bash
cd /home/lzc/ROS2_Workspace/PiperL_Robot
PIPERL_ROS_DOMAIN_ID=43 bash scripts/task/visual_servo/run_local.sh record-pnp
```

**2026-12-16，实机仍暂停验收。** [时钟跳变会影响哪些环节](LATENCY.md#为什么单调计时仍会受系统跳时影响) · [单码实验和人工验收步骤](PNP.md) · [各轴误差与逐时刻曲线](../../../outputs/tasks/visual_servo/pnp_20261216/index.html)。只想看效果时在仓库根目录任选一条，进入 RViz 后点击“开启跟踪”。两条都是纯仿真。

```bash
# 10% 控制倍率，目标原速的 15%，完整组合路径约 53.33 秒
PIPERL_ROS_DOMAIN_ID=92 bash scripts/task/visual_servo/run_local.sh sim-pnp-slow

# 50% 控制倍率，目标原速，同一组合路径 8 秒
PIPERL_ROS_DOMAIN_ID=92 bash scripts/task/visual_servo/run_local.sh sim-pnp
```

**慢速组和原速组分开验收。** [慢速六项](PNP.md#当前结果)在种子 1217 的同一批次全部通过。该批折线平移峰值 0.745 mm，组合 0.372 mm。默认种子 1213 的复测中，往返达到 0.986 mm，静止和倾斜在跳时后中断。两批合计通过 10/12。相同倍率下的四项附加轨迹也通过。双倍扰动加随机丢帧时，组合一次超过 1 mm。[RViz 同帧核对和压力对照](PNP.md#丢帧执行和显示验证)独立列出。

只把目标速度提至 20% 时，折线平移曾达到 1.084 mm。控制和目标均为 20% 时，六项分批通过，折线峰值最高 0.892 mm，关节参考 Jerk 较高。[倍率对照](PNP.md#折线平移的三组对照)保留了每次独立运行数据。原速组保留 50% 控制倍率、原路径和 8 秒计分。首轮六项通过四项，折线平移 4.048 mm、组合 1.232 mm。仅把机械臂倍率降至 10% 并让目标继续按原速运动，早期测试的组合峰值为 45.751 mm。

仿真只画一张 `DICT_ARUCO_ORIGINAL` 码，黑框外边长 60 mm。从模型孔口中心沿工具 +Z 量取 150 mm 停距。实机候选初始倍率仍为 10%。两者按同一套 RGB 角点、位姿估计、速度前馈、三维位置与二维法向联合 QP 和自由滚转优化运行。手眼标定时的标记尺寸只属于标定会话。

| 用途 | RGB 单码 PnP | 原 RGB-D 对照 |
| --- | --- | --- |
| 实机特性仿真 | `sim-pnp-slow` 或 `sim-pnp` | `sim-realistic` |
| 单终端采集 | `record-pnp` | — |
| 相机 | `camera-pnp` | `camera` |
| 只读识别 | `observe-pnp` | 见下文通用预览 |
| 操作者手动验收 | [`real-pnp`](PNP.md#p7-人工验收) | `real` 或 `real-low-latency` |

上表均为 [run_local.sh](run_local.sh) 子命令。原 `real` 入口仍用深度估计。请勿混用相机入口，切换前先停止原任务和相机。

## RGB-D 对照的 3 mm 仿真验收与性能参数

**12 月 16 日第二轮**的[执行预测与增益复现命令](LATENCY.md#复现候选)仅用于仿真。静止和微动达到 3 mm 门槛，动态组未通过，压力组峰值退化。默认入口不加载该候选。实机统一 QP 使用最新一帧图像队列，每 150 帧记录采集配对和处理耗时。

**12 月 16 日延迟对照**见[厂家报告、分段实测与滤波实验](LATENCY.md)。实机 `real` 保留原滑动平均，使用光学射线缓存和新增分段诊断。独立的 `real-low-latency` 使用有界加速度和 Jerk 滤波器，尚未实机验收。10% 仿真走停误差有退化，原有实机暂停说明继续适用。常规 `sim-realistic` 启用新滤波，但有额外的仿真估计器。与实机配置对照请用下文批量仿真命令加 `--native-estimator --filter bounded`，旧版用 `--native-estimator --filter boxcar`。

**2026-12-14 关节参考更新。** 常规仿真与实机共用 [关节配置](../servo_tracking/config/config.yaml)。100% 时 J1–J6 速度上限依次为 180、195、180、225、225、225 °/s。实机初始 10% 时依次为 18、19.5、18、22.5、22.5、22.5 °/s。视觉 QP 与 MIT Guard 的关节加速度上限为 3 rad/s²，不随该倍率缩放。该值来自厂家所述上位机默认设置，尚未验证带载持续能力。

[原 MIT 滑动平均滤波器](../servo_tracking/joint_velocity.py)先逐轴限制速度变化，再对最近 `2 × 加速度上限 / Jerk 上限` 秒的分段线性速度按时间积分取均值。Jerk 仍为 45 rad/s³，窗口从 66.7 增至 133.3 ms，滑动平均本身的低频群延迟从 33.3 增至 66.7 ms。实机执行预测仍为 65 ms。新滤波器的动态仿真辨识中位数约为 55 ms，实机仍待手动验证。历史 A–H 脚本固定使用原始 2.4 rad/s 和 1.5 rad/s² 基线，不能用其结果直接代表新默认配置。

[12 月 14 日 A–H 速度和加速度消融](LIMITS_ABLATION.md)包含七工况误差、关节平滑性、滤波时延及复现命令。所有倍率仅用于仿真。

**当前实机特性仿真尚未全项通过。** [本轮实测、时延预算与消融结果](P0_P7.md) · [可直接转给厂家的参数确认单](VENDOR_PARAMETERS.md)。实机验收由操作者手动进行。

本轮方法保留三维位置、二维法向和自由滚转的联合关节 QP。新的方形轮廓辅助估计、静动切换与关节制动前瞻仅在实机特性仿真中启用。运行原有的 `run_local.sh real` 不会加载这些实验功能。以下是无界面、无实机的完整七组验收命令，使用独立域 94。全部通过才返回 0，结果保存在 `outputs/tasks/visual_servo/s2r/<批次>/summary.json`。

```bash
cd /home/lzc/ROS2_Workspace/PiperL_Robot
PIPERL_ROS_DOMAIN_ID=94 bash scripts/piperl/run.sh env \
  RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT \
  FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/scripts/task/visual_servo/config/local_rgbd.xml" \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 \
  python -m tests.visual_s2r --limit-mm 3 --cases combined tilt reversal translate micro still stress
```

## D405 实机预测跟踪

**2026-12-13 19:07 急停后暂停实机验收。** 先排查主机反复跳时和急停后的关节位移。不要仅凭等待一段时间或重启程序恢复测试。以下启动说明供排除故障后使用。

### 默认实机入口（D405 + ArUco + 标定工具 TCP）

需要使用速度前馈和自由滚转优化时，直接使用下面的两个终端。每个终端先进入仓库根目录。域号 43 只用于 ROS 通信。手眼目录指定相机外参，TCP 档案指定工具工作点。

下列命令使用 [combined_qp_real.yaml](config/combined_qp_real.yaml)。旧的 `combined_follow.yaml` 保留分层逆解。仿真专用的 `combined_qp_sim.yaml` 含模拟输入选项，不能用于实机。

先退出旧相机、同一域的仿真、手柄和其他占用 CAN 的控制栈。清空工作区，保证物理急停可用，按[控制面板说明](../../tools/control_panel/README.md)核对使能、支撑和静止反馈。任务不自动使能或回零。命令沿用 12 月 12 日 20:42 的手眼与工作 TCP，若安装角或工具发生变化，请换用匹配的标定档案。

两个终端使用相同域号。新脚本仅为本机启动的进程设置 Fast DDS 共享内存，不使用网络传输。两端都要用新脚本，不能复用先前以不同通信设置启动的相机。其他电脑上的 ROS 节点无法通过此配置参与测试。原有通用启动入口保留。

**终端 1 · 启动 D405 原生 RGB-D，保持运行**

```bash
cd /home/lzc/ROS2_Workspace/PiperL_Robot
PIPERL_ROS_DOMAIN_ID=43 bash scripts/task/visual_servo/run_local.sh camera
```

**终端 2 · 相机就绪后启动视觉伺服与 RViz**

```bash
cd /home/lzc/ROS2_Workspace/PiperL_Robot
PIPERL_ROS_DOMAIN_ID=43 bash scripts/task/visual_servo/run_local.sh real \
  --handeye-dir scripts/tools/handeye_calibration/results/20261206_210625_540379 \
  --tcp-file scripts/tools/tcp_calibration/results/cam_connector_002/20261204_112604_757246_b61085/profile.yaml
```

### 命令默认启用了什么

[本机脚本](run_local.sh) 的 `real` 分支自动传入 `--mode real --effector-type d405_connector --velocity-servo --predictive --record-trial` 和 [实机配置](config/combined_qp_real.yaml)。无需再加前馈或零空间开关。实机配置通过 `qp_common: true` 继承 [共享参数](config/control_common.yaml)。直接执行下文通用入口的 `run.py --mode real` 会使用不同的默认参数。


| 功能               | 默认行为                                                                                                                         | 退出后核对 `control_ticks.jsonl`                                                                 |
| -------------------- | ---------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------- |
| 速度前馈           | 曝光预测与 P 反馈，前馈增益 0.98，线速度前馈上限 120 mm/s。`workpoint_feedforward: false` 关闭另一条估计路径，当前路径仍计算前馈 | `feedforward_state` 为 `active` 时检查 `linear_feedforward_mps` 的模长。静止或估计不足时允许为零 |
| 位置和姿态联合控制 | 统一 QP 同时跟踪三维位置和二维工具轴方向，允许绕工具轴自由滚转                                                                   | `task_priority.solver` 为 `joint_qp`，查看 `task_priority.state` 和 `task_priority.reason`       |
| 零空间滚转优化     | `roll_relief: true`，满足条件时向同一个 QP 提交滚转偏好                                                                          | `roll_relief_state=active` 表示提出调整，`clear` 表示无需调整。滚转角变化本身不能证明优化器介入  |

### 启动核对与停止

1. 确认终端显示 `real · joint_qp`，RViz 速度为 **10%**（TCP 线速度上限 30 mm/s）。先确认目标 ID、法向和 150 mm 停距对应的目标位姿可达，板面保持静止，再点“开启跟踪”。首轮只做静止接近、停止保持与退出，留出制动空间。出现下沉、异常运动或保护时中止试验，按现场急停流程处理。
2. 脚本传入 `--velocity-servo --predictive --record-trial`。要求 D405、有效标定、RViz、反馈来源和连接件碰撞模型。使用实测 TCP，工具 +Z 对齐板法向，允许自由滚转。原生深度拟合与相机曝光时间同步保持开启。QP 在法向有效的连续跟踪周期工作，首次接近、丢失、停止和保护仍走各自的控制分支。
3. 保持板静止，确认接近后不再走停。停止跟踪后在现场监护下观察保持至少 20 s，覆盖原故障出现时间。核对实际关节反馈、终端和退出后的 `stack.log`、`cleanup.json`。记录 `MIT 静止保持补发次数` 及任何故障，清理完成不能证明保持正常。通过后才考虑 10% 小幅横移，随后单独测试换向。

### 离线检查最近一次实机记录

1. 停止并退出任务后，核对 `outputs/tasks/visual_servo/<会话>/configuration.json` 的 `joint_solver=joint_qp`、`controller=ExposureController`、`connector_avoidance=true` 和 `dynamic_view=true`。逐周期查看 `control_ticks.jsonl` 里的 `task_priority.solver`、`state`、`reason`、`roll_relief_state` 与 `stop_servo_code`。下面的 `qp_ticks` 统计实际 QP 调用记录，`qp_brakes` 统计制动回退。手持板的曝光对齐误差含视觉估计误差，不能替代独立真值。
2. `zero_feedback_far_ticks` 统计距已批准目标超过 10 mm、反馈权重与关节请求同时为零的运行周期，`zero_feedback_far_events` 统计连续段。结合 `qp_proactive_ticks`、`qp_conflict_joints` 和逐周期的 `task_priority.bounds` 判断是否提前减速、是否出现约束无交集。零回退不代表目标可达。

```bash
session=$(ls -dt outputs/tasks/visual_servo/*_real_d43_* | head -n 1)
bash scripts/piperl/run.sh python -m scripts.task.visual_servo.combined_report "$session"
```

以下命令只读取最近一次域 43 实机会话。比较多次测试时，将 `session` 改为对应目录。

```bash
session=$(ls -dt outputs/tasks/visual_servo/*_real_d43_* | head -n 1)
python3 - "$session" <<'PYTHON'
import json, math, sys
from collections import Counter
from pathlib import Path

session = Path(sys.argv[1])
cfg = json.loads((session / 'configuration.json').read_text())
print(session, cfg['controller'], cfg['joint_solver'], cfg['work_tcp_file'])
states, roll = Counter(), Counter()
nonzero = 0
with (session / 'control_ticks.jsonl').open() as ticks:
    for line in ticks:
        row = json.loads(line)
        if (row.get('task_priority') or {}).get('solver') != 'joint_qp':
            continue
        states[row.get('feedforward_state')] += 1
        roll[row.get('roll_relief_state')] += 1
        nonzero += math.hypot(*(row.get('linear_feedforward_mps') or [])) > 1e-6
print('QP 周期', sum(states.values()), '非零线速度前馈', nonzero)
print('前馈状态', dict(states), '滚转优化状态', dict(roll))
PYTHON
```

### 时钟故障背景与复测注意事项

**2026-12-16 仿真反复遇到时钟异常。** 早期批次三次跟踪分别在时钟偏移变化 +444.8、+484.3 和 −477.1 ms 后因反馈超时或时间戳倒退停止。随后还记录到约 1.708 s 的回跳。实机入口的预检也识别出近期跳时。参见[时钟与停止事件对照](PNP.md#主机跳时与中断)。即使系统显示已同步，也要先排查校时路径及急停后关节位移。

会话 `20261213_190606_real_d43_2413589` 中，系统日志的实时时钟与单调时钟之差在 19:07:11 增加 457.794 ms。Guard 于 19:07:11.834 报关节反馈超时，驱动随后报控制许可失效并调用阻尼急停。看门狗当时距上一条已接受的命令仅 7.6 ms。Guard 和 SDK 都会拒绝源时间年龄超过 250 ms 的反馈。系统时间跳变足以造成两处拒绝，现有日志不能独立证明 CAN 断流，也不能确认急停后关节位移的原因。

实机入口只检查本次启动。历史跳时日志保留供排障，不参与放行，无需清日志或等待 30 分钟。每次[预检](LATENCY.md#为什么单调计时仍会受系统跳时影响)采样约 3 秒，前后须确认系统时钟同步，系统时间与单调时间的偏移波动须小于 50 ms。无法可靠采样也会中止。进入任务后、点击跟踪前仍会对照启动时的时钟偏移，异常时锁定本次会话。反馈时限、Guard 和急停保持不变。

可只读运行 `journalctl -b -u systemd-resolved --grep='Clock change detected' -n 16 --no-pager` 核对跳时记录。结合时间同步服务的日志排查校时来源。新故障信息分别记录单调时钟接收间隔、反馈源时间年龄，以及 MIT 驱动两种时钟的增量差。不要通过延长超时或重写旧反馈时间来规避急停。

**2026-12-13 复测版**　实机统一 QP 增加静止板判断和腕部对齐停滞保持。[回放数据与验收步骤](QP_SIM.md#静止板与腕部对齐停滞)。本次变更尚待人工实机验收。先检查静止保持和退出，出现保护锁定、下沉或异常运动就中止。若提示“当前腕部构型对齐停滞”，请等机械臂停稳，移板至此前能对齐的位置。若仍受限，停止跟踪后重新选择起始姿态。程序不会自动切换腕部逆解构型。

如需复测旧分层算法，退出任务后在第二条命令末尾追加 `--config scripts/task/visual_servo/config/combined_follow.yaml`。旧配置初始倍率为 50%，开启前手动调整到相同倍率。务必保留同一手眼、TCP、相机和日志设置。

## 最新图像仿真与关节约束求解

### 带实机记录扰动的纯仿真

在项目根目录运行。先退出同一域的其他仿真，保留默认 ArUco，选择 100 号板后点击“开启跟踪”。不启动相机或硬件驱动。

```bash
PIPERL_ROS_DOMAIN_ID=92 bash scripts/task/visual_servo/run_local.sh sim-realistic
```

[实机特性配置](config/sim_realistic.yaml) 使用模型孔口 TCP、30 Hz 图像、实测观测残差和六轴附加延迟，默认倍率 50%。`depth_trend` 和 `square_motion` 为仿真候选。对照理想模型时把命令中的 `sim-realistic` 换成 `sim`。两者共用同一工具几何，时延与静止处理有差异。此项测试不代表实机通过 1 mm 验收。见[数据来源](QP_SIM.md#实机特性回放)与[本轮复测](P0_P7.md)。候选在静止、快速换向和复合运动中的效果不同，不能作为实机放行依据。

### 理想图像仿真

2026-12-12 更新了仿真图像传输、丢帧后的法向估计、换向前馈和过载时的制动。仿真与实机共用 QP，分别选择模拟或真实图像。**P8 全工况验收尚未通过。** 以下命令在仓库根目录运行，保留 RViz 和相机预览。

```bash
cd /home/lzc/ROS2_Workspace/PiperL_Robot
PIPERL_ROS_DOMAIN_ID=92 bash scripts/piperl/run.sh python scripts/task/visual_servo/run.py \
  --mode sim --sim-input image --effector-type d405_connector \
  --velocity-servo --predictive --record-trial \
  --config scripts/task/visual_servo/config/combined_qp_sim.yaml
```

**工具口和零位已与 `servo_tracking` 对齐。** 上面的纯仿真命令请省略旧的 `--tcp-file`。D405 默认采用模型前端圆孔中心，在法兰系为 (0, −60, 82) mm。工具 +Z 沿吸口轴线。准备位保留 J1–J5，J6 为 0°。六轴全零时连接杆向上。实机和实景预演继续使用各自的标定参数。

点击“开启跟踪”。要复现自动测试，选择位于场景原点的 100 号板，保持 50% 倍率。其他目标仍可选。默认轨迹下，每次启动进程后首次进入 running，仿真板静止 0.6 s，再从原轨迹起点开始完整演示。在同一进程停止再开启时，板的时钟继续运行。横向、纵向和深度方向振幅分别为 36、28、12 mm，绕三轴的振幅分别为 12°、7°、25°。TCP 跟随板中心沿法线偏移 150 mm 的工作点，工具 +Z 对齐法线，允许自身滚转。板面绕法线旋转 25° 不要求腕部同步转 25°。

**自定义虚拟板轨迹**　编辑 [sim_trajectory.yaml](config/sim_trajectory.yaml) 顶部的 `active`，重启上面的命令即可。可选 `combined`（默认八字）、`circle`（圆）、`translate`（匀速、停顿和换向）、`still`、`micro`、`tilt`、`reversal` 和 `legacy`。首次启动延时由 `start_delay_s` 控制，仅在任务启用 `sim_start_after_ready` 时生效。

例如，把下面的 `ellipse` 加到 `profiles` 下，与 `combined` 同级，再把顶部改为 `active: ellipse`。该轨迹从原点出发，沿 X、Y 半轴分别为 30、15 mm 的椭圆运动，同时绕 X 轴摆动 ±5°。

```yaml
  ellipse:
    ramp_s: 1
    sine:
      x:  [30, 0.25]
      y:  [15, 0.25, 90, -15]
      rx: [5, 0.25]
```

- 每轴依次填写振幅、频率 Hz、初相位（度）、固定偏移。后两项默认 0。平移用 mm，姿态用度。参考轴取初始 TCP，板中心相对初始观察点平移。默认按内旋 XYZ 计算姿态。
- 自定义折线或停顿可复制 `translate`，每行填写 `[秒, x, y, z, rx, ry, rz]`，相邻行逐列线性插值。`loop: false` 到终点后保持。起点偏移或姿态过大可能让板离开视野。
- 外部连续波和手动位姿沿用原有优先级。自动演示时，任务中显式指定的 `sim_scenario` 优先；否则 `sim_dynamic_board: true` 使用 `active`，未开启时使用 `legacy`。实机不使用虚拟板。独立的 `--trial-trajectory` 试验不受此文件控制。
- `tests/visual_demo.py` 会保存所选轨迹参数。其 `--cycles` 沿用每单位 8 秒的评估窗口，自定义周期时按所需时长选择窗口。

默认以 30 Hz 生成 640×480 图像，在相机进程内直接运行所选的像素检测和深度拟合。图像预览直接发布给 RViz。无需指定 DDS 共享内存配置。仿真相机相对工具口的位姿由模型给出。无需打开实体相机或使能机械臂。请在独立 Domain 内串行测试。若要在相同场景比较原预测控制，换用 `config/combined_follow.yaml`。其旧启动时刻也会恢复。详见[消融结果、重复测试与验收限制](QP_SIM.md)。

当前工具口版本在默认动态板上各测 16 s。50% 倍率位置误差 P95 为 0.487 mm，峰值 1.654 mm。100% 倍率 P95 为 0.428 mm，峰值 0.996 mm。两轮均无 Servo 保护，仍未满足多轮全程 1 mm 判据。此前的对照测试使用不同的 TCP 和 J6 零位，不能直接作为当前工具口版本的验收结果。

**统一对照轨迹**　`run_local.sh sim` 和 `run_local.sh sim-realistic` 均读取同一个 `active`、`start_delay_s` 和 `profiles`。批量测试的 ideal、delay、baseline、combined 和 stress 默认跟随 active。这里的 combined 代表开启候选算法的测试组。其余五个专项组默认使用同名轨迹。传入 `--scenario` 可让所有指定组使用同一条 YAML 路径，包括自行新增的名称，不修改配置文件。

```bash
PIPERL_ROS_DOMAIN_ID=94 bash scripts/piperl/run.sh env \
  RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT \
  FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/scripts/task/visual_servo/config/local_rgbd.xml" \
  python -m tests.visual_s2r --cases ideal baseline combined --scenario circle
```

**实机特性仿真 3 mm 验收** 仅在独立仿真域 94 串行执行。保留当前噪声回放、响应延迟、50% 倍率和原始保护。默认复合组与压力组读取 YAML 的 active，复现本轮时应为 combined。

```bash
PIPERL_ROS_DOMAIN_ID=94 bash scripts/piperl/run.sh env \
  RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT \
  FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/scripts/task/visual_servo/config/local_rgbd.xml" \
  LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2 \
  python -m tests.visual_s2r --cases still micro translate reversal tilt combined stress --limit-mm 3
```

每组在批次目录的 `summary.json` 写入 `pass_3mm`。要求全程位置峰值、P95、RMS 和适用的换向超调或静止离散度均不超过 3 mm，法向峰值不超过 2°，并检查覆盖、保护、求解回退、限位、滚转与耗时。失败返回非零。省略 `--limit-mm` 仍按原 1 mm 标准判断。附加的 `exposure_errors` 在曝光时刻比较原始工作点、控制目标和 TCP 与场景真值，只作诊断，不平移曲线，也不参与控制。实验进展见 [QP_SIM](QP_SIM.md)。

单次计分窗口为 8 s，较长的关键帧轨迹自动延至最后一帧。`--cycles` 乘以该窗口长度，不保证是任意正弦频率的整周期。每组记录 `demo_reference.json` 中的实际轨迹名、参数和时长。已保存的参考不会随之后的 YAML 修改而变化。评分使用独立轨迹真值。若比较组运行期间更改 YAML，应重新启动整组对照。

### 用黄色模型判断跟踪效果

启动上面的图像仿真，点击“开启跟踪”。默认拉近视角并隐藏绿色可达范围，仍能在“显示与诊断”中打开。当前工作区已重新编译。其他已构建的工作区首次同步新增消息和 RViz 插件后，在仓库根目录运行一次 `bash scripts/piperl/build.sh` 并重启任务。

- **黄色机械臂**显示仿真板在最新收到的反馈时间戳对应的目标。黄环中心是目标工作点。绿色框标出选中板，绿线表示停距。
- **原色机械臂**使用这一帧的实际仿真关节角。蓝点是反馈 TCP，蓝箭头是工具 +Z。面板的“同帧位置误差”和“同帧法向误差”来自同一对数据，保留完整的时间序列时请用下面的复核命令。
- 只要求 TCP 位置与法向对齐，允许滚转。请看蓝点和黄环中心的距离，以及蓝箭头与板法向的夹角。不同连杆不必完全重合。默认工作点与独立姿态球仿真的前端孔心一致。
- 未锁定、观测中断或目标失效时不沿用旧黄模。若当前目标没有找到精确的显示逆解，保留黄环并标明原因。黄模仅供比较，不代表轨迹已通过运动审批。

仿真相机仍以 30 Hz 在同一进程中渲染图像、检测和拟合深度。RViz 单独刷新三维画面，使用原始网格。若检测到 Mesa 软件渲染，启动脚本仅为 RViz 设置软件渲染环境。画面刷新频率不能用来估计控制周期。见 [RViz 视图](../../../outputs/generated_images/visual_servo_rviz_pair_20261212.png) 和 [同帧复核结果](QP_SIM.md#如何判读画面)。

### 如何复核刚才的仿真

在同一项目目录下，退出手动仿真后可用下列命令检查最近一次 Domain 92 会话。若跑过多个任务，按实际日志目录替换 `"$session"`。

```bash
session=$(ls -dt outputs/tasks/visual_servo/*_sim_d92_* | head -n 1)
bash scripts/piperl/run.sh python -m scripts.task.visual_servo.combined_report "$session"
```

`position_p95_mm` 和 `position_max_mm` 比较曝光时刻的 TCP 与当帧深度观测构成的工作点。`observation_gaps_over_100ms` 统计同一轮、同一板号内超过 100 ms 的有效观测空档。`exposure_to_command_max_ms` 对应同一目标版本首次发出非零指令的最大延迟。没有有效法向时不输出位置分数。该报告不覆盖观测缺失时段。需要全程峰值时，按 [QP_SIM.md](QP_SIM.md) 的 `tests.visual_demo` 命令复测，使用独立仿真轨迹和反馈 FK 评分。

## 旧预测配置对照仿真

以下命令使用原分层逆解、模拟 RGB-D 图像、板子平移及倾斜和 D405 偏置 TCP，保留 RViz。与实机任务分开运行。

```bash
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh python scripts/task/visual_servo/run.py \
  --mode sim --sim-input image --effector-type d405_connector --velocity-servo --predictive \
  --config scripts/task/visual_servo/config/combined_follow.yaml --record-trial
```

连续目标模式下，在曝光时间上拟合工作点 `p = center − distance × normal`，自适应选择局部曲率估计。往返运动有足够历史后拟合频率、方向、幅值及偏置，最近三帧留作检验，失配回到局部估计。法向角速度和角加速度由同一工作点方向求得。目标突变或超时重建估计，前馈只使用审批版本对应的样本。跳变重置不会替代上游异常目标检查。

平移加速度预算先分配给目标运动，再缩放速度误差修正。沿各分量的相对接近速度分别制动，关节可行性统一求解。法向模式仍以 0° 为目标。有视野模型时，若未触发关节协调变速且法向纠偏需求达到 3°/s，分层求解后的法向误差预计会增大 0.2° 以上且超过 1°，按观察距离把法向速度残差换算为线速度，允许在同一组关节边界内牺牲部分平移以减轻偏转。只有预测法向偏差减小且自转速率不增加时才采用这一步。`normal_reserve_ticks` 记录介入次数。仅在相机视野、关节余量和当前帧可信条件允许时使用 `roll_relief`，若视野受限会重新求解并复查。旧配置 `workpoint_feedforward: true` 不与本实验叠加。

逐周期记录在 `control_ticks.jsonl`，含求解器状态、滚转、加速度受限、前馈、视野及关节缩放。复测方法和离线分析见 [联合验收清单](TRIAL_V3.md)。

## 快速测试 · MIT 跟踪与位置保持

加上 `--velocity-servo` 后，连续跟踪和正常停止均使用 MIT。Guard 从实测关节角起步，生成连续的位置与速度参考。停止时驱动平滑减速，随后以固定位置和零目标速度持续保持。视觉任务的 [MIT 配置](config/control_velocity.yaml) 当前六轴试验值为 kp=10、kd=0.8。厂家示例仅覆盖 J6；这组参数尚未完成六轴实机验证。以下命令用于仿真。

**交互仿真**使用模拟 RGB-D 和模型前端圆孔 TCP，无需启动 D405。

```bash
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh python scripts/task/visual_servo/run.py \
  --mode sim --sim-input image --effector-type d405_connector --velocity-servo
```

要观察零空间避限，在上面的交互仿真命令末尾追加 `--config scripts/task/visual_servo/config/combined_follow.yaml --record-trial`。选择 ArUco 100，点击“开启跟踪”。模拟板在 1 秒内平滑加速，随后每 8 秒重复一次，沿初始工具 XYZ 轴分别摆动 ±36、±28、±12 mm，绕 XYZ 轴分别转动 ±12°、±7°、±25°。打开“显示与诊断”，实际施加二次调整时状态显示“零空间避限中”。也可查看 `control_ticks.jsonl` 中的 `roll_relief_state`。将联合配置的 `sim_dynamic_board` 设为 `false` 可恢复慢速演示。外部发布的 `sim/board_offset` 优先于自动演示。

**自动测量动态误差**。以下命令自行启动仿真并运行四个周期。

```bash
PIPERL_ROS_DOMAIN_ID=92 bash scripts/piperl/run.sh python -m tests.visual_combined_follow --velocity-servo --input image
```

[移动目标跟踪 v3 执行清单](TRIAL_V3.md) 包含无视觉基线、D405 闭环与静态四板回归的运行命令和判定标准。

实时跟踪手持棋盘格或 ArUco 码，使目标中心始终位于 **TCP +Z 正前方** `distance_m` 处并自动纠倾（TCP +Z 持续对准经过滤波的板面法线，目标夹角为 0°，板面内滚转不带动腕部滚转）。

默认任务配置使用 250 mm 工作距离。联合试验配置使用 150 mm 工作距离。DirectPBVS 联合试验使用中心 α–β 速度估计和最多 100 ms 的曝光年龄补偿。静止中心速度归零。法向仅参与经过滤波和限速的几何目标，工作点速度前馈关闭。

## 可选速度控制

在原启动命令末尾加 `--velocity-servo`，可选择视觉任务的 MIT 速度预设。视觉后端对已批准的工作 TCP 目标估计平动和角速度，按反馈位姿纠偏。法向跟踪沿用配置中的深度滤波、朝向速率和视野约束。冻结目标关闭速度前馈。Guard 在输出端限制关节 jerk。生效参数见该次日志的 `control.yaml`。

MIT 的默认平移前馈在基座系中组合原始板中心与经过限速的 TCP 偏移。每次曝光按真实采样间隔拟合工作点轨迹，拟合窗口为 `feedforward_filter_s` 的四倍，最多保留 24 帧。静止、孤立跳变和采样中断会抑制前馈。位移相对深度噪声足够大时，使用连续位置、速度与加速度估计，避免 4 mm 静止带把移动轨迹量化成台阶。拟合结果与对应的 IK 审批版本绑定。

`mit_feedforward_gain` 只用于 MIT，默认值为 1.0。位置预测按曝光年龄计算，最长 100 ms。速度额外向前预测 45 ms，并通过 `relative_velocity_gain` 对目标速度与实测速度之差进行反馈。预测速度仍受 `feedforward_max_mps` 限制。为减少大倾角往返中的姿态超调，视觉外环 `orientation_gain` 由 5.0 降至 1.2，静态纠倾可能变慢。以上设置仅在仿真中测试，电机 MIT 增益未改动。

计算前馈衰减时，仅对曝光至该帧接收的延迟给予最多 60 ms 补偿。IK 等待和重复使用同一帧的时间均计入衰减，距曝光满 160 ms 时该帧的前馈必定归零（当前预设）。实机误差可用同一曝光的 `tracking_sample.target_m` 与 `tcp_m` 之差评估。`control_ticks.jsonl` 中 MIT 实际采用的前馈见 `linear_feedforward_mps`，默认 MIT 配置下，`estimated_velocity_mps` 和 `estimated_acceleration_mps2` 是对应已批准目标的工作点速度和加速度估计。加上 `--lateral-only --smooth-start` 运行上面的自动测量命令，可测试板面法向固定时的左右往返。

### 联合试验中的 MIT 候选算法

`config/combined_follow.yaml` 配合 `--velocity-servo` 用于仿真评估。追加 `--predictive` 可按本文开头的命令进入 D405 预测实机复测。两种组合均使用 0.95 的平移前馈增益。下列选项在默认 `config.yaml` 中均未开启。六轴实机动态精度和起步保持仍待验证。

- `adaptive_timing` 按曝光同刻沿运动方向的误差微调预测时间。只在速度至少 12 mm/s 且三维残差不超过 3 mm 时生效。修正时间限制在 ±15 ms，按当前估计速度折算的位移限制在 ±0.5 mm。审批等待和过期判定保持原有时钟。
- `limit_pursuit` 估算加减速需求，接近当前倍率的加速度上限时限制额外位置纠偏，衰减期间逐步恢复。速度前馈、速度上限和制动检查继续生效。
- `motion_normal_fit` 使用最近 6–10 帧一致的深度法向拟合曝光时刻的方向。变化量与拟合残差相近时沿用滤波值。目标仍为 TCP +Z 与法向夹角 0°。
- `roll_relief` 使用标定工作 TCP 的雅可比，在三维平移和二维法向的一阶零空间内优化关节余量。仅在法向跟踪、观测新鲜、板角可见、批准有效时尝试。相对初始姿态的滚转角只用于监测。QP 对瞬时自转速度施加软惩罚，不设角度边界，不要求回正。秩不足、腕部滚转能力太低、制动或视野受限时退回原解。保留 Guard、碰撞和关节限制。

用 `bash scripts/piperl/run.sh python -m scripts.task.visual_servo.response_report <会话目录>` 离线检查带有 `control_ticks.jsonl` 和 `tracking.jsonl` 的记录。结果包括前馈状态、零空间状态、曝光延迟和各关节指令至反馈的相关峰。`timing` 包含运行期间等待和冻结拍数，以及同一次运行内相邻记录的最大反馈与命令时间间隔。有间距记录时，`connector` 给出采样次数、最小间距和限速拍数。`servo_code_ticks` 统计各状态码的记录拍数，含退出运行态的过渡拍，多拍可能属于同一次保护。旧日志缺失原因时标为 `unrecorded`。相关峰包含控制和执行链延迟。实际绝对误差需要独立、同步的目标与 TCP 参考。

单独测量横移时运行以下命令。去掉 `--lateral-only` 可同时测试 ±12° 倾斜。

```bash
PIPERL_ROS_DOMAIN_ID=92 bash scripts/piperl/run.sh python -m tests.visual_combined_follow \
  --velocity-servo --predictive --input image --lateral-only --smooth-start --frequency 0.25
```

自动试验的 `combined.json` 使用模拟板在同一时刻的真实工作点计算三维误差。查看 `position_p95_mm`、`position_max_mm`、`coverage` 和 `position_1mm_pass`。2026-12-10 的 25 mm 平移、±12° 倾斜、0.25 Hz 图像仿真中，CPV 的 P95 为 39.85 mm、峰值为 55.22 mm，动态 1 mm 尚未达标。手持实机日志中的已批准目标与反馈 TCP 偏差仅衡量控制跟随。完整结果见 [联合仿真记录](../../../outputs/tasks/visual_servo/20261210_115943_sim_d92_34/combined.json)。

## 仿真中移动或遮挡目标

运行中可从另一终端手动偏移或遮挡棋盘：

```bash
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh ros2 topic pub --once /piper_servo/sim/board_offset \
  geometry_msgs/msg/Pose '{position: {x: 0.020}, orientation: {x: 0.0697565, w: 0.9975641}}'
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh ros2 topic pub --once /piper_servo/sim/visible \
  std_msgs/msg/Bool '{data: false}'
```

## 实景预演（真实 D405、模拟机械臂）

`--mode live-sim` 读取真实相机话题、手眼标定、工作 TCP、实机装配和关节零点，启动 mock 控制器与 MoveIt。该任务不打开 CAN，不启动实机驱动。将真实相机固定在已知姿态；`--camera-joints-rad` 填拍摄时真实臂的六个反馈角（rad）。模拟臂以同一组角度初始化，按“开始跟踪”后从此处跟踪。实物臂或相机底座变动后应重新测量并重启。固定相机所看到的是真实画面，目标在基座系中定位，使用模拟腕部位姿计算跟踪与视野约束。

以下示例仅在实物臂六轴确实为零时使用六个 0，其他姿态替换为实测值。相机和任务使用同一个独立 ROS Domain，保持实机控制任务关闭。

```bash
PIPERL_ROS_DOMAIN_ID=95 bash scripts/tools/handeye_calibration/run.sh camera --camera-options scripts/task/aruco_board_visit/config/camera_options.yaml
```

```bash
PIPERL_ROS_DOMAIN_ID=95 bash scripts/piperl/run.sh python scripts/task/visual_servo/run.py \
  --mode live-sim --velocity-servo --effector-type d405_connector \
  --camera-joints-rad 0 0 0 0 0 0 \
  --handeye-dir scripts/tools/handeye_calibration/results/20261206_210625_540379 \
  --tcp-file scripts/tools/tcp_calibration/results/cam_connector_002/20261204_112604_757246_b61085/profile.yaml
```

ArUco 检测器随任务启动。选棋盘格时按下节另开 `chessboard-detector`，Domain 也设为 95。RViz 显示真实识别预览及模拟机械臂。该预演用于观察几何路径、方向和软件限位；电机振荡、电流、实际停车距离和未建模的现场障碍不在验证范围内。

## 通用入口与棋盘格预览

**当前 D405 实机预测跟踪请使用[顶部双终端命令](#d405-实机预测跟踪)。** 本节保留通用入口和独立检测器示例。请整套使用同一通信配置，不要把本节相机命令与顶部本机脚本混用。

在 [board_config.yaml](config/board_config.yaml) 设置 `target: aruco` 或 `target: chessboard`。以下通用 RGB-D 入口允许未知标记边长，用 RGB 角点识别并定位深度采样区域，再从原生深度拟合中心和法向。棋盘格使用内角点列数、行数与单格边长（毫米）。[纯 RGB 单码入口](PNP.md)仅支持 60 mm ArUco。手眼外参通过 `--handeye-dir` 单独加载。相机、检测器和任务使用同一 ROS Domain，运动前先用 [CAN 控制面板](../../tools/control_panel/README.md) 使能。

```bash
# 两种板共用：启动同步 RGB-D 和曝光元数据
PIPERL_ROS_DOMAIN_ID=43 bash scripts/tools/handeye_calibration/run.sh camera --camera-options scripts/task/aruco_board_visit/config/camera_options.yaml

# 选棋盘格时另开终端启动检测器，保持运行；切换自定义 --config 时与跟踪任务传同一路径
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh python scripts/task/visual_servo/run.py --mode chessboard-detector

# 可选：仅观察配置选定的板。--observe-target 可临时覆盖目标种类
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh python scripts/task/visual_servo/run.py \
  --mode observe --handeye-dir <手眼结果目录>

# 终端 2（实机跟踪）：核对视野与轴向无误后运行
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh python scripts/task/visual_servo/run.py \
  --mode real --effector-type d405_connector --handeye-dir <手眼结果目录>
```

**使用标定工作 TCP 对齐。** 在实机或实景预演命令中添加 `--tcp-file <profile.yaml>`，也可以在任务 YAML 中设置 `tcp_file`。命令行优先。未指定时沿用非零 `tcp_offset`。D405 纯视觉仿真忽略旧命令里的标定档案，独立轨迹试验保持原配置。例如使用四板任务当前选用的标定档案：

```bash
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh python scripts/task/visual_servo/run.py \
  --mode real --effector-type d405_connector \
  --handeye-dir scripts/tools/handeye_calibration/results/20261206_210625_540379 \
  --tcp-file scripts/tools/tcp_calibration/results/cam_connector_002/20261204_112604_757246_b61085/profile.yaml
```

停距从所选 TCP 原点量起，沿其 +Z 朝向板中心。MoveIt IK、Servo 的雅可比、RViz 目标和实测 TCP 使用同一工具变换。手眼外参随工作 TCP 换算；旧手眼会话未记录标定 TCP 偏移时，按零偏移解释。查看会话 `configuration.json` 的 `work_tcp_file`、`tcp_offset` 和 `extrinsic.work_tcp_T_camera` 可复核。工具几何的选择与工作 TCP 的选择各自独立。

同一目标的中心滤波跨越 Guard 保持和短暂重获；跳变需下一次一致曝光确认。中心移动和纠倾方向变化按曝光间隔限幅，连续几何目标经过原有可达性、IK 和碰撞检查。日志中的 `center_jump_pending` 表示本次中心跳变未获确认。

连续性保护比较两次逆解验证所对应的完整视觉工作点。完整点暂不可达时，局部接近点单独进行逆解、关节限位及碰撞检查。切回完整点的第一帧重新建立目标速度估计，避免把接近点切换的距离计入前馈。真正的视觉工作点超限会停车，并在 `tracking.jsonl` 写入 `workpoint_jump`。

同一曝光重复验证不会触发跨帧跳变。丢板后超过观测新鲜期才重获时，Guard 进入保持，连续新观测通过验证、停稳并检查首段后自动恢复。分段逆解发生关节分支冲突时也进入保持。MIT 换向时若组合速度被制动压至零，平移、姿态中仍能减小误差的分量可单独经过制动和运动约束检查。

实机 MIT 启动时，J2 和 J3 各自判断是否从零位附近起步。准备阶段及进入运行的前 0.5 秒内，J2 下限允许反馈至 −1°，J3 上限允许反馈至 +1°。某轴离开自身 ±1° 范围或窗口到期后，该轴恢复常规反馈容差（默认 0.1°）。其余关节按各自原有限位运行。IK、碰撞检查和 MIT 位置指令使用模型范围内的参考，原始反馈用于检查关节运动及记录。

**RViz 内切换目标**：点击 **停止** 等停稳后，在面板 **跟踪对象** 下拉框切换 **棋盘格 / ArUco 码**（ArUco 支持 **自动锁定** 或输入指定 **跟踪 ID**，需连续 3 帧有效位姿确认），再点 **开启跟踪**。实机切到棋盘格前需启动上述棋盘检测器；ArUco 检测器随任务启动。面板选择仅在本次会话生效。

## 关键行为与配置要点

- **丢板与遮挡**：相机正常出帧但目标离开画面时，沿最后有效基座目标续行到位后原地等候，目标重现且连续 3 帧通过检查后自动续跟；迟到帧按 `max_age_s` 判定，短时减速窗口由 `brake_window_s` 控制。
- **关节边界保护与恢复**：接近关节限位时按制动余量减速或用有界最小二乘求可行速度；触及边界后全轴保持并提示受限轴，将目标向反方向移回且连续 3 帧通过首步检查后自动续跟。 MIT 跟踪对 J4 两侧额外预留 `j4_brake_reserve_deg`（默认 2°），按驱动的限加加速度制动时间估算停止位置。J4 边界保持后，实测角距该侧硬限须大于此余量才允许自动恢复；余量不足时仅移动视觉目标不能重新开门。

## 配置参数与日志字段

配置文件为 [config/config.yaml](config/config.yaml)（支持 `--config <路径>` 切换，内部相对路径按该配置目录解析）：


| 参数                                                                        | 默认值                              | 说明                                                                                                 |
| ----------------------------------------------------------------------------- | ------------------------------------- | ------------------------------------------------------------------------------------------------------ |
| `distance_m`                                                                | `0.15 m`                            | TCP 原点沿 `+Z` 到目标中心的期望距离                                                                 |
| `normal_filter_s`                                                           | `0.25 s`                            | 在基座系按曝光时间过滤板面方向，最近五个有效法向取分量中值后归一化，至少三帧开始纠倾。中心独立更新。 |
| `tracking_mode`                                                             | `normal_align`                      | 可选 `center_only` 锁定工具姿态；缺少该项的旧配置沿用法向模式。                                      |
| `linear_speed_mps` / `angular_speed_deg_s`                                  | `0.30 m/s` / `86°/s`               | 与共享 Servo 上限取较小值（满量程 `300 mm/s`、`1.50 rad/s`）                                         |
| `default_speed_scale`                                                       | `0.50`                              | 启动倍率 50%，对应上限 `150 mm/s`、`43°/s`                                                          |
| `linear_acceleration_mps2` / `angular_acceleration_deg_s2`                  | `0.55 m/s²` / `65°/s²`           | 视觉任务的平动和转动加速度上限                                                                       |
| `center_filter_s`                                                           | `0.05 s`                            | 连续跟踪基座系目标中心低通滤波时间常数                                                               |
| `feedforward_gain` / `feedforward_position_band_m`                          | `0.85` / `0.010 m`                  | 目标速度前馈增益与换向时反向前馈淡出带；增益设 0 可关闭前馈                                          |
| `feedforward_filter_s` / `feedforward_deadband_mps` / `feedforward_max_mps` | `0.12 s` / `0.025 m/s` / `0.12 m/s` | 前馈估速滤波、死区与限幅                                                                             |
| `view_margin_px` / `view_prediction_s`                                      | `14 px` / `0.20 s`                  | 纠倾保视野的画面边缘余量与预测时长                                                                   |
| `max_age_s` / `max_feedback_gap_s`                                          | `0.22 s` / `0.05 s`                 | 图像曝光年龄上限与 TCP 反馈插值最大间隔                                                              |
| `brake_window_s` / `tracking_loss_timeout_s`                                | `0.10 s` / `0.80 s`                 | 短时迟帧减速窗口 / 长期无新观测触发保持超时                                                          |
| `workspace_min_m` / `workspace_max_m`                                       | 均为 null                           | 默认关闭固定 TCP 包围盒，现场可同时指定基座系 XYZ 上下界                                                                             |
| `stationary_position_m` / `stationary_angle_deg`                            | `4 mm` / `1.2°`                    | 静止噪声死区（小于阈值时保持原目标与标记）                                                           |
| `retreat_frames` / `frozen_progress_window_s`                               | `3` / `1.5 s`                       | 停稳后恢复需连续有效帧数 / 丢板续行进展观察窗                                                        |

- **日志输出**：`outputs/tasks/visual_servo/<会话>/`，其中 `tracking.jsonl` 记录实测关节、已验证目标、前馈 `linear_feedforward_mps`、逆解受限比例 `joint_constraint_scale`、发送前限速 `joint_bound_speed_scale`、视野余量 `view_margin_px`、轨迹末点 `queued_joints_rad` / `queued_joint_speed_rad_s`、制动原因 `joint_brake_reason` 及固定目标结果 `frozen_target_reached` / `frozen_target_stalled`。
- RGB-D 入口均需同步深度、匹配的内参及原生 depth→color 外参。棋盘格任务位姿由 `depth_chessboard` 发布到 `/piper_servo/vision/depth_chessboard/pose`。纯 RGB 单码入口仅配对彩色图、对应内参和曝光元数据。

## 重现验收

```bash
bash scripts/piperl/run.sh python -m unittest tests.test_visual_servo tests.test_aruco_visual_servo
bash scripts/piperl/run.sh python -m tests.visual_servo_kinematics
PIPERL_ROS_DOMAIN_ID=91 bash scripts/piperl/run.sh python -m tests.visual_servo_ros --sim-input image
PIPERL_ROS_DOMAIN_ID=91 bash scripts/piperl/run.sh python -m tests.visual_servo_ros --sim-input image --aruco
```

使用 `--replay-start <旧会话的 tracking.jsonl>` 可在位姿输入模式下重放旧会话的实测起点与前 12 秒板位姿。完整设计约定和验收场景见 [DEVELOPMENT.md](DEVELOPMENT.md#7-验收场景)。

### 往返跟踪滞后

保持板面朝向和目标 ID，沿单一方向稳定往返至少两个周期。任务将同一曝光的基座系原始目标和插值实测 TCP 写入 `tracking_sample`。分析命令如下。

```bash
bash scripts/piperl/run.sh python -m scripts.task.visual_servo.tracking_metrics outputs/tasks/visual_servo/<会话>/tracking.jsonl
```

每个连续有效段给出采样间隔、最佳时移（ms）、沿运动方向的有符号落后中位数和最差换向超调（mm）。同时输出有配对记录时的曝光至指令、接收至批准、批准至指令 P95。有效段须至少 2 秒、主轴行程至少 10 mm、至少两次换向。空结果表示缺少满足条件的数据。时移分辨率由实际有效曝光间隔决定。

### 静止板与单轴加速度对比

默认配置以 0.16 s 为平动制动前瞻。控制器从带时间戳的工作 TCP 反馈估计沿目标方向的接近速度，扣除前瞻期间的相对行程，再计算位置反馈和制动速度上限。此参数为初始估计，可将 `linear_braking_delay_s` 设为 0 作同速对照。

相机启动后，在原实机命令末尾加 `--linear-acceleration-mps2 0.20` 开启试验记录。保持距离 300 mm、角加速度 40°/s²、相同板号和面板倍率。先固定板和机械臂，保持 RViz 跟踪关闭至少 10 秒，再开启跟踪，继续保持板静止。预览时若画面中有多个有效 ArUco，请在面板指定 ID，自动模式只记录唯一目标。

随后保持板面朝向，沿同一轴往返至少三个周期。第二次启动把参数换成 `--linear-acceleration-mps2 0.35`，重复相同的行程与周期。参数只覆盖本次会话，上游已有的更低控制上限仍然生效。会话的 `configuration.json` 保存请求值和生效值。姿态试验可固定中心、只转板面，单独比较原始法向、过滤法向和反馈 TCP 朝向。

```bash
bash scripts/piperl/run.sh python -m scripts.task.visual_servo.tracking_metrics --trial outputs/tasks/visual_servo/<会话>/tracking.jsonl
```

`trial_observation` 记录曝光时刻的基座系中心、原始和过滤法向、几何目标及 TCP。汇总按预览与跟踪分别给出相邻曝光的变化量。往返指标优先使用控制目标，旧日志回退为原始目标。这是对视觉生成目标的跟随量；测量对物理板的绝对滞后需要独立记录其运动。

实机默认写入 `control_ticks.jsonl`，无需指定加速度。每次 JointJog 发布时记录获批目标位姿、指令时间、实际六轴速度指令、反馈关节位置及反馈时间。控制更新时另有斜率限幅前后的六维速度和平移、旋转共用的反馈 TCP 位姿。速度前三项为 m/s、后三项为 rad/s。汇总给出平动和转动各自受斜率限幅的拍数比例。有效连续往返段另列各关节发布速度与实测速度的相关峰时移、相关系数及是否触及 600 ms 搜索上界。信号弱、运动单向、采样有长缺口或触及搜索上界的结果不宜用来估计执行延迟。

中心模式验收时，固定板中心并转动板面跨过 10°，再遮挡后重现。检查 tracking.jsonl 中 candidate 的四元数及 center_m 减去 candidate 前三项得到的停距向量；同一会话二者应恒定。保持板面朝向后沿单轴往返，可按上节采集速度预测对照所需数据。

位置与板面姿态同时变化的跟踪使用 `config/combined_qp_real.yaml` 进行实机复测，旧对照配置为 `config/combined_follow.yaml`。仿真复现、实机启动与同刻误差统计见 [联合跟踪试验](TRIAL_V3.md#平移与板面姿态联合跟踪)。
