# 视觉伺服延迟与 Jerk 对照

200 Hz 理想 MoveJ 的计时与大幅拖动复测见[自由滚转与实时性复测](../../../docs/视觉伺服任务进展与实时控制方案.md#自由滚转验证)。纯 RGB 单码的感知计时和执行预测见[单码 PnP 实验](PNP.md)。以下数据保留原 RGB-D 条件、当时的参数与时间定义。

2026-12-16。只做离线回放、纯仿真和软件测试。已新增上位机配置，未启动相机、CAN 或实机控制栈。文中“实机日志”均为变更之前的记录。

## 为什么单调计时仍会受系统跳时影响

同一进程测量经过多久、比较不同传感器的曝光时刻、检查驱动发来的样本是否过期，各用到不同的时钟。[ROS 2 时钟说明](https://design.ros2.org/articles/clock_and_time.html)指出，未启用仿真时源时，ROS 时间跟随系统时间。只把某处的 `time.time()` 换成 `time.monotonic()`，再减一个纪元时间戳，两个量连起点都不同。

| 测量 | 代码与时源 | 系统跳时的影响 |
| --- | --- | --- |
| 两次控制之间经过多久、消息在本地已接收多久 | [反馈缓存](../servo_tracking/core.py)用单调时钟记接收时间。[检测耗时](aruco_detector.py)用单调时间差。 | 单调差值不会跟着墙钟前跳或后跳，线程仍有可能晚调度。 |
| 图像什么时候曝光 | [CaptureClock](../../tools/handeye_calibration/chessboard.py)取设备读出时刻与主机内核帧时间的差，用最近最多 30 帧的最小偏移，至少 4 帧。扣除读出与曝光时差，缺传感器曝光戳时扣除一半曝光时长。 | 设备时钟独立，但映射后的曝光时间使用主机纪元，与 ROS 时间比较。 |
| 曝光时相机在基座中的位置 | [观测同步](observation.py)用同一时间系中的关节源戳求曝光时刻的位姿。[茉莉花双流](../jasmine_multi_point/camera/rgbd.py)为彩色和深度分别计算曝光时刻。 | 跨越时钟跳变的历史无法直接当作同一条连续时间轴。直接用收到图像时的关节位置还会引入传输延迟对应的运动误差。 |
| 是否继续接受这条运动观测 | [关节检查](../servo_tracking/core.py)还会比较系统时间和关节源戳。[茉莉花多点任务](../jasmine_multi_point/live.py)在定位时检查彩深帧龄与曝光前后的关节反馈，锁定后单纯帧龄超限只告警。 | 新收到的消息可能是积压的旧帧。只检查接收间隔会漏掉这个情况。 |

[共享预检](clock_health.py)每次重新建立基线，不读取历史日志，不延续上次预检的失败状态。采样前后都要求 `timedatectl show --property=NTPSynchronized --value` 返回 `yes`。用单调时间计满 3 秒，每隔约 50 ms 采样系统时间与单调时间的差值。采样间隔超过 150 ms、单次配对读取超过 5 ms 或偏移极差达到 50 ms 均中止启动。50 ms 是本项目按茉莉花任务反馈时限选取的启动阈值。同步标志及短时采样不能保证后续没有跳时。

视觉伺服与[茉莉花多点实机任务](../jasmine_multi_point/live.py)均在启动前执行时钟预检。多点任务可单独运行 `bash scripts/task/jasmine_multi_point/run.sh clock`。运行中继续检查相对启动基线的时钟偏移。两次检查之间发生又完全恢复的短暂跳变可能无法捕捉。

2026-12-16 本机时间 16:47:36.803 和 16:50:07.973 的记录分别给出 +439.639、−458.620 ms。[离线复现](../../../outputs/tasks/visual_servo/pnp_20261216/clock_replay.json)用这两组真实日志复现旧版历史预检，再构造收发时钟初始一致、接收间隔 10 ms 的模拟关节反馈。若此间系统时钟发生相同幅度的变化，源年龄会变成 449.639、−448.620 ms。两条都被 `FreshJoints.get(0.25)` 拒绝。这里的 250 ms 是回放使用的共享检查时限，茉莉花任务还有自身更严格的条件。

日志偏移差包括相邻记录间的时钟调整，不能直接当成相机延迟、机械臂延迟或单次校时的精确步长。与实际控制记录、同步服务偏移和中断的对照见[单码实验](PNP.md#主机跳时与中断)。保留原始时间戳与停止条件，先核对同步服务、时间服务器地址、网络时延和抖动。未核实时不启动实机。

在仓库根目录可单独查看系统和共享预检结果。以下检查不接入 ROS、相机、CAN 或驱动，也不会调整主机时钟。

```bash
timedatectl timesync-status
journalctl -b -u systemd-resolved --grep='Clock change detected' -n 16 --no-pager -o short-iso-precise
python3 - <<'PY'
from scripts.task.visual_servo.clock_health import preflight
try:
    print(preflight() or '本次时钟采样通过，仍需核对时间同步与设备状态')
except ValueError as error:
    raise SystemExit(str(error))
PY
```

`timesync-status` 适用于本机的 systemd-timesyncd。查看系统时钟与单调时钟两者偏移时，需读取日志的 JSON 时间戳或使用上面的共享预检，不能用两条墙钟时间直接相减。

## 厂家报告的适用范围

松灵技术支持团队何士玉，[《机械臂反馈延迟报告说明》V1.0](https://agilexsupport.yuque.com/staff-hso6mo/ihw47g/qsgrz704e4z9xayd)（2025-10-23）。2026-12-22 按操作者提供的报告正文核对。采样频率 200 Hz，M1 按主控完成标记 `seq2 != 0`，M2 按上位机夹爪角度 `gripper_angle <= 0`。各时间列依次列出均值 ± 标准差（最小值～最大值），单位 ms。

| 工控机模式 | 判据与样本数 | T0 指令传输 | T1 执行至完成 | T2 完成反馈 |
|---|---|---:|---:|---:|
| 高性能 | M1，101 | 3.22 ± 0.77（2～4） | 235.45 ± 2.37（231～241） | 4.85 ± 1.32（2～8） |
| 高性能 | M2，104 | 1.89 ± 0.36（1～3） | 235.62 ± 2.88（228～242） | 8.66 ± 2.96（5～17） |
| 低性能 | M1，87 | 2.91 ± 2.25（2～22） | 236.57 ± 2.89（230～242） | 3.51 ± 1.56（1～7） |
| 低性能 | M2，87 | 3.37 ± 3.95（2～38） | 235.03 ± 2.44（230～242） | 8.00 ± 2.79（4～16） |

按报告的序列定义，T0 = `seq1 − seq_start`，从下发 159 到主控收到指令。T1 = `seq2 − seq1`，到主控判定动作完成，包含动作本身。T2 = `seq3 − seq2`，到报告所称的“101 反馈”事件。报告结论另提到电机执行结束，但未单列物理停止时间戳，也未解释两个判据下 `seq3` 与 `seq_end` 的具体关系。200 Hz 对应 5 ms 采样周期，表中存在 1 ms 差值，需另行确认序号计时单位与时钟同步方式。

**六轴 MoveJ 的计时边界。** 按本地 SDK，[`0x159` 控制夹爪](../../../external/pyAgxArm/pyAgxArm/protocols/can_protocol/drivers/effector/agx_gripper/default/parser.py#L151)，六轴位置目标用 [`0x155～0x157`](../../../external/pyAgxArm/pyAgxArm/protocols/can_protocol/drivers/piper/default/parser.py#L983)，位置反馈用 [`0x2A5～0x2A7`](../../../external/pyAgxArm/pyAgxArm/protocols/can_protocol/drivers/piper/default/parser.py#L908)。本地驱动[保留接收帧时间戳](../../../external/pyAgxArm/pyAgxArm/protocols/can_protocol/drivers/core/table_driven.py#L61)，[取三组中最早的时间](../../../external/pyAgxArm/pyAgxArm/protocols/can_protocol/drivers/piper/default/driver.py#L316)写入[关节反馈消息头](../../../piperl_ws/src/agx_arm_ros/src/agx_arm_ctrl/agx_arm_ctrl/agx_arm_ctrl_single_node.py#L618)。该时间戳不能证明六轴编码器同时采样。

[12 月 21 日短曝光实机记录](../../../docs/MoveJ实机验收.md#1150-短曝光实机复核)的[离线分析](movej_response.py#L24)按 ROS 消息时间戳，以 5 ms 步长平移关节目标曲线，与反馈位置做相关匹配。三个连续段的各轴最佳平移量为 35～75 ms，受驱动、轨迹规划、机械响应和反馈时序共同影响。没有逐帧 CAN 收发配对，不能从中扣除厂家 T0、T2 来反推规划耗时。

历史[低延迟对照配置](config/low_latency_real.yaml)的执行前瞻为 65 ms。[MoveJ 实机配置](config/movej_real.yaml)和[本次记录](../../../outputs/tasks/visual_servo/20261221_115041_real_d43_244312/configuration.json)均为 `tracking_response_s: 0.0`，仍由 FrameMotion 进行观测预测。未将厂家数据或相关滞后直接加到预测时间。

## 变更前的实机分段测量

[12 月 14 日 10:24](../../../outputs/tasks/visual_servo/latency_20261216/20261214_102450_real_d43_475986.json) 和 [10:37](../../../outputs/tasks/visual_servo/latency_20261216/20261214_103710_real_d43_482909.json) 两次。前两列给中位数与 P95，后三列为可辨识关节的相关延迟中位数，单位 ms。

| 会话 | 曝光至接收 | 曝光至首条指令 | JointJog 至 MIT 参考 | MIT 参考至反馈 | JointJog 至反馈 |
|---|---:|---:|---:|---:|---:|
| 10:24 | 52.1 / 57.9 | 69.6 / 83.8 | 35 | 10 | 50 |
| 10:37 | 50.2 / 54.9 | 64.8 / 74.3 | 40 | 15 | 62.5 |

[response_report.py](response_report.py) 对照上位机请求、Guard 的 MIT 位置和速度参考、关节反馈。80 ms 位移窗口，5 ms 搜索步长，剔除跨代次、跨中断和激励不足的窗口。各段按不同信号独立估计，不能直接相加。低速时相关峰不清晰，尤其静止组不用于辨识硬件。两次记录早于 3 rad/s² 默认值改动，不可把它们当作新旧滤波器实机同条件对照。

## 新滤波器

[关节速度滤波代码](../servo_tracking/joint_velocity.py) 的 `bounded` 保存当前速度 v 与加速度 a。对间隔 h 分段，求下一时刻加速度 b，使速度误差满足

```text
v_target − v − h(a+b)/2 = τ b + b |b| / (2 J)
```

右侧为 28 ms 的平滑时间常数项和按最大 Jerk 将加速度收回零所需的带符号速度余量。对解同时施加绝对加速度限制与每步 Jerk 限制，再按梯形积分更新速度。28 ms 是设计参数，不能直接当作滤波延迟。超时或时间逆序仍报错，重新开始时从零速度及零加速度起步。原有制动余量、IK 审核、跟随误差、丢帧保持、关节保护、位置法向联合控制和滚转优化均保留。制动仍使用独立的原始制动轨迹，连续跟踪的导数约束不涵盖故障切换或真实电机。

[实机候选](config/low_latency_real.yaml)与实机特性仿真使用 `joint_filter: bounded`。实机入口 `real` 保留 `boxcar` 原滑动平均。对照入口 `real-low-latency` 只改变滤波类型，使用同样的手眼目录和 TCP 参数。两者都能控制实机，当前均不应作为自动验收命令。其他任务省略该字段仍用原方案。原 A–H 实验显式固定旧滤波和旧标称限制。速度、关节加速度 3 rad/s²、Jerk 45 rad/s³、MIT 增益与实机 10% 初始倍率未调整。

[相机检测](aruco_detector.py) 在收到深度内参时建立 640×480 及以下分辨率的整数像素射线表。更换内参或畸变参数时重建，只缓存光学几何，每次仍用当前深度。彩深时间匹配和曝光有效期不变。[合成内参微基准](../../../outputs/tasks/visual_servo/latency_20261216/optics.txt)每次取 5000 点，240 次。射线计算中位耗时约 0.58–0.59 → 0.11–0.12 ms，首次建表约 44 ms。该优化不改变 D405 曝光及 USB 传输耗时。

## Jerk 选择

[同输入离线回放](../../../outputs/tasks/visual_servo/latency_20261216/replay.json) 用两次记录的 JointJog 作为滤波器输入代理，保持 3 rad/s²，截断不连续区间，每段去除 0.4 s 合成初值过渡。速度误差是滤波输出与原请求的六轴 RMS，单位 rad/s。接近限制指任一轴参考 Jerk 差分达到上限的 95%，非控制器内部裁剪计数。

| 输入 | 原滑动平均 45 | 新滤波 45 | 新滤波 90 | 新滤波 45 接近限制的周期 |
|---|---:|---:|---:|---:|
| 10:24 | 0.02226 | 0.01353 | 0.01187 | 1.11% |
| 10:37 | 0.04884 | 0.03424 | 0.03107 | 6.54% |

回放没有重新模拟 MoveIt 或机械臂。90 虽然继续减小速度偏差，但 50% 倍率闭环复合、换向、走停的位置峰值由 45 时的 34.92、17.03、9.98 mm 变为 35.70、16.98、10.48 mm。没有稳定收益，保留 45。

## 配对图像仿真

[逐项对照表](../../../outputs/tasks/visual_servo/latency_20261216/comparison.csv)包含 30 次有成绩的试验和 7 次失败。前两次批次有 6 次遇到域 94 任务锁，后续使用域 92 串行运行，未解除其他任务的锁。一次走停在计分前 Servo 输出中断，保留原始记录并补跑。各工况每种配置仅一次有效成绩，存在调度噪声。保留原 8 秒轨迹、30 Hz 图像、模拟执行延迟和独立真值，不做时间平移。使用原实机估计路径，不启用仿真方形角点、深度趋势或预制动。Jerk 上限均为 45 rad/s³。

| 倍率 | 工况 | JointJog 到反馈 ms，原→新 | TCP 峰值 mm，原→新 | TCP RMS mm，原→新 |
|---|---|---|---|---|
| 50% | 复合 | 90 → 60 | 33.53 → 34.92 | 20.48 → 21.39 |
| 50% | 快速换向 | 90 → 60 | 17.41 → 17.03 | 8.59 → 8.29 |
| 50% | 走停 | 90 → 57.5 | 9.53 → 9.98 | 4.73 → 4.65 |
| 50% | 倾转 | 90 → 60 | 20.90 → 19.51 | 11.87 → 10.72 |
| 50% | 压力 | 90 → 55 | 34.55 → 40.66 | 21.27 → 25.03 |
| 50% | 微动 | 92.5 → 50 | 5.15 → 4.36 | 2.96 → 2.29 |
| 50% | 静止 | 90 → 55 | 4.33 → 4.92 | 2.09 → 1.85 |
| 10% | 静止 | 80 → 55 | 3.17 → 5.76 | 1.84 → 3.28 |
| 10% | 走停 | 87.5 → 55 | 22.97 → 25.95 | 11.43 → 14.61 |
| 10% | 复合 | 90 → 50 | 57.18 → 54.64 | 40.61 → 39.40 |

10% 复合组分别有 93 和 89 个中断周期，不能视为连续跟踪结果。50% 复合组参考 Jerk RMS 从 8.77 增至 12.89 rad/s³，超调从 1.23 增至 16.59 mm。缩短延迟也会放大测量波动。上述结果未达到 3 mm 验收条件，保留旧实机默认值。

另做[仅深度趋势的仿真](../../../outputs/tasks/visual_servo/s2r/20261216_122627_861394/summary.json)。50% 复合峰值降至 19.23 mm，但有 1 个关节限幅周期。微动、静止和走停峰值分别为 8.12、6.51、12.78 mm。暂不向实机开放该分支。先前 A–H 的模拟器还启用了方形轮廓估计，不宜直接比较绝对误差。

## 离线复核与纯仿真复现

在仓库根目录运行。下列命令不会发出实机控制指令。仿真未过门槛会返回非零，需区分已有成绩与启动失败。

```bash
python3 -m scripts.task.visual_servo.response_report outputs/tasks/visual_servo/20261214_103710_real_d43_482909
python3 -m tests.visual_filter_replay outputs/tasks/visual_servo/20261214_*real*
PIPERL_ROS_DOMAIN_ID=94 bash scripts/piperl/run.sh env \
  RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT \
  FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/scripts/task/visual_servo/config/local_rgbd.xml" \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 \
  python -m tests.visual_s2r --limit-mm 3 --native-estimator --filter bounded --jerk 45 \
  --speed-scale 0.1 --cases still translate combined
```

将 `--filter bounded` 改为 `--filter boxcar` 复现原滤波，将倍率改为 0.5 可做动态试验。仅图像仿真可用 `--jerk 90`。深度趋势对照用 `--depth-only` 替换 `--native-estimator`。

## 12 月 16 日第二轮，重新辨识与闭环调参

保持原图像噪声、采样周期、额外关节延迟、位置法向联合 QP、滚转优化和全部保护。未改变轨迹、真值时间或验收门槛。所有调参开关只用于图像仿真。实机仍为 65 ms，不能直接套用新滤波仿真的数值。

### 区分执行时间和反馈年龄

[分段报告](response_report.py)新增 `prediction_timing`。用 80 ms 窗口的指令积分与编码器位移匹配，搜索步长 5 ms。剔除边界峰和相似度低于 0.90 的轴。至少三轴可辨识才报告中位数。反馈年龄另列，静止组没有可信响应时间时返回空值。旧实机两组为 50、62.5 ms，本次有界滤波的动态仿真多为 55 ms。这个数值包含仿真器人为加入的关节响应，不能当成本机新滤波器的辨识结果。

[预测控制候选](exposure_control.py)按各次指令持续时间，累计从反馈时间向前一个执行延迟至当前时刻的 QP 实现速度。把这部分待执行位移从未来误差里扣除。反馈年龄和执行前瞻在各自的时间段使用一次。历史不足、计时断裂或过载时回退到原有控制。位置和法向反馈仍共用一个 QP。

### 采集与计算

实机统一 QP 的彩色、深度 DDS 图像队列只保留最新一帧。保留原彩色内参与元数据精确同步、彩深 12 ms 配对门槛及过期检查。负载大时可能多丢帧。实机日志每 150 帧输出曝光至配对、转换检测含预览的 P50/P95。后者包含结果发布后的工作，不能直接加到闭环延迟上。未实测 USB、曝光或实机丢帧变化。

[平面拟合](../common/board_depth.py)若首个有效假设支持所有点，可直接用同一组内点继续覆盖校验和 SVD，否则按原顺序完整搜索。[合成对照](../../../outputs/tasks/visual_servo/tune_1216/bench.txt)每档各 120 次，平面深度噪声标准差为 0、0.4、1.5 mm 时，检测中 fit_native 的中位耗时分别从 6.64、6.99、6.95 降到 4.77、5.90、6.92 ms。三个样例中心、法向和角点逐值一致。仅测量算法耗时。

### 复现候选

`--correlated-center` 用最近最多 90 次曝光估计中心，加入 66 ms 短时相关噪声模型，抑制弱运动轴的导数噪声。它需要仿真专用的方形角点估计。实机估计路径对照时替换为 `--native-estimator`。保留 50% 倍率，初始 10% 的实机配置不变。

```bash
PIPERL_ROS_DOMAIN_ID=92 bash scripts/piperl/run.sh env \
  RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT \
  FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/scripts/task/visual_servo/config/local_rgbd.xml" \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 \
  python -m tests.visual_s2r --limit-mm 3 --filter bounded --speed-scale 0.5 \
  --prediction-gain 10 --normal-gain 6 --response-ms 55 --ff-gain 1 --correlated-center \
  --cases combined reversal tilt translate micro still stress
```

[完整批次](../../../outputs/tasks/visual_servo/tune_1216/comparison.csv)中 base 为未调参组，corr 为上述候选，retry 为启动中断后的独立补跑。gain 和 soft 去掉相关噪声模型，位置增益和前馈分别取 10/0.85、6/1，均用法向增益 6 和执行前瞻 55 ms。native 使用实机估计路径。各组单次有效结果，调度和噪声相位可影响成绩，组间同时改变多项参数，无法单独归因。

### 3 mm 的可达性

[时延与速度预算](../../../outputs/tasks/visual_servo/tune_1216/timing.json)按记录的独立真值计算。若 TCP 速度不超过 V，任意两个时刻的目标位移 D 都满足 D ≤ V Δt + 2 E，其中 E 为峰值误差。原复合轨迹在 10% 倍率、30 mm/s 条件下得到 E ≥ 13.22 mm。该下界只适用于上述速度约束，不能外推到 50%。批量结果中的 `speed_floor_mm` 按本次倍率计算。

对从静止开始、无法预先获知方向的 24 mm/s 走停阶跃，取 50% 倍率的理想 TCP 加速度 275 mm/s²，追上目标速度前的误差为 24 T + 24²/(2 × 275) mm。由此得到 81.36 ms 延迟预算。corr 组三次起动后，首个含新曝光的指令分别在 81.67、113.63、124.12 ms 发出。即使指令立刻生效，理想模型也对应 3.01、3.77、4.03 mm。该估算假设起始无误差、无预动，且未计入执行器响应或 Jerk，并非实际电机下界。没有将真值、起动时刻或轨迹参数传给控制器。

### 50% 倍率对照结果

共 31 次尝试，24 次有成绩。其余在计分前出现 Servo 输出中断，日志中可见状态更新等待。所有失败均保留，未改变 Guard 超时。表中每个配置、工况仅有一次有效成绩。

|工况|原峰值 mm|候选 RMS mm|候选 P95 mm|候选峰值 mm|候选验收|
|---|---:|---:|---:|---:|---|
| 静止 | 1.305 | 0.433 | 0.653 | 0.653 | 通过 |
| 微动 | 2.95 | 1.147 | 2.125 | 2.998 | 通过 |
| 倾转 | 5.995 | 1.603 | 3.161 | 3.612 | 未通过 |
| 换向 | 6.711 | 2.816 | 5.519 | 6.288 | 未通过 |
| 走停 | 9.884 | 3.122 | 6.045 | 7.308 | 未通过 |
| 复合 | 8.767 | 3.482 | 5.896 | 8.002 | 未通过 |
| 压力 | 8.898 | 4.090 | 7.305 | 10.321 | 未通过 |

候选的复合及压力组法向峰值分别为 3.01° 和 3.08°，求解 P99 为 2.15、2.40 ms，也未达门槛。微动峰值仅比 3 mm 低约 0.002 mm，单次通过不足以证明可重复。压力峰值退化，因此不切换默认值。对比关闭仿真专用估计和预制动、使用相同预测增益的 native 组，复合和倾转在曝光时刻的目标估计峰值已达 21.63、19.68 mm，TCP 峰值为 29.56、22.96 mm。这是仿真中实机估计路径的结果，不能当作实测。后续应优先用有独立真值的 RGB-D 样本验证法向融合及 150 mm 工作距离下的误差传播，再评估低延迟预测是否适合实机。
