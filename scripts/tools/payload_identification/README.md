# PiPER-L 末端负载辨识

从多组静止关节角与电机反馈电流估计刚性负载的总质量、质心和一阶矩。适用于固定安装在法兰上的 D405 和打印件。只读工具不占用控制权，不切换模式、不使能、不保持机械臂、不发运动帧，也不把估计值写入 [control_panel](../control_panel/README.md)。

## 运行

在仓库根目录运行。无需 ROS 域号。使用项目 Python 环境、NumPy、SciPy、PiPER-L URDF 与本地 pyAgxArm 系数。实时监听还需要 64 位 Linux 上已经就绪且当前用户可读取的 SocketCAN 端口。

```bash
bash scripts/piperl/run.sh --python-only python scripts/tools/payload_identification/run.py collect --channel can0 --mode mit --poses 20
```

- 该命令只旁听已有控制会话。模式参数只决定进度计数和结束条件。若已有稳定保持来自 MoveJ，可用 `--mode movej`。两种模式分别拟合。不要为采集反复执行失败的回零、手扶带电机械臂或解除保护。
- 采集依赖独立控制器已能在净空区域稳定保持，按现场安全规程操作。若发生下沉、异响、卡滞、失稳或接触，先按现场规程停机并排查。工具无法检测全部外力或阻止运动。按 Ctrl+C 仅结束监听。
- 同一批次保持基座方向、线缆布置和装配一致。只使用无碰触、无额外支撑、线束不拉紧的静止段。建议来自 15 至 25 个不同姿态，每次稳定至少 2 秒，覆盖不同肩肘角和腕部朝向。仅变化 J1 对正装基座的重力辨识没有帮助。
- 达到目标数量后自动分析，也可按 Ctrl+C 提前分析或加 `--seconds 300` 限时。若界面持续提示反馈中断，检查所选端口和采集权限。权限错误不会自动尝试提权。
- 默认基座水平正装，重力方向为 `--down-base 0 0 -1`。其他固定安装需提供实测基座系重力方向。不要合并不同安装方向、负载或硬件配置的会话。

### 空载对照

单次装载拟合依赖 URDF 裸臂模型。若估计随关节偏置显著变化，优先使用空载对照。空载指卸下待辨识的全部组件，其他条件保持一致。装拆只在按现场规程停机、断能且已可靠支撑后进行。若没有安全的拆装和独立保持条件，保留现有记录即可。

下面两条命令用于两次独立会话，分别在对应条件就绪后运行。在同一终端使用相同的会话目录。示例中的 01 是一组新记录的编号，另一次采集请更换编号。第一条单独分析空载时可能返回 2，仍可保留其原始静止记录作对照。

```bash
session=outputs/payload_identification/pair_01
bash scripts/piperl/run.sh --python-only python scripts/tools/payload_identification/run.py collect \
  --channel can0 --mode mit --poses 20 --output "${session:?请先设置这组数据的会话目录}/empty"
```

装载会话可直接使用空载文件。尽量使用相同的接近方向，工具不识别接近方向。变化太大无法匹配时，可提前结束并查看未配对数。

```bash
bash scripts/piperl/run.sh --python-only python scripts/tools/payload_identification/run.py collect \
  --channel can0 --mode mit --poses 20 --reference "${session:?请先设置这组数据的会话目录}/empty/poses.json" \
  --output "${session:?请先设置这组数据的会话目录}/loaded"
```

已有装载和空载两份记录时，令 `session` 指向这组配对目录，直接重新计算。工具按同一反馈模式和六轴角度差均不超过 0.5° 做一对一匹配，先最大化配对数，再最小化各对最大关节误差之和。使用各自实测角度扣除裸臂模型，再对残差做装载减空载。每个空载样本只使用一次。差分可消除重复的常值偏差，无法保证消除摩擦、外力或电流比例误差。

```bash
bash scripts/piperl/run.sh --python-only python scripts/tools/payload_identification/run.py fit \
  "${session:?请先设置这组数据的会话目录}/loaded/poses.json" --reference "${session:?请先设置这组数据的会话目录}/empty/poses.json"
```

### 离线重放

`replay` 接收一个或多个单端口、带 Unix 时间戳的 candump 文本文件。每个文件重新建立状态窗口，支持同批次多段记录。下例按本项目历史文件命名匹配，运行前核实装配与基座方向。可用 `fit` 合并多个同条件的 `poses.json`。离线命令不打开 CAN 端口。

```bash
bash scripts/piperl/run.sh --python-only python scripts/tools/payload_identification/run.py replay \
  outputs/validation/*can*20261211*/can_raw.log outputs/validation/visual_servo_mit_20261211_*.log
```

## 结果和诊断

默认在 `outputs/payload_identification/<时间戳>/` 新建目录。`--output` 只接受尚不存在的目录。每次采集到静止段都会更新原始记录。

| 文件 | 内容 |
| --- | --- |
| `poses.json` | 来源、时间、反馈模式、六轴角度 q（rad）、电流 current（A）、稳定性统计、基座重力方向 |
| `report.md` | 静止段与独立姿态数、覆盖角度、各方法估计、逐轴留出误差和拒绝原因 |
| `report.json` | 各模式的 candidate、result、模型摘要、换算系数和验证指标。质量 kg，一阶矩 kg·m，质心 m，力矩 N·m |

**只看对应模式的 `result`。** 为 null 表示检查失败。`candidate` 仅用于诊断。退出码 0 表示采集目标模式通过，或离线至少一个模式通过。1 表示读写、格式或运行错误。2 表示检查未通过或命令行参数错误。通过也只表示离线一致，仍需独立验证装配几何、实际重量、负载变化和目标工况的覆盖范围。该工具不会计算可直接发送的 MIT 前馈。

### 计算与筛选

1. [反馈解析](can_data.py)按 PiPER v188/v189 的 0x2A1 区分 MIT 和 MoveJ。要求六轴使能且状态正常，三个角度帧和六个电机帧时间跨度不超过 6 ms。重复时间戳的同一 ID、断档、故障与模式变化会中断统计。实时使用内核接收时间戳。
2. [静止筛选](stationary.py)要求至少连续 1.20 s，舍去前 0.35 s，再取至少 50 组反馈的中位数。六轴角度跨度不超过 0.15°，电机速度绝对值峰值不超过 0.15 rad/s，后段 P95 不超过 0.05 rad/s，电流 P95 与 P5 差不超过 0.10 A。任一轴距 URDF 边界不超过 2° 则剔除。按 3° 邻近关系合并重复姿态，水平安装忽略 J1。
3. [重力模型](model.py)在驱动 link6 法兰系计算。由 [SDK 系数](../../../external/pyAgxArm/pyAgxArm/api/constants.py)及[官方反馈定义](https://github.com/agilexrobotics/pyAgxArm/blob/master/docs/piper/firmware_reference.md)换算电流估计力矩。对每个姿态求 `τ测量 − τ裸臂 = Y(q) [m, m·cx, m·cy, m·cz]ᵀ + ε`。质心坐标与 TCP、相机光心不同，正负方向以驱动法兰轴为准。
4. [辨识与验证](identify.py)在电流单位下使用 Huber 稳健拟合，每组姿态等权。另算最小二乘和带关节常偏置的解。按完整姿态组留一验证，避免近似重复数据同时进入训练和验证。
5. 工具的离线筛查要求至少 12 个独立姿态，矩阵满秩，按 0.10 m 缩放后的条件数不超过 50，质量为正，质心距法兰不超过 250 mm。偏置对照或留一拟合的质量变化超过 20% 或质心变化超过 30 mm 时拒绝。要求可感知重力的轴合计电流误差降低至少 20%，各有效轴留出 RMS 不超过 0.08 A，近似重复姿态残差电流跨度不超过 0.16 A。以上为工程筛选值，未经过实机安全标定，也不改变任何运动保护参数。

## 离线测试

```bash
bash scripts/piperl/run.sh --python-only python -m pytest -q -p no:cacheprovider tests/test_payload_*.py
```
