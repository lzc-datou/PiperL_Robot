# 手柄控制参考

操作步骤见 [连接与仿真](README.md) 与 [首次实机操作](REAL_MACHINE.md)，验证进度见 [VALIDATION.md](VALIDATION.md)。

## 运行环境与控制模式

运行环境（`--mode`）与窗口内控制模式彼此独立：

| `--mode` | 说明 |
| --- | --- |
| `demo` | 纯静态界面预览，不连手柄/ROS/机械臂 |
| `input` | 只读实体手柄诊断，不启动运动栈 |
| `sim` | FakeSystem + MoveIt Servo + Guard + JTC，不连 CAN |
| `real` | 官方实机驱动 + Servo + Guard + 手柄（不自动使能或回零） |

| 窗口控制模式 | 映射 |
| --- | --- |
| `single_axis`（默认 J1） | 十字键在 J1–J3 / J4–J6 选轴；左摇杆上下控制选中关节 |
| `cartesian_axis`（默认 X） | 十字键在 X/Y/Z 与 Roll/Pitch/Yaw 选自由度；左摇杆上下点动 |
| `cartesian` | 左摇杆前后/左右=`vx`/`-vy`，右摇杆上下/左右=`vz`/`-wz`，方向键上下/左右=`±wy`/`±wx` |

**参考轴与 TCP**：TCP 定义受控点（[tcp_profiles.yaml](config/tcp_profiles.yaml)）；参考轴独立决定平移和旋转方向——基座轴（$\Delta R_B R$）、工具轴（$R\Delta R_T$）、三点标定工件轴（[workframes.yaml](config/workframes.yaml)）。主面板始终显示相对 `base_link` 的位置（mm）和绝对姿态 RPY（°）。

## 手柄回零

停稳且输入中立时持续按住 `Y + LB` 满 1 秒进入规划回零，全过程经历 `HOME_ARMING` → `HOME_PLANNING`（MoveIt 碰撞检查）→ `HOMING`（固定 10% 速度），松开任一键或偏转输入立即取消，按 `B` 停止并清空旧指令。心跳或反馈异常仍会锁定。

- 映射：`GamepadInput.home` 对应实体 `Y`（USB 默认 `LB/B/Y = BTN_TL / BTN_EAST / BTN_WEST`；蓝牙 `045e:02e0` 为 `BTN_WEST / BTN_EAST / BTN_NORTH`），换连接方式后须先在 `--mode input` 核对。
- 复用 `/piper_servo/guard/plan_joint_target`（`purpose=home`），附带 `guard_epoch` 防止停止后迟到请求被执行。

## 速度与响应

配置文件：[config/config.yaml](config/config.yaml)（限速与响应）、[config/flydigi_direwolf2.yaml](config/flydigi_direwolf2.yaml)（evdev 映射）。修改后重启生效。

| 项目 | 软件上限 | 默认 20% |
| --- | ---: | ---: |
| 单轴关节速度 | `1.50 rad/s`（85.9°/s） | `0.30 rad/s`（17.2°/s） |
| 笛卡尔平移速度 | `0.30 m/s` | `60 mm/s` |
| 笛卡尔角速度（摇杆/方向键） | `1.50 rad/s`（85.9°/s） | `0.30 rad/s`（17.2°/s） |
| 关节加速度 | `1.50 rad/s²` | 下游独立约束 |

- 三种点动与示教点回位共用底栏速度比例（5%–100%，默认 20%）；摇杆经死区、曲线映射与 **40 ms 低通滤波**，松开 `LB` 立即清零并撤销许可。
- **边界制动**：结合实测反馈与 Guard 已校验轨迹尾点，留出 `0.015 rad`（0.86°）软余量与动态制动距离，贴边减速但允许保持 `LB` 直接反向退回。

### 点动可达性

- **严格模式纯平移**：每 10 ms 按当前关节计算 TCP 雅可比，优先跟踪目标直线并在容差 `0.01 rad`（0.57°）内保持锁存姿态；遇腕部奇异自动加阻尼，方向不可达时在状态栏提示“方向受限”。
- **自由旋转**：先保持 TCP 线速度为零，再求指定旋转方向。弱方向使用自适应阻尼，方向不符时复核精确解。无解时显示“奇异方向受限”。通过中点雅可比和带符号的路径速度约束处理直接换向。反向操作仍有制动行程。
- **混合手势**同时缩放平移和转动，避免队列中已覆盖平移位移时继续单独转腕。纯平移和纯转动的入口仍保留手柄串扰过滤。
- **连续点动**以原方向进度及允许的零空间速度为变量，按实测角、参考角、已发轨迹、制动距离及速度和加速度约束求解。加加速度限制优先级低于制动和主约束。不可行或计算超过一个手柄周期时降速制动。原有最终限幅和独立 Guard 继续工作。局部求解器不检查整段路径的环境碰撞。

[手柄配置](config/config.yaml) 修改后重启。辅助只作用于连续纯平移。步进、人工转动和混合操作不使用姿态让位。参考轴选“工具轴”时，使用辅助起始姿态解释推杆方向。释放再按不能逐次放宽预算。切换选择或人工转动后重新建立参考。

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `cartesian_policy` | `strict` | 保持完整姿态。可选 `tool_axis` 保持工具 Z 方向，或 `position` 优先保持位置路径 |
| `roll_budget_deg` | 10 | 相对参考姿态的累计滚转上限，可设 1–15° |
| `tilt_budget_deg` | 3 | `position` 的累计倾斜上限，可设 0.5–5° |
| `joint_jerk` | 75 | 连续笛卡尔点动的加加速度目标上限，可设 10–300 rad/s³ |

诊断中的受限轴、剩余角度、预测用时及距离以当前运动趋势外推。姿态、指令或队列改变后估计值会变化。没有可用方向时，辅助也不能保证继续前进。启动时端口锁与后端使用同一个 Servo 配置文件。界面等待 Guard 和后端新状态，普通操作同时要求关节反馈有效。超时服务的旧回复不得确认后续选择。

## 常用命令行参数

| 参数 | 作用 |
| --- | --- |
| `--mode demo\|input\|sim\|real` | 选择运行环境 |
| `--list-devices` | 列出兼容 evdev 手柄并退出 |
| `--device usb\|bluetooth\|<路径>` | 指定连接方式或设备路径（按总线查找支持热插拔） |
| `--input-source evdev\|fixture` | 实体输入或模拟输入（`sim` 默认 `fixture`，指定 `--device` 自动切 `evdev`） |
| `--rviz` / `--no-rviz` | 是否显示 RViz（`sim` 默认开，`real` 默认关） |
| `--effector-type none\|d405_connector` | 选择末端模型 |
| `--verified-link` / `--verified-mapping` | 实机模式确认项 |
| `--trace-can-timing` | 实机诊断：用 `candump` 记录三组关节 CAN 帧时间戳 |

## 故障速查

| 现象 | 处理 |
| --- | --- |
| 等待中立 / 等待 LB | 松开 `LB/B/Y`、摇杆回中，停稳后重新按住 `LB` 使能 |
| 方向受限 | 保持 `LB` 向反方向推，或切单轴把受限关节退回安全区 |
| 机械臂模式未就绪（`teach_status`） | 仅允许 `ctrl_mode=0\|1`、`arm_status=0`、`teach_status=0\|2\|6`（退出拖动示教若仍为 2/2，先保持当前位置并验证切回 CAN）；各枚举值见 [实机操作](REAL_MACHINE.md#拖动示教切换与-teach_status-状态说明) |
| B 停止 | 确认停稳、松键回中后重新按住 LB 使能 |
| 断线 / 异常锁定 | 排除原因并确认停稳后，点 **恢复控制** |
| 轻微抖动 | 用 [监控工具 gamepad_trace.py](../monitoring/README.md) 同域只读采样定位 |

## 文件与输出

- **主要模块**：`run.py` / `stack_supervisor.py`（启动与进程组清理）、[panel_link.py](panel_link.py)（面板本机通信与心跳）、`app.py` / `ros_bridge.py`（界面与桥接）、`input_adapter.py` / `ros_input.py`（evdev 读取）、`core.py` / `settings.py` / `motion.py` / `jog_constraints.py`（速度映射与边界限速）、`workframes.py`（工件坐标系）、[gamepad_backend.py](../../task/servo_tracking/gamepad_backend.py)（三模式后端）。
- **ROS 服务**：切换模式/选轴走 `/piper_servo/gamepad/select_control`（[SelectGamepadControl.srv](../../task/servo_tracking/srv/SelectGamepadControl.srv)）；示教点回位走 `/piper_servo/gamepad/teach_return`。
- **运行日志**：保存在 `outputs/gamepad_control/<时间>_<环境>_d<Domain>_<PID>/`（含 `stack.log`、`cleanup.json`、`joint_feedback_can.log`）。停机、首次受限或故障时保存事件前 2 s、后 1 s 的 `jog_event_*.json`：

| `jog_event_*.json` 字段 | 含义 |
| --- | --- |
| `tcp` / `frame` / `work_rotation` / `axes` / `dpad` | 当前 TCP、参考轴、工件朝向与原始手柄输入 |
| `intent` / `filtered_intent` / `jog_rad_s` | 参考轴 TCP 请求、滤波结果与最终发出的六轴关节速度 |
| `measured` / `interpolated` / `forwarded` / `tail` | 实测反馈、控制器插值、实机转发与 Guard 放行的轨迹尾点（均含源时间与到达时间） |
| `speed_scale` / `path_speed_fraction` / `constraint` / `braking_s` | 共享倍率、求解器允许速度比例、限速原因与排队制动时间 |
| `planner` | 本帧策略、队列比例、剩余速度请求、预估受限关节及余量、求解时间、辅助量和回退原因，具体字段随分支变化 |
| `control_cycle_s` / `tick_interval_s` / `expired_sources` | 单步耗时、控制周期与按到期排序的超时链路 |

- **离线预览参数**：`preview.py` 支持 `--output-dir <目录>`（默认 `outputs/generated_images/gamepad_control/`）；`stack_supervisor.py` 由 `run.py` 内部传入 `--lifeline-fd` 与 `--logs`。
