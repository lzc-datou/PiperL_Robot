# 任务共用模块

供 `multi_point`、`obstacle_avoidance` 等任务导入，不单独运行（多点操作见 [多点任务](../multi_point/README.md#启动)）。

## 五维伺服

[servo/](servo/) 提供不依赖 ROS 节点的控制数学。输入采用基座 `base_link`、米、弧度、单调秒和 xyzw 四元数。两项任务先完成来源相关的检查，随后交给公共层。

| 模块 | 分工 |
| --- | --- |
| [target](servo/target.py)、[geometry](servo/geometry.py) | 保存获准目标的来源、版本、有效期、位置、法向与可选导数，检查时序 |
| [motion](servo/motion.py)、[feedback](servo/feedback.py)、[cartesian_control](servo/cartesian_control.py) | 因果估计、同一时刻的误差反馈、前馈和制动 |
| [kinematics](servo/kinematics.py)、[velocity](servo/velocity.py)、[qp](servo/qp.py) | FK、雅可比、制动包络和统一五维关节求解 |
| [joint_qp](servo/joint_qp.py)、[roll_relief](servo/roll_relief.py)、[clearance](servo/clearance.py) | 约束求解、自由滚转与连接件间隙 |
| [controller](servo/controller.py)、[executor](servo/executor.py) | 理想位置仿真的 200 Hz 闭环与零阶保持。仅用于仿真 |
| [timing](servo/timing.py) | 理想仿真的单调时钟、整拍计算、控制线程 CPU 时间、唤醒延迟和连续超时 |
| [joint_velocity](servo/joint_velocity.py) | MoveJ 角度量化、ROS Guard 使用的关节滤波与制动 |

[servo_sim](servo_sim.py) 提供独立 MoveIt 复核。[servo_rviz](servo_rviz.py)、[sim_display](sim_display.py) 和 [servo_messages](servo_messages.py) 处理显示和消息转换。黄模只用于展示。旧任务导入路径重导出公共实现，修改控制数学请改公共模块。完整 ROS 链路保留 MoveIt Servo、Guard 和官方驱动。

鼠标与视觉的五维任务共用自由滚转策略。位置与工具 +Z 的方向决定跟踪误差，QP 对当前工具轴上的角速度施加小权重，限制无效自转。参考姿态仅用于角度记录。关节避限和连接件避让产生的附加速度仍受速率、加速度与可行区间限制。完整姿态单点继续约束三个旋转自由度。

理想仿真逐拍核验 MoveIt FK、自碰撞和工作空间，并记录相对滚转。连接件间隙用 URDF 碰撞体外接半径和 J4～J6 相对转角，计算距最近一次精确 FCL 查询的最大位移。只有保守下界达到 12 mm 才直接通过，否则同步精查。模型不支持该几何界时同样精查。已执行位置触发下一拍所需的距离和梯度预取，刷新时必须等到结果可用。自动验收在控制结束后用精确距离复核所有可能刷新最小值的候选点。见[自由滚转与实时性复测](../../../docs/视觉伺服任务进展与实时控制方案.md#自由滚转验证)。

异频仿真先将 30 Hz 光学观测变换到基座系，再由 [FrameMotion](../visual_servo/frame_motion.py) 拟合运动。`TrackingTarget.stamp` 为预测时刻，`observed_at` 为原始曝光。预测不产生新版本或延长有效期。稀疏观测对应的 200 Hz 理想执行会给量化后的速度变化预留余量，逐拍复查关节、制动与视野。鼠标和原同步观测仍用既有控制参数。详见[异频视觉验证](../../../docs/视觉伺服任务进展与实时控制方案.md#异频视觉验证)。

## 模块清单

| 文件 | 职责 |
| --- | --- |
| `piper_l.py` | 按固件档位创建 PiPER-L 官方驱动，提供原生运动、CPV、MIT、反馈、参数和末端接口。 |
| `schema.py` | 校验任务配置与监控快照，统一米制位置与四元数/RPY |
| `pose.py` | 固定轴 RPY ↔ 四元数换算、笛卡尔位置/姿态误差 |
| `board_depth.py` | D405 原生深度反投影、ROI 筛选、板面与中心估计 |
| `aruco.py` | ArUco 解码、亚像素角点细化与板观测坐标变换 |
| `joint_bounds.py` | 从当前 URDF 读取六轴位置限位并校验关节值 |
| `ros_context.py` | ROS 生命周期、服务请求与 FK（不初始化 SDK/CAN） |
| `robot_feedback.py` | 真实反馈新鲜度、使能诊断与停稳窗口判断 |
| `moveit_client.py` | MoveIt 规划、官方执行 Action、取消与到位复核 |
| `planning_scene.py` | 按前缀（默认 `multi_point/`）管理虚拟障碍物与场景指纹 |
| `runtime.py` | 官方链路复用/拉起、独立 `task.rviz` 生成与自有进程清理 |
| `process_cleanup.py` | 按进程组逐级终止（SIGINT → SIGTERM → SIGKILL） |
| `run_logger.py` | 每次运行的配置快照、分段与结果日志 |
| `ui_theme.hpp`、`rviz_theme.qss`、`rviz_window.hpp` | RViz 面板局部自适应字号、两行状态详情与首次窗口适配 |

## 关键约定

- **到位与停留复核**：笛卡尔规划默认按到位容差的一半留余量；执行结束后用新鲜实测关节 FK 在停稳窗口内复核关节与 TCP 误差，停留期间持续核验，超限直接报错不盲目补发。
- **控制门恢复**：显式 `recover` 检查旧动作终止、反馈健康且停稳后，在闭门状态下同步保持目标再开门（不自动使能，不续跑旧轨迹）。
- **默认缩放**：`schema.DEFAULTS` 速度/加速度缺省 `0.10`；随附多点配置显式设为 `0.30`，避障配置设为 `0.15`。
- **RViz 主题与窗口**：修改 `ui_theme.hpp` / `rviz_theme.qss` 后须运行 `bash scripts/piperl/build.sh` 重编插件；样式仅作用于自有面板，不覆盖官方 MotionPlanning。

## PiPER-L 官方 SDK 入口

通过 `from scripts.task.common import create_piper_l` 获取该固件对应的官方驱动实例。默认 CAN 口来自项目 `config/baseline.json`，也可显式指定。固件档位按机械臂实际版本选择，见[官方固件对照表](../../../external/pyAgxArm/docs/piper/firmware_reference.md)。方法名、参数、返回值以及分版本新增的方法全部沿用[官方 API 手册](../../../external/pyAgxArm/docs/piper/piper_api.md)。

| 需求 | 返回实例上的方法 | 语义 |
|---|---|---|
| 关节目标速度 | `move_cpv_vel(joint_index, vel)` | 每次一轴，轴号 1–6，速度 rad/s。SDK 处理轴向符号。 |
| CPV 加速、减速 | `set_cpv_acc`、`set_cpv_dcc`；查询用 `get_cpv_acc`、`get_cpv_dcc` | 单轴轮廓参数，单位 rad/s²。设置返回确认状态；查询超时可返回 None。 |
| 关节与法兰限值 | `set_joint_acc_limits`、`set_joint_angle_vel_limits`、`set_flange_vel_acc_limits` | 设置运动上限。当前公开接口没有逐拍关节加速度或 TCP 六维速度指令。 |
| 其他功能 | `move_j`、`move_js`、`move_l`、`move_mit`、`get_motor_states`、`init_effector` 等 | 由所选固件对应的驱动提供。 |

视觉和速度伺服通过 `send_mit_reference(arm, position, velocity, kp, kd)` 提交 J1 至 J6 的位置、速度和增益。该函数先校验整组参数，再逐轴调用官方 `move_mit`，前馈力矩为零。六次 CAN 写入不具备原子性；驱动在写入异常时请求阻尼急停。
