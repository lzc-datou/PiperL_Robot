# 任务共用模块

供 `multi_point`、`obstacle_avoidance` 等任务导入，不单独运行（多点操作见 [多点任务](../multi_point/README.md#启动)）。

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
