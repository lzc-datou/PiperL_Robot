# 测试与集成验证入口

本目录包含离线回归测试（`test_*.py`）、C++ Qt 界面测试（`qt/`）、隔离仿真集成脚本和纯数学对照脚本。

## 1. 离线回归（不连机械臂）

在项目根目录按模块运行（按依赖选择是否加 `--python-only`）：

```bash
# 纯 Python 数学 / 配置 / 核心状态机
bash scripts/piperl/run.sh --python-only python -m unittest tests.test_gamepad_core -v

# 依赖 ROS 消息类型或离屏 Qt 的回归
bash scripts/piperl/run.sh python -m unittest tests.test_servo_guard_recovery -v
```

| 类别 | 主要文件 |
| --- | --- |
| 控制数学与手柄逻辑 | `test_cartesian_control.py`、`test_servo_damped_velocity.py`、`test_joint_bounds.py`、`test_gamepad_{core,modes,motion,teach_points}.py` |
| 状态机与假服务 | `test_servo_guard_recovery.py`、`test_servo_joint_motion.py`、`test_gamepad_backend.py`、`test_task_ros_messages.py` |
| 离屏 UI 与进程清理 | `test_control_panel_ui.py`、`test_gamepad_{input_lifecycle,stack_cleanup,ui_modes}.py` |
| [末端负载辨识](../scripts/tools/payload_identification/README.md) | `test_payload_can_data.py`、`test_payload_stationary.py`、`test_payload_identify.py`、`test_payload_cli.py`（仅离线与模拟接收器） |
| TCP / D405 / ArUco | `test_tcp_calibration.py`、`test_d405_effector_selection.py`、`test_aruco_board_visit.py`、`test_aruco_visual_servo.py` |
| C++ Qt 界面 | `test_rviz_layout.py`、`test_scene_editor_ui.py`、`test_motion_controls_ui.py`、`test_scene_marker_display.py` |
| ROS 桥接队列 | `test_gamepad_ros_bridge.py`（需本机 DDS） |

本轮工具专项回归还包括 `test_control_panel_mit_home.py` 的模拟六轴反馈、轨迹边界、延迟、卡滞和控制权检查，以及 `test_gamepad_bridge_upgrade.py`、`test_gamepad_queue_upgrade.py`、`test_gamepad_constraints_upgrade.py`、`test_tools_ui_upgrade.py`、`test_monitoring_upgrade.py`、`test_d405_quality_upgrade.py` 和 `test_maintenance_upgrade.py`。面板测试禁止使用实际 CAN，模拟反馈不包含负载或重力模型。

## 2. 隔离仿真集成（需独立 ROS Domain）

> [!CAUTION]
> 集成脚本会拉起 ROS 仿真节点，**禁止在运行实机任务的同一 Domain 执行**。

```bash
# 手柄全模式仿真集成（结果写入 outputs/gamepad_control/three_modes_*/）
PIPERL_ROS_DOMAIN_ID=76 bash scripts/piperl/run.sh python tests/gamepad_sim_integration.py

# 笛卡尔点动与腕部姿态专项回归
PIPERL_ROS_DOMAIN_ID=207 bash scripts/piperl/run.sh python tests/gamepad_sim_integration.py --recorded
```

| 脚本 | 验证内容 |
| --- | --- |
| `gamepad_sim_integration.py` | 三模式 12 方向 Jog、自定义 TCP、LB/B、失联锁定、贴边退回与规划回零（见 [手柄验证矩阵](../scripts/tools/gamepad_control/VALIDATION.md)） |
| `servo_integration.py` / `servo_goal_preview_integration.py` | 接入已启动的 `--mode sim` 栈，测目标、预览与反馈 |
| `servo_rotation_translation_integration.py` / `servo_live_drag_integration.py` | 自建仿真栈（Domain 91 / 94），测旋平顺序、边界恢复与 IK 延迟 |
| `aruco_board_visit_ros.py` | 双相机几何仿真、途中入队与撤离交接（支持 `--config`、`--initial-ids` 自定义布局，见 [ArUco 验收](../scripts/task/aruco_board_visit/VALIDATION.md)） |
| `visual_servo_ros.py`（支持 `--aruco`） / `visual_servo_kinematics.py` | 棋盘格 / ArUco 视觉伺服闭环与运动学（见 [视觉伺服](../scripts/task/visual_servo/README.md)） |
| `servo_zeroedge_mock_real.py` / `servo_zeroedge_ik_probe.py` | Domain 89 无驱动模拟实机分支与 IK 种子对比 |

*注：`servo_singularity_integration.py` 与 `servo_modes_integration.py` 为旧版本历史脚本，断言已与当前 DLS 行为不同。*

## 3. 纯数学性能对照

- `servo_control_benchmark.py`：对比五种笛卡尔控制律。
- `servo_release_braking_benchmark.py`：对比松手制动策略。
- 均基于理想 TCP 速度对象，不含动力学与碰撞，说明见 [Servo 控制接口](../docs/Servo控制接口.md)。
