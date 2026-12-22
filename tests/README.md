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

控制面板离线测试 `test_control_panel.py` 和 `test_control_panel_ui.py` 核对四条指令的报文、回零速度、端口占用、取消操作与五按钮界面。`test_gamepad_coordination.py` 还验证本机 Unix 套接字通信、面板协同回零、使能授权、B 停止和示教后 CAN 接管。使用模拟发送器、临时锁和假服务，需项目 ROS 环境和本机 Unix 套接字权限。测试禁止使用实际 CAN。

其他工具专项回归包括 `test_gamepad_bridge_upgrade.py`、`test_gamepad_queue_upgrade.py`、`test_gamepad_constraints_upgrade.py`、`test_tools_ui_upgrade.py`、`test_monitoring_upgrade.py`、`test_d405_quality_upgrade.py` 和 `test_maintenance_upgrade.py`。

### 茉莉花多点任务离线回归

覆盖手眼与 TCP、彩深消息、推理通信、近邻识别、姿态筛选、往返执行与安全检查。需已安装 RealSense 消息。光栅测试依赖[仿真资源](../scripts/task/jasmine_multi_point/README.md#重建仿真资源)。

```bash
PIPERL_ROS_DOMAIN_ID=96 bash scripts/piperl/run.sh bash -ec 'source .deps/handeye_ws/install/realsense2_camera_msgs/share/realsense2_camera_msgs/local_setup.bash; python -Bm unittest tests.test_jasmine_camera tests.test_jasmine_camera_ros tests.test_jasmine_multi_point'
```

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
| `test_unified_servo.py` | 五维目标、法向锁存、大幅平移与自由滚转、间隙下界与精查、突然反向、松手、不可达目标及两条 150 mm/s 轨迹，离线 MoveIt，无硬件 |
| `servo_ideal_rviz.py` | 自动开关鼠标 RViz 纯仿真并模拟平移、调向和松手，使用空闲隔离域运行 `PIPERL_ROS_DOMAIN_ID=97 bash scripts/piperl/run.sh python -m tests.servo_ideal_rviz`，加 `--large-drag` 测试首个样本沿 Y 移动 80 mm 时允许超过旧滚转范围的预览解 |
| `test_visual_movej.py` | 100/200 Hz Guard、位置通道独占、跟随误差、间隔超时、假 SDK 调用 |
| `visual_movej_ideal.py` / `test_visual_movej_ideal.py` | [200 Hz MoveJ 理想仿真与全程验收](../docs/视觉伺服任务进展与实时控制方案.md)，用 `--headless --realtime` 核对 5 ms 截止期和连续超时，需 MoveIt Python 环境，无设备连接 |
| `servo_zeroedge_mock_real.py` / `servo_zeroedge_ik_probe.py` | Domain 89 无驱动模拟实机分支与 IK 种子对比 |

*注：`servo_singularity_integration.py` 与 `servo_modes_integration.py` 为旧版本历史脚本，断言已与当前 DLS 行为不同。*

### 茉莉花静态多点任务的帧龄回归

需要 GPU、已准备的茉莉花仿真资源和空闲域 95。以下命令仅启动共享内存模拟链路。在密集四花场景 P4 的到位检查中注入 243.4 ms 和 273.6 ms 的旧帧后恢复至 35 ms。检查只出现一次告警和一次恢复，全部四颗均返回 O。结果在 `outputs/tasks/jasmine_multi_point/<会话>/events.jsonl` 和 `summary.json`。

```bash
PIPERL_ROS_DOMAIN_ID=95 bash scripts/piperl/run.sh env \
  RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT \
  FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/scripts/task/visual_servo/config/local_rgbd.xml" \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 \
  bash -ec 'source .deps/handeye_ws/install/realsense2_camera_msgs/share/realsense2_camera_msgs/local_setup.bash; exec python -Bm tests.jasmine_locked_age_sim'
```

## 3. 纯数学性能对照

- `servo_control_benchmark.py`：对比五种笛卡尔控制律。
- `servo_release_braking_benchmark.py`：对比松手制动策略。
- 均基于理想 TCP 速度对象，不含动力学与碰撞，说明见 [Servo 控制接口](../docs/Servo控制接口.md)。

## MoveJ 异频观测和输出链

在仓库根目录串行运行。前两行只用仿真时钟，每个速度含起步和十周期。最后一行覆盖原曝光有效期、异常帧、量化、Guard 端点、相机档案与官方驱动桩。全程无实机连接。

```bash
PIPERL_ROS_DOMAIN_ID=96 bash scripts/piperl/run.sh env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python -m tests.visual_multirate --source sampled
PIPERL_ROS_DOMAIN_ID=96 bash scripts/piperl/run.sh env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python -m tests.visual_multirate --source rgb
PIPERL_ROS_DOMAIN_ID=96 bash scripts/piperl/run.sh python -m pytest -q tests/test_visual_multirate.py tests/test_visual_movej.py tests/test_visual_movej_candidate.py
```

可用 `--cases combined --speeds 150 --cycles 2 --phases 0 .25 .5 .75` 检查采样相位。加 `--methods hold linear polynomial` 对比保持、匀速、因果多项式。任一工况保护停机或未满足 1 mm、2° 时返回非零，结果仍写入 `outputs/tasks/visual_servo/multirate/<时间>/results.json`。墙钟与 RViz 见[任务说明](../scripts/task/visual_servo/README.md#异频视觉与-movej-候选)。

在同一理想位置执行器下复现 [MetricMotion 与 FrameMotion 对照](../docs/MoveJ实机验收.md#预测器同条件对照)。去掉 `--latency-ms 53.5` 即可测试零附加延迟。改为 `--source sampled` 可绕过渲染和 PnP，仍只给 30 Hz 的相机观测。该入口不连接 CAN。

```bash
PIPERL_ROS_DOMAIN_ID=96 bash scripts/piperl/run.sh env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  python -m tests.visual_multirate --source rgb --cases combined --speeds 150 \
  --cycles 2 --phases 0 .5 --methods metric frame --latency-ms 53.5
```
