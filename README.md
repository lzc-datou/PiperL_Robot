# PiperL_Robot

PiPER-L 机械臂控制项目，基于 AgileX 官方 ROS 2、MoveIt 2 和 `pyAgxArm`。

## 快速上手（手柄控制）

1. **准备环境**：首次使用或换电脑先按 [环境准备](docs/环境准备.md) 构建。
2. **先跑仿真**：不连实机，用虚拟机械臂核对手柄方向、LB/B 逻辑和模式切换，见 [手柄连接与仿真](scripts/tools/gamepad_control/README.md)。
3. **硬件上电使能**：关闭旧控制程序，用 [CAN 控制面板](scripts/tools/control_panel/README.md) 连接 CAN → 点击“机械臂使能”→ 等状态确认。
4. **实机控制**：按 [首次实机操作](scripts/tools/gamepad_control/REAL_MACHINE.md) 启动实机手柄，从低速单轴开始确认方向与停机。

**核心操作速记**（详见 [手柄参考](scripts/tools/gamepad_control/REFERENCE.md)）：
- **许可与急停**：按住 `LB` 允许运动，松开即停；按 `B` 立即停止并锁定，需显式解除。
- **三种模式**：`单轴控制`（默认 J1）、`笛卡尔控制`、`笛卡尔单轴`，共用底栏速度百分比。
- **参考系与 TCP**：位姿卡可切换基座轴 / 工具轴 / 自定义工件坐标系，TCP 菜单可切换或新建工具点。

> [!IMPORTANT]
> - 同一台机械臂同时只能运行**一套**运动控制栈（不同 ROS Domain 仍共享物理 CAN）。
> - 实机启动前先用面板使能；急停恢复需先关闭旧控制栈，再用面板重置、使能，然后重启。
> - 软件停止和面板阻尼急停均不能替代现场物理急停按钮。

## 功能入口

| 场景 | 文档 | 硬件影响 |
| --- | --- | --- |
| 手柄检测与仿真 | [手柄控制](scripts/tools/gamepad_control/README.md) | 离线，不连实机 |
| 手柄控制实机 | [首次实机操作](scripts/tools/gamepad_control/REAL_MACHINE.md) | 连接实机 |
| CAN 连接 / 使能 / 重置 / 阻尼急停 | [控制面板](scripts/tools/control_panel/README.md) | 操作 CAN（`--demo` 离线） |
| 鼠标拖动末端 / 单点伺服 | [RViz 六轴伺服](scripts/task/servo_tracking/README.md) | 按 `sim` / `real` 区分 |
| 官方单点规划执行 | [单点规划](scripts/task/single_point/README.md) | 支持实机 / 离线 |
| 多点连续规划执行 | [多点任务](scripts/task/multi_point/README.md) | 连接实机反馈与执行链 |
| 静态避障与路径对比 | [避障任务](scripts/task/obstacle_avoidance/README.md) | 纯预览离线；交互执行连实机 |
| 棋盘格 / ArUco 视觉伺服 | [视觉伺服](scripts/task/visual_servo/README.md) | 仿真 / 只读预览 / 实机，含 D405 预测跟踪人工复测 |
| 双相机 ArUco 多点采摘 | [ArUco 多点任务](scripts/task/aruco_board_visit/README.md) | 仿真 / 实机双相机 |
| 关节监控、限位记录、示教存点 | [监控工具](scripts/tools/monitoring/README.md) | 只读反馈 |
| 工具点与工具轴标定 | [TCP 标定](scripts/tools/tcp_calibration/README.md) | 离线复算 / 现场采样 |
| D405 预览与眼在手上标定 | [手眼标定](scripts/tools/handeye_calibration/README.md) | 仅采样，不自动移动机械臂 |
| D405 深度与 PnP 精度验证 | [D405 深度精度验证](scripts/tools/d405_depth_accuracy/README.md) | 只读图像、深度与位姿 |
| 茉莉花识别与目标跟踪 | [YOLO26s、BoT-SORT 与 SAM2](scripts/tools/jasmine_edge_kit/README.md) | 离线或只读相机，输出二维观测 |

## 环境与核心文档

运行环境：Ubuntu 24.04 · ROS 2 Jazzy · Python 3.12（`.venv-piperl` + `piperl_ws`）。所有终端统一通过 `scripts/piperl/run.sh` 执行，默认 ROS Domain 43（手柄示例用 64）。

- [完整文档索引](docs/README.md)
- [环境准备与构建](docs/环境准备.md)
- [项目结构与控制接口](docs/项目结构与控制接口.md)
- [Servo 控制接口与调参](docs/Servo控制接口.md)
- [D405 末端装配与碰撞模型](config/terminal_connector/README.md)
- [验证矩阵：手柄](scripts/tools/gamepad_control/VALIDATION.md) · [Servo](scripts/task/servo_tracking/VALIDATION.md) · [测试入口](tests/README.md)
- [官方源码版本](config/source_versions.json) · [官方 ROS 说明](piperl_ws/src/agx_arm_ros/README.md)
