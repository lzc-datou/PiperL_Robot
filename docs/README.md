# 文档目录

## 日常操作指南

| 目标 | 文档 |
| --- | --- |
| 连接手柄并跑三维仿真 | [手柄连接与仿真](../scripts/tools/gamepad_control/README.md) |
| 用手柄控制实机 | [手柄首次实机操作](../scripts/tools/gamepad_control/REAL_MACHINE.md) |
| CAN 连接、使能、MoveJ 回零、重置、阻尼急停 | [控制面板](../scripts/tools/control_panel/README.md) |
| 核对 MIT 速度、协议和伺服实现 | [MIT 模式资料索引](MIT模式资料索引.md) |
| 鼠标拖动末端 / 单点伺服 | [RViz 六轴伺服](../scripts/task/servo_tracking/README.md) |
| 棋盘格 / ArUco 视觉伺服 | [视觉伺服](../scripts/task/visual_servo/README.md) |
| MoveJ 200 Hz 理想仿真、验收与厂家底层参数 | [视觉伺服任务进展与实时控制方案](视觉伺服任务进展与实时控制方案.md) |
| MoveJ 响应试验与 D405 实机闭环 | [操作员验收说明](MoveJ实机验收.md) |
| 30 Hz 视觉、200 Hz 控制与实机验收路线 | [MoveJ 视觉伺服 Goal 方案](MoveJ视觉伺服Goal方案.md) |
| 双相机 ArUco 多点采摘 | [ArUco 多点任务](../scripts/task/aruco_board_visit/README.md) |
| 官方单点 Plan/Execute | [单点规划](../scripts/task/single_point/README.md) |
| 茉莉花多点访问进度、已验证能力及测试命令 | [茉莉花多点任务进度](茉莉花多点任务进度.md) |
| 多点连续规划与执行 | [多点任务](../scripts/task/multi_point/README.md) |
| 静态避障与路径对比 | [避障任务](../scripts/task/obstacle_avoidance/README.md) |
| 关节监控、限位记录与存点 | [监控工具](../scripts/tools/monitoring/README.md) |
| 工具点 / 工具轴标定 | [TCP 标定](../scripts/tools/tcp_calibration/README.md) |
| D405 预览与眼在手上标定 | [手眼标定](../scripts/tools/handeye_calibration/README.md) |
| D405 深度与 PnP 精度验证 | [D405 深度精度验证](../scripts/tools/d405_depth_accuracy/README.md) |

## 环境、架构与参考

- [环境准备与构建](环境准备.md) · [常用命令速查](手动命令.md)
- [项目结构与控制接口](项目结构与控制接口.md) · [Servo 控制接口](Servo控制接口.md)
- [手柄模式与参数参考](../scripts/tools/gamepad_control/REFERENCE.md)
- [D405 末端装配与碰撞模型](../config/terminal_connector/README.md)
- [任务目录](../scripts/task/README.md) · [工具目录](../scripts/tools/README.md) · [共用模块](../scripts/task/common/README.md) · [RViz 面板](../scripts/task/multi_point/rviz_panel/README.md)
- [测试与集成入口](../tests/README.md) · [文档审计工具](../scripts/tools/maintenance/README.md)

## 验证矩阵与历史归档

- 当前验证：[手柄验证矩阵](../scripts/tools/gamepad_control/VALIDATION.md) · [Servo 验证矩阵](../scripts/task/servo_tracking/VALIDATION.md) · [ArUco 多点验收](../scripts/task/aruco_board_visit/VALIDATION.md)
- 历史归档（仅供参考，不作当前操作依据）：
  - [手柄原开发方案（2026-11-14）](history/gamepad_control/2026-11-14-development-plan.md)
  - [手柄历史验证（2026-11-17）](history/gamepad_control/2026-11-17-validation-history.md)
  - [Servo 历史验证（2026-11-17）](history/servo_tracking/2026-11-17-validation-history.md)

## 硬件与官方参考

- [PiPER-L 公开资料](PiPER-L公开资料.md)
- [RealSense D405 公开资料](RealSense-D405公开资料.md)
- [官方源码版本记录](../config/source_versions.json) · [官方 ROS 说明](../piperl_ws/src/agx_arm_ros/README.md)
