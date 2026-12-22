# 实用工具目录

与实机手柄配合采样或监控时，保持 `PIPERL_ROS_DOMAIN_ID` 一致（手柄示例为 `64`）；纯 CAN 读取与离线工具无需指定域号。

| 工具 | 作用 |
| --- | --- |
| [gamepad_control](gamepad_control/README.md) | 手柄控制（单轴 / 笛卡尔 / 笛卡尔单轴、自定义 TCP、仿真与实机） |
| [control_panel](control_panel/README.md) | 硬件准备：CAN 连接、使能、重置、回零、阻尼急停 |
| [payload_identification](payload_identification/README.md) | 只读采集与回放，按 MIT 或 MoveJ 静态辨识末端质量与法兰系质心，可配对空载记录 |
| [monitoring](monitoring/README.md) | 关节与 TCP 实时监控、关节范围记录、点位保存、手柄链路采样、D405 茉莉花二维跟踪预览 |
| [tcp_calibration](tcp_calibration/README.md) | 工具点与工具轴标定、独立复核、MoveIt / 手柄导出 |
| [handeye_calibration](handeye_calibration/README.md) | D405 三合一预览与眼在手上标定 |
| [jasmine_edge_kit](jasmine_edge_kit/README.md) | 茉莉花 YOLO26s + BoT-SORT、SAM2.1 Tiny 和二维观测回放 |
| [d405_depth_accuracy](d405_depth_accuracy/README.md) | D405 深度、RGB PnP 与测针参考四角精度对比 |
| [maintenance](maintenance/README.md) | 项目 Markdown 链接与规范只读审计 |
| [ui](ui/README.md) | 独立 PyQt5 工具共用的样式与图标资源 |

日常硬件准备统一走 [控制面板](control_panel/README.md)，完整入口见 [文档目录](../../docs/README.md)。
