# 实用工具目录

从下表选择要执行的操作。配合实机手柄采样或监控时，命令开头的 `PIPERL_ROS_DOMAIN_ID=64` 应与手柄一致。直接读取 CAN、设备检查和离线计算均可省略域号。

工具按用途放在独立子目录，每类 README 提供运行条件、入口、参数与输出。环境与构建入口保留在 `scripts/piperl/`。

| 工具 | 用途 |
| --- | --- |
| [gamepad_control](gamepad_control/README.md) | 单关节点动、基座轴、工具轴或工件轴笛卡尔点动、单轴步进和所选 TCP 姿态调整，支持仿真与实机 |
| [control_panel](control_panel/README.md) | 硬件准备：CAN 连接、使能、重置、回零与阻尼急停 |
| [monitoring](monitoring/README.md) | CAN 关节和 TCP 位姿监控、范围记录、点位保存及只读手柄链路采样 |
| [tcp_calibration](tcp_calibration/README.md) | 标定点采样、工具坐标系定义、TCP 参数保存及 MoveIt 导出 |
| [handeye_calibration](handeye_calibration/README.md) | `preview` 一条命令启动 D405、棋盘格或 ArUco 检测及结果窗口；眼在手上标定采样 |
| [d405_depth_accuracy](d405_depth_accuracy/README.md) | 用测针坐标对比 D405 深度和 RGB PnP 对 ArUco 四角的估计 |
| [maintenance](maintenance/README.md) | 第一方文档链接、生成物与过期操作入口的只读审计 |
| [ui](ui/README.md) | 独立 Python Qt 窗口共用的字体、色彩与控件样式 |

日常硬件操作统一使用控制面板，先连接并确认使能，再启动实机运动栈。手柄仿真不需要 CAN 或使能。完整入口见 [项目文档索引](../../docs/README.md)。
