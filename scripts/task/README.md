# 任务目录

所有任务均走官方 MoveIt / Servo 执行链，不自行直发 CAN 指令；实机启动前须先通过 [CAN 控制面板](../tools/control_panel/README.md) 完成连接与使能。

| 任务 | 作用 |
| --- | --- |
| [single_point](single_point/README.md) | 官方 RViz 单点 Plan/Execute 与离线模型预览 |
| [multi_point](multi_point/README.md) | 多点连续规划、RViz 面板、任务切换与虚拟障碍物 |
| [obstacle_avoidance](obstacle_avoidance/README.md) | 多点多障碍物有/无避障双路径对比与交互执行 |
| [servo_tracking](servo_tracking/README.md) | RViz 鼠标六轴连续伺服、单点/恢复/回零与工作空间显示 |
| [visual_servo](visual_servo/README.md) | 棋盘格 / ArUco 定距视觉伺服（仿真、只读预览、实机） |
| [aruco_board_visit](aruco_board_visit/README.md) | 双相机（全局 + 腕部 D405）ArUco 多点模拟采摘 |
| [common](common/README.md) | 多点与避障共用的配置、反馈、场景、规划与进程管理层 |

默认 ROS Domain 为 `43`（手柄联动为 `64`），任务输出统一保存在 `outputs/tasks/<任务名>/`（鼠标 Servo 在 `outputs/servo_tracking/`）。

## D405 末端选择

| 入口 | 默认末端 | 启用 D405 装配方式 |
| --- | --- | --- |
| [伺服](servo_tracking/README.md#末端选择)、[视觉伺服](visual_servo/README.md#启动图像闭环仿真)、[手柄](../tools/gamepad_control/README.md#2-启动虚拟机械臂) | 裸法兰 | `--effector-type d405_connector` |
| [单点](single_point/README.md) | 裸法兰 | `effector_type:=d405_connector` |
| [多点](multi_point/README.md#末端选择) | 随附配置已选 D405 | 点位 YAML 中 `settings.effector_type` |
| [避障](obstacle_avoidance/README.md#配置目录与场景) | A–I 示例已选 D405；简单示例为裸法兰 | 点位 YAML 中 `settings.effector_type` |
| [四板访问](aruco_board_visit/README.md#仿真) | 任务 YAML 已选 D405 | `--effector-type d405_connector` |

规划与仿真任务会加载 D405 碰撞体；实机伺服/视觉伺服/手柄仅显示装配、实时碰撞检查针对机械臂本体。切换末端后须重启加载模型的会话，详见 [D405 末端装配](../../config/terminal_connector/README.md)。
