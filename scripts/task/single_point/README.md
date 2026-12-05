# 官方单点规划与控制

## 打开实机规划界面

先完成 [环境准备](../../../docs/环境准备.md)，结束其他实机控制程序。按 [控制面板说明](../../tools/control_panel/README.md) 连接 CAN、点击“机械臂使能”并等待六轴确认，再启动：

```bash
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/start_moveit.sh effector_type:=d405_connector
```

本目录提供 AgileX 官方 MoveIt 2 + RViz 操作说明，不新增规划执行程序。底层使用官方 ROS 驱动和 pyAgxArm，SDK 本身不是图形规划界面。

入口同时启动官方驱动、MoveIt 和 RViz。`effector_type:=d405_connector` 将连接件和相机纳入规划碰撞检测。实机启动会初始化 SDK，自动使能默认关闭。驱动默认参数见 [baseline.json](../../../config/baseline.json)。

## 规划与执行

1. 等待 MotionPlanning 面板和模型加载，核对新鲜实机反馈与模型姿态。
2. 在 **MotionPlanning → Planning** 选择 `arm`，起点设为 `<current>`。
3. 拖动交互标记，点击 **Plan**，检查轨迹与现场空间。
4. 确认状态正常后点击 **Execute**。目标、起点、模型或场景变化后重新规划。

Plan 只预览，Execute 会控制实机。Executed 不等于实测到位，需对照反馈与实物。保持面板只用于必要的阻尼急停，不在运动中回零或重置。急停恢复时先结束旧控制会话和驱动，经面板恢复使能后再重启规划入口。

## 离线模型与规划

退出该 Domain 的所有实机控制程序，再运行：

```bash
PIPERL_ROS_DOMAIN_ID=88 bash scripts/piperl/run.sh ros2 launch \
  agx_arm_moveit demo.launch.py arm_type:=piper_l \
  effector_type:=d405_connector follow:=false
```

实机和离线入口省略末端选项时都使用裸法兰，也可明确写 `effector_type:=none`。单点任务的选项采用 ROS 2 launch 写法 `effector_type:=d405_connector`，与伺服任务的 `--effector-type d405_connector` 对应。选用该装配时，两种模型的全零姿态均为支撑杆朝上。[末端零位说明](../../../config/terminal_connector/README.md#相机连接杆的全零姿态)

此方式不启动实机驱动，不需要面板连接或使能。同一 Domain 的已有驱动仍可能消费控制话题，不能仅凭 `follow:=false` 判断与实机隔离。

可换一个空闲的 ROS Domain 做离线规划。运行状态和规划结果在终端与 MotionPlanning 面板查看，项目启动环境的 ROS 日志位于 `outputs/ros_logs/`。

更多参数见 [官方 MoveIt 说明](../../../piperl_ws/src/agx_arm_ros/src/agx_arm_moveit/README.md)，日常入口见 [项目文档](../../../docs/README.md)。
