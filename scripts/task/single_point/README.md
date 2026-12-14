# 官方单点规划与控制

使用 AgileX 官方 MoveIt 2 + RViz 界面进行单点 `Plan` / `Execute`（底层为官方 ROS 驱动与 `pyAgxArm`，参数基线见 [baseline.json](../../../config/baseline.json)）。

## 实机单点规划

先关闭其他实机控制栈，通过 [CAN 控制面板](../../tools/control_panel/README.md) 完成 CAN 连接与使能，再运行：

```bash
# 带 D405 连接件碰撞模型（省略 effector_type 或填 none 使用裸法兰）
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/start_moveit.sh effector_type:=d405_connector
```

1. 等待 MotionPlanning 面板和模型加载，核对 RViz 姿态与实物一致。
2. 在 **MotionPlanning → Planning** 选规划组 `arm`，起点选 `<current>`。
3. 拖动交互球，点 **Plan** 确认轨迹和现场空间无碰撞，再点 **Execute**。

## 离线模型与规划（不连实机）

使用独立空闲 Domain，无需连接 CAN 或使能：

```bash
PIPERL_ROS_DOMAIN_ID=88 bash scripts/piperl/run.sh ros2 launch \
  agx_arm_moveit demo.launch.py arm_type:=piper_l \
  effector_type:=d405_connector follow:=false
```

- 选用 `d405_connector` 时，实机与仿真全零姿态支撑杆均朝上（详见 [D405 末端零位](../../../config/terminal_connector/README.md#全零姿态与-j6-零位偏置)）。
- 更多官方参数见 [官方 MoveIt 说明](../../../piperl_ws/src/agx_arm_ros/src/agx_arm_moveit/README.md)。
