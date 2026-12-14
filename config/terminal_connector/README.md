# D405 末端连接件模型（`d405_connector`）

`effector_type:=d405_connector` 用于在 MoveIt 和 RViz 中加载末端连接件、相机支架和 D405 外壳；裸法兰用 `effector_type:=none`。

## 碰撞模型启用范围

| 入口 | 参与场景碰撞检查的几何 |
| --- | --- |
| 实机手柄、鼠标伺服、视觉伺服 | 仅机械臂本体（RViz 仍显示完整末端） |
| 单点、多点、避障、ArUco 多点等 MoveIt 规划任务 | 机械臂本体 + 新末端 |
| 全部仿真入口（含手柄 / 伺服仿真） | 机械臂本体 + 新末端 |

## 快速预览与启用

```bash
# 离线预览装配与碰撞体（RViz -> MotionPlanning -> Scene Robot -> Show Robot Collision）
PIPERL_ROS_DOMAIN_ID=88 bash scripts/piperl/run.sh ros2 launch \
  agx_arm_moveit demo.launch.py arm_type:=piper_l \
  effector_type:=d405_connector follow:=false

# 实机官方 MoveIt 规划
bash scripts/piperl/start_moveit.sh effector_type:=d405_connector
```

- 伺服、视觉伺服和手柄默认裸法兰，启动时加 `--effector-type d405_connector` 启用（详见 [D405 末端选择](../../scripts/task/README.md#d405-末端选择)）。
- 修改装配参数或切换末端后，需重启 MoveIt 和 RViz。

## 全零姿态与 J6 零位偏置

加载 `d405_connector` 后，实机和仿真在**六轴全 0°** 时支撑杆均朝上（D405 背面安装孔中点在法兰上方约 139 mm，J6 轴抬高约 5°）：
- **实机**：驱动保持原关节坐标与限位，模型通过 [mount.yaml](mount.yaml) 中的 `real_joint6_zero_offset_deg`（默认 `+161.875°`）旋转固定装配体，使显示和碰撞与实体对齐。
- **独立 servo_tracking 仿真** 使用默认配置选择 D405 时，采用与实机相同的固定装配角，J6 初值为 0°，前端孔口中心为法兰系 (0, −60, 82) mm，显式 TCP 文件优先。
- **其他仿真**：通过 [simulation.yaml](../simulation.yaml) 中的 `joint6_zero_offset_deg` 直接偏置仿真 J6 关节零位（当前限位约 `−331.875° ~ +8.125°`）。旧任务点位按 `仿真角 = 原始角 − 零位偏置` 自动换算；若在伺服配置中直接填校准后仿真角，将 `simulation_joint_coordinates` 设为 `calibrated`（默认 `nominal`）。

## 装配基准与关键参数

| 名称 | 说明 |
| --- | --- |
| `terminal_connector_link` | 源自 [STEP 装配](../../external/models/末端安装连接件_261125.STEP)，六孔圆心贴合 `link6` 原点，STEP `+Y` 对齐法兰 `+Z` |
| `flange_yaw_deg` | [mount.yaml](mount.yaml) 法兰孔位角，默认 `18.125°`（Ø27 mm 六孔均布，换孔位每档 ±60°） |
| `terminal_camera_plate_link` | 相机板姿态；改动锁紧角时同步更新 [tool.xacro](tool.xacro) 中 `terminal_camera_plate_joint` |
| `d405_slot_offset_mm` | D405 沿安装槽直段的偏移（默认 0，范围 `−15 ~ +15 mm`，沿板 `+Z` 为正） |
| `d405_housing_link` | 原点在背面 20 mm 孔距中点、`+Z` 朝前；外壳网格源自 [realsense-ros 4.59.2](https://github.com/realsenseai/realsense-ros/tree/4.59.2/realsense2_description)（见 [Apache 2.0 许可](meshes/REALSENSE_LICENSE)） |

**注意事项**：
- 安装底板（`terminal_mounting_plate_link`）与 `link5` 固定间隙约 0.6 mm，SRDF 已对该对连杆放行自碰撞，避免 Servo 误触发 10 mm 减速；底板与其他连杆及场景障碍物仍正常做碰撞检查。软管与 USB 线束不在碰撞模型内。
- `d405_housing_link` 仅用于几何与碰撞，视觉定位仍以手眼标定外参为准；换装或移动相机后必须重新手眼标定。
