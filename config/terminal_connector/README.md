# PiPER-L 的 d405_connector 末端

`effector_type:=d405_connector` 加载末端连接件、相机支架和 D405。裸法兰用 `effector_type:=none`。官方夹爪和灵巧手使用各自的 `effector_type`。项目通过 `scripts/piperl/run.sh` 把对应的 URDF 和 SRDF 加载到 MoveIt。

| 使用 `d405_connector` 的入口 | 碰撞几何 |
| --- | --- |
| 实机手柄、普通伺服、视觉伺服 | 机械臂本体 |
| 单点、多点、避障、四板访问等 MoveIt 规划任务 | 机械臂本体和新末端 |
| 仿真，包括手柄和伺服仿真 | 机械臂本体和新末端 |

MoveIt 使用表中的几何检查场景障碍物。实机持续控制和会话内回位共用一套模型，RViz 中显示完整装配。规划任务接入外部 MoveIt 时，核对运行模型与任务配置中的 `effector_type`。

## 启动和查看

```bash
PIPERL_ROS_DOMAIN_ID=88 bash scripts/piperl/run.sh ros2 launch \
  agx_arm_moveit demo.launch.py arm_type:=piper_l \
  effector_type:=d405_connector follow:=false
```

这条命令使用模拟关节。RViz 的 MotionPlanning 显示项里，可以在 `Scene Robot` 下打开 `Show Robot Collision` 查看碰撞体。修改安装参数或切换模型后，重新启动 MoveIt 和 RViz。

实机官方规划入口接受 `bash scripts/piperl/start_moveit.sh effector_type:=d405_connector`。共享伺服配置在仿真和实机均默认用裸法兰，伺服、视觉伺服和手柄都可用 `--effector-type d405_connector` 显式挂载。各任务的默认配置与操作命令见 [D405 末端选择](../../scripts/task/README.md#d405-末端选择)。

## 相机连接杆的全零姿态

选用 `d405_connector` 后，实机模型和仿真模型在六轴读数全为 0° 时，支撑杆都朝上，D405 后安装孔中点在法兰上方约 139 mm。沿 J6 轴看，杆的长轴与基座 +Z 的投影对齐。J6 轴比水平面抬高约 5°，杆在三维空间中与基座 +Z 约差 5°。

以当前法兰孔位装配，CAD 推算的新零位对应原模型 J6 的 +161.875°。实机模型将 `real_joint6_zero_offset_deg` 加到装配固定关节的安装角，连接件的外观和碰撞体随之旋转。实机继续使用驱动坐标、现有关节限位和 TCP 定义。现场角度可用实体支架在同一组反馈下的方向核对。参数见 [mount.yaml](mount.yaml)。

仿真在 J6 本身应用 `joint6_zero_offset_deg`，RViz、MoveIt 和控制器共用一套关节坐标。这一标定适用于带连接件和裸法兰两种仿真。当前仿真 J6 限位约为 −331.875° 至 +8.125°。上面的离线命令默认从全零启动。任务启动时显示的其他姿态由对应的初始关节配置或任务点决定。配置见 [simulation.yaml](../simulation.yaml)。

既有任务中的原始 J6 点位会按 `仿真角 = 原始角 − 零位偏置` 换算，保持相同物理姿态。伺服配置默认使用 `simulation_joint_coordinates: nominal`。用仿真新坐标填写 `initial_joints` 和 `ready_joints` 时，设为 `calibrated`。

## 装配基准

单点、多点、避障、四板访问、伺服、视觉伺服和手柄都通过同一条固定关节链把选中的装配接到 `link6`。复用已有 MoveIt 或 RViz 时，应先结束加载旧 URDF 的会话，再以所需的末端选项重新启动。

| 内容 | 基准或参数 |
| --- | --- |
| `terminal_connector_link` | [原 STEP 装配](../../external/models/末端安装连接件_261125.STEP)的六孔圆心，贴合面置于 `link6` 的原点。STEP 连接件的 +Y 映射到法兰 +Z。 |
| `flange_yaw_deg` | [mount.yaml](mount.yaml) 中的法兰孔位角。默认 18.125°，来自 PiPER-L 法兰模型的孔系。Ø27 mm 六孔均布，实物使用其他孔位时每档相差 60°。 |
| `real_joint6_zero_offset_deg` | 原模型的 J6 在驱动报告 0° 时对应的转角，实机装配使用。仿真由关节本身应用零位偏置。 |
| `terminal_camera_plate_link` | 相机板的固定姿态取自 STEP 装配。实际锁紧角改变时，更新 [tool.xacro](tool.xacro) 中 `terminal_camera_plate_joint` 的固定变换。 |
| `d405_slot_offset_mm` | D405 背面 20 mm 孔距与两条槽匹配。默认使用槽中点。沿板 +Z 为正，槽直段的调整范围为 −15 至 +15 mm。 |
| `d405_housing_link` | 原点在背面两孔中点，+Z 指向相机前方。使用 RealSense 官方外观网格与覆盖制造尺寸公差的箱体。 |

碰撞范围包括 STEP 中的连接件、相机板、刚性风管、执行管头和装配中的刀口、螺钉，以及 D405 外壳。安装底板使用固定连杆 `terminal_mounting_plate_link` 单独承载两块碰撞几何。沿 J6 轴，底板与腕部 `link5` 的几何跨不过各自的轴向边界，始终至少相距约 0.6 mm。SRDF 将这对固定间隙纳入允许碰撞矩阵，避免 Servo 按 10 mm 自碰撞阈值持续减速。底板仍与其他可相对运动的连杆及场景障碍检查碰撞，风管、支架和相机仍纳入腕部碰撞检查。外接软管和 USB 线缆的位置由现场布置决定，超出当前碰撞范围。

`tcp_link` 继续使用现有 TCP 偏置。吸口作为规划目标时，填入实测 TCP。`d405_housing_link` 用于几何，视觉定位继续用手眼标定的相机变换。实机换装或调整相机后，按新的固定位置做手眼标定。

原始 STEP 用毫米，导出的外观 STL 保留毫米，URDF 用 `0.001` 转为米。D405 外观来自 RealSense, Inc. 的 [realsense-ros 4.59.2](https://github.com/realsenseai/realsense-ros/tree/4.59.2/realsense2_description)（本地版本 `9603068`），随网格保留 [Apache 2.0 许可](meshes/REALSENSE_LICENSE)。机械尺寸和安装孔见 [D400 数据手册](https://www.realsenseai.com/wp-content/uploads/2026/03/RealSense-D400-Series-Datasheet-Mar-2026.pdf)表 3-54 和图 10-14。
