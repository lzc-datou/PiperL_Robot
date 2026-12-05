# PiPER-L 双相机 ArUco 多点模拟采摘

## 仿真

初始化递归子模块，在项目的 ROS 2 Jazzy 环境构建，再启动任务。

```bash
git submodule update --init --recursive
bash scripts/piperl/build.sh
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh python scripts/task/aruco_board_visit/run.py \
  --mode sim --effector-type d405_connector
```

随附四板配置显式指定 `effector_type: d405_connector`，因此省略命令行选项时也会加载装配和碰撞体。命令行优先于任务 YAML。需要裸法兰仿真时，改用 `--effector-type none`。六轴全零时 D405 支撑杆朝上，任务实际显示的观察位由点位配置决定。[末端零位说明](../../../config/terminal_connector/README.md#相机连接杆的全零姿态)

在 RViz 点击 **开始任务**。仿真使用固定的全局视点和随关节运动的腕部视点。每次观测依据相机视场、深度范围和码面朝向生成。默认摆法在观察位看到 200、400，另外两块会随腕部运动入镜。面板显示当前板、待访问顺序和任务阶段。RViz 显示 TCP +Z、已确认板中心和外法向、预接近点、轨迹及规划场景。

改摆位时，可用 `--config` 加载仅包含覆盖项的 YAML。沿用默认的板号、距离和控制参数时，只写 `sim_boards` 即可。每块板的 `position_m` 为板心在 `base_link` 中的 XYZ，`rpy_deg` 依次为固定轴 Roll、Pitch、Yaw。板的局部 +Z 指向印刷面外侧。`size_m` 省略时使用 `marker_size_m`，仿真缺省 0.05 m。`sim_global_pose` 可设置全局相机在基座下的 `[x, y, z, roll, pitch, yaw]`，单位米、弧度，省略时固定在示教位腕部视点附近。可从 [默认布局](config/config.yaml) 选取两三块或改位置，`ids` 是允许入队的板号。

`--preview` 开放观察和停止入口。仿真可加 `--no-rviz`，通过以下请求启动或停止。

```bash
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh ros2 service call /piper_servo/start std_srvs/srv/Trigger '{}'
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh ros2 service call /piper_servo/stop std_srvs/srv/Trigger '{}'
```

操作员先用手柄示教全局拍摄位。任务到位停稳后，使用全局相机确认首批可见板，按实际观测安排访问。MoveIt 执行预接近，腕部 D405 持续观察，并用 RGB-D 局部伺服让工作 TCP 在板前 200 mm 对准和停稳。板号用于关联与去重。队列清空且还有未见板号时，机械臂回观察位继续等候。

一块板的接近、对准与撤离提交后，动作执行到正常撤离交接点。两路相机在此期间都能确认新板。协调器以预计撤离关节姿态为起点，枚举剩余板的访问顺序，用各段预计关节运动时间排序，并异步预规划。交接优先取最新路线中已复核的首段。新规划仍在处理时，可接续仍有效的候选轨迹。实际起点偏离预计位置超过 0.005 rad 时，以实测位置重新规划。

## 实机配置

1. 固定台架，确认 D405 与手眼标定时的安装一致。用手柄示教全局拍摄位，停稳后在[监控工具](../../tools/monitoring/README.md)保存关节快照。固定全局相机时，可在示教时让机械臂避开拍摄视线。将该次的 `joint.yaml` 用作观察位。
2. 复制 [real.example.yaml](config/real.example.yaml) 为 `config/real.yaml`，按下表填实际内容。相对路径按本配置所在目录解析。启动实机相机驱动，使用与任务一致的 ROS Domain。
3. 在 RViz 预览并核对观察位置、坐标、台架与随末端运动的碰撞体。退出示教手柄控制栈。依照[现有实机启动流程](../servo_tracking/README.md)，在控制面板完成 CAN 连接和实机使能，保留现场停止能力，再启动自动任务。

| 字段 | 填写方式 |
| --- | --- |
| `dictionary`、`ids`、`marker_size_m` | 填打印实物使用的 OpenCV 字典、一至四个唯一板号及实测黑色码边长，单位米。仿真字典缺省为 `DICT_5X5_1000`。 |
| `global_camera.image_topic`、`info_topic`、`frame_id` | 全局相机图像、同分辨率 `CameraInfo` 和对应光学帧。图像编码支持 `rgb8`、`bgr8`、`rgba8`、`bgra8`、`mono8`。使用 ROS 时钟下的曝光时间戳。 |
| `global_camera.reference_frame`、`extrinsic_file` | 固定安装填 `base_link`，随法兰安装填 `link6`，并指定带帧名的外参文件。 |
| `global_camera.aligned_depth_topic` | 可选。需为与彩色图同帧名、分辨率且时间配对的对齐深度。有效深度平面与 PnP 一致时使用深度位姿，缺少可用深度时可用 PnP。 `16UC1` 按全局深度比例换算，`32FC1` 使用米。 |
| `handeye_file` | 指向实际会话的 `T_end_camera.json`。相邻的 `session.json` 提供基座、参考末端、相机光学坐标系与矩阵方向。当前接入零偏移 `tcp_link` 参考的 eye-in-hand 标定结果。 |
| `tcp_file` 或 `servo_config` | 使用任务所需工具的实测 TCP。可直接填写 TCP 标定导出的 `profile.yaml`。也支持六项 `tcp_offset`，单位米和弧度，或旧格式 `translation_m` 与 `orientation_xyzw`。指定 Servo 配置时读取其中的 `tcp_offset`。 |
| `observation_file` | 监控工具保存的实测 `joint.yaml`，包含 `capture` 和一条关节点位。[观察位模板](config/observation_joint.yaml)展示文件结构。 |
| `scene_file` | 参考 `config/scene.yaml` 填入实物尺寸与位置。`objects` 为基座系下的桌面、各板和支架。`attached` 用于补充工作 `tcp_link` 下的工具碰撞体。两类记录支持盒体、球体、圆柱体，见[项目场景格式](../multi_point/README.md)。 |
| `camera_topic`、`camera_frame` | 腕部 D405 的话题前缀与彩色光学帧。与手眼文件、曝光元数据及相机内参保持一致。 |

全局相机外参为 YAML 或 JSON 映射，包含 `reference_frame`、`camera_frame` 和 `transform`。前两项须与相机配置匹配。`transform` 是将光学帧内坐标变换到参考帧的 4 × 4 刚体矩阵，平移使用米。固定相机直接使用该变换，法兰安装使用曝光时刻的关节反馈。

手眼文件的参考末端保持零偏移定义。程序将该外参换算到当前工作 TCP，再乘曝光时刻实测关节的正运动学。局部对准和碰撞模型都读取同一个工作 TCP。可在 `effective_config.yaml` 查看两份相机外参和所选标定文件的哈希。

先在一个终端启动 D405。下面的[相机参数](config/camera_options.yaml)启用帧同步并保留设备硬件时间，用来校正曝光时刻。相机默认同时开启彩色与原生深度。

```bash
PIPERL_ROS_DOMAIN_ID=43 bash scripts/tools/handeye_calibration/run.sh camera \
  --camera-options scripts/task/aruco_board_visit/config/camera_options.yaml
```

在另一个终端加载手眼工作区中的 RealSense 消息定义，再启动任务。以下将 `real.yaml` 替换为上一步填好的文件。

```bash
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh bash -c '
  source .deps/handeye_ws/install/local_setup.bash
  exec "$PIPER_PYTHON" scripts/task/aruco_board_visit/run.py \
    --mode real --config "$1" --effector-type d405_connector
' bash scripts/task/aruco_board_visit/config/real.yaml
```

实机预览可在最后的 Python 命令上加 `--preview`。结束预览后以普通实机模式重启。任务启动后，在 RViz 核对反馈和场景，再点击 **开始任务**。启动任务会申请 Guard 控制许可，操作员可在面板点击 **停止**。

## 运行参数和故障处理

默认从 270 mm 预接近，在 200 ± 5 mm、横向误差 ≤ 5 mm、工具轴偏差 ≤ 5° 的区间稳定约 0.3 s 后记录到位。每路相机独立要求最近 5 帧内至少 3 次位置和法向一致的观测。近处优先使用已确认的 D405 位姿。

| 参数 | 含义 |
| --- | --- |
| `observation_wait_s`、`confirm_*`、`filter_s` | 首次停稳后的观测窗口、确认帧数与一致性、基座系滤波时间常数。 |
| `global_camera.max_reprojection_error_px`、`global_camera.depth_range_m` | 全局 PnP 重投影门限、有效深度范围，默认 2 px 和 0.07–2.0 m。 |
| `local_position_deadband_m`、`local_angle_deadband_deg` | 已复核局部目标的位置和角度更新门限，默认 1.5 mm 和 0.7°。 |
| `local_reference_acceleration_mps2`、`local_reference_angular_acceleration_deg_s2` | 局部参考位置和朝向的加速度限制，默认 0.12 m/s² 和 90°/s²。参考速度同时受任务速度与控制配置限制。 |
| `vision_timeout_s`、`local_timeout_s`、`refine_position_m`、`refine_normal_deg` | 观测年龄、局部阶段时限以及粗精位姿允许修正范围。 |

局部失去有效观测时，在 250 ms 窗口内减速，超过窗口由 Guard 保持。新鲜稳定观测恢复后，从当前反馈重新生成平滑参考。持续超时后撤离并记录失败。粗精位姿差超出局部修正范围时，任务先撤离，再按确认的精位姿尝试一次新的预接近。

静态场景启动后保持固定。MoveIt 对 `d405_connector` 检查连接件与 D405 的碰撞，并计入 `attached` 中补充的工具。选用该末端且没有额外工具时，`attached` 可留空。实机用 `--effector-type none` 启动自动访问时，在 `attached` 中提供随末端运动的相机和工具几何。[末端模型说明](../../../config/terminal_connector/README.md)

Guard 在执行前检查场景、实测起点和轨迹约束。场景回读变化、无合格深度或无可用逆解时，可在面板和日志查看原因。纯视觉动态避障方案见[待开发方案](#待开发的纯视觉避障)。

## 输出文件

会话记录位于 `outputs/tasks/aruco_board_visit/<会话>/`。

| 文件 | 内容 |
| --- | --- |
| `effective_config.yaml`、`servo_config.yaml`、`control.yaml` | 实际任务配置、标定与碰撞场景，以及传给共享执行栈的硬件和笛卡尔参数。 |
| `observations.jsonl` | 全局或局部来源、曝光时刻、帧龄、反馈跨度、原始与滤波位姿、拒绝原因、双相机分歧和定位质量。 |
| `queue_events.jsonl` | 板号确认来源、剩余路线、候选轨迹、目标更新与交接选择。按 `handoff` 和单调时间核对规划与执行。 |
| `motion.jsonl`、`feedback.csv` | 阶段、控制许可、关节路径起终点、局部参考、实测关节与 TCP 位姿和对准误差。 |
| `summary.json` | 启动、等待及终止时的逐板状态。完成板包含停距、横向误差、轴向角和局部指令间隔统计。 |
| `stack.log`、`cleanup.json` | ROS 启动、运行及进程退出报告。 |
| `visit.rviz` | 启用 RViz 时生成的本次显示配置。 |

测距、时序与台架验收见 [VALIDATION.md](VALIDATION.md)。

## 待开发的纯视觉避障

按曝光时间将深度图或点云变换到基座系，过滤机械臂和工具，把新的环境几何写入动态占据层。根据当前路径的前方关节采样和连杆扫掠范围检测冲突，并结合感知延迟和实测制动距离请求 Guard 减速保持。再从实测关节位置规划绕行，更新受影响的备用段。依次通过仿真插障、受控台架测试和遮挡回退验证。现场急停链独立工作。[MoveIt 3D 感知教程](https://moveit.picknik.ai/main/doc/examples/perception_pipeline/perception_pipeline_tutorial.html)
