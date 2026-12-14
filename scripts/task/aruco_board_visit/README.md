# ArUco 多板访问

## 快速测试 · MIT 跟踪与位置保持

加上 `--velocity-servo` 后，连续跟踪和正常停止均使用 MIT。Guard 从实测关节角起步，生成连续的位置与速度参考。停止时驱动平滑减速，随后以固定位置和零目标速度持续保持。实机预设需要与当前负载配套的六轴 `mit_kp`、`mit_kd`（J1 至 J6 顺序）；缺失时启动报错。以下命令用于仿真。

**交互仿真**。使用模拟板位。

```bash
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh python scripts/task/aruco_board_visit/run.py \
  --mode sim --effector-type d405_connector --velocity-servo
```

**自动四板回归**。以下命令自行启动仿真并检查发现顺序与最终访问结果。

```bash
PIPERL_ROS_DOMAIN_ID=97 bash scripts/piperl/run.sh python -m tests.aruco_board_visit_ros --velocity-servo
```


[移动目标跟踪 v3 执行清单](../visual_servo/TRIAL_V3.md) 包含无视觉基线、D405 闭环与静态四板回归的运行命令和判定标准。

实机默认由一台腕部 D405 完成 **同曝光 D405 深度粗定位与局部精定位**，使用同一次曝光的手眼变换。也可配置独立全局相机。从任务启动起，腕部相机沿途确认目标并入队。实机配置在示教观察位交接，由 MoveIt 规划到板前 230 mm，再由视觉伺服对准到约 100 mm。确认同一块静止板的近期 RGB-D 位姿后，沿板法向直线推进至 50 mm，停稳后以当前实测关节为起点，直接规划到下一块板的预接近位。途中发现的板自动加入访问队列。

## 可选速度控制

在原启动命令末尾加 `--velocity-servo`，可让局部接近使用共享 MIT 速度控制。规划段沿用原执行接口，局部接近跟踪当前通过路径校验的固定步进点，换点时目标速度取零，Guard 限制输出 jerk。局部交接要求沿法向和横向误差的合成距离小于 1 mm，并通过原有角度、停稳和观测检查。`handoff_error_mm` 为相对当前板观测的交接误差。2026-12-10 默认布局仿真完成 4/4，交接误差范围 0.123–0.735 mm。该布局使用 200 mm 可视停距，实机 100 mm 交接和 50 mm 末段的绝对精度仍待测量。[四板仿真记录](../../../outputs/tasks/aruco_board_visit/20261210_115456_sim_d97_41/summary.json)

## 仿真操作

- 在 RViz 点击 **开始任务** 启动（无窗口 `--no-rviz` 时用 `ros2 service call /piper_servo/start std_srvs/srv/Trigger '{}'` 与 `.../stop` 启停；加 `--preview` 仅开放观察）。
- 自定义板位时通过 `--config` 传入覆盖 YAML（填 `sim_boards` 的 `position_m` / `rpy_deg` 与 `ids`，参考 [config/config.yaml](config/config.yaml)）。

## 实机运行

1. **准备配置**：核对现有 [real.yaml](config/real.yaml)。首次部署时可从 [real.example.yaml](config/real.example.yaml) 创建配置（相对路径按配置所在目录解析），按表填写：

| 字段 | 说明 |
| --- | --- |
| `dictionary` / `ids` / `marker_size_m` | OpenCV 字典名（仿真默认 `DICT_5X5_1000`）、1–4 个唯一板号、实测黑框边长（m） |
| `global_camera.image_topic` / `info_topic` / `frame_id` | 仅外接全局相机时填写。全局相机图像（支持 `rgb8`/`bgr8`/`rgba8`/`bgra8`/`mono8`）、同分辨率 `CameraInfo` 与光学帧 |
| `global_camera.reference_frame` / `extrinsic_file` | 固定安装填 `base_link`，法兰安装填 `link6`；外参文件含 `reference_frame`、`camera_frame` 与 4×4 `transform`（m） |
| `global_camera.aligned_depth_topic` | 使用独立 D405 时必填的对齐深度话题（与彩色同帧同分辨率；`16UC1` 按比例换算，`32FC1` 为米） |
| `handeye_file` | 指向 `T_end_camera.json`（同目录须有 `session.json`，零偏移 `tcp_link` eye-in-hand） |
| `tcp_file` / `servo_config` | 工作工具实测 TCP（支持 TCP 标定 `profile.yaml`、6 项 `tcp_offset` 或 `translation_m` + `orientation_xyzw`） |
| `observation_file` | 手填时只需在 [observation_joint.yaml](config/observation_joint.yaml) 的 `points[0].joints_rad` 写一次 J1 到 J6 的角度（弧度）。也可直接使用监控工具导出的 `joint.yaml` |
| `tabletop_z_m` / `table_clearance_m` | 水平桌面上表面在 `base_link` 下的 Z（当前 0 m）和规划净空（默认 0.020 m）。任务自动添加覆盖整个臂展的桌面碰撞体，只有固定基座允许与其接触。 |
| `scene_file` | 可选，可省略或填 `null`。用于添加桌面以外的现场障碍物。已有场景可填写 YAML 路径（`objects` 为基座系台架/板，`attached` 为随工作 `tcp_link` 运动的附加工具几何） |
| `camera_topic` / `camera_frame` | 腕部 D405 话题前缀与彩色光学帧 |

配置核对后使用页首实机命令。预览场景时可给任务加 `--preview`。

局部腕相机持续检测所有任务板号。运动日志的 `rgbd_pipeline` 记录时间窗、同步图像对数、待处理帧覆盖数和处理完成数。

## 核心参数与输出

| 参数 | 默认值 / 说明 |
| --- | --- |
| `confirm_max_span_s` / `confirm_window_frames` / `confirm_min_frames` | 每个 ID 各自保留最近 5 个有效曝光；0.30 s 内至少 3 次中心一致。稳定法向独立确认。 |
| `depth_range_m` / `plane_residual_m` | 腕部有效光学深度 0.07–0.50 m，拟合阈值取 3 mm 与光学深度的 1.5% 中的较大者。 |
| `local_linear_speed_mps` | 实机配置满速上限 0.18 m/s，50% 启动时上限 0.090 m/s。实际速度还受已校验余段、关节和视野限制。 |
| `local_linear_acceleration_mps2` / `local_angular_acceleration_deg_s2` | 局部平动、转动加速度上限 0.40 m/s²、90°/s²。 |
| `speed_scale` / `speed_scale_limit` | 实机默认 50%，面板上限 85%；仿真默认 20%。转场由 `transfer_velocity_factor` / `transfer_acceleration_factor` 单独控制（0.90/0.55）。末段按 `stroke_scale_limit` 截断倍率后乘 `stroke_velocity_factor` / `stroke_acceleration_factor`（0.40、0.80/0.45）。 |
| `vision_timeout_s` / `vision_hold_s` | 0.33 s 后停止继续接近，已开启的 Guard 在正常短缺帧期间接收零速。0.80 s 后请求保持。Servo 输出、关节反馈和 Guard 自身的故障检测继续生效。 |
| `refine_position_m` / `refine_normal_deg` | 粗/精位姿允许局部修正上限（多帧确认后先尝试就地修正，视野或逆解不允许时重新预接近一次） |

实机的三个距离分别由 `approach_distance_m`、`visual_handoff_m`、`target_distance_m` 设置，均指工作 TCP 沿板面法向的停距。基础仿真配置仍使用 270 mm 预接近和 200 mm 全程可视伺服。将 `visual_handoff_m` 留空可选用全程视觉模式。

1. 局部控制器向当前已批准步进点计算速度，默认使用 DirectPBVS，页首命令使用 MIT。MoveIt 以 2 mm 步长检查下一段笛卡尔路径，完整通过后才更新余段。预取触发距离包含当前速度乘校验和执行延迟、理论制动距离及 8 mm 余量；平移前瞻限制在 40–120 mm，单段转角至多 5°。
2. 最近可信法向短时冻结时可用有效中心修正平移，旧法向的曝光时间独立过期。近端锁定要求横向误差 ≤5 mm、轴向误差 ≤5°、近期多帧完整深度位姿一致，并停稳 0.3 s。当前板重捕、无进展和总时限分别判定。
3. 停稳后在基座系锁定目标。末段下发前再次检查目标，MoveIt 必须返回完整的碰撞检查直线路径，最大推进量 50 mm。锁定后允许码角出画，关节反馈和 Guard 继续生效。最终到位按实测关节 FK 对锁定位姿核对，绝对停距精度需要独立测量。
4. 板体和支架在停稳交接处写入 MoveIt，回读几何成功后才选用对应场景版本的轨迹。`board_dimensions_m` 是居中贴码板的宽、高、厚（米）。实机按 79×79 mm 板和 10 mm 厚度包络配置。`printed_table_stands: true` 使用项目中竖放在桌面上的 70×80 打印支架 CAD 包络，根据板心高度生成底座、背板和背肋的包络。其他支架可按板号在 `stand_templates` 配置 `dimensions_m` 和 `offset_m`，板系 +X 向码右、+Y 向码上、+Z 朝板外。识别前的物体没有自动碰撞模型。
5. 预接近按 22.5° 间隔尝试绕板法向的滚转姿态。场景更新后从实测起点重新规划，可用旧逆解作初值。前往观察位、访问及板间转场中确认的新板立即入队，在下一次停稳交接时选用可执行的访问计划。观察位已有候选就开始规划；没有候选时留出一次初始采样窗。已知板处理完且仍有缺失时，返回观察位途中继续检测。无可执行路线时记录未确认或失败的 ID 并结束。

- **输出目录**：`outputs/tasks/aruco_board_visit/<会话>/`（含 `effective_config.yaml`、`observations.jsonl`、`queue_events.jsonl`、`motion.jsonl`、`feedback.csv`、`summary.json`、`stack.log`、`cleanup.json`）。
- **验收记录**：见 [VALIDATION.md](VALIDATION.md)。

`motion.jsonl` 的 `local_path_checked` 给出场景版本、路径点数、校验时延和预取距离；`local_command` 给出曝光到该帧首个控制包的时间。局部阶段结果的 `local_seconds` 分别累计 motion、vision、ik、guard 时间。
