# 机械臂电脑接收视觉观测

此工具把一帧识别结果封装成一条 UTF-8 JSON 消息，可用文件联调，也可通过 ROS 2 发送。话题 `/jasmine/vision/observations`、类型 `std_msgs/msg/String` 和版本 `jasmine.vision.observation.v1` 是本包新增的约定，发布与订阅都使用 reliable、volatile、队列深度 10。接收器只校验并记录数据，无控制客户端。

## 先在电脑回放

在 `scripts/tools/jasmine_edge_kit` 目录运行。离线模式只使用 Python 标准库。下例读取[快速上手](../README.md)生成的 YOLO 观测，也可换成 SAM2 的输出。

```bash
out=../../../outputs
python3 handoff/observations.py replay "$out"/jasmine/yolo.jsonl > "$out"/jasmine/received.jsonl
```

程序保留原始帧号和时间戳。目标丢失时，本帧的目标框、类别和分数均为空。

## 两台电脑使用 ROS 2

在机械臂电脑和视觉设备上各自加载匹配的 ROS 2 Python 环境，使用相同的 `ROS_DOMAIN_ID`，确保 DDS 能互相发现。先在机械臂电脑运行第一条命令，再在视觉设备运行第二条。首联调只需 ROS 2 基础环境、rclpy 和 std_msgs，无需启动机械臂驱动或 MoveIt。

项目默认的 `scripts/piperl/run.sh` 将 ROS 2 发现范围限制在本机。跨机测试需要在两端使用允许跨主机发现的 ROS 2 环境。示例假定输入文件有 24 帧，请按实际帧数调整 `--count`。

```bash
# 机械臂电脑
out=../../../outputs
mkdir -p "$out"/jasmine
python3 handoff/observations.py receive --count 24 --timeout 120 > "$out"/jasmine/received_ros.jsonl
```

```bash
# 视觉设备，发现接收端后以每秒 5 帧发送样例
out=../../../outputs
python3 handoff/observations.py publish "$out"/jasmine/yolo.jsonl --hz 5 --timeout 30
```

连续接收时省略 `--count`。`--timeout` 同时用于首次接收和后续消息空闲超时。`publish - --hz 0` 从标准输入按生产者速度接收 JSONL。接收结果逐行写至标准输出，计数和错误写至标准错误。空文件、字段错误、未知版本、等待接收端超时都会使命令以非零状态退出。两台机器用相同样例时，可比较 `received.jsonl` 和 `received_ros.jsonl` 的 SHA-256。

## 字段与单位

| 字段 | 含义 |
| --- | --- |
| schema_version | 此话题的数据版本 |
| run_id、frame_index、source_frame、source | 跟踪会话标识（来源提供时转发）、本次运行帧号、可选的原始录像帧号及图像来源。普通图像目录的源帧号可为空 |
| camera_id、frame_id | 逻辑相机标识和光学坐标系名称。unconfigured 表示现场尚未设置 |
| timestamp_ms、timestamp_source | 毫秒和时间来源。recorded_capture_ms 为历史采集时间，video_position_ms 为视频进度，host_received_unix_ms 为主机收到图像的 Unix 时间，unavailable 对应 null |
| image_size、coordinate_frame | [宽, 高] 及 image_pixels。框为原图 [左, 上, 右, 下] 像素坐标，原点在左上 |
| detections、model_version | 检测候选列表和模型标识。每项含 class_id、class_name、confidence 和 box_xyxy |
| target | 当前选定目标。tracked 含 track_id 和观测框。lost 保留 ID，框、类别和置信度为空。uninitialized 的 ID 也为空。ID 只在当前流及本次跟踪会话内有效 |
| target.confidence、target.confidence_source | YOLO / 历史 T1 的可见目标使用数值置信度。SAM2 掩膜给出目标框时，confidence 可为 null，同时必须带 confidence_source=not_provided_by_sam2_mask。接收端保留此标记 |
| measurement_source | SAM2 入口标记首帧为 manual_first_box，随后帧为 sam2_cleaned_mask |
| status | 机械臂侧观测状态。tracked 映射到 observe_again，即存在二维观测、操作几何待确认。lost 和 uninitialized 映射到 invalid |
| point_camera_m、point_base_m、grasp_point_m、cut_point_m、stem_axis_unit_vector、frame_id_3d | 当前接口只交付二维观测，这些几何值均为 null |
| calibration_version、result_age_ms | 本版缺少真机标定和同步后的曝光至接收延迟，填 null |

下游清除丢失目标的当前观测，不复用上一帧的框。录像时间保留原值，即使刚收到消息也不能据此判断目标仍在原位。要计算实时时效，需明确设备时钟域并同步曝光与接收时间。

现有 Piper-L 工程从 targets.yaml 读取 base_link 下以米为单位的目标点。二维花体框只供显示和跟踪验证。进入位姿联调前，还需实机标定、曝光时刻坐标变换、可用的花梗操作点和对应质量判定。首轮可以单独启动本接收器，逐帧核对 ID、时间和丢失处理。
