# 视觉推理入口

`run_vision.py` 支持单模型和 [Steady 多模型](../steady/README.md)，两者共用图像、视频和相机输入，输出逐帧二维观测。Steady 需先构建推理库并准备公共特征权重，运行时指定 `--steady B` 或 `--steady D`，不能和 `--weights` 同用。以下介绍默认的 YOLO26s 单模型和 BoT-SORT T1 跟踪。

## 安装与运行

在 `scripts/tools/jasmine_edge_kit` 目录执行命令。程序默认加载 `models/best.pt`。这是原训练任务 `detect_s960` 的最优检查点，入口会在导入推理依赖和打开输出文件之前核对其 SHA-256。

```text
6ab85506f27dc59fc6c300cc1a384c2704e046fa7786d994519d2c2424efe7e0
```

历史服务端的检测和跟踪环境使用 Ultralytics 8.4.153、PyTorch 2.7.1、torchvision 0.22.1、NumPy 1.26.4、OpenCV 4.11.0.86、lap 0.5.12。在目标机器上先准备与系统、JetPack/CUDA 及相机采集组件兼容的 PyTorch、torchvision、NumPy 和 OpenCV，再补齐 Ultralytics 与 lap。根据目标架构决定具体构建版本。程序关闭 Ultralytics 的依赖自动安装并启用离线模式，只接受上面的本地权重。使用下列命令检查帮助、运行样例或打开相机。

将下方的 `/path/to/rgb` 换成本地图像目录。若已在本地放置原联调包的 `samples/bag_028/rgb`，也可以省略 `--source`。

```bash
python3 -m pip install -r runtime/requirements.txt
python3 runtime/run_vision.py --help
out=../../../outputs
python3 runtime/run_vision.py --source /path/to/rgb --device cpu --camera-id wrist --output "$out"/jasmine/observations.jsonl
python3 handoff/observations.py replay "$out"/jasmine/observations.jsonl
```

本地视频和相机可使用单独的输出文件。`--device 0` 表示首张可用的 CUDA 卡，CPU 运行时改用 `--device cpu`。点选坐标需要按实际视频的首帧填写。

```bash
out=../../../outputs
python3 runtime/run_vision.py --source path/to/local.mp4 --point 790 421 --device 0 --output "$out"/jasmine/video.jsonl
python3 runtime/run_vision.py --camera 0 --camera-id wrist --frame-id wrist_color_optical_frame --max-frames 100 --device 0 --output "$out"/jasmine/camera.jsonl
```

相机入口支持 OpenCV 能打开的设备编号。ZED X、末端深度相机的专用采集和 ROS 2 驱动需要在目标机器上配置，可先将录制的彩色帧目录或视频传给 `--source`。每次运行写一个新文件，逐帧落盘。中途停止时可检查已完成的记录。

## 检测、首帧选取及失跟

检测使用 960 输入尺寸、单帧矩形预处理和 FP32。将置信度达到推理门槛 0.10 的候选按置信度排序，执行项目固定的额外跨类别 IoU 0.7 去重后恢复原检测顺序。BoT-SORT 使用去重后的候选，工作配置见 `settings.json`，已关闭 ReID。对外的 `detections` 列出置信度 ≥0.25 的三类检测结果。一个已关联目标可能由低于 0.25 的候选续跟。类别 0、1、2 分别是成熟花苞、青蕾和开放花。

默认从首帧有轨迹的成熟检测中选择置信度最高的一朵。可用 `--point X Y` 指定原图中的一点，或用 `--box X1 Y1 X2 Y2` 指定原图框。点必须落在唯一的首帧轨迹框内。框必须与恰好一条首帧轨迹的 IoU ≥0.5。人工选取允许三类目标，匹配失败时整段输出 `uninitialized`。该操作仅从实际首帧检测轨迹中选择。

成功时只绑定该次运行的一个轨迹 ID。缺少该 ID 的帧输出 `lost` 并继续发布全场检测；原 ID 再次出现时恢复 `tracked`。记录始终绑定首帧的 ID，重新选择另一朵花需要开始新一段运行。跟踪器仍可能在遮挡时把同一 ID 错配到邻花。历史 T1 的逐折权重和初始化时刻与本入口有差异，样例中的历史跟踪记录用于检查接口和场景表现。

## 每帧 JSONL

- `run_id` 用于区分不同会话中的轨迹编号，`model_version` 记录检测器和权重摘要。 `frame_index` 从本次输入的 0 开始，`source_frame` 保留原始序号或视频帧序号。
- `camera_id` 和 `frame_id` 由启动参数指定，默认都是 `unconfigured`。后者供记录相机光学坐标系的逻辑名称。 `image_size` 为 [宽, 高]，`box_xyxy` 全为对应原图像素，`source` 是图像/视频名或相机编号。
- 若图像目录的父目录含 `frames.csv`，程序按表的顺序读取并核对 `filename,source_frame,timestamp_ms` 和可选 `sha256`。这种 `timestamp_source` 为 `recorded_capture_ms`，使用源记录的毫秒时间。无表目录按文件名自然排序并输出 `timestamp_ms=null`。视频使用 OpenCV 返回的相对位置毫秒 `video_position_ms`，无法取得时使用 `unavailable`。实时采集为主机收到图像时的 Unix 毫秒 `host_received_unix_ms`。真机新鲜度检查需要接入同步后的实际采集时间。
- `detections` 包含逐目标的原图框、类别、置信度。 `tracker_candidate_count` 包含跟踪端使用的低分候选。 `target.status` 为 `tracked`、`lost` 或 `uninitialized`。后两种状态的当前框、类别和置信度均为 `null`。 `lost` 仍保留最初的目标 ID。
- `point_camera_m`、`point_base_m` 均为 `null`。本入口只观察彩色画面。机械臂接收观测时可检验时钟域、坐标系和有效状态。

研究实现依据为项目中的 `scripts/tracklong_worker.py`、`scripts/tracklong_tracking.py`、`scripts/run_round5_detection_dedup.py` 及历史 `tracklong` 协议。此入口使用实时计算的每帧运动矩阵。
