# 茉莉花识别与跟踪

用 YOLO26s 识别成熟花苞、青蕾和开放花，再用 BoT-SORT 跟踪首帧选中的一朵。默认运行单模型。D405 的 1280×720 彩色画面可选 Steady 多模型，增加小蕾补检、连续判熟和背光校色。已知首帧目标框时，也可以直接用 SAM2.1 Tiny 跟踪这朵花。

所有入口都逐帧输出原图像素框和跟踪状态。工具不计算机械臂基座坐标，不发送运动指令。

| 任务 | 入口与配置 | 输入 |
| --- | --- | --- |
| [自动检测与跟踪](runtime/README.md) | `runtime/run_vision.py`、`runtime/settings.json` | 本地图像目录、视频或 OpenCV 相机编号 |
| [Steady 多模型识别与跟踪](steady/README.md) | `runtime/run_vision.py --steady B` 或 `--steady D` | 同一入口，要求 1280×720 彩色画面 |
| [首帧框选跟踪](sam2_tracking/README.md) | `sam2_tracking/track.py`、`sam2_tracking/project_frames.py` | 连续 PNG、帧表、首帧框 |
| [回放或转发观测](handoff/README.md) | `handoff/observations.py` | 任一入口生成的 JSONL |

## 从本地视频运行

以下命令从仓库根目录开始。在独立 Python 环境中准备匹配平台的 PyTorch 和 torchvision。Windows 可将 `python3` 换成 `python`。把示例视频路径替换为自己的文件或图像目录，原始录像和样例图像不随仓库分发。

```bash
cd scripts/tools/jasmine_edge_kit
python3 verify.py --require-model
python3 -m pip install -r runtime/requirements.txt
out=../../../outputs
python3 runtime/run_vision.py --source /path/to/flowers.mp4 --camera-id wrist --device cpu --output "$out"/jasmine/yolo.jsonl
python3 handoff/observations.py replay "$out"/jasmine/yolo.jsonl
```

单模型使用 `models/best.pt`，类别顺序和 SHA-256 见 [detector.json](models/detector.json)。默认跟踪首帧置信度最高的成熟花苞。可以改用 `--point X Y` 或 `--box X1 Y1 X2 Y2` 指定目标。每次运行请指定新的输出文件，程序会自动创建父目录。

## 已有首帧框时

按 [SAM2 说明](sam2_tracking/README.md) 下载官方权重到 `models/sam2.1_hiera_tiny.pt`，或从已有联调包复制同名文件。运行 `python3 verify.py --require-sam2` 核对权重。仅运行 YOLO 时可以跳过这一步。

## 读取观测

每行 JSON 对应一帧。`target.status` 为 `tracked` 时，读取 `target.box_xyxy` 的左、上、右、下像素坐标。`lost` 表示目标暂时丢失，`uninitialized` 表示首帧没有选中目标。两种情况下当前框都为空，应清除旧框。YOLO 的 `detections` 仍会列出当帧检测结果。

离线回放仅需要 Python 标准库。可选的 ROS 2 接口使用 `/jasmine/vision/observations` 话题。D405 彩色录像可直接按视频或帧目录输入，RealSense 原生 `.bag` 需先导出彩色帧。设备专用采集、深度定位和手眼变换不在此工具中。
