# 给第一帧一个框，跟踪这朵花

此入口使用 SAM2.1 Hiera Tiny 和项目实验冻结的模型源码。第一帧由人指定要看的花苞，后续帧的框来自模型掩膜。模型只接收图像和首框。

## 运行

在 `scripts/tools/jasmine_edge_kit` 目录执行。先准备目标机器上可运行的 PyTorch、torchvision、NumPy、OpenCV 和 Pillow。权重约 156 MB，已从原包复制同名文件的用户可跳过下载。

```sh
python3 -m pip install -r sam2_tracking/requirements.txt
curl -fL https://dl.fbaipublicfiles.com/segment_anything_2/092824/sam2.1_hiera_tiny.pt -o models/sam2.1_hiera_tiny.pt
python3 verify.py --require-sam2
```

在本地序列目录中放置 `frames.csv` 和 `rgb/`，把连续、同尺寸的 PNG 放在 `rgb/` 中。帧表用 UTF-8 保存，首行为 `filename,source_frame,timestamp_ms,sha256`。每行依次填 PNG 文件名、源帧号、采集时间（毫秒）和文件的 SHA-256 小写十六进制值。帧号与时间均须严格递增。

下例假设已将原联调包的 `samples/bag_028` 放在本地。使用自己的序列时，替换帧表路径、相机标识和首帧像素框（左、上、右、下）。可加 `--limit 2` 先检查前两帧，或用 `--device cuda` 启用 CUDA。

```sh
out=../../../outputs
mkdir -p "$out"/jasmine
python3 sam2_tracking/track.py --frames samples/bag_028/frames.csv --box 777 412 805 431 --camera-id bag_028_rgb --device cpu > "$out"/jasmine/sam2.jsonl
python3 handoff/observations.py replay "$out"/jasmine/sam2.jsonl
```

## 结果含义

首帧输出手工框，每个后续框取自掩膜正值区。程序在原始分辨率删除面积为 1 或 2 像素的八连通域，再对所有保留像素取外接框（实验 L5）。掩膜为空时输出 `lost`。有框只说明模型本帧输出了区域；相似邻花可能造成漂移。成熟类别及检测置信度由独立的 YOLO 检测入口提供。SAM2 输出中这两个字段为空。机械臂侧接收器记录二维观测，三维点为空。

## 模型与预处理

权重 SHA-256 为 `7402e0d864fa82708a20fbd15bc84245c2f26dff0eb43a4b5b93452deb34be69`。本次交付从项目冻结版本对应的官方权重地址取回并逐字节校验。源码来自实验保存的 Meta SAM2 提交 `2b90b9f5ceec907a1c18123530e92e794ad901a4`，随附许可证在 `vendor/`。[官方权重](https://dl.fbaipublicfiles.com/segment_anything_2/092824/sam2.1_hiera_tiny.pt) · [官方源码版本](https://github.com/facebookresearch/sam2/tree/2b90b9f5ceec907a1c18123530e92e794ad901a4)

`project_frames.py` 的 PNG 预处理和掩膜清理来自原工程的 `scripts/trackopt_sam2.py` 和 `scripts/trackopt_mask_speckles.py`。本次回放保留前向时序、原图归一化和 `fill_hole_area=0`。CPU 使用 FP32，支持 BF16 的 CUDA 环境启用 BF16 autocast。不同设备与数值精度可能产生不同的掩膜边界。
