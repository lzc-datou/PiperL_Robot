# D405 茉莉花识别与同花跟踪

在原 [视觉入口](../runtime/README.md) 加 `--steady B` 或 `--steady D`，即可用多模型识别熟蕾、青蕾和开放花。BoT-SORT 关联花蕾编号，按同一编号的连续观测复核成熟度。省略 `--steady` 仍使用原单模型。

## 准备

从仓库根目录运行。使用 Python 3.10–3.12、支持 C++17 的 g++ 和匹配的 PyTorch、torchvision。服务器验证用 PyTorch 2.5.1、torchvision 0.20.1。建议在独立环境中安装。Windows 可用 MinGW-w64 的 g++，把命令中的 `python3` 换为环境中的 `python`。

```bash
kit=scripts/tools/jasmine_edge_kit
python3 -m pip install -r "$kit/steady/requirements.txt"
python3 "$kit/verify.py" --require-steady
python3 "$kit/steady/build.py"
python3 -m scripts.tools.jasmine_edge_kit.steady.weights --prepare
```

- [构建脚本](build.py) 编译合框和颜色特征库，产物放在仓库的 outputs 目录。可用 `CXX` 指定编译器。
- [清单](../models/steady/manifest.json) 列出两组专用权重。每次只加载并校验所选的一组。B 和 D 分别表示训练花丛，原验证用 B 测 D、D 测 B。新场景应按独立样本选组。
- `--prepare` 先检查 `models/steady/` 和 Torch Hub 缓存。缺少公共特征权重时才从 PyTorch 下载 [ConvNeXt-Tiny](https://download.pytorch.org/models/convnext_tiny-983f1562.pth)。离线机器可事先把同名文件放到 `models/steady/`。文件指纹不匹配时会停止，推理期间不下载模型。

## 运行与输出

输入为 **1280×720 彩色帧**。用 `--source` 指定视频或帧目录，也可改用 `--camera 0` 请求 OpenCV 相机提供该分辨率。若相机返回其他尺寸，程序会停止。原生 bag 文件需先导出彩色帧。下面示例处理前 16 帧，去掉 `--max-frames 16` 可处理整段。

```bash
kit=scripts/tools/jasmine_edge_kit
out=outputs
python3 "$kit/runtime/run_vision.py" --steady B --source /path/to/clip --device 0 \
  --camera-id wrist --max-frames 16 --output "$out/jasmine/steady.jsonl"
python3 "$kit/handoff/observations.py" replay "$out/jasmine/steady.jsonl"
python3 -m unittest tests.test_jasmine_steady
```

每次使用新的输出文件。CPU 用 `--device cpu`，首张 CUDA 卡用 `--device 0`。两种精度的检测结果可能略有不同。

- 原始 JSONL 的 `detections` 记录原图像素框、类别、定位置信度、成熟分数 `maturity_score` 及编号 `track_id`。开放花不判熟、不跟踪。未分配的编号为 null。
- `frame_pick_index` 是当前首选熟蕾在检测列表中的下标，从 0 起算，无候选时为 null。默认只锁定首帧首选熟蕾的编号。也可用 `--point X Y` 或 `--box X1 Y1 X2 Y2` 唯一匹配首帧有编号的花蕾。
- `target` 不随当帧首选切换。首帧未能锁定时整段为 `uninitialized`。原号消失时为 `lost` 并清空框，原号恢复时才回到 `tracked`。编号只在本次运行内有效。
- [观测回放](../handoff/README.md) 沿用原二维格式。查看各花蕾编号、成熟分数和首选下标请读取原始 JSONL。

[检测与关联](engine.py) 合并三路位置检测，结合三分类网络[补查漏检](recovery.py)。[成熟度估计](history.py) 使用最近 15 帧的有效观测。[背光复核](pipeline.py) 只在两档校色结果一致、同一编号最近 8 帧至少 4 次支持且通过质量检查时改判为熟蕾。
