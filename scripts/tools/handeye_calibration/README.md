# PiPER-L + D405 眼在手上标定

将 D405 彩色光学系标定到机械臂末端坐标系（输出 `end_T_camera`，单位：米）。采样全程只读反馈，不自动移动机械臂。

## 环境准备

首次使用在仓库根目录执行（已安装直接跑第二条检查）：

```bash
python3 scripts/tools/handeye_calibration/prepare.py
bash scripts/tools/handeye_calibration/run.sh check
```

`prepare.py` 会在 `.deps/handeye_ws/` 下构建 D405 驱动、`aruco_ros`（含 [相机参数补丁](config/aruco_camera_info.patch)）与标定依赖。

## 快速采样流程

固定标定板和相机，关闭占用 D405 的其他程序。以下三个终端使用**同一 ROS Domain**（示例 `64`）：

**终端 1 · 启动 D405、检测器与预览窗口**（默认自动选当前 USB 支持的最高 RGB8 分辨率，建议 USB 3.0 以获得 `1280×720`）：

```bash
PIPERL_ROS_DOMAIN_ID=64 bash scripts/tools/handeye_calibration/run.sh preview
```

**终端 2 · 启动标定采样器**（预览中稳定识别整板后再开）：

```bash
PIPERL_ROS_DOMAIN_ID=64 bash scripts/tools/handeye_calibration/run.sh calibrate
```

**终端 3 · 启动实机手柄**（若同域手柄已运行可跳过；启动前先用控制面板使能）：

```bash
# USB 有线（蓝牙将 --device usb 改为 bluetooth）
PIPERL_ROS_DOMAIN_ID=64 bash scripts/piperl/run.sh python scripts/tools/gamepad_control/run.py \
  --mode real --input-source evdev --device usb --verified-link --verified-mapping
```

**采样操作（在终端 2）**：
1. 用手柄移动至新姿态，松开 `LB` 停稳约 2 秒（程序自动检查曝光前 1 秒内变化 ≤ 1 mm / 0.2°）。
2. 按 `Enter` 采一组（`d` + 回车删除上一组）。
3. 建议采 **20–25 组**（最少 10 组），输入 `q` + 回车求解（仅保存样本输 `c` + 回车）。
4. 结果保存在 `scripts/tools/handeye_calibration/results/<时间戳>/`，读取 `T_end_camera.json`。

## 打开旧会话、按残差删点和续采

在项目根目录启动，`--resume` 接受会话名或目录路径，源目录需要包含 `session.json` 和 `samples.json`。

```bash
PIPERL_ROS_DOMAIN_ID=64 bash scripts/tools/handeye_calibration/run.sh calibrate --resume 20261206_203211_311714
```

工具复制样本及其原图到新的时间戳目录。输入 `l` 查看当前拟合的逐样本编号、平移和旋转残差，输入如 `d 8` 删除当前编号 8 的样本。编号从 0 开始，删除后后续编号前移。样本不足以求解时，`l` 仍可查看编号。输入 `q` 求解，或用 `c` 只保存编辑后的样本。查看、删除和重算可离线进行。

追加采样要求相机装夹、反馈 TCP 和标定板相对基座的位置与姿态与原会话一致。按原流程启动相机、检测和机械臂反馈，换姿态停稳后按 Enter 采入新样本。若标定板已挪动，请另开采样会话。

## 标定配置与提精度要点

编辑 [config.yaml](config/config.yaml)（修改后重启预览和采样）：

| 配置项 | 推荐值与说明 |
| --- | --- |
| `target` | `chessboard`（推荐，多角点更稳）或 `aruco` |
| `marker_size_m` / `square_size_mm` | 用游标卡尺实测打印尺寸（ArUco 582 测黑框外沿，不含白边，默认 `0.14` m；棋盘格默认 `8×11` 内角点、`15.0` mm） |
| `handeye_method` | 默认 **`horaud`**（可选 `park` / `tsai` / `andreff` / `daniilidis`；`horaud`/`park` 远比 `tsai` 稳定） |
| `outlier_reject` | 默认 `true`：自动迭代剔除明显离群样本（同时保留旋转可观性） |
| `nonlinear_refine` | 默认 `true`：线性初值后做 SE(3) 非线性联合精修 |

**实机采样建议**：
- **距离控制在 200–400 mm**（严禁超过 500 mm；D405 短焦在 600 mm 外误差剧增）。
- **重点做三轴充分旋转**（俯仰、偏航、滚转都要转到位），臂展尽量贴近实际作业区，避免大范围拉伸引入机械臂挠度误差。
- 求解完成后终端会打印逐样本 `t_err` / `r_err` 与剔除列表，正常情况平移 RMS 应控制在 **< 3–5 mm**。

## 结果文件与独立验证

| 文件 | 说明 |
| --- | --- |
| `T_end_camera.json` | 4×4 变换矩阵（`p_end = R @ p_cam + t`，单位 m） |
| `session.json` / `samples.json` / `images/` | 参数、完整位姿样本、内参与原图（支持离线重算） |
| `consistency.json` | 求解方法、剔除样本、整体与逐样本残差 |

**独立验证**：另采 ≥5 个新姿态按 `c` 保存，运行（对比旧矩阵可追加 `--baseline <旧目录>`）：

```bash
bash scripts/piperl/run.sh python scripts/tools/handeye_calibration/verify.py \
  --calibration <求解目录> --validation <独立验证目录>
```

**多板位联合求解**（相机装夹未动、标定板移动过时，按固定板位分 `--group`）：

```bash
bash scripts/piperl/run.sh python scripts/tools/handeye_calibration/combined.py \
  --group <位置A会话1> <位置A会话2> \
  --group <位置B会话3> \
  --context-note '相机与末端安装未变，组内板固定'
```

## 常见问题

- **找不到机器人 TCP 话题**：核对三个终端的 `PIPERL_ROS_DOMAIN_ID`（手柄发 `/piper_servo/feedback/tcp_pose`，单点发 `/feedback/tcp_pose`）。
- **有图但未检出标定板**：检查 `target`、ID / 内角点数与整板入镜；ArUco 看 `/aruco_single/pose`，棋盘格看 `/handeye/chessboard/pose`。
- **按 Enter 超时**：查看本次目录下的 `input_diagnostics.json`；需要单独排查时退出 `preview`，分三个终端依次运行 `run.sh camera`、`run.sh marker`、`run.sh view`。
- 离线自测：`run.sh offline-test` / `run.sh integration-test`。坐标系审计见 [AUDIT.md](AUDIT.md)。
