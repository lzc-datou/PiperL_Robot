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
3. 建议采 **30 组**（最少 10 组），输入 `q` + 回车求解（仅保存样本输 `c` + 回车）。
4. 结果保存在 `scripts/tools/handeye_calibration/results/<时间戳>/`，读取 `T_end_camera.json`。

## 本轮 18 点验证，按回车记录 21 次

手柄实机示教点列表末尾已按首次使用顺序加入 `R1`、`R2`、`R3` 和 `V01` 至 `V15`。如列表已打开，关闭列表再打开即可。在手柄反馈与普通棋盘格预览就绪后，终端 2 使用以下命令，已有预览可沿用。

```bash
PIPERL_ROS_DOMAIN_ID=64 bash scripts/tools/handeye_calibration/run.sh validate21
```

看终端显示的点名，人工确认路径并到位，停稳约 2 秒，确认整板可见后按 **Enter**。看到“已保存”再换点。第 7、17、21 次分别复用 `V02`、`V11`、`R1`。未采入时重试当前项。提前结束可输入 `c` 回车，保留已保存的记录。

该命令仅用于本机 2026-12-16 的固定板验证，依赖 `outputs/piperl_goal_20261216/` 和原始会话。入口 `field21/guide.py` 按锁定表核对六轴原始反馈，任一轴偏差超过 0.5° 时不会保存。第 1、3 次保存后自动检查取景，检查失败时停止并留存数据。第 21 次自动离线评分，报告在新会话的 `analysis/goal_20261216_blind/final.md`。不自动回位、不求解或写入手眼参数。使用 `validate21 --check` 可离线查看顺序，`validate21 --offline-test` 可运行合成数据回归。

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

**独立验证**：新开 calibrate 会话，不用 --resume，另采 15 个新姿态按 `c` 保存，运行（对比旧矩阵可追加 `--baseline <旧目录>`）：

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

## 棋盘格精度诊断

默认使用 8×11 内角点、15 mm 格距，先检查实物和 config/config.yaml。保持板面平整，预览中的坐标原点要始终落在同一个内角点。报告统计的是这个原点。请使用普通 preview，避免跟踪模式的硬件时钟。

1. 启动上文预览。相机和棋盘格都静止后，在另一终端执行下方命令，不需要机械臂反馈。90 秒内收集 100 个不同曝光的有效检测，输出到 results/时间戳_static/static.json。仅统计成功检测的位姿，无法推断漏检率或绝对误差。可分别测正视和斜视。
2. 按快速采样流程采 30 个不同姿态，覆盖多轴旋转、不同伸展范围和实际 J6 范围，输入 q。记录结果目录名。
3. 保留相机安装和相同的 TCP 参数，另开 calibrate 采 15 个新姿态，输入 c。不要用这批样本选择求解器或删点后再宣称独立验证。按上文 verify.py 命令验证。若板相对基座始终未动，可追加 --same-board-pose。报告在标定目录的 verification_against_*.md 和同名 JSON。样本 ID 或完整矩阵对与训练集重复会中止独立验证。
4. 单独开一个验证会话做重复返回实验。同一目标姿态每次返回停稳后输入 g A，另一个姿态用 g B，以此类推，每组至少两次，建议五次。以 c 退出，单独运行 verify.py。避免重复组改变独立验证的姿态权重。

```bash
PIPERL_ROS_DOMAIN_ID=64 bash scripts/tools/handeye_calibration/run.sh static
```

普通采样会额外记录与图像同时间戳的棋盘格重投影 RMS 和 TCP 同命名空间下 feedback/joint_states 中最近的六轴反馈。关节时间差为关节时间减图像时间，允许 ±20 ms，按 joint1 至 joint6 排序。附加信息缺失时保留原样本，缺失项不参与相应诊断。关节消息与 TCP 反馈没有硬件同步保证。原有停稳、TCP 插值及求解流程保持不变。

报告中的伸展为 TCP 到基座 Z 轴的水平距离。MDH 使用给定 PiPER-L 表，计算到名义法兰。驱动从控制器读取法兰反馈并应用 TCP 偏移。检查反推偏移能否保持固定，需另行确认其均值是否符合现场配置。不要把仿真 J6 零位修正加入实机关节反馈。用 python3 scripts/tools/handeye_calibration/tests_diagnostics.py 可离线对比 SDK、原始 URDF 和参考公式。
