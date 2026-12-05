# PiPER-L + D405 眼在手上标定

## 用手柄采一轮标定

固定标定板和相机支架，关闭占用 D405 的其他程序。以下命令均从仓库根目录运行，三个终端使用同一个 ROS Domain（示例为 **64**）。

**终端 1 · 打开 D405、标定板检测和结果窗口**

```bash
PIPERL_ROS_DOMAIN_ID=64 bash scripts/tools/handeye_calibration/run.sh preview
```

**终端2 · 启动采样器**。等预览里能稳定识别整块板，再运行：

```bash
PIPERL_ROS_DOMAIN_ID=64 bash scripts/tools/handeye_calibration/run.sh calibrate
```

如果此时提示“等待机器人 TCP 位姿反馈”，保持采样器运行，继续启动终端 1。

默认按 D405 当前 USB 连接实际提供的 RGB8 档位选择最高分辨率，同分辨率优先较高帧率。启动时会显示所选档位。USB 2 连接可能提供较低帧率或较小分辨率。可在本次预览目录的 `camera.log` 中核对 `Open profile: stream_type: Color` 一行的实际宽、高和帧率。

**终端 3 · 启动实机手柄示教器**。如果手柄会话已在同一域运行，保留现有会话，跳过这一步。首次使用先按[实机手柄说明](../gamepad_control/REAL_MACHINE.md)核对连接和按键映射，在控制面板确认六轴已使能，再按连接方式任选一条。

USB 有线：

```bash
PIPERL_ROS_DOMAIN_ID=64 bash scripts/piperl/run.sh python scripts/tools/gamepad_control/run.py --mode real --input-source evdev --device usb --verified-link --verified-mapping
```

蓝牙：

```bash
PIPERL_ROS_DOMAIN_ID=64 bash scripts/piperl/run.sh python scripts/tools/gamepad_control/run.py --mode real --input-source evdev --device bluetooth --verified-link --verified-mapping
```

等终端 3 自动找到实机位姿话题并进入采样提示后，按下面的步骤采样。

1. 用手柄移动到一个新姿态，松开 LB，停稳约 2 秒。
2. 在终端 3 按 **Enter** 采一组，看到接受提示再移动。输入 **d** 再回车可撤销上一组。
3. 默认采满 **10 组**后即可输入 **q** 再回车求解。只想保存样本时输入 **c** 再回车。
4. 打开终端打印的 `results/<时间戳>/`，读取 `T_end_camera.json`。结束预览用 Ctrl+C。

## 1. 环境准备

首次安装在仓库根目录运行以下命令。现有环境可直接运行第二条检查依赖。准备脚本针对本项目的 amd64、ROS 2 Jazzy 和 RealSense SDK 2.59.2 环境。

```bash
python3 scripts/tools/handeye_calibration/prepare.py
bash scripts/tools/handeye_calibration/run.sh check
```

`prepare.py` 会为固定版本的 ArUco 检测器应用 [相机参数补丁](config/aruco_camera_info.patch) 后构建。原始彩色图按行读取 K，D405 的五个畸变系数全部用于估计位姿。更新后重新启动已有的预览进程即可加载新检测器。

## 选择标定板与末端

编辑 [config.yaml](config/config.yaml)。切换标定板或修改尺寸后，重启预览和采样，另开一轮。

| 使用的板  | 需要核对                                                                                                                                                                                 |
| --------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| ArUco 582 | 设置 `target: aruco`、`marker_id: 582`。`marker_size_m` 填黑框外沿的实测边长（米），白边不计。当前配置的 0.14 对应 140 mm。[A4 打印图](assets/original_582_A4.svg) 按实际大小打印。 |
| 棋盘格    | 设置 `target: chessboard`。`columns`、`rows` 分别填写横、纵内角点数，`square_size_mm` 填实测格长。当前棋盘配置是 8 × 11 个内角点、15 mm 格长。                                  |

相机刚性安装在末端。保留手柄已有的官方驱动并确认驱动使用零 TCP 偏移。使用单点控制时可以改用该会话的官方位姿反馈。采样与后续应用应使用相同的末端坐标定义。

## 选择手眼标定算法

在启动 `calibrate` 前修改 [config.yaml](config/config.yaml) 的 `handeye_method`。默认是 `tsai`，也可填 `park`、`horaud`、`andreff` 或 `daniilidis`。例如，使用 Park–Martin 法时填写以下配置。

```yaml
handeye_method: park
```

启动采样器时会显示所选算法，按 **q** 用该算法求解。会话配置 `session.json` 和结果报告 `consistency.json` 均记录算法名。五种方法输出的矩阵方向相同，均将相机彩色光学系中的点转换到末端系。

## 怎样采到有效样本

一轮采样内保持板和底座固定。改变观察位置、距离和倾角，包含绕至少两根不平行轴的旋转。每个姿态都让整板清晰入镜，如果求解时提示旋转覆盖不足，换一个不同的旋转轴补采。

按 Enter 后，采样器配对同一曝光的彩色原图、内参和板位姿，并利用曝光前后的实测末端位姿反馈插值。默认检查曝光前 1 秒内的位置与姿态变化（1 mm、0.2°）。采样超时会拒绝本组，已接受的样本仍然保留。

## 读取与验证结果

| 结果目录里的文件                                   | 用途                                                                     |
| -------------------------------------------------- | ------------------------------------------------------------------------ |
| `T_end_camera.json`、`*_calibration.json`      | 相机彩色光学系到末端系的 4×4 变换，以及对应的位置和姿态。平移单位为米。 |
| `session.json`、`samples.json`、`images/`    | 配置、坐标系、每组位姿、时间戳、内参和原图，用于复核与离线重算。         |
| `consistency.json`                               | 训练样本的旋转覆盖和固定板反算散布。                                     |
| `input_diagnostics.json`、`sampling_error.txt` | 超时或异常时记录的输入状态或错误堆栈。                                   |

定位板时使用 `base_T_marker = base_T_end × end_T_camera × camera_T_marker`。末项来自彩色光学系下的检测结果。要检查换姿态后的定位一致性，另开一轮，用至少 5 个新姿态采同一块固定板，输入 **c** 保存。将以下两个路径替换成实际会话目录：

```bash
bash scripts/piperl/run.sh python scripts/tools/handeye_calibration/verify.py \
  --calibration /实际的求解目录 --validation /独立验证目录
```

验证报告写入求解目录。固定板散布衡量换姿态后的重复性；评价绝对定位误差还需要已知位置的外部参考。比较旧矩阵可加 `--baseline`。当相机与 TCP 安装一致、不同轮次之间移动过棋盘时，用 `combined.py` 按固定板位置分别传入 `--group`，并用 `--context-note` 记录安装与分组依据。每组内部保持板固定，联合求解后另取独立验证集。

多轮联合求解示例（路径需换成实际会话目录）：

```bash
bash scripts/piperl/run.sh python scripts/tools/handeye_calibration/combined.py \
  --group /板在位置A时的会话1 /板在位置A时的会话2 \
  --group /板在位置B时的会话3 \
  --context-note '相机与末端安装未变，板在两组之间移动，组内固定'
```

## 遇到问题时

| 现象                    | 先检查什么                                                                                                                                                                                      |
| ----------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 找不到机器人 TCP 发布者 | 核对手柄、预览、采样三者的域号。手柄示例用 64，项目默认 43。手柄发布 `/piper_servo/feedback/tcp_pose`，官方单点通常发布 `/feedback/tcp_pose`。`robot_pose_topic: auto` 只在当前域内查找。 |
| 有图像但没检测到板      | 检查所选板型、ID 或内角点数、整板是否入镜。ArUco 模式查看 `/aruco_single/pose`，棋盘格查看 `/handeye/chessboard/pose`。                                                                     |
| Enter 后超时            | 查本次的 `input_diagnostics.json`，区分位姿、图像、检测或内参缺失，以及数据过期或停稳不足。                                                                                                   |
| 需要单独定位预览故障    | 退出三合一预览，在三个终端依次启动下面的相机、检测和显示命令。                                                                                                                                  |

```bash
PIPERL_ROS_DOMAIN_ID=64 bash scripts/tools/handeye_calibration/run.sh camera
PIPERL_ROS_DOMAIN_ID=64 bash scripts/tools/handeye_calibration/run.sh marker
PIPERL_ROS_DOMAIN_ID=64 bash scripts/tools/handeye_calibration/run.sh view
```

软件检查可用 `run.sh offline-test` 或 `run.sh integration-test`（合成 ROS 输入）。标定算法、坐标系审计与历史验证见 [AUDIT.md](AUDIT.md)。
