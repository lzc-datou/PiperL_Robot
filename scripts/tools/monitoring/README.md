# 机械臂监控与点位保存工具

被动监听 SocketCAN 关节反馈并计算实时 TCP 位姿，支持示教存点、手动关节范围记录和手柄链路只读采样。依赖关节反馈的功能需先通过 [控制面板](../control_panel/README.md) 连接 CAN。第 4 节的花苞预览只需相机。

## 1. 实时关节与 TCP 监控（示教存点）

```bash
# 默认本地 FK（仅需 CAN，不依赖 ROS）
bash scripts/piperl/run.sh --python-only python scripts/tools/monitoring/read_joint_angles.py

# 固定到手柄档案中的指定 TCP。此例要求已有名为 probe 的档案
bash scripts/piperl/run.sh --python-only python scripts/tools/monitoring/read_joint_angles.py --tcp-profile probe

# 跟随同一实机手柄的当前 TCP。将 64 换成手柄会话的 ROS Domain
PIPERL_ROS_DOMAIN_ID=64 bash scripts/piperl/run.sh python scripts/tools/monitoring/read_joint_angles.py --follow-gamepad

# 使用运行中的 MoveIt FK 服务（需与规划同 Domain）
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh python scripts/tools/monitoring/read_joint_angles.py --fk-source moveit
```

### 选择和核对 TCP


| 方式                 | TCP 来源                                                                                                            | 手柄切换后的行为                            |
| ---------------------- | --------------------------------------------------------------------------------------------------------------------- | --------------------------------------------- |
| 默认本地 FK          | [servo_tracking/config/config.yaml](../../task/servo_tracking/config/config.yaml) 的 `tcp_offset`，与手柄启动时一致 | 固定                                        |
| `--tcp-profile 名称` | [手柄 TCP 档案](../gamepad_control/config/tcp_profiles.yaml) 或内置档案，`flange` 表示法兰中心                      | 固定，找不到名称时退出                      |
| `--follow-gamepad`   | 订阅同域 `/piper_servo/gamepad/backend_status` 的 `active_tcp`                                                      | 收到有效切换后重新计算 FK，重新累计停稳时间 |
| `--fk-source moveit` | 运行中 MoveIt 模型的指定连杆                                                                                        | 遵循模型定义                                |

两个 TCP 选项互斥，仅适用于启用点位的本地 FK 和 `--tcp tcp_link`。跟随模式需加载 ROS 环境，移除 `--python-only`。只有一个发布者、模式为 `real`、CAN 端口匹配且消息在 350 ms 内时才采用手柄状态。发布者切换、消息过期或来源冲突时暂停新存点，等待下一条有效状态。此时仍可查看关节读数，工具不会改用默认 TCP。终端显示 TCP 名称、相对法兰的 XYZ（mm）和 RPY（度），便于与手柄核对。

### 冻结与保存

终端默认 10 Hz 刷新。`Pos age(ms)` 和 `Vel age(ms)` 为反馈年龄，`*` 表示过期，`--` 表示未收到。窗口较小时可加 `--no-points`。

- `p` 冻结下方点位区，`s` 保存至 `outputs/points/<时间>/`，`r` 恢复实时刷新，`Ctrl+C` 退出。冻结后按 `s` 始终保存原时刻、原 TCP 的快照。需要记录新 TCP 时先按 `r`。
- 新存点需要六轴位置反馈齐全，帧间差不超过 50 ms，每轴反馈间隔及末帧年龄不超过 120 ms。六轴共同覆盖至少 0.3 s 且每轴角度极差不超过 0.003 rad。按帧检查短时往返，重复刷新相同时间戳不会增加停稳时长。
- 有效 FK 同时生成 `joint.yaml` 和 `pose.yaml`。默认本地或 MoveIt FK 不可用时仅保存关节点。使用本地 TCP 时，两个文件的 `capture` 同时记录 `tcp_source`、`tcp_profile`（`name`、`position_m`、`rpy_deg`）与 `kinematics_sha256`。

### 在规划任务中使用快照

先核对规划模型与快照的坐标系、TCP 及偏移。完整快照会校验运动学摘要，直接复制 `points` 条目会丢失这项校验。跟随手柄不会替其他任务更改 TCP。点位格式见 [多点任务说明](../../task/multi_point/README.md#多行写法与监控中的紧凑写法)。

- `joints_rad`（6 轴弧度）、`position_m`（`[X, Y, Z]` 米）、`orientation_xyzw`（四元数）、`rpy`（固定轴 `Rz·Ry·Rx` 度）。四元数与 RPY 保留其一即可；同时填写时角差 ≤ 0.001° 默认采用四元数。
- 直接用保存的 `pose.yaml` 跑多点规划：
  ```bash
  PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh python scripts/task/multi_point/run.py \
    --config "outputs/points/<实际时间>/pose.yaml" --stack attach --rviz
  ```

## 2. 记录关节观察范围

```bash
bash scripts/piperl/run.sh --python-only python scripts/tools/monitoring/read_joint_angles.py \
  --hz 5 --record-dir "outputs/joint_ranges/manual_$(date +%Y%m%d_%H%M%S_%N)"
```

手动活动机械臂，`Ctrl+C` 或 `--seconds <秒>` 结束后写入 `summary.json` 和 `ranges.csv`（目标目录不能已存在，仅记录本次实测极值，不会自动修改控制器限位）。

## 3. 手柄控制链路只读采样

在手柄会话运行期间，用同一 ROS Domain 采样输入、JointJog、Servo 轨迹、三层反馈及 Guard 状态（不发控制指令）：

```bash
PIPERL_ROS_DOMAIN_ID=64 bash scripts/piperl/run.sh python scripts/tools/monitoring/gamepad_trace.py --duration 10
```

默认输出到 `outputs/gamepad_control/traces/<时间>/`（`trace.jsonl` + `summary.json`，`--duration` 最大 60 秒，可用 `--output-dir <目录>` 指定新目录，`--help` 查看完整参数）。

## 4. D405 茉莉花实时识别与跟踪

在本机图形桌面、仓库根目录运行。使用现有 D405 驱动、`outputs/jasmine/venv` 和 [茉莉花模型](../jasmine_edge_kit/README.md)。无需 CAN 或机械臂使能。两个终端的 ROS Domain 必须一致。已经在域 64 运行 D405 标定预览时沿用该彩色流，跳过第一条。

```bash
# 终端 1，仅启动 D405 彩色流
PIPERL_ROS_DOMAIN_ID=64 bash scripts/tools/handeye_calibration/run.sh camera --color-only

# 终端 2，订阅已有彩色图，默认域 64、CUDA 0
bash scripts/tools/monitoring/jasmine_view.sh
```

`jasmine_view.sh` 加载 ROS 和推理环境。`jasmine_view.py` 按手眼配置订阅彩色话题，默认是 `/handeye/handeye_d405/color/image_raw`。绿色表示成熟花苞，橙色表示青蕾，蓝色表示开放花。框上标有 BoT-SORT 轨迹 ID、预测类别和置信度。只显示当前帧确认的轨迹。遮挡可能造成 ID 变化或误关联。窗口只做二维预览，不计算深度、不请求运动、不保存图像。若一直等待，核对相机日志和两个终端的域号。

可加 `--min-confidence 0.6` 减少显示框，默认 0.25，模型和跟踪参数保持不变。没有可用 GPU 时可加 `--device cpu`。预览窗口按 Q 或 Esc 退出，终端 1 用 Ctrl+C 关闭本次启动的相机。

## 常用参数与文件

- 参数：`--hz`（默认 10，最大 100）、`--stale-after`（默认 0.5 s）、`--seconds`、`--fk-source local|moveit`、`--frame`、`--tcp`、`--snapshot-dir`、`--can`（仅核对 `config/baseline.json`）、`--no-points`。
- 模块：`read_joint_angles.py`（主入口）、`tcp_source.py`（档案选择与只读跟随）、`point_panel.py` / `point_snapshot.py`（FK 与快照）、`joint_range_recorder.py`（范围记录）、`gamepad_trace.py`（链路诊断）。
