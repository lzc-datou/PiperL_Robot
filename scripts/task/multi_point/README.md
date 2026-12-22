# 多点连续规划与执行

保留官方单点控制，并在同一窗口内反复加载、预览和执行多点任务（支持虚拟障碍物与逐点到位复核）。

## 启动

实机启动前用 [CAN 控制面板](../../tools/control_panel/README.md) 连接 CAN、发送使能指令，并从独立反馈核对六轴使能。

```bash
# 持续交互会话（先用官方单点，随时加载多点配置）
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh python scripts/task/multi_point/run.py --rviz --interactive

# 启动并直接加载默认多点配置预览（不立即运动）
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh python scripts/task/multi_point/run.py \
  --config scripts/task/multi_point/config/config.yaml --rviz --interactive

# 仅离线校验配置文件（不连 ROS/CAN）
bash scripts/piperl/run.sh --python-only python scripts/task/multi_point/run.py \
  --config scripts/task/multi_point/config/config.yaml --check-config
```

- **链路模式**：默认 `--stack auto`（有完整链路则复用，有驱动则补起 MoveIt，否则全量启动）；`--stack attach` 仅接入已有链路；`--stack start` 要求无既有链路。
- **一次性模式**：省略 `--interactive` 默认只规划预览，加 `--execute` 规划后直接执行。

### 末端选择

点位 YAML 中的 `settings.effector_type` 控制末端（默认随附配置为 `d405_connector`，裸法兰填 `none`）。复用已有 MoveIt 时，配置末端须与运行模型一致；切换末端后须重启 MoveIt 与 RViz。

## 面板与终端操作

面板与终端共用任务队列（详见 [RViz 面板说明](rviz_panel/README.md)）：

| RViz 面板 | 终端命令 | 功能 |
| --- | --- | --- |
| 选择文件 → 加载配置 | `l <路径>` | 切换点位文件（不运动） |
| 规划预览 | `p` | 重读当前文件，从实测位置规划 |
| 执行（实机） | `e` | 执行已预览的轨迹（一次预览仅限执行一次） |
| 重播 | `Enter` | 仅重播预览动画 |
| 停止任务 | `s` | 取消当前任务并关闭控制门 |
| 返回单点 | `m` | 恢复官方单点显示（不开控制门） |
| 恢复控制 | `r` | 停稳后重新同步并打开控制门（不续跑旧轨迹） |
| — | `q` / `Ctrl+C` | 取消任务并清理本次启动的进程组 |

- **恢复顺序**：停止 → `恢复控制 (r)` → 重新 `规划预览 (p)` → `执行 (e)`（检测 `control_gate` 冲突时拒绝接入，需 `auto_control_gate:=false`）。
- 多点执行期间切勿同时点官方 MotionPlanning 的 `Execute`。

## 点位配置

默认配置在 `config/config.yaml`（变体 `config/config_0.yaml`，障碍物 `config/scene.yaml`）。同一 `points` 列表可混用关节点和位姿点，支持直接粘贴 [监控工具](../../tools/monitoring/README.md) 输出的紧凑条目。

```yaml
version: 1
settings:
  effector_type: d405_connector
  frame_id: base_link
  tcp_link: tcp_link
  velocity_scaling: 0.3
  acceleration_scaling: 0.3
  hold_seconds: 0.5
  return_to_initial: false
points:
  - name: point_a
    type: joint
    joints_rad: [0.0, 0.2, -0.5, 0.0, 0.3, 0.0]
  - name: point_b
    type: pose
    frame_id: base_link
    position_m: [0.2, 0.1, 0.3]
    orientation_xyzw: [0.0, 0.0, 0.0, 1.0]
  - name: point_c
    type: pose
    frame_id: base_link
    position_m: [0.2, 0.1, 0.35]
    rpy: [0.0, 30.0, -15.0]
```

- `joints_rad`：6 轴弧度；`position_m`：`[X, Y, Z]` 米；朝向填 `orientation_xyzw` 或固定轴 `rpy`（度，`Rz·Ry·Rx`）之一（同时填写时角差须 ≤ 0.001°）。
- 点名须唯一，按列表顺序执行；`return_to_initial: true` 时保留名称 `return_to_initial`。

### 多行写法与监控中的紧凑写法

上面 `points` 与监控工具输出的紧凑单行写法完全等价（缩进用空格，每项以 `-` 开头，行末不加逗号）：

```yaml
points:
  - {name: point_a, type: joint, joints_rad: [0.0, 0.2, -0.5, 0.0, 0.3, 0.0]}
  - {name: point_b, type: pose, frame_id: base_link, position_m: [0.2, 0.1, 0.3], orientation_xyzw: [0.0, 0.0, 0.0, 1.0]}
  - {name: point_c, type: pose, frame_id: base_link, position_m: [0.2, 0.1, 0.35], rpy: [0.0, 30.0, -15.0]}
```

## 可调项

写在 `settings` 下（省略时用解析器缺省值；随附多点配置显式设为缩放 `0.30`）：

| 参数 | 缺省值 | 说明 |
| --- | --- | --- |
| `velocity_scaling` / `acceleration_scaling` | `0.1` / `0.1` | MoveIt 速度/加速度缩放 `(0, 1]` |
| `hold_seconds` | `0.5 s` | 到位后默认停留复核时间 |
| `planning_time` / `planning_attempts` | `5 s` / `5` | 单次规划时限与尝试次数 |
| `feedback_timeout` / `diagnostic_timeout` | `0.5 s` / `1.5 s` | 关节反馈与诊断超时 |
| `arrival_timeout` / `settle_seconds` | `15 s` / `0.5 s` | 到位等待与停稳窗口 |
| `start_tolerance_rad` / `joint_tolerance_rad` | `0.01` / `0.02 rad` | 起点匹配与关节到位容差 |
| `position_tolerance_m` / `orientation_tolerance_rad` | `0.003 m` / `0.02 rad` | TCP 到位容差（规划时按一半留余量） |
| `approach_offset_m` | `[0, 0, 0]` | 附加到笛卡尔目标的 XYZ 偏移 |

## 虚拟障碍物与日志

- **常用命令行参数**：`--config <路径>`、`--scene <路径>`、`--rviz`、`--interactive`、`--execute`（一次性模式规划后执行）、`--stack auto|attach|start`、`--check-config`（离线校验）、`--output-dir <目录>`。
- **虚拟障碍物**：启动加 `--scene scripts/task/multi_point/config/scene.yaml`（`enabled: true` 仅管理 `multi_point/` 前缀物体，支持 `box [长,宽,高]`、`sphere [半径]`、`cylinder [高,半径]`，单位 m）。图形化拖拽与草稿规则见 [RViz 场景编辑](rviz_panel/README.md#场景编辑)。
- **日志与排查**：会话日志在 `outputs/tasks/multi_point/<会话>/rounds/<轮次>/`（规划失败见 `planning_failure.json` 与 `official_stack.log`；起点越界见 `initial_feedback.json`；反馈中断排查见 [面板中断说明](rviz_panel/README.md#预览遇到反馈短暂中断)）。
