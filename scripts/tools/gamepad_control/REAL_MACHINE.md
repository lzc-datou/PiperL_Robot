# 手柄首次控制实机

开始前须先在 [仿真测试](README.md) 中完成当前连接方式（USB 或蓝牙）的按键映射（含 `Y`）、运动方向、断线停机和回零取消验证。

## 1. 硬件准备（先使能，再启动）

1. 关闭占用同一机械臂的旧仿真、驱动或其他运动任务。
2. 打开 [CAN 控制面板](../control_panel/README.md) → 连接 CAN → 确认安全空间 → 点击 **机械臂使能** → 等待“MIT 模式和六轴使能已确认”。
3. 面板可保留作阻尼急停入口，**运动期间不要点面板回零或重置**。

## 2. 启动前自检

- 确认实物安装（裸法兰 / D405 连接件）与所选 TCP 一致；若需在 RViz 显示 D405 装配，在下方启动命令末尾加 `--effector-type d405_connector`。
- `--verified-link` 和 `--verified-mapping` 表示操作者已核对当前连接方式的断线停机与键轴映射。

## 3. 启动手柄实机栈

按实际连接方式任选一条在仓库根目录执行（首次蓝牙使用前先在系统完成配对）：

```bash
# USB 有线手柄
PIPERL_ROS_DOMAIN_ID=64 bash scripts/piperl/run.sh python scripts/tools/gamepad_control/run.py \
  --mode real --input-source evdev --device usb --verified-link --verified-mapping --rviz

# 蓝牙手柄
PIPERL_ROS_DOMAIN_ID=64 bash scripts/piperl/run.sh python scripts/tools/gamepad_control/run.py \
  --mode real --input-source evdev --device bluetooth --verified-link --verified-mapping --rviz
```

等待窗口显示手柄已连接、真实关节反馈在线，核对 RViz 模型与实物姿态一致后再点 **开始控制**。如需排查 CAN 时序，可追加 `--trace-can-timing`。

### 拖动示教切换与 `teach_status` 状态说明

Guard 要求反馈满足 `ctrl_mode=0|1`（待机 / CAN 控制）、`arm_status=0`（正常）、六轴全使能，且 `teach_status` 不处于示教/复现活动状态：


| `teach_status` | 固件枚举                               | 含义                                                 |         手柄是否允许控制         |
| ---------------- | ---------------------------------------- | ------------------------------------------------------ | :--------------------------------: |
| `0`            | `DISABLED`                             | 示教关闭（上电默认）                                 |               允许               |
| `1`            | `START_RECORDING`                      | 正在拖动示教记录                                     |               禁止               |
| `2`            | `STOP_RECORDING`                       | 已退出拖动示教（按物理按钮退出后固件会保持锁存为 2） | **允许**（仍须满足上方全部条件） |
| `3`            | `EXECUTE_TRAJECTORY`                   | 正在执行示教轨迹复现                                 |               禁止               |
| `4` / `5`      | `PAUSE_EXECUTION` / `RESUME_EXECUTION` | 示教轨迹暂停 / 继续                                  |               禁止               |
| `6`            | `TERMINATE_EXECUTION`                  | 已终止示教轨迹复现                                   | **允许**（仍须满足上方全部条件） |
| `7`            | `MOVE_TO_START`                        | 正在运动到示教轨迹起点                               |               禁止               |

- 按机械臂物理按钮进入拖动示教后再按按钮退出时，固件会切回正常状态但将 `teach_status` 保持为 `2`。只要通过控制面板确认已切回 CAN 模式并六轴使能（`ctrl_mode=1`、`arm_status=0`），还需等待 Guard 确认许可；若仍处于停止锁定，请按下方恢复流程处理。
- 若按 `LB` 仍提示“机械臂模式未就绪”，可只读查看实时状态字段核对：
  ```bash
  PIPERL_ROS_DOMAIN_ID=64 bash scripts/piperl/run.sh ros2 topic echo /piper_servo/feedback/arm_status
  ```
- 若机械臂确实停留在示教/复现或异常状态无法恢复，按“松开 `LB` → 面板 **阻尼急停** → 结束旧手柄会话 → 托住机械臂点 **重置** → **机械臂使能** → 重启手柄”恢复。

## 4. 低速上机顺序

1. 保持默认 **单轴控制（J1）**，将底栏速度设为 **5%**。
2. 点 **开始控制**，回中 ≥150 ms，按住 `LB` 轻推左摇杆确认实物运动与松键即停；逐轴核对 J1–J6 及按 `B` 锁定/恢复。
3. 停稳回中后切 **笛卡尔控制 / 笛卡尔单轴**（确认共享倍率仍为 5%），先测单方向平移再测纯旋转。
4. 若安装了测针等自定义 TCP：选中对应 TCP 和 **工具轴**，在留足空间的静止参照旁低速测试绕工具 X/Y/Z 正反转，核对针尖位移；测工件轴时建议先在笛卡尔单轴用 `1 mm` 步进核对平面与法向。

## 5. 需要回零时使用 Y + LB

停稳并让全部按键/摇杆回中后，**持续按住 `Y + LB` 满 1 秒** 发起 MoveIt 规划回零（固定 10% 速度、含碰撞检查）；确认、规划、运动全程须保持两键，松开任一键或偏转摇杆即取消，按 `B` 停止锁定。

## 6. 结束与急停恢复

- **正常结束**：点 **结束控制** 确认停稳 → 关窗口或按 `Ctrl+C` 等终端返回（关闭程序不会给电机失能）。
- **急停恢复**：先关闭旧手柄会话与驱动 → 托住机械臂 → 控制面板点 **重置** → **机械臂使能** → 重新启动手柄。
- **日志位置**：每次运行日志与 `jog_event_*.json` 保存在 `outputs/gamepad_control/`，详见 [参数参考](REFERENCE.md#文件与输出)。

## 示教点回位与低速松键复核

分别记录示教点保存和回位请求时使用的 TCP、参考轴、关节反馈及时间戳。区分服务受理、运动结束与反馈证实停稳三个时刻。若反馈中断、状态过期或停止尚未确认，本次结果记为未验证。检查低速松键时的输入释放时刻、最后一条非零命令、实测停稳时刻及剩余位移。仿真结果不能代替这项实机记录。

本轮新增的姿态辅助只做了离线运动学对照。精确示教、TCP 测量和首次实机复核均保持 `cartesian_policy: strict`。手柄 Y + LB 走原有规划回零，独立 CAN 面板的 MIT 回零速度设置只对面板生效。
