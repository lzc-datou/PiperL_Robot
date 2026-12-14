# Servo 控制接口

本页说明 **RViz 鼠标目标跟踪** 的模块边界、ROS 接口、控制律与调参方法（手柄走专用 `gamepad_backend.py`，不经过这里的目标追赶控制律）。日常操作见 [RViz 六轴伺服](../scripts/task/servo_tracking/README.md)，当前默认算法为 [control.yaml](../scripts/task/servo_tracking/config/control.yaml) 中的 `pi`。

## 架构与模块边界

```mermaid
flowchart LR
    U[RViz 目标位姿] --> N[node: revision / 碰撞感知 IK / FK 校验]
    F[新鲜实测关节] --> K[core: FK]
    N -->|已验证 pose7 + 原始时间| C[CartesianController]
    K -->|actual pose7| C
    C -->|base_link TCP Twist| D[core: 有界 DLS]
    D -->|JointJog| S[MoveIt Servo]
    S --> G[Guard / JTC / 驱动]
    D & S & G & F --> O[ExecutionFeedback 观察层]
    O --> C
    N -->|恢复 / 单点 / 回零| P[MoveIt 关节规划] --> G
```

| 模块 | 职责 |
| --- | --- |
| [cartesian_control.py](../scripts/task/servo_tracking/cartesian_control.py) | 纯数值笛卡尔控制器：已验证目标 + 实测 FK → TCP Twist |
| [execution_feedback.py](../scripts/task/servo_tracking/execution_feedback.py) | 观察层：对齐请求、DLS、Servo/JTC 与实测速度，输出抗积分饱和反馈 |
| [ik_selection.py](../scripts/task/servo_tracking/ik_selection.py) | 多初值种子生成与合法候选评分 |
| [core.py](../scripts/task/servo_tracking/core.py) | URDF FK、雅可比、有界 DLS、工作空间与轨迹校验 |
| [node.py](../scripts/task/servo_tracking/node.py) | RViz 交互、目标 revision、异步 IK、状态发布 |
| [guard.py](../scripts/task/servo_tracking/guard.py) | 独立反馈看门狗、控制门与官方指令转发 |
| [joint_motion.py](../scripts/task/servo_tracking/joint_motion.py) | 恢复 / 单点 / 回零共用关节规划与取消交接 |
| [task.launch.py](../scripts/task/servo_tracking/task.launch.py) | 拉起完整专用栈（仅 `real` 模式启动实机驱动） |

**核心约束**：
- MoveIt Servo 使用原生 **`JOINT_JOG`** 模式：`delta_twist_cmds` 仅作诊断输出，实际控制走 `delta_joint_cmds`。
- 控制律不直接读 CAN、不解 IK、不开控制门；所有目标必须先通过碰撞感知 IK、限位和 FK 残差检查。

## ROS 接口（命名空间 `/piper_servo`）

| 话题 / 服务 | 类型与作用 |
| --- | --- |
| `target/feedback` | `InteractiveMarkerFeedback`，鼠标拖动目标与接收时间 |
| `compute_ik` | `GetPositionIK`，碰撞感知逆解（再叠加硬限位、软余量与 FK 残差检查） |
| `servo_node/delta_twist_cmds` | `TwistStamped`，请求 TCP Twist 诊断 |
| `servo_node/delta_joint_cmds` | `JointJog`，有界 DLS 后的关节速度指令 |
| `servo/trajectory` | `JointTrajectory`，Servo 输出短轨迹，Guard 校验后转发 |
| `arm_controller/controller_state` | `JointTrajectoryControllerState`，观察层读取 `.reference` |
| `feedback/joint_states` | `JointState`（`real` 为真实反馈，`sim` 为 `commanded_joint_states`） |
| `guard/enable` / `guard/hold` | `SetBool` / `Trigger`，独立运动许可与保持 |
| `guard/plan_joint_target` / `guard/joint_plan_command` | 关节规划与计划执行/取消服务 |
| `target_robot_state` / `workspace` / `status` | 目标预览、工作空间可视化与 JSON 状态 |

**异步目标验证与多初值 IK**：
- 每个目标带 `(pose, target_time, revision, epoch)` 快照。高频拖动时允许时限内的已验证旧 revision 作为中间目标，避免被 45 ms IK 延迟饿死；停止、切模式或新 epoch 自动丢弃过期结果。
- `make_ik_seeds()` 构造最多 6 个种子（规划参考、前次预览、`ready_joints`、范围中点、两个腕部翻转）。实时拖动取首个合法解降低延迟；预览/单点/恢复按“关节位移 RMS + 0.5×最大位移 − 0.15×最小边界余量”择优。

## 有界 DLS 速度映射

`core.damped_joint_velocity(q, twist, model, config, scale)` 将 TCP Twist 映射为 6 轴关节速度（rad/s），使用旋转权重 `L = 0.25 m/rad`（`W = diag(1,1,1,L,L,L)`）与固定阻尼 `λ = 0.02`：

$$J_w = W J(q), \quad v_w = W v, \quad \dot{q} = J_w^\top (J_w J_w^\top + \lambda^2 I)^{-1} v_w$$

- 通过 SVD 求解避免显式求逆；各轴上限为 `min(joint_speed, joint_velocity_limits[i]) × speed_scale`，超限时按统一比例缩放整组速度以保持方向不变。
- 已移除基于条件数的在线停机门槛，但 DLS 不能让奇异点处不可达方向变成可达。

## 核心算法输入与输出

```python
twist = controller.update(
    target_pose7,          # 已验证目标 [x,y,z,qx,qy,qz,qw] (base_link, m)
    actual_pose7,          # 实测 FK 位姿（同格式）
    now,                   # 严格递增单调时钟 (s)
    target_time,           # 目标原始接收单调时间 (s)，不能替换成 IK 完成时间
    speed_scale,           # 输出比例 [0, 1]
    feedforward_active=True,       # 松手传 False，立即清零前馈
    execution_feedback=feedback,   # ExecutionFeedback 或 None
    actual_time=feedback_stamp,    # 实测 FK 源时间戳 (s)，仅同源差分估速
)
```

返回 `base_link` 下的 TCP 速度 `[vx, vy, vz, wx, wy, wz]`（m/s、rad/s）。调用间隔超 `max_dt` 自动清理历史状态；停止、切换、拒绝或进入关节动作时调用 `reset()`，松手仅关闭前馈不清零已有误差/积分。

### 五种控制律（位置误差 $e_p = p_d - p$，姿态误差 $e_R = \operatorname{Log}(R_d R^\top)$）

| `algorithm` | 限幅前控制律 | 说明 |
| --- | --- | --- |
| `p` | $K_p e$ | 纯比例 |
| `pi` | $K_p e + K_i \int e\,dt$ | 当前默认，带本地限幅与执行反馈抗饱和 |
| `pd` | $K_p e + K_d\,\text{filt}(\dot{e})$ | 滤波微分 |
| `feedforward_p` | $\text{filt}(v_{\text{target}}) + K_p e$ | 前馈 + 比例 |
| `feedforward_pd` | $\text{filt}(v_{\text{target}}) + K_p e + K_d\,\text{filt}(\dot{e})$ | 前馈 + PD |

前馈滤波时间常数默认 `0.04 s`，目标静止 0.04–0.10 s 平滑归零，松手立即归零。

### 松手制动（防超调）

松手后基于实测源时间速度 $v_{\text{meas}}$ 施加平滑阻尼：$u \leftarrow u - w K_p T v_{\text{meas}}$。在距目标 $2(T\|v_{\text{meas}}\|+\text{tol})$ 到 $(T\|v_{\text{meas}}\|+\text{tol})$ 间线性增权，背离目标时 $w=1$，低于停稳速度容差不施加阻尼。

| 参数 | 默认值 |
| --- | --- |
| `settling_linear_prediction_time` / `settling_angular_prediction_time` | `0.18 s` / `0.18 s`（设 `0` 关闭） |
| `measured_velocity_filter_time_constant` / `measured_velocity_timeout` | `0.03 s` / `0.10 s` |
| `hold_linear_velocity_tolerance` / `hold_angular_velocity_tolerance` | `0.003 m/s` / `0.02 rad/s` |

### PI 抗积分饱和（`execution_feedback.py`）

观察层综合 DLS 投影、Servo 轨迹、JTC reference 和实测关节差分速度，生成不可变 `ExecutionFeedback`：

| `ExecutionFeedback` 字段 | 说明 |
| --- | --- |
| `stamp` / `command_time` | 反馈接收单调时间（超时 `0.10 s`）/ 对应控制器输出时刻（匹配窗口 `0.50 s`） |
| `requested_twist` / `effective_twist` | 当时六维请求 / 限幅后或实测有效速度 |
| `limited` | `(linear_limited, angular_limited)`，线/角分块受限标记 |
| `source` / `valid` | `command` 或 `measured`，以及数据是否具备比较资格 |

- 反馈过期、未匹配或为 `None` 时**冻结新积分**（允许反向退零，不盲目继续积分）。
- 确认某块受限时按 $\Delta I = (1 - e^{-\Delta t / \tau_{aw}})(u_{\text{eff}} - u_{\text{req}})/K_i$ 回算；默认 `antiwindup_mode: clamped_tracking` 截零防反向偏置。
- 关键参数：`observer_stable_window = 0.16 s`、`observer_saturation_window = 0.08 s`、`observer_linear_noise = 0.005 m/s`、`observer_angular_noise = 0.025 rad/s`、`observer_relative_noise = 0.10`、`antiwindup_tracking_time_constant = 0.20 s`、`integral_position_limit = 0.05 m·s`、`integral_orientation_limit = 0.20 rad·s`。

## 参数分层与路径优先级

- [config/config.yaml](../scripts/task/servo_tracking/config/config.yaml)：硬件连接、TCP、DLS、关节约束、心跳、IK 与工作空间。
- [config/control.yaml](../scripts/task/servo_tracking/config/control.yaml)：算法、独立增益、TCP 限幅、制动与抗饱和参数。

`core.load_config(task_path, control_path)` 查找控制文件的优先级：**① `--control-config` 显式路径 → ② 任务 YAML 的 `control_config` → ③ 任务 YAML 同目录的 `control.yaml` → ④ 模块默认 `config/control.yaml`**。

## 调参对照示例

复制配置单独实验（修改后重启生效，不支持热加载）：

```bash
cp scripts/task/servo_tracking/config/config.yaml scripts/task/servo_tracking/config/task_tune.yaml
cp scripts/task/servo_tracking/config/control.yaml scripts/task/servo_tracking/config/control_p4.yaml
# 修改 control_p4.yaml 中 algorithm: p 及 gains.p 后启动纯仿真：
bash scripts/piperl/run.sh python scripts/task/servo_tracking/run.py --mode sim \
  --config scripts/task/servo_tracking/config/task_tune.yaml \
  --control-config scripts/task/servo_tracking/config/control_p4.yaml
```

纯数学对照脚本为 [servo_control_benchmark.py](../tests/servo_control_benchmark.py)（理想速度对象，不含动力学与碰撞），历史对照结果见 [Servo 历史验证](history/servo_tracking/2026-11-17-validation-history.md)，当前检查矩阵见 [Servo 验证矩阵](../scripts/task/servo_tracking/VALIDATION.md)。

### 视觉任务的笛卡尔速度生成

四板访问与视觉跟踪使用 `DirectPBVS`（`cartesian_control.py`），从基座系 TCP 误差计算平动和转速，分别按增益、速度上限、制动距离和逐拍加速度约束。移动目标可传入按曝光时间估计的线速度；四板为静态目标。执行链沿用 JointJog、MoveIt Servo 与 Guard。手动拖动仍由 `CartesianController` 执行所选 P/PI/PD 与松手停稳。
