# PiPER-L MIT 模式资料索引

核对日期为 2026-12-14。本地 pyAgxArm 子模块版本为 `d90e234`。[历史固件记录](../scripts/task/visual_servo/VENDOR_PARAMETERS.md)显示 S-V1.9-1 对应 SDK v189。下文的源码行号以本次工作区为准。

## 先区分三种速度

| 量 | 在哪里看 | 含义 |
| --- | --- | --- |
| 关节期望速度 `v_des` | [SDK 参数说明](../external/pyAgxArm/pyAgxArm/protocols/can_protocol/drivers/piper/versions/v188/driver.py#L112)、[12 位编码](../external/pyAgxArm/pyAgxArm/protocols/can_protocol/drivers/piper/versions/v188/driver.py#L211) | ±45 rad/s 是字段可表示的范围。每个码约 0.02198 rad/s，不能据此推断电机或关节最高转速。 |
| 模式帧速度百分比 | [0x151 Byte 2](../external/pyAgxArm/pyAgxArm/protocols/can_protocol/msgs/piper/default/transmit/arm_mode_ctrl.py#L42)、[面板模式帧](../scripts/tools/control_panel/core.py#L12) | 面板写入 0x32，十进制 50。厂家反馈 MIT 支持百分比限速，最大 200%。本地 SDK 只接受 0～100，具体固件映射待确认。 |
| 上位机参考速度上限 | [各轴配置](../scripts/task/servo_tracking/core.py#L18)、[限幅计算](../scripts/task/servo_tracking/core.py#L54)、[视觉伺服调用](../scripts/task/visual_servo/velocity.py#L160) | 取任务标称值和各轴配置的较小值，再乘倍率。项目各轴上界依次为 180、195、180、225、225、225 °/s，最高约 3.927 rad/s。TCP 线速度另以 m/s 计算。 |

[官方 API 中文说明](../external/pyAgxArm/docs/piper/piper_api.md#L4695)给出的概念公式为
`T_ref = kp × (p_des − p) + kd × (v_des − v) + T_ff`。当实际速度等于期望速度时，速度误差项归零，位置误差仍可产生力矩。厂家也反馈此时可能继续加速。因此单次回零中 v_des 为零并不意味着实际速度为零。

### 实机历史记录

[2026-12-14 10:37:10 会话](../outputs/tasks/visual_servo/20261214_103710_real_d43_482909/execution_endpoint.jsonl)中，筛选 topic 为 `control/mit_reference` 的 4,764 条记录，对 velocities 各列取绝对值最大值。日志仅在保留该会话的本地工作区可用。

| 单位 | J1 | J2 | J3 | J4 | J5 | J6 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| rad/s | 0.471 | 0.490 | 0.590 | 0.930 | 0.695 | 1.098 |

这里统计的是执行端参考，未测量电机转速，也不能据此确定固件限速值。

## 厂家公开资料

- [官方手册目录](https://agilexsupport.yuque.com/staff-hso6mo/dna5gm/gi7odbvgetmuvtzw?singleDoc) · [PiPER-L 中文用户手册](https://agilexsupport.yuque.com/staff-hso6mo/alxgtf/fvtsoyfpewxeuy5v?singleDoc)
- [L 型 CAN 入口](https://agilexsupport.yuque.com/staff-hso6mo/alxgtf/gxh6w5tdqkglyoqp) · [对外通信协议表](https://agilexsupport.yuque.com/staff-hso6mo/tetraz/qii9wce225nvworv#7305)。重点查 0x151 和 0x15A～0x15F。语雀链接来自[项目公开资料汇总](PiPER-L公开资料.md)，本次未能在线核对表格。
- [pyAgxArm](https://github.com/agilexrobotics/pyAgxArm) · [中英文 API](https://github.com/agilexrobotics/pyAgxArm/blob/master/docs/piper/piper_api.md) · [固件兼容矩阵](https://github.com/agilexrobotics/pyAgxArm/blob/master/docs/piper/firmware_reference.md)
- [旧版 piper_sdk](https://github.com/agilexrobotics/piper_sdk) · [旧版问答](https://github.com/agilexrobotics/piper_sdk/blob/master/assets/Q%26A.MD)，仅供版本对照。

## 本地官方 SDK 源码

| 核查项 | 阅读入口 |
| --- | --- |
| 版本与继承 | [中文兼容矩阵](../external/pyAgxArm/docs/piper/firmware_reference.md#L150) · [MIT 分版本参数](../external/pyAgxArm/docs/piper/firmware_reference.md#L215) · [L 型 v189](../external/pyAgxArm/pyAgxArm/protocols/can_protocol/drivers/piper_l/versions/v189/driver.py) · [通用 v189](../external/pyAgxArm/pyAgxArm/protocols/can_protocol/drivers/piper/versions/v189/driver.py) |
| 百分比范围 | [API 说明](../external/pyAgxArm/docs/piper/piper_api.md#L3659) · [set_speed_percent](../external/pyAgxArm/pyAgxArm/protocols/can_protocol/drivers/piper/default/driver.py#L850) · [消息范围检查](../external/pyAgxArm/pyAgxArm/protocols/can_protocol/msgs/piper/default/transmit/arm_mode_ctrl.py#L154) |
| MIT 模式码 | [v188 的 0x06](../external/pyAgxArm/pyAgxArm/protocols/can_protocol/msgs/piper/versions/v188/arm_mode_ctrl.py#L19) · [set_motion_mode](../external/pyAgxArm/pyAgxArm/protocols/can_protocol/drivers/piper/versions/v188/driver.py#L47) |
| 单轴控制 | [move_mit](../external/pyAgxArm/pyAgxArm/protocols/can_protocol/drivers/piper/versions/v188/driver.py#L80) · [输入校验](../external/pyAgxArm/pyAgxArm/protocols/can_protocol/drivers/piper/versions/v188/driver.py#L165) · [旧版报文](../external/pyAgxArm/pyAgxArm/protocols/can_protocol/msgs/piper/default/transmit/arm_joint_mit_ctrl.py) |

v188 起力矩字段由 8 位加 CRC 改为 12 位无 CRC。核对 L 型时注意区分矩阵中仅适用于 X 型的关节方向修正。

## 项目实现

- [面板说明](../scripts/tools/control_panel/README.md) · [模式帧](../scripts/tools/control_panel/core.py#L12) · [使能](../scripts/tools/control_panel/backend.py#L230) · [恢复](../scripts/tools/control_panel/recovery.py) · [回零参数](../scripts/tools/control_panel/mit_home.py#L22) · [SocketCAN 编码](../scripts/tools/control_panel/mit_home.py#L82) · [本地日志](../outputs/control_panel/mit_home/)
- 默认回零为 MoveJ。[MIT 单次回零](../scripts/tools/control_panel/mit_home.py#L305)发送一帧模式和六帧零位目标，kp=3、kd=0.15、速度和前馈力矩参考为零，随后监测反馈。没有上位机轨迹限速。
- [六轴独立 MIT 伺服回零](../scripts/tools/control_panel/mit_home.py#L413)按 100 Hz 根据逐轴反馈更新，不预规划轨迹。启动、运动及停稳阶段均不执行面板软件关节限位，kp=10、kd=0.8。默认各轴参考上限依次为 18、19.5、18、22.5、22.5、22.5 °/s，最大约 0.393 rad/s。[跟随误差处理](../scripts/tools/control_panel/mit_home.py#L447)比较实际角与上次参考。
- [积分力矩补偿](../scripts/tools/control_panel/mit_home.py#L64)可用 `--home-mode trajectory --mit-integral` 显式启用。完成前撤除补偿并复核停稳，见[离线仿真](../tests/test_control_panel_integral.py)。
- [视觉伺服说明](../scripts/task/visual_servo/README.md) · [任务配置](../scripts/task/visual_servo/config/control_common.yaml) · [位置反馈与前馈](../scripts/task/visual_servo/exposure_control.py#L163) · [关节速度计算](../scripts/task/visual_servo/velocity.py#L122) · [驱动写入](../scripts/task/servo_tracking/velocity_driver.py#L123) · [逐轴 SDK 调用](../scripts/task/common/piper_l.py#L33)
- 官方 ROS 节点可对照[百分比设置](../piperl_ws/src/agx_arm_ros/src/agx_arm_ctrl/agx_arm_ctrl/agx_arm_ctrl_single_node.py#L262)及[MIT 消息转发](../piperl_ws/src/agx_arm_ros/src/agx_arm_ctrl/agx_arm_ctrl/agx_arm_ctrl_single_node.py#L1089)。面板直接使用 SocketCAN。
- [厂家性能参数确认单](../scripts/task/visual_servo/VENDOR_PARAMETERS.md)记录了其他待核对的动态性能问题。

## 继续向厂家核对

1. S-V1.9-1 的 200% 是否对应 0x151 Byte 2？为什么当前 SDK 拒绝超过 100 的输入？
2. 100% 对应各轴多少 rad/s？限制作用于实际关节转速、内部参考还是输出能力？加减速度是否同步缩放？
3. 单次目标保持多久，是否有超时和重力补偿？大位置误差下如何执行限速？

在获得版本对应的说明前，不能把 50% 换算为 45 × 50% rad/s，也不能从 SDK 接口范围推断实机允许速度。
