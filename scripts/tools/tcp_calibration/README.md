# 工具坐标系（TCP）标定

求解工具点（测针尖、球心、孔口或夹爪中心）相对法兰 `link6` 的位置和朝向，支持现场采样、独立复核、手柄栈回位及一键导出到 MoveIt / 手柄列表。

## 启动

```bash
# 在线模式（与实机手柄保持同一 ROS Domain；若仅有一个反馈源可省略 --topic）
PIPERL_ROS_DOMAIN_ID=64 bash scripts/tools/tcp_calibration/run.sh --topic /piper_servo/feedback/joint_states

# 离线查阅、改定义或重新求解
bash scripts/tools/tcp_calibration/run.sh --offline --open '<路径>/session.yaml'

# 命令行离线复算 / 输出 MoveIt tcp_offset 字符串
bash scripts/tools/tcp_calibration/run.sh solve '<路径>/session.yaml'
bash scripts/tools/tcp_calibration/run.sh offset '<路径>/profile.yaml'
```

- 右上角显示 **已停稳**（0.5 s 内六轴各自变化 ≤ 0.10°）即可采样。
- **回到选中点** 需要同 Domain 下的实机手柄窗口处于打开状态。

## 标准标定流程（四点位置 + 两轴方向）

1. **新建会话**：输入工具名称和 ID，固定工装基准；位置选 **固定点标定**，朝向选 **两轴平移**。
2. **采接触点**：让同一物理工具点从不同倾斜姿态触及同一固定基准，停稳后点 **记录接触点**（至少 3 个满秩姿态，推荐 ≥4 个不同方向）。
3. **选定方向起点**：默认取第 4 个接触点（或用 **设为方向起点** / **记录方向起点** 指定）。
4. **标定 +Z**：保持法兰朝向不变，沿工具实际 +Z 平移 ≥10 mm（朝向变化 ≤ 0.30°），停稳后选 **记录 +Z 终点**。
5. **回起点标定 +X**：选中方向起点点 **回到选中点**，到位后沿工具实际 +X 平移 ≥10 mm，选 **记录 +X 终点**。
6. **求解与独立复核**：点 **求解工具坐标系** → 换 2–3 个新倾斜姿态触碰基准点 **记录复核点** 核对 **复核 RMS** → 点 **保存 TCP 参数** 或 **添加到手柄 TCP 列表**。

> [!TIP]
> 仅需调整已有工具朝向时，打开原 `session.yaml` 修改 **工具轴方向** 重新求解并保存即可，无需重采接触点。

## 支持的位置与朝向定义方式

| 类型 | 可选方法 | 说明 |
| --- | --- | --- |
| **工具点位置** | `固定点标定` / `从参考点换算` / `录入外测位置` | 参考点换算需填写参考点在目标工具系下的 XYZ（mm）；外测位置直接填相对 `link6` 的 XYZ（mm） |
| **工具轴方向** | `两轴平移` / `沿用法兰轴` / `录入 RPY` / `录入四元数` / `输入法兰方向` / `输入基座方向` / `用两个基准点定 +Z` | 向量/平移输入以 `+Z` 为基准，将 `+X` 正交投影后按右手系定 `+Y`；支持逗号/空格分隔直接粘贴到第一栏 |

## 导出、回位与结果归档

- **导出到 MoveIt**：点 **更多 → 复制 MoveIt 参数**，或用 `run.sh offset` 传给 `start_moveit.sh`：
  ```bash
  tcp_offset="$(bash scripts/tools/tcp_calibration/run.sh offset '<路径>/profile.yaml')" &&
    bash scripts/piperl/start_moveit.sh auto_enable:=false "tcp_offset:=$tcp_offset"
  ```
- **导出到手柄**：点 **更多 → 添加到手柄 TCP 列表**，写入 `scripts/tools/gamepad_control/config/tcp_profiles.yaml`；覆盖同名项后在手柄窗口重新选中即可生效。
- **回位安全**：**回到选中点** 走 MoveIt 规划 + Guard 校验（速度固定 10%），到位判据为关节误差 ≤ 0.10° 且停稳；运动中可点 **取消回位** 或按手柄 **B** 停止。
- **归档路径**：`scripts/tools/tcp_calibration/results/<tcp_id>/<会话>/`（含 `session.yaml` 与导出的 `profile.yaml`）。
- **回归测试**：`bash scripts/piperl/run.sh --python-only python -B -m unittest tests.test_tcp_calibration -v`。
