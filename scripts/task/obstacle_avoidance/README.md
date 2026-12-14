# 多点多障碍物避障对比与执行

对同一组有序点位分别规划 **无避障基准路径（红线）** 和 **有避障绕行路径（绿线）**，支持纯虚拟对比预览及同一窗口内的实机交互执行与障碍物编辑。

## 1. 纯虚拟对比预览（不连实机）

```bash
# 默认 A–I 复杂场景（含 D405 连接件碰撞体，独立 Domain 87）
bash scripts/piperl/run.sh python scripts/task/obstacle_avoidance/run.py --domain 87

# 裸法兰简单 A/B 双点演示
bash scripts/piperl/run.sh python scripts/task/obstacle_avoidance/run.py \
  --config scripts/task/obstacle_avoidance/config/config_simple.yaml \
  --scene scripts/task/obstacle_avoidance/config/scene_simple.yaml
```

- 启动后自动完成：规划无避障红线 → 加入障碍物检碰 → 加留边（默认 `--clearance 0.025` m）规划绿线 → 在原始场景复查采样点碰撞 → 回放绿线。
- **终端按键**：`r` 重读并重规划、`b` 播红线、`v`/`Enter` 播绿线、`s` 仅更新场景、`c` 清除障碍物与预览、`q`/`Ctrl+C` 退出。
- **离线自检**：`--check-config` 仅校验 YAML；`--no-rviz --once --self-test` 无窗口执行完整对比与碰撞拒绝自测。

## 2. 同一窗口双路径执行与场景编辑

实机启动前先在 [CAN 控制面板](../../tools/control_panel/README.md) 完成连接与使能：

```bash
bash scripts/piperl/run.sh python scripts/task/obstacle_avoidance/run.py --interactive --control-domain 43
```

- 复用 `multi_point` 官方链路与 [RViz 面板](../multi_point/rviz_panel/README.md)（仅接入已有链路加 `--control-stack attach`）。
- **运动页双列流程**：`规划无避障 / 规划有避障` → `预览无避障 / 预览有避障` → `执行无避障 / 执行有避障`（对应路径须先预览才能执行；执行一次消耗两套缓存，起点或场景变动须重规划）。
- **规划设置**：交互模式使用专用 `ObstacleControl / RRTConnect`（`longest_valid_segment_fraction=0.0001`，每段最多重试 5 次，不套用虚拟演示的 `--clearance` 扩边）。
- **场景页编辑**：加载、拖拽、草稿与应用规则见 [RViz 场景编辑](../multi_point/rviz_panel/README.md#场景编辑)。

## 3. 配置目录与场景

| 点位文件 | 配套场景 | 默认末端 / 缩放 |
| --- | --- | --- |
| `config/config.yaml` | `config/scene_d405.yaml`（交互用 `scene.yaml`） | `d405_connector` / `0.15` |
| `config/config_simple.yaml` | `config/scene_simple.yaml` | `none`（裸法兰）/ `0.15` |

- 点位格式与 [多点任务](../multi_point/README.md#点位配置) 完全一致（`position_m`、`orientation_xyzw`、`rpy`、`velocity_scaling`、`acceleration_scaling`、`hold_seconds`）；障碍物仅管理 `obstacle_avoidance/` 前缀物体（不做动态避障）。
- **常用命令行参数**：`--domain <id>`（纯虚拟域，默认 87）、`--clearance <m>`（纯虚拟规划扩边，默认 `0.025`）、`--config <路径>`、`--scene <路径>`、`--rviz` / `--no-rviz`、`--once`、`--self-test`、`--check-config`、`--output-dir <目录>`；交互模式参数：`--interactive`、`--control-domain <id>`（默认 43）、`--control-stack auto|attach|start`。
- **实测起点越界**：若提示如 `起点越界 · joint2 -2.60°`，表示实测关节超出模型限位（常见于未使能自然下垂），需恢复有效姿态后再规划。
- **日志位置**：纯虚拟输出在 `outputs/tasks/obstacle_avoidance/<会话>/rounds/`，交互控制在 `outputs/tasks/obstacle_avoidance/control/`（含 `NNN_inspection.json`、`baseline_trajectory.json`、`avoidance_trajectory.json`、`result.json`、`process_exit.json`）。
