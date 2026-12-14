# RViz 多点任务面板（`piper_multi_point_rviz/TaskPanel`）

供 [多点任务](../README.md) 和 [避障交互任务](../../obstacle_avoidance/README.md#同一窗口双路径执行与场景编辑) 共用的 RViz 侧栏插件，负责任务调度与虚拟障碍物编辑（单点控制仍用官方 MotionPlanning）。

## 构建与打开

```bash
bash scripts/piperl/build.sh
PIPERL_ROS_DOMAIN_ID=43 bash scripts/piperl/run.sh python scripts/task/multi_point/run.py --rviz --interactive
```

- 任务新开的 RViz 自动加载左侧面板（默认初始窗口 `1100×680` 并自适应主屏，可通过 **窗口 → 移到主屏幕 / 适应当前屏幕** 调整）。
- 已有 RViz 可从 **Panels → Add New Panel → piper_multi_point_rviz/TaskPanel** 手动添加；更新插件后须关闭旧 RViz 重启生效。
- 关闭面板不会停掉后台任务，退出请用终端 `q` 或 `Ctrl+C`。

## 界面显示说明

- **顶部固定区**：标题、两行状态（点击或按 Enter/空格弹完整诊断）、全宽 **停止任务 / 恢复控制** 按钮，滚动或切页始终可见。
- **区分实体与预览**（`timed_displays.cpp` 已修正本机 RViz 14.1.23 动画帧时间）：

| 显示项 | 含义 |
| --- | --- |
| 原色不透明模型（Alpha 1.0） | 实测反馈姿态 |
| 原色半透明虚影（Alpha 0.35） | 规划轨迹回放（`/multi_point/display_planned_path`） |
| 黄色半透明模型（Alpha 0.45） | 官方单点交互目标 |
| 绿色球（`/multi_point/targets`） | 多点目标位置 |

## 场景编辑

面板分 **运动** 和 **场景** 两页；障碍物支持 `box [长,宽,高]`、`sphere [半径]`、`cylinder [高,半径]`（米 / 度）。

1. 点 **加载场景** 读入 YAML（仅生成草稿，原碰撞场景不变）。
2. 选择物体，编辑数值后点 **写入草稿**；或勾选 **拖拽编辑**，用 RViz 顶部 **Interact** 工具拖动选中物体上的轴箭头/圆环（松手自动写入草稿）。
3. 点 **应用场景** 将草稿同步到 MoveIt（关闭手柄、作废旧预览）。
4. 点 **另存为** 将已应用场景写入新 YAML。
5. 切回 **运动** 页重新规划预览再执行。

### 选择物体与草稿操作

| 操作 | 更新草稿 | 生效碰撞 | 写盘 |
| --- | :---: | :---: | :---: |
| 修改表单数值 | 否 | 否 | 否 |
| 点击 **写入草稿** / 拖拽手柄松手 | 是 | 否 | 否 |
| 点击 **应用场景** | — | 是 | 否 |
| 点击 **另存为** | — | 不变 | 是 |

- 存在未应用草稿或开启拖拽编辑时禁止规划/执行；仅勾选拖拽却无手柄时，确认 **Displays → Scene editor** 已启用且命名空间为 `/multi_point/scene_editor`（末尾不加 `/update`）。

## 预览遇到反馈短暂中断

交互预览获取起点时最多等待 5 秒有效反馈，中断后重新累计停稳窗口（数据年龄上限 `feedback_timeout`，默认 0.5 s）。持续中断会提示“反馈中断 · 检查连接”并在 `result.json.error_details` 记录详情；实机执行期反馈中断会立即终止任务，恢复后须重新规划。

## 内部接口

面板经 `/piper_multi_point/command`（`TaskCommand`）与 `/piper_multi_point/status` 通信，不直接发机械臂轨迹。运动命令含 `plan`/`execute` 及避障双路径 `{plan,preview,execute}_{baseline,avoidance}`；场景命令含 `scene_{load,edit,select,upsert,delete,pose,apply,save}`。
