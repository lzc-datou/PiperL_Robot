# Qt 公共界面

本目录供独立的 PyQt5 工具窗口复用。控制面板、手柄示教器和 TCP 标定窗口共享主题和图标。手柄示教器还使用这里的控件与窗口缩放功能。项目设计约定见 [DESIGN.md](../../../DESIGN.md)，RViz 面板样式见 [任务公共模块](../../task/common/README.md)。

## 运行与预览

在项目根目录使用已安装 PyQt5 与 QtSvg 的 Python 环境，Ubuntu 的 QtSvg 包为 `python3-pyqt5.qtsvg`。以下命令使用模拟数据，无需 ROS、CAN 或实体手柄。

```bash
bash scripts/piperl/run.sh --python-only python scripts/tools/gamepad_control/preview.py
bash scripts/piperl/run.sh --python-only python scripts/tools/control_panel/preview.py
```

截图默认分别保存在 `outputs/generated_images/gamepad_control` 和 `outputs/generated_images/control_panel`。两个预览脚本均可用 `--output-dir` 指定归档子目录。预览只展示窗口状态，不发送控制请求。

## 复用控件

| 文件 | 用法 |
| --- | --- |
| `theme.py`、`theme.qss` | 用 `apply_theme(window)` 设置当前窗口的调色板和样式。需要紧凑布局时传 `compact=True`。单独读取样式请用 `stylesheet()` 展开颜色、字号与资源路径。 |
| `theme.qrc`、`chevron-down.svg`、`chevron-up.svg` | 下拉框和步进控件图标。 |
| `components.py` | 提供自适应数字读数、选择框、模式按钮、状态公告、诊断表和操作按钮。 |
| `scaling.py` | 提供窗口缩放、可缩放对话框、命名框及默认选择「否」的确认框。 |

`ValueTable` 每次接收一份完整字段快照。字段缺失或值为 `None` 时清空旧读数和提示，显示「—」。数值零与布尔值仍正常显示。公告可在窄窗口省略显示，点击可查看完整内容。已打开的详情也会随新消息更新。

```python
from scripts.tools.ui.components import SessionStatus, ValueTable

status = SessionStatus("采集状态")
table = ValueTable(("关节角度", "停稳"), "当前反馈")
table.display({"关节角度": 0, "停稳": True})
status.set_message("等待反馈", "当前无法记录", "warning")
table.display({})
```

以上片段在已有 `QApplication` 的窗口中使用。`NumericReading` 按可用空间调整字号，`SelectorPicker` 按参考文本预留宽度。`ModeButton` 只提出切换请求，选中状态由调用方根据已确认的反馈设置。`action_button` 的角色可以是空字符串、`primary` 或 `stop`。调用方负责按钮权限与实际动作。

需要按窗口尺寸调整文字时，将 `WindowScale` 放在 Qt 窗口类之前继承，设置主题和布局后调用 `enable_scaling(设计宽度, 设计高度)`。对话框可复用 `ScaledDialog`、`NameDialog.prompt` 和 `confirm_action`。这些操作仅修改目标窗口的样式。

## 离线回归

```bash
QT_QPA_PLATFORM=offscreen bash scripts/piperl/run.sh --python-only python -m unittest tests.test_tools_ui_upgrade
```

测试用固定时钟分别过期后端和 Guard 消息，核对选择确认、手柄重连、采集条件、停止入口及关闭窗口的停稳确认，同时检查控件对失效读数的处理。
