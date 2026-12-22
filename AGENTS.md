# PiPER-L 项目约定

涉及 `scripts/` 下的任务、工具或启动脚本时，按 [scripts/AGENTS.md](scripts/AGENTS.md) 处理目录、接口和执行链路。

## 验证与实机边界

- 从仓库根用 `bash scripts/piperl/run.sh` 运行项目程序。改动代码后按[测试入口](tests/README.md)运行相关模块，修复本次引入的失败并复测。纯 Python 示例为 `bash scripts/piperl/run.sh --python-only python -m unittest tests.test_gamepad_core`。依赖 ROS 环境时去掉 `--python-only`。
- 默认离线验证。ROS 集成仿真用独立的 `PIPERL_ROS_DOMAIN_ID`，确认仿真不连接物理 CAN。报告结果时区分离线测试、仿真和实机证据。
- 实机使能、复位、运动或发送物理 CAN 控制指令须有用户明确授权。按[实机注意事项](README.md)确认同一机械臂只有一套运动控制栈，运动前核对模式、使能、最新反馈、现场净空和物理急停。不同 ROS Domain 仍可共享物理 CAN。

## 产物归档

路径相对仓库根。不得在根目录新建文件夹。代理和工具生成的设计稿、截图、报告、日志、导出文件及中间产物默认放 `outputs/`。优先指定下列专用路径，交付时引用实际归档位置。

- 生成图片统一放 `outputs/generated_images/`。若工具自动创建根目录 `generated_images/`，立即移入本次生成的图片，仅在目录已空时清理。
- TCP 标定的工具档案、样本和报告放 `scripts/tools/tcp_calibration/results/<tcp_id>/`，按 TCP 隔离并保留历次会话。
- 手眼标定的样本、结果和验证报告放 `scripts/tools/handeye_calibration/results/`，相机预览日志放其 `preview/`。原始相机图像随标定会话归档。新会话、结果读取和文档示例沿用这些路径。
