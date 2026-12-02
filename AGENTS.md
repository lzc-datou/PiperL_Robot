# 项目文件存放约定

- 默认将由代理或其调用工具生成的设计稿、截图、报告、日志、导出文件和中间产物放在仓库根目录的 `outputs/` 下。
- 通用 TCP 标定的工具档案、样本和报告保存在 `scripts/tools/tcp_calibration/results/<tcp_id>/`。每个 TCP 使用独立子目录，重复标定保留各自的会话。
- 手眼标定的样本、结果和验证报告保存在 `scripts/tools/handeye_calibration/results/`，相机预览日志放在其中的 `preview/`。新会话、结果读取和文档示例使用这些目录。校准目录下的相机原始图像随标定会话归档。
- 生成的图片一律存放在 `outputs/generated_images/`。调用工具时优先指定该输出路径。如果工具自动创建了根目录的 `generated_images/`，生成后立即将图片移入规定位置，并清理已空的目录。
- 不得在仓库根目录新建文件夹。引用生成文件时使用其实际的归档路径。
