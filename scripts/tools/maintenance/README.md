# 项目文档审计

`audit_project.py` 在本地检查 Markdown 链接、启动示例和工具说明。依赖 Python 3.9 及以上版本的标准库。审计只读取文件，既不执行文档里的命令，也不导入待检查的 Python 入口。无需 ROS、CAN 或机械臂。

## 运行

在仓库根目录直接运行，可按文件和行号查看问题。

```bash
python3 scripts/tools/maintenance/audit_project.py
```

用 `--root` 指定其他项目根目录。省略时从脚本自身的位置向上查找。报告写到标准输出，`--json` 和 `--markdown` 二选一。可在修改前后分别运行以下命令，将审计结果存到项目的 `outputs` 目录。

```bash
report_dir=outputs
mkdir -p "$report_dir/maintenance"
python3 scripts/tools/maintenance/audit_project.py --json > "$report_dir/maintenance/before.json"

# 完成文档修改后再运行
python3 scripts/tools/maintenance/audit_project.py --markdown \
  --baseline "$report_dir/maintenance/before.json" > "$report_dir/maintenance/changes.md"
```

使用 `--baseline` 时，审计按相对文件名、级别、问题类型和目标匹配，并保留重复次数。移动行号不会重复计入新增问题。JSON 中的 `issues` 是当前问题列表，`changes` 包含新增、已解决的明细和遗留数。基线需为本工具的 JSON 报告。退出码始终按当前问题计算，即便没有新增问题，遗留错误仍会返回 `1`。

## 检查范围

扫描根目录的 `README.md` 和 `docs`、`scripts`、`tests` 下的 Markdown。跳过符号链接、第三方和环境目录、构建生成的 `build`、`install`、`log`、`__pycache__`、`outputs`，以及 TCP 和手眼标定工具的 `results`。历史文档保留链接检查，省略启动命令检查。

| 检查项 | 报告判定 |
| --- | --- |
| 相对链接和锚点 | 目标缺失或标题不存在报错。识别页内和跨页的中文标题、重名后缀、URL 转义、显式 HTML 锚点及常见 Markdown 标题。保留标题中的数字前缀。代码示例中的标题和链接不参与索引。 |
| 启动示例 | 检查直接调用的 Python 和 Shell 文件，识别常用环境变量前缀、续行、项目启动包装脚本及静态配置路径。示例中先用简单的 `cp 源文件 目标文件` 复制已有配置后，可在同一代码块引用新文件。 |
| 命令行选项 | 用 Python AST 提取入口中直接声明的 `add_argument` 字面量。未识别的选项仅警告，需人工核对共享解析器或动态选项。Shell 入口不做参数定义推断。 |
| 工具说明 | `scripts/tools` 下每个工具目录都应有非空的 `README.md`。缺少运行、使用或接口说明关键词会提示复核。 |
| 本地依赖 | 本机绝对路径、生成物引用、缺失的本地输出或标定结果、多个一级标题和直接操作 CAN 或使能的命令产生警告。 |

静态检查只能覆盖常用的文档语法和字面量命令。复杂 Markdown 扩展、变量展开及运行时配置仍需结合原文和实际解析器复核。回归测试可用 `python3 -m unittest tests.test_maintenance_upgrade` 运行。

| 退出码 | 含义 |
| --- | --- |
| `0` | 无错误，可能有警告 |
| `1` | 存在错误，报告仍已输出 |
| `2` | 参数、根目录或历史报告无效 |
