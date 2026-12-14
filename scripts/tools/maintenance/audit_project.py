#!/usr/bin/env python3
"""Read-only checks for first-party Markdown and project documentation drift."""
import argparse
import ast
from collections import Counter
from functools import lru_cache
import html
import json
import os
from pathlib import Path
import re
import shlex
import unicodedata
from urllib.parse import unquote, urlsplit


EXCLUDED = {"build", "install", "log", "__pycache__", "external", ".deps", ".venv", "piperl_ws", "outputs", ".git"}
LOCAL_CALIBRATION_RESULTS = {
    Path("scripts/tools/tcp_calibration/results"),
    Path("scripts/tools/handeye_calibration/results"),
}
LINK_START = re.compile(r"(?<!\\)!?\[[^\]\n]*\]\(")
REFERENCE = re.compile(r"^ {0,3}\[[^\]\n]+\]:\s*(.+)$")
OUTPUT_PATH = re.compile(r"(?<![\w-])outputs[/\\]")
COMMANDS = (
    ("can-inspection-command", re.compile(r"\bip\s+-(?:details|d)\s+link\s+show\b")),
    ("can-activation-command", re.compile(
        r'''(?:^|[\s`;&|"'])(?:[^\s`"']*/)?activate_can\.sh(?=[\s`;&|"']|$)''')),
    ("arm-enable-command", re.compile(
        r"\bros2\s+service\s+call\s+[^\s`]*enable_agx_arm\b")),
    ("raw-can-command", re.compile(r"\bcansend\s+[^\s`]+\s+[^\s`]+")),
)


def markdown_files(root):
    """Do not enter third-party, generated, build or environment directories."""
    readme = root / "README.md"
    if readme.is_file() and not readme.is_symlink():
        yield readme
    for name in ("docs", "scripts", "tests"):
        directory = root / name
        if not directory.is_dir() or directory.is_symlink():
            continue
        for current, directories, files in os.walk(directory):
            directories[:] = sorted(
                d for d in directories if d not in EXCLUDED
                and (Path(current) / d).relative_to(root) not in LOCAL_CALIBRATION_RESULTS
            )
            for filename in sorted(files):
                if filename.lower().endswith(".md") and not (Path(current) / filename).is_symlink():
                    yield Path(current) / filename


FENCE = re.compile(r"^ {0,3}(`{3,}|~{3,})")
INLINE_CODE = re.compile(r"(`+)(.*?)\1")


def without_code(lines, *, keep_inline=False):
    """Preserve line numbers while excluding fenced and inline code examples."""
    marker = None
    for line in lines:
        fence = FENCE.match(line)
        if marker is not None:
            if (fence and fence[1].startswith(marker) and not line[fence.end():].strip()):
                marker = None
            yield ""
        elif fence:
            marker = fence[1]
            yield ""
        else:
            yield line if keep_inline else INLINE_CODE.sub("", line)


def destination(value):
    """Accept angle destinations, spaces, CJK, escaped brackets and link titles."""
    value = value.strip()
    if value.startswith("<"):
        end = value.find(">")
        return value[1:end] if end >= 0 else ""
    value = re.sub(r'''\s+(?:"[^"\n]*"|'[^'\n]*'|\([^()\n]*\))\s*$''', "", value)
    return html.unescape(re.sub(r"\\([\\() <>])", r"\1", value.strip()))


def inline_links(line):
    for match in LINK_START.finditer(line):
        start = match.end()
        if line[start:].lstrip().startswith("<"):
            value = line[start:].lstrip()
            end = value.find(">")
            if end >= 0:
                yield destination(value[:end + 1])
            continue
        depth, end = 1, start
        while end < len(line):
            char = line[end]
            if char == "\\":
                end += 2
                continue
            if char == "(":
                depth += 1
            elif char == ")":
                depth -= 1
                if depth == 0:
                    yield destination(line[start:end])
                    break
            end += 1


def anchors(lines):
    """Index rendered ATX/Setext headings and explicit HTML fragments."""
    found = set()
    previous = ""
    for line in without_code(lines, keep_inline=True):
        for name in re.findall(r"""<[a-z][\w-]*\b[^>]*?\s(?:id|name)\s*=\s*["']([^'"]+)["']""",
                               INLINE_CODE.sub("", line), re.I):
            found.add(html.unescape(name))
        heading = re.match(r"^ {0,3}#{1,6}\s+(.+)", line)
        if heading:
            title = re.sub(r"\s+#+\s*$", "", heading[1])
        elif re.fullmatch(r" {0,3}(?:=+|-+)\s*", line):
            title = previous
        else:
            title = ""
        previous = "" if title else line.strip()
        if not title:
            continue
        # Keep visible text, including code labels and underscores within words.
        title = re.sub(r"<[^>]*>", "", title)
        title = re.sub(r"\[([^]]+)\]\([^)]*\)", r"\1", title)
        title = re.sub(r"(?<![\w\\])(_{1,2})(\S.*?)(?<!\s)\1(?!\w)", r"\2", title)
        base = "".join(c for c in html.unescape(title).strip().lower()
                       if c in " _-" or unicodedata.category(c)[0] in "LMN").replace(" ", "-")
        slug = base
        suffix = 0
        while slug in found:
            suffix += 1
            slug = f"{base}-{suffix}"
        found.add(slug)
    return found


@lru_cache(maxsize=256)
def document_anchors(path):
    return anchors(path.read_text(encoding="utf-8").splitlines())


@lru_cache(maxsize=256)
def declared_options(path):
    """Parse literal options without importing code from the repository."""
    tree = ast.parse(path.read_text(encoding="utf-8"))
    return {arg.value for call in ast.walk(tree) if isinstance(call, ast.Call)
            and getattr(call.func, "attr", "") == "add_argument"
            for arg in call.args if isinstance(arg, ast.Constant)
            and isinstance(arg.value, str) and arg.value.startswith("-")}


INPUT_FLAGS = {"--config", "--control-config", "--reference", "--camera-options",
               "--board-config", "--tcp-file", "--handeye-dir"}


def example_path(token, root):
    token = token.removeprefix("./")
    if not re.fullmatch(r"(?:scripts|config|tests|outputs)/[\w./-]+", token):
        return None
    try:
        path = (root / token).resolve()
    except (ValueError, RuntimeError, OSError):
        return None
    return path if path.is_relative_to(root) else None


def is_local_result(path, root):
    return path.is_relative_to(root / "outputs") or any(
        path.is_relative_to(root / d) for d in LOCAL_CALIBRATION_RESULTS)


def check_example(command, root, line, report, copies):
    # Inspect literal launches only. Ignore dynamic templates and shell expansion.
    try:
        tokens = shlex.split(command, comments=True)
    except ValueError:
        return
    if not tokens:
        return
    if tokens[0] == "cp" and len(tokens) == 3:
        source, target = (example_path(t, root) for t in tokens[1:])
        if source and target:
            if source.is_file() or source in copies:
                copies.add(target)
            else:
                report("error", "missing-config", line, "示例复制源文件不存在", tokens[1])
        return
    for index, token in enumerate(tokens):
        candidate = token.removeprefix("./")
        if not re.fullmatch(r"(?:scripts|tests)/[\w./-]+\.(?:py|sh)", candidate):
            continue
        # A script named as a data argument is not a second entry point.
        if not index or tokens[index - 1] not in ("python", "python3", "bash", "sh"):
            continue
        path = example_path(candidate, root)
        if not path:
            continue
        if not path.is_file():
            report("error", "missing-entry", line, "启动文件不存在", candidate)
            continue
        if path.suffix == ".sh" and candidate == "scripts/piperl/run.sh":
            continue  # Generic wrapper; check the wrapped entry instead.
        try:
            options = declared_options(path) if path.suffix == ".py" else set()
        except (OSError, SyntaxError, UnicodeError):
            report("warning", "entry-unparsed", line, "入口无法静态解析", candidate)
            continue
        args = tokens[index + 1:]
        for pos, arg in enumerate(args):
            if arg in ("--", "|", "&&", ";", "||"):
                break
            name, _, value = arg.partition("=")
            if not name.startswith("--"):
                continue
            if options and name not in options and name != "--help":
                report("warning", "option-unverified", line, "入口未直接声明此参数，请核对共享解析器", name)
            if name not in INPUT_FLAGS:
                continue
            value = value or (args[pos + 1] if pos + 1 < len(args) else "")
            input_path = example_path(value, root)
            if input_path and input_path not in copies and not input_path.exists():
                local = is_local_result(input_path, root)
                report("warning" if local else "error",
                       "local-result" if local else "missing-config", line, "示例输入路径不存在", value)


def difference(current, previous):
    """Match by identity and occurrence count, ignoring shifts in line numbers."""
    def key(item):
        return item["file"], item["severity"], item["code"], item.get("target", "")

    def unmatched(items, other):
        remaining = Counter(map(key, other))
        for item in items:
            if remaining[key(item)]:
                remaining[key(item)] -= 1
            else:
                yield item

    if not isinstance(previous, list):
        raise ValueError("issues 必须为列表")
    for issue in previous:
        if not isinstance(issue, dict) or not isinstance(issue.get("line"), int):
            raise ValueError("问题记录缺少有效的行号")
        if not all(isinstance(field, str) for field in key(issue)):
            raise ValueError("问题记录字段类型无效")
    added = list(unmatched(current, previous))
    return dict(added=added, resolved=list(unmatched(previous, current)), unchanged=len(current) - len(added))


def markdown(report):
    def cell(value):
        return html.escape(str(value)).replace("|", "&#124;").replace("\n", " ")

    yield "# 项目文档审计\n"
    yield "检查 {files_scanned} 份文档，{errors} 个错误，{warnings} 条警告。\n".format(**report)
    if "changes" in report:
        changes = report["changes"]
        yield f"新增 {len(changes['added'])} 条，解决 {len(changes['resolved'])} 条，遗留 {changes['unchanged']} 条。\n"
        for key, label in [("added", "新增"), ("resolved", "解决")]:
            for item in changes[key]:
                yield (f"- {label} · {cell(item['file'])} L{item['line']} · "
                       f"{cell(item['code'])} {cell(item.get('target',''))}")
    yield "\n| 等级 | 文件 | 行 | 类型 | 说明 |"
    yield "|---|---|---:|---|---|"
    for item in report["issues"]:
        fields = [item["severity"], item["file"], item["line"], item["code"],
                  item["message"] + " " + item.get("target", "")]
        yield "| " + " | ".join(map(cell, fields)) + " |"


def audit_file(path, root):
    relative = path.relative_to(root).as_posix()
    issues = []

    def report(severity, code, line, message, target=None):
        issue = dict(severity=severity, code=code, file=relative, line=line, message=message)
        if target is not None:
            issue["target"] = target
        if issue not in issues:
            issues.append(issue)

    try:
        lines = path.read_text(encoding="utf-8").splitlines()
    except (OSError, UnicodeError) as error:
        report("warning", "unreadable-document", 1, str(error))
        return issues
    visible = list(without_code(lines))
    headings = []
    for index, line in enumerate(visible):
        number = index + 1
        if re.match(r"^ {0,3}#\s+", line):
            headings.append(number)
        elif (re.match(r"^ {0,3}={3,}\s*$", line) and index and
              visible[index - 1].strip()):
            headings.append(number - 1)
        links = list(inline_links(line))
        reference = REFERENCE.match(line)
        if reference:
            links.append(destination(reference[1]))
        for target in links:
            if not target:
                continue
            if (target.startswith(("/", "~/", "\\")) and not target.startswith("//") or
                    re.match(r"^[A-Za-z]:[/\\]", target) or target.startswith("file:")):
                report("warning", "absolute-local-link", number,
                       "本机绝对链接无法随项目迁移", target)
                continue
            if target.startswith("//") or re.match(r"^[A-Za-z][A-Za-z0-9+.-]*:", target):
                continue
            # Split before unquoting so an encoded # remains part of a filename.
            url = urlsplit(target)
            local = unquote(url.path)
            try:
                linked = (path.parent / local).resolve() if local else path
            except (OSError, RuntimeError, ValueError):
                report("error", "invalid-link", number, "相对链接无法解析", target)
                continue
            section = unquote(url.fragment)
            if not linked.exists():
                if is_local_result(linked, root):
                    report("warning", "missing-output", number, "缺少本地生成物", target)
                else:
                    report("error", "missing-link", number, "相对链接目标不存在", target)
            elif section and linked.suffix.lower() == ".md" and linked.is_relative_to(root):
                try:
                    if section not in document_anchors(linked):
                        report("error", "missing-anchor", number, "标题或锚点不存在", target)
                except (OSError, UnicodeError):
                    report("warning", "unreadable-document", number, "锚点无法检查", target)
    for number in headings[1:]:
        report("warning", "multiple-h1", number, "同一文档存在多个一级标题")
    for number, line in enumerate(lines, 1):
        if OUTPUT_PATH.search(line):
            report("warning", "generated-output-reference", number,
                   "引用 outputs 生成物，请确认新检出项目仍可使用")
    if not relative.startswith("docs/history/"):
        # Join shell continuations for detection, retaining the original line.
        pending, started = "", 1
        copies = set()
        for number, line in enumerate(lines, 1):
            if FENCE.match(line):
                copies.clear()
            if not pending:
                started = number
            pending += line.rstrip().removesuffix("\\") + " "
            if line.rstrip().endswith("\\"):
                continue
            if re.match(r"^\s*(?:\w+=\S+\s+)*(?:python3?|bash|sh|cp)\s+", pending):
                check_example(pending, root, started, report, copies)
            for code, pattern in COMMANDS:
                if pattern.search(pending):
                    report("warning", code, started,
                           "当前文档包含需人工确认的 CAN 或实机操作命令")
            pending = ""
    return issues


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[3],
                        help="项目根目录，默认根据脚本位置确定")
    parser.add_argument("--baseline", type=Path, help="与上一份 JSON 结果比较")
    fmt = parser.add_mutually_exclusive_group()
    fmt.add_argument("--markdown", action="store_true", help="以 Markdown 输出")
    fmt.add_argument("--json", action="store_true", help="输出 JSON，便于后续整理")
    args = parser.parse_args()
    root = args.root.resolve()
    if not root.is_dir():
        parser.error(f"项目目录不存在：{root}")
    document_anchors.cache_clear()
    declared_options.cache_clear()
    files = sorted(markdown_files(root))
    issues = [issue for path in files for issue in audit_file(path, root)]
    tools = root / "scripts/tools"
    if tools.is_dir() and not tools.is_symlink():
        for directory in sorted(tools.iterdir()):
            if (not directory.is_dir() or directory.is_symlink() or
                    directory.name in EXCLUDED or directory.name.startswith(".")):
                continue
            readme = directory / "README.md"
            try:
                content = readme.read_text(encoding="utf-8").strip() if readme in files else ""
            except (OSError, UnicodeError):
                continue  # Already reported by audit_file.
            if not content:
                issues.append(dict(file=str(readme.relative_to(root)), line=1, severity="error",
                                   code="missing-tool-readme", message="工具缺少非空 README.md"))
            elif not re.search(r"使用|运行|启动|调用|示例|组件|接口|预览|usage|example", content, re.I):
                issues.append(dict(file=str(readme.relative_to(root)), line=1, severity="warning",
                                   code="tool-usage", message="请补充工具使用说明"))
    issues.sort(key=lambda item: (item["file"], item["line"], item["code"]))
    errors = sum(issue["severity"] == "error" for issue in issues)
    warnings = len(issues) - errors
    report = dict(root=str(root), files_scanned=len(files), errors=errors,
                  warnings=warnings, issues=issues)
    if args.baseline:
        try:
            baseline = json.loads(args.baseline.read_text(encoding="utf-8"))
            report["changes"] = difference(issues, baseline["issues"])
        except (ValueError, KeyError, OSError, TypeError) as error:
            parser.error(f"历史报告无效 {error}")
    if args.markdown:
        print(*markdown(report), sep="\n")
    elif args.json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        print(f"扫描 {len(files)} 份 Markdown；错误 {errors}，警告 {warnings}")
        if args.baseline:
            changes = report["changes"]
            print(f"新增 {len(changes['added'])}，解决 {len(changes['resolved'])}，遗留 {changes['unchanged']}")
        for issue in issues:
            target = f" → {issue['target']}" if "target" in issue else ""
            print(f"{issue['severity'].upper()} {issue['file']}:{issue['line']} "
                  f"[{issue['code']}] {issue['message']}{target}")
    return 1 if errors else 0


if __name__ == "__main__":
    raise SystemExit(main())
