"""Static audit regressions. Example scripts and shell commands are never run."""
from contextlib import redirect_stderr, redirect_stdout
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

from scripts.tools.maintenance import audit_project


class MaintenanceAuditTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name).resolve()

    def put(self, relative, content):
        path = self.root / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content, encoding="utf-8")
        return path

    def cli(self, *args, expected=0):
        out = io.StringIO()
        err = io.StringIO()
        argv = ["audit_project.py", "--root", str(self.root), *args]
        with patch.object(sys, "argv", argv), redirect_stdout(out), redirect_stderr(err):
            try:
                code = audit_project.main()
            except SystemExit as exc:
                code = exc.code
        self.assertEqual(code, expected, (out.getvalue(), err.getvalue()))
        return out.getvalue()

    def report(self, *args, expected=0):
        return json.loads(self.cli("--json", *args, expected=expected))

    def test_local_and_cross_page_anchors_with_encoding_and_duplicates(self):
        self.put("docs/A#B.md", "## 1. 运动 TCP\n## 1. 运动 TCP\n<span id='legacy'></span>\n")
        self.put("README.md", "# 测试\n[本页](#%E6%B5%8B%E8%AF%95)\n[重名](docs/A%23B.md#1-运动-tcp-1)\n"
                 "[旧版]: docs/A%23B.md#legacy\n[失效](#失效)\n[失效](docs/A%23B.md#1-运动-tcp-2)\n")
        issues = self.report(expected=1)["issues"]
        self.assertEqual([(item["code"], item["line"]) for item in issues],
                         [("missing-anchor", 5), ("missing-anchor", 6)])

    def test_setext_escaped_links_inline_text_and_fenced_headings(self):
        self.put("README.md", "_Hello_ `task_id`\n---\n[副标题](#hello-task_id)\n"
                 "\\[假链接](broken.md)\n`[假链接](#missing)`\n"
                 "~~~~md\n## 不可用\n~~~\n## 仍不可用\n~~~~\n[链接](#仍不可用)\n")
        issues = self.report(expected=1)["issues"]
        self.assertEqual([(item["code"], item["line"]) for item in issues], [("missing-anchor", 11)])

    def test_exclusions_and_local_results_are_not_source_errors(self):
        for folder in ("docs/external", "scripts/build", "tests/install", "tests/log", "docs/outputs",
                       "scripts/tools/handeye_calibration/results", "scripts/tools/tcp_calibration/results"):
            self.put(f"{folder}/ignore.md", "[坏链接](bad)")
        for tool in ("handeye_calibration", "tcp_calibration"):
            self.put(f"scripts/tools/{tool}/README.md", "## 用法示例")
        self.put("README.md", "[缺图](outputs/not-here.png)\n"
                 "[本地结果](scripts/tools/handeye_calibration/results/absent.yaml)")
        report = self.report()
        self.assertEqual(report["files_scanned"], 3)
        self.assertEqual([item["code"] for item in report["issues"]].count("missing-output"), 2)

    def test_tools_need_nonempty_readmes(self):
        self.put("scripts/tools/empty/README.md", "  \n")
        self.put("scripts/tools/undocumented/run.py", "")
        self.put("scripts/tools/ui/README.md", "可用预览")
        self.assertEqual([item["code"] for item in self.report(expected=1)["issues"]],
                         ["missing-tool-readme", "missing-tool-readme"])

    def test_bad_link_does_not_abort_other_checks(self):
        self.put("README.md", "[invalid](bad%00.md)\n[also missing](missing.md)")
        self.assertEqual([row["code"] for row in self.report(expected=1)["issues"]],
                         ["invalid-link", "missing-link"])

    def test_wrapped_example_copy_is_local_to_its_fence(self):
        self.put("scripts/piperl/run.sh", "exit 1\n")
        self.put("scripts/run.py", 'raise AssertionError("never import")\np.add_argument("--config")\n')
        self.put("config/original.yaml", "value: 1\n")
        self.put("README.md", "```bash\ncp config/original.yaml config/new.yaml\n"
                 "PIPERL_ROS_DOMAIN_ID=60 bash scripts/piperl/run.sh python scripts/run.py " + "\\" +
                 "\n    --config config/new.yaml --oops\n```\n"
                 "```sh\npython3 scripts/run.py --config=config/new.yaml\n```\n")
        issues = self.report(expected=1)["issues"]
        self.assertEqual([(i["line"], i["code"]) for i in issues],
                         [(3, "option-unverified"), (7, "missing-config")])
        self.assertFalse((self.root / "config/new.yaml").exists())

    def test_dynamic_options_and_history(self):
        self.put("docs/history/archive.md", "python3 scripts/removed.py\n")
        self.put("scripts/main.py", 'p.add_argument("--prefix")\n')
        self.put("README.md", "python scripts/main.py --prefix scripts/data.py -- --external\n"
                 "python3 scripts/gone.py\n")
        issues = self.report(expected=1)["issues"]
        self.assertEqual([(i["line"], i.get("target")) for i in issues], [(2, "scripts/gone.py")])

    def test_baseline_preserves_counts_and_ignores_line_changes(self):
        self.put("README.md", "[a](x)\n[a](x)\n[b](y)")
        baseline = self.put("before.json", self.cli("--json", expected=1))
        self.put("README.md", "\n\n\n[a](x)\n[c](z)")
        changes = self.report("--baseline", str(baseline), expected=1)["changes"]
        self.assertEqual(changes["unchanged"], 1)
        self.assertEqual([i["target"] for i in changes["added"]], ["z"])
        self.assertEqual([i["target"] for i in changes["resolved"]], ["x", "y"])
        md = self.cli("--markdown", "--baseline", str(baseline), expected=1)
        self.assertIn("新增 1 条，解决 2 条，遗留 1 条", md)

    def test_invalid_baselines_and_exclusive_formats(self):
        for content in ("not json", '{"issues":{}}', '{"issues":[{}]}'):
            self.cli("--baseline", str(self.put("invalid.json", content)), "--markdown", expected=2)
        self.cli("--json", "--markdown", expected=2)
