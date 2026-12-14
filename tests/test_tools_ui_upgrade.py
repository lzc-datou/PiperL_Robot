"""Offscreen pendant regressions with a fixed clock and a read-only preview bridge."""
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

os.environ["QT_QPA_PLATFORM"] = "offscreen"

from PyQt5 import QtWidgets

from scripts.tools.gamepad_control import app
from scripts.tools.gamepad_control.preview import PreviewBridge
from scripts.tools.gamepad_control.tcp_profiles import FLANGE_TCP
from scripts.tools.ui import theme
from scripts.tools.ui.components import SessionStatus, ValueTable, action_button


class QtTestCase(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.application = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


class PendantReadinessTests(QtTestCase):
    def setUp(self):
        clock = patch.object(app, "time")
        self.clock = clock.start()
        self.addCleanup(clock.stop)
        self.clock.monotonic.return_value = 100.
        self.clock.time.return_value = 1000.
        self.bridge = PreviewBridge()
        # PreviewBridge.spin normally renews every timestamp simultaneously.
        self.bridge.spin = Mock()
        self.bridge.request = Mock(return_value=object())
        self.bridge.select_control = Mock(return_value=object())
        self.bridge.select_reference_frame = Mock()
        self.bridge.status.update(active_tcp=FLANGE_TCP.as_dict(), builtin_tcps=[FLANGE_TCP.as_dict()])
        self.renew()
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.window = app.GamepadWindow("sim", bridge=self.bridge,
                                       tcp_profiles_file=Path(directory.name) / "tcp_profiles.yaml")
        self.window.timer.stop()
        self.window.show()
        self.window.refresh()
        self.application.processEvents()
        self.assertTrue(self.window.start.isEnabled())
        self.assertTrue(self.window.teach_ready())

    def renew(self):
        now = self.clock.monotonic()
        self.bridge.guard_received = self.bridge.status_received = now
        self.bridge.input["received_at"] = now
        self.bridge.status["feedback"]["source_stamp"] = self.clock.time()

    def tearDown(self):
        self.window.allow_close = True
        self.window.close()
        self.application.processEvents()

    def assert_stop_available(self):
        self.assertTrue(self.window.stop.isEnabled())
        self.assertTrue(self.window.stop.isVisible())
        self.bridge.request.reset_mock()
        self.window.stop.click()
        self.assertEqual(self.bridge.request.call_args.args[0], "stop")

    def assert_capture_blocked(self):
        self.assertFalse(self.window.record_point.isEnabled())
        self.assertFalse(self.window.teach_ready())
        with patch.object(app.NameDialog, "prompt") as prompt:
            self.window._record_point()
            prompt.assert_not_called()
        with self.assertRaises(ValueError):
            self.window._capture_workpoint()

    def test_guard_or_status_expiry_suppresses_actions_and_clears_feedback(self):
        for stamp in ("guard_received", "status_received"):
            for state in ("WAITING", "LOCKED"):
                with self.subTest(stamp=stamp, state=state):
                    self.renew()
                    self.bridge.status.update(state=state)
                    self.window.refresh()
                    self.assertTrue(self.window.feedback_state.online)
                    setattr(self.bridge, stamp, self.clock.monotonic() - .36)
                    self.window.refresh()
                    self.assertFalse(self.window.feedback_state.online)
                    self.assertTrue(all(v.text() == "—" for v in self.window.joint_values))
                    self.assertFalse(self.window.start.isEnabled())
                    self.assertFalse(self.window.recover.isEnabled())
                    self.assertFalse(self.window.speed.isEnabled())
                    self.assertFalse(self.window.axes_picker.isEnabled())
                    self.assertIn("等待状态确认", self.window.status.text())
                    self.assert_capture_blocked()
                    self.assert_stop_available()

    def test_selection_must_wait_for_status_newer_than_ack(self):
        cartesian = self.window.mode_buttons["cartesian"]
        cartesian.click()
        self.assertFalse(cartesian.isChecked())
        self.assertTrue(self.window.selection_request_pending)
        self.assert_capture_blocked()
        self.assert_stop_available()
        callback = self.bridge.select_control.call_args.args[-1]
        self.bridge.selection_ack = self.clock.monotonic()
        callback(True, "已接受")
        self.window.refresh()
        self.assertFalse(self.window.selection_request_pending)
        self.assertFalse(cartesian.isEnabled())
        self.assertFalse(self.window.start.isEnabled())
        self.assert_capture_blocked()
        self.assert_stop_available()
        self.clock.monotonic.return_value += .01
        self.bridge.status_received = self.clock.monotonic()
        self.bridge.status.update(control_mode="cartesian", selection_revision=2)
        self.window.refresh()
        self.assertTrue(cartesian.isChecked())
        self.assertTrue(cartesian.isEnabled())
        self.assertEqual(self.window._capture_workpoint()[0], FLANGE_TCP.as_dict())

    def test_input_reconnect_needs_matching_backend_generation(self):
        self.bridge.input["generation"] += 1
        self.window.refresh()
        self.assertFalse(self.window.start.isEnabled())
        self.assertFalse(self.window.device.online)
        self.assert_capture_blocked()
        self.assert_stop_available()
        self.bridge.status["generation"] = self.bridge.input["generation"]
        self.window.refresh()
        self.assertTrue(self.window.start.isEnabled())
        self.assertTrue(self.window.record_point.isEnabled())
        self.assertTrue(self.window.device.online)

    def test_capture_needs_recent_stationary_feedback_and_released_sticks(self):
        self.assertEqual(self.window._capture_workpoint(), (FLANGE_TCP.as_dict(), [.25, 0., .30]))
        with patch.object(app.NameDialog, "prompt", return_value=("", False)) as prompt:
            self.window.record_point.click()
            prompt.assert_called_once()
        self.assertFalse(self.window.teach_file.exists())
        for target, update in (
            (self.bridge.status["feedback"], {"source_stamp": self.clock.time() - .26}),
            (self.bridge.status["feedback"], {"age_s": .26}),
            (self.bridge.status, {"selection_ready": False}),
            (self.bridge.input, {"lb": True}),
            (self.bridge.input, {"axes": (.5, 0., 0., 0.)}),
            (self.bridge.input, {"received_at": self.clock.monotonic() - 1.}),
        ):
            with self.subTest(change=update), patch.dict(target, update):
                self.window.refresh()
                self.assert_capture_blocked()
                self.assert_stop_available()

    def test_workpoint_requires_active_tcp_and_an_idle_session(self):
        with patch.dict(self.bridge.status):
            del self.bridge.status["active_tcp"]
            with self.assertRaises(ValueError):
                self.window._capture_workpoint()
        for state in ("ACTIVE", "STOPPING", "LOCKED"):
            with self.subTest(state=state), patch.dict(self.bridge.status, state=state):
                self.window.refresh()
                self.assert_capture_blocked()
                self.assert_stop_available()

    def test_shutdown_blocks_workpoint_even_if_previous_status_looks_ready(self):
        self.assertTrue(self.window.teach_ready())
        self.assertFalse(self.window.close())
        self.window.refresh()
        self.assert_capture_blocked()
        self.assert_stop_available()

    def test_stale_status_clears_limit_predictions(self):
        self.bridge.status["jog_planner"] = {
            "limiting_axis": 4, "room_deg": 2.75, "policy": "tool_axis",
            "distance_to_margin_mm": 10., "time_to_margin_s": .18, "relief_rad_s": .01,
        }
        self.window.details_button.click()
        self.application.processEvents()
        self.window.refresh()
        cells = self.window.diag.cells
        self.assertIn("J4", cells["预测受限轴"].text())
        self.assertEqual(cells["姿态策略"].text(), "保持工具轴")
        self.clock.monotonic.return_value += .4
        self.window.refresh()
        for field in ("预测受限轴", "姿态策略", "预计剩余（mm）", "停稳确认"):
            self.assertEqual(cells[field].text(), "—")

    def test_shutdown_requires_fresh_guard_for_new_stop_generation(self):
        self.bridge.status.update(state="ACTIVE", selection_ready=False)
        self.bridge.guard.update(stop_generation=5, stop_confirmed=True)
        self.window.refresh()
        self.assertFalse(self.window.close())
        self.assertEqual(self.bridge.request.call_args.args[0], "shutdown")
        self.assertEqual(self.window.close_stop_generation_required, 6)
        self.clock.monotonic.return_value += 7.
        self.renew()
        self.window.refresh()
        self.assertTrue(self.window.isVisible())
        self.assertFalse(self.window.allow_close)
        self.assert_stop_available()
        self.bridge.guard.update(stop_generation=6)
        self.bridge.guard_received -= .36
        self.window.refresh()
        self.assertFalse(self.window.allow_close)
        self.assertTrue(self.window.isVisible())
        self.renew()
        self.window.refresh()
        self.assertTrue(self.window.allow_close)
        self.assertFalse(self.window.isVisible())


class CommonControlsTests(QtTestCase):
    def test_table_preserves_zero_and_clears_expired_readings_and_tooltips(self):
        table = ValueTable(("角度", "连接"), "实时读数")
        self.addCleanup(table.close)
        table.display({"角度": 0, "连接": False})
        self.assertEqual(table.cells["角度"].text(), "0")
        self.assertEqual(table.cells["连接"].text(), "False")
        table.display({"角度": None})
        for cell in table.cells.values():
            self.assertEqual(cell.text(), "—")
            self.assertEqual(cell.toolTip(), "—")

    def test_status_announces_full_text_and_updates_open_details(self):
        status = SessionStatus("测试 · 详情")
        self.addCleanup(status.close)
        status.set_message("等待反馈", "采集已暂停", "warning")
        self.assertEqual(status.accessibleDescription(), "等待反馈\n\n采集已暂停")
        status.click()
        self.addCleanup(status.dialog.close)
        self.assertEqual(status.dialog.windowTitle(), "测试 · 详情")
        self.assertTrue(status.detail_text.isReadOnly())
        status.set_message("反馈在线", "已恢复")
        self.assertEqual(status.detail_text.toPlainText(), "反馈在线\n\n已恢复")
        self.assertEqual(status.accessibleDescription(), status.full_text())

    def test_action_button_has_explicit_presentation_and_accessible_name(self):
        button = action_button("停止", "stop")
        self.addCleanup(button.close)
        self.assertEqual(button.objectName(), "stop")
        self.assertEqual(button.accessibleName(), "停止")
        with self.assertRaises(ValueError):
            action_button("错误样式", "unexpected")

    def test_qss_variables_are_resolved_without_global_application_changes(self):
        original = self.application.styleSheet()
        widget = QtWidgets.QWidget()
        self.addCleanup(widget.close)
        for compact, px in ((True, theme.COMPACT_PX), (False, theme.BODY_PX)):
            theme.apply_theme(widget, compact=compact)
            style = widget.styleSheet()
            self.assertNotRegex(style, r"@[A-Z_]+@")
            self.assertIn(f"font-size: {px}px", style)
            self.assertIn(theme.COLORS["text"], style)
            self.assertEqual(self.application.styleSheet(), original)
