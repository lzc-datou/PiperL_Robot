"""Owned offscreen Qt windows only; no ROS, evdev or robot dependencies."""
import os
os.environ['QT_QPA_PLATFORM'] = 'offscreen'

import unittest
import time
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch, Mock
from PyQt5 import QtCore, QtTest, QtWidgets
from scripts.tools.gamepad_control.app import GamepadWindow
from scripts.tools.gamepad_control.preview import PreviewBridge
from scripts.tools.gamepad_control.workframes import load_workframes
from scripts.tools.gamepad_control.workframe_dialog import WorkFrameDialog
from scripts.tools.gamepad_control.tcp_profiles import FLANGE_TCP, TcpProfile, load_tcp_profiles, save_tcp_profile


class UiBridge(PreviewBridge):
    def __init__(self):
        super().__init__()
        self.selections = []
        self.requests = []
        self.speeds = []
        self.selection_callback = None
        self.tcp_requests = []
        self.frame_requests = []

    def select_control(self, control_mode, joint_index, callback=None):
        self.selections.append((control_mode, joint_index))
        self.selection_callback = callback
        return object()

    def request(self, name, callback=None):
        self.requests.append(name)
        return object()

    def select_tcp(self, name, callback=None):
        self.tcp_requests.append(name)
        self.selection_callback = callback
        return object()

    def select_reference_frame(self, frame, callback=None):
        self.frame_requests.append(frame)
        self.selection_callback = callback
        return object()

    def set_step(self, *, enabled, linear_m, angular_rad, callback):
        self.status['step_settings'] = dict(enabled=enabled, linear_m=linear_m, angular_rad=angular_rad)
        self.selection_callback = callback
        return object()

    def set_speed(self, value):
        self.speeds.append(value)

    def complete_selection(self, success=True, message='已接受'):
        callback, self.selection_callback = self.selection_callback, None
        if callback:
            callback(success, message)


class GamepadUiModeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.application = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def setUp(self):
        self.bridge = UiBridge()
        profile_directory = TemporaryDirectory()
        self.addCleanup(profile_directory.cleanup)
        self.tcp_path = Path(profile_directory.name) / 'tcp_profiles.yaml'
        self.window = GamepadWindow('sim', bridge=self.bridge, tcp_profiles_file=self.tcp_path)
        self.window.timer.stop()
        self.window.resize(1000, 760)
        self.window.show()
        self.refresh()

    def tearDown(self):
        self.window.allow_close = True
        self.window.close()
        self.application.processEvents()

    def refresh(self, **status):
        self.bridge.status.update(status)
        self.window.refresh()
        self.application.processEvents()

    def test_guard_refusal_takes_priority_over_lb_release_hint(self):
        self.refresh(state='ARMED', neutral_seen=False, input_lb=True,
                     reason='请松开 LB', prepare_rejection='机械臂模式未就绪')
        self.assertEqual(self.window.status.text(), '上次使能未完成')
        self.assertIn('机械臂模式未就绪', self.window.hint.text())

    def test_external_calibration_updates_picker_without_switching_tool(self):
        first = TcpProfile('测针', (0., 0., .20), (0., 0., 0.))
        save_tcp_profile(first, self.tcp_path)
        self.window.next_tcp_check = 0.
        self.refresh(state='ARMED')
        self.assertIn(first, self.window.listed_tcps)
        self.refresh(state='ACTIVE', active_tcp=first.as_dict(), builtin_tcps=[FLANGE_TCP.as_dict()])
        updated = TcpProfile(first.name, (0., 0., .21), first.rpy_deg)
        save_tcp_profile(updated, self.tcp_path, replace_existing=first)
        self.window.next_tcp_check = 0.
        self.refresh()
        self.assertIn(updated, self.window.listed_tcps)
        self.assertEqual(self.window.active_tcp, first)
        self.assertIn('重新选择', self.window.tcp_picker.toolTip())
        self.assertEqual(self.bridge.tcp_requests, [])

    def test_main_and_each_editor_scale_from_their_own_window(self):
        from scripts.tools.gamepad_control.tcp_dialog import TcpDialog
        main = self.window
        main.resize(1060, 700)
        self.application.processEvents()
        small = main.stop.font().pixelSize()
        main.resize(1920, 1080)
        self.application.processEvents()
        large = main.stop.font().pixelSize()
        self.assertGreater(large, small)
        main.status_area.show_details()
        status = main.status_area
        work = WorkFrameDialog(main, lambda: None, self.tcp_path)
        for dialog in (TcpDialog(main, [FLANGE_TCP], FLANGE_TCP.name),
                       TcpDialog(main, [FLANGE_TCP], FLANGE_TCP.name, save=lambda _: None),
                       work, status.dialog):
            dialog.show()
            self.application.processEvents()
            field = dialog.findChild(QtWidgets.QPushButton)
            original = dialog.size()
            before = field.font().pixelSize()
            dialog.resize(original * 1.6)
            self.application.processEvents()
            self.assertGreater(field.font().pixelSize(), before)
            self.assertEqual(main.stop.font().pixelSize(), large)
            dialog.resize(original)
            self.application.processEvents()
            self.assertEqual(field.font().pixelSize(), before)
            dialog.close()
        main.resize(1060, 700)
        self.application.processEvents()
        self.assertEqual(main.stop.font().pixelSize(), small)

    def test_manual_teach_create_edit_cancel_and_paste(self):
        from math import radians
        from scripts.tools.gamepad_control.point_editor import PointEditor
        from scripts.tools.gamepad_control.teach_points import load_points
        self.bridge.teach_return = Mock()
        self.window._open_points()
        dialog = self.window.teach_dialog
        self.assertFalse(dialog.modify_button.isEnabled())
        self.assertTrue(dialog.new_button.isEnabled())

        def create(editor):
            editor.name.setText('A')
            with patch.object(QtWidgets.QApplication, 'clipboard') as clip:
                clip.return_value.text.return_value = '35.55°，89.08°，−43.12°，−67.68°，43.49°，76.88°'
                editor.paste_button.click()
            editor.save_button.click()
            return editor.result()

        with patch.object(PointEditor, 'exec_', create):
            dialog.new_button.click()
        self.assertEqual(dialog.table.currentRow(), 0)
        first = dialog.rows[0]
        self.assertEqual(first.joints_rad[2], radians(-43.12))
        self.assertTrue(dialog.modify_button.isEnabled())

        def change(editor):
            editor.fields[3].setText('10')
            editor.name.setText('B')
            editor.save_button.click()
            return editor.result()

        with patch.object(PointEditor, 'exec_', change):
            dialog.modify_button.click()
        point = load_points(self.window.teach_file, 'sim')[0]
        self.assertEqual(point.name, 'B')
        self.assertEqual(point.joints_rad, first.joints_rad[:3]+(radians(10),)+first.joints_rad[4:])
        self.assertEqual(dialog.table.item(0, 0).text(), 'B')
        editor = PointEditor(dialog)
        editor.name.setText('b')
        editor.save()
        self.assertIn('J1', editor.error.text())
        for field in editor.fields:
            field.setText('0')
        editor.save()
        self.assertIn('同名', editor.error.text())
        editor.name.setText('C')
        editor.fields[4].setText('200')
        editor.save()
        self.assertIn('J5', editor.error.text())
        editor.reject()
        self.assertEqual(load_points(self.window.teach_file, 'sim'), [point])
        self.assertEqual(load_points(self.window.teach_file, 'real'), [])
        self.bridge.teach_return.assert_not_called()
        dialog.close()

    def test_teach_dialog_scales_text_and_timestamp_column(self):
        self.window._open_points()
        dialog = self.window.teach_dialog
        for width, height, size in [(820, 360, 18), (1060, 420, 22), (1920, 1080, 34), (1060, 420, 22)]:
            dialog.resize(width, height)
            self.application.processEvents()
            for widget in (dialog.table, dialog.table.horizontalHeader(), dialog.buttons[2], dialog.notice):
                self.assertEqual(widget.font().pixelSize(), size)
            metrics = dialog.table.fontMetrics()
            self.assertGreater(dialog.table.columnWidth(7), metrics.horizontalAdvance('2026-12-04 09:54:02'))
            self.assertGreater(dialog.table.verticalHeader().defaultSectionSize(), metrics.height())
        dialog.close()

    def test_teach_point_capture_and_cancel_use_clicked_snapshot(self):
        from scripts.tools.gamepad_control.teach_points import load_points
        self.bridge.status_received = time.monotonic()
        self.refresh()
        initial = tuple(self.bridge.status['feedback']['joints_rad'])
        def name(*args, **kwargs):
            self.bridge.status['feedback']['joints_rad'] = [1.] * 6
            return '取景点', True
        with patch('scripts.tools.gamepad_control.app.NameDialog.prompt', side_effect=name):
            self.window.record_point.click()
        points = load_points(self.window.teach_file, 'sim')
        self.assertEqual(points[0].joints_rad, initial)
        self.assertEqual(load_points(self.window.teach_file, 'real'), [])
        self.window.point_list.click()
        dialog = self.window.teach_dialog
        self.assertRegex(dialog.table.item(0, 7).text(), r'^\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}$')
        self.assertEqual(dialog.table.item(0, 7).toolTip(), points[0].recorded_at)
        dialog.table.selectRow(0)
        self.bridge.teach_return = Mock()
        self.bridge.cancel_teach_return = Mock()
        self.window.speed.setValue(36)
        dialog.buttons[2].click()
        owner = dialog.owner
        self.assertIsNotNone(owner)
        self.assertFalse(dialog.new_button.isEnabled())
        self.assertFalse(dialog.modify_button.isEnabled())
        self.assertFalse(dialog.buttons[2].isVisible())
        self.assertTrue(dialog.buttons[3].isVisible())
        self.assertIn('36%', dialog.speed_label.text())
        self.assertEqual(self.bridge.teach_return.call_args.args[:3], (owner, initial, .36))
        dialog.close()
        self.bridge.cancel_teach_return.assert_called_once_with(owner)
        self.bridge.status_received -= 1.
        self.assertFalse(self.window.teach_ready())

    def test_kinematic_limit_shows_its_cause_even_while_guard_permits_motion(self):
        self.refresh(state='ACTIVE', control_mode='cartesian_axis', joint_bound_limited=False,
                     cartesian_direction_blocked=True, cartesian_constraint='方向不可达', guard_state='running')
        self.window.details_button.click()
        self.refresh()
        self.assertEqual(self.window.diag.cells['方向受限'].text(), '方向不可达')
        self.assertIn('方向不可达', self.window.hint.text())

    def test_three_point_dialog_saves_only_after_valid_stationary_samples(self):
        samples = iter([(0.,0.,0.), (.05,0.,0.), (.1,0.,0.), (0.,.05,0.)])
        path = self.tcp_path.with_name('workframes.yaml')
        dialog = WorkFrameDialog(self.window, lambda: ('法兰', next(samples)), path)
        dialog.name.setText('台面')
        for index in range(3):
            dialog.capture(index)
        self.assertFalse(dialog.save.isEnabled())
        dialog.capture(2)
        self.assertTrue(dialog.save.isEnabled())
        self.assertIn('RPY', dialog.preview.text())
        dialog.save.click()
        self.assertEqual(load_workframes(path)[0].name, '台面')
        self.window._load_workframes()
        self.assertGreaterEqual(self.window.axes_picker.findData('work:台面'), 0)

    def test_selector_text_fits_after_window_resize(self):
        w = self.window
        for mode in ('cartesian', 'cartesian_axis'):
            self.refresh(control_mode=mode)
            for width, height in ((1000, 760), (1920, 1080), (2560, 1440), (600, 480)):
                w.resize(width, height)
                self.application.processEvents()
                for picker in (w.axes_picker, w.tcp_picker):
                    option = QtWidgets.QStyleOptionComboBox()
                    picker.initStyleOption(option)
                    style = picker.style()
                    field = style.subControlRect(style.CC_ComboBox, option, style.SC_ComboBoxEditField, picker)
                    self.assertGreaterEqual(field.width(), option.fontMetrics.horizontalAdvance(option.currentText) + 4)
                self.assertLessEqual(w.tcp_picker.geometry().right() + 16, w.selector_row.width())

    def test_cartesian_heading_and_optional_precision_steps(self):
        w = self.window
        for mode in ('cartesian', 'cartesian_axis'):
            self.refresh(control_mode=mode, selection_ready=True, selected_cartesian_axis=1)
            self.assertEqual([c for c in w.work_card.findChildren(QtWidgets.QComboBox) if c.isVisible()],
                             [w.axes_picker, w.tcp_picker])
            self.assertFalse(w.feedback_title.isVisible())
            self.assertTrue(w.selector_row.isVisible())
            self.assertEqual(w.selector_row.layout().itemAt(0).widget().text(), '末端位姿')
            self.assertEqual(w.axes_caption.text(), '参考轴')
            self.assertEqual(w.tcp_caption.text(), 'TCP')
            self.assertGreaterEqual(w.tcp_caption.x() - w.axes_picker.geometry().right(), 48)
            self.assertEqual(w.speed_label.text(), '20%')
            self.assertGreaterEqual(w.axes_picker.findText('定义工件坐标系…'), 0)
            self.assertFalse(w.step_indicator.isVisible())
        w.axes_picker.activated[int].emit(w.axes_picker.findData('new'))
        self.assertTrue(w.workframe_dialog.isVisible())
        w.workframe_dialog.close()
        w.details_button.click()
        w.step_group.button(2).click()
        self.bridge.complete_selection()
        self.refresh()
        w.details_button.click()
        self.assertTrue(w.step_indicator.isVisible())
        self.assertEqual(w.step_indicator.text(), '步进 1 mm')
        w.step_indicator.click()
        self.bridge.complete_selection()
        self.refresh()
        self.assertFalse(w.step_indicator.isVisible())

    def assert_selection_enabled(self, enabled):
        for button in (*self.window.mode_buttons.values(), *self.window.joint_buttons,
                       *self.window.cartesian_axis_buttons):
            self.assertEqual(button.isEnabled(), enabled, button.text())

    def test_cartesian_panels_share_confirmed_axes_and_independent_tcp(self):
        self.assertFalse(self.window.axes_picker.isVisible())
        self.refresh(control_mode='cartesian', reference_frame='base', selection_ready=True)
        picker = self.window.axes_picker
        self.assertTrue(picker.isVisible() and picker.isEnabled())
        picker.activated[int].emit(picker.findData('tool'))
        self.assertEqual(self.bridge.frame_requests, ['tool'])
        self.assertEqual(picker.currentData(), 'base')
        self.assertFalse(picker.isEnabled())
        self.bridge.complete_selection()
        self.refresh(control_mode='cartesian_axis', reference_frame='tool')
        self.assertEqual(picker.currentData(), 'tool')
        self.assertFalse(self.bridge.tcp_requests)
        self.refresh(state='ACTIVE', selection_ready=False)
        self.assertFalse(picker.isEnabled())

    def test_single_axis_tiles_show_all_angles_and_confirmed_selection(self):
        self.assertEqual(self.window.control_mode, 'single_axis')
        self.assertEqual(self.window.selected_joint, 1)
        self.assertTrue(self.window.mode_buttons['single_axis'].isChecked())
        self.assertEqual([button.isChecked() for button in self.window.joint_buttons],
                         [True, False, False, False, False, False])
        self.refresh(selected_joint=3)
        self.assertEqual([label.text() for label in self.window.joint_values],
                         ['0.000', '80.214', '-68.755', '17.189', '57.296', '0.000'])
        for index, tile in enumerate(self.window.joint_buttons):
            self.assertTrue(tile.isAncestorOf(self.window.joint_values[index]))
            self.assertEqual(tile.isChecked(), index == 2)
        self.assertIn('17.2°/s', self.window.speed_label.toolTip())
        self.assertNotIn('mm/s', self.window.speed_label.toolTip())
        self.assertTrue(self.window.mapping.single)

    def test_selection_waits_for_backend_snapshot_after_success_response(self):
        self.window.mode_buttons['cartesian'].click()
        self.assertEqual(self.bridge.selections, [('cartesian', 1)])
        self.assertEqual(self.window.control_mode, 'single_axis')
        self.assertTrue(self.window.mode_buttons['single_axis'].isChecked())
        self.assert_selection_enabled(False)
        self.bridge.complete_selection()
        self.refresh()
        self.assertEqual(self.window.control_mode, 'single_axis')
        self.assertFalse(self.window.mode_buttons['cartesian'].isChecked())
        self.refresh(control_mode='cartesian', selection_revision=2)
        self.assertTrue(self.window.mode_buttons['cartesian'].isChecked())
        self.assertTrue(self.window.joint_panel.isHidden())
        self.refresh(control_mode='single_axis', selection_revision=3)
        tile = self.window.joint_buttons[4]
        value = self.window.joint_values[4]
        point = value.mapTo(tile, value.rect().center())
        target = self.window.childAt(tile.mapTo(self.window, point))
        self.assertIs(target, tile)
        QtTest.QTest.mouseClick(target, QtCore.Qt.LeftButton, pos=point)
        self.assertEqual(self.bridge.selections[-1], ('single_axis', 5))
        self.assertEqual(self.window.selected_joint, 1)
        self.bridge.complete_selection()
        self.refresh(selected_joint=5, selection_revision=4)
        self.assertEqual(self.window.selected_joint, 5)
        self.assertTrue(self.window.joint_buttons[4].isChecked())

    def test_rejected_selection_keeps_authoritative_mode_and_reports_reason(self):
        self.window.mode_buttons['cartesian'].click()
        self.bridge.complete_selection(False, '请先停稳')
        self.refresh()
        self.assertEqual(self.window.control_mode, 'single_axis')
        self.assertIn('请先停稳', self.window.hint.text())

    def test_lb_b_neutral_and_phase_gate_selection_and_speed(self):
        self.assert_selection_enabled(True)
        self.assertTrue(self.window.speed.isEnabled())
        for key in ('lb', 'b'):
            with self.subTest(button=key):
                self.bridge.input[key] = True
                self.refresh()
                self.assert_selection_enabled(False)
                self.assertFalse(self.window.speed.isEnabled())
                self.window.speed.setValue(35)
                self.assertEqual(self.bridge.speeds, [])
                self.bridge.input[key] = False
                self.refresh()
        self.bridge.input['axes'] = (.4, 0., 0., 0.)
        self.refresh()
        self.assert_selection_enabled(False)
        self.assertTrue(self.window.speed.isEnabled())
        self.bridge.input['axes'] = (0.,) * 4
        self.refresh(selection_ready=False)
        self.assert_selection_enabled(False)
        self.refresh(selection_ready=True)
        for phase in ('ACTIVE', 'PREPARING', 'STOPPING', 'LOCKED', 'STOP_UNKNOWN'):
            with self.subTest(phase=phase):
                self.refresh(state=phase)
                self.assert_selection_enabled(False)
                self.assertFalse(self.window.speed.isEnabled())
        self.refresh(state='ARMED')
        self.assert_selection_enabled(True)
        self.assertTrue(self.window.speed.isEnabled())

    def test_cartesian_pose_is_readonly_and_equal_dpad_speed_is_visible(self):
        self.refresh(control_mode='cartesian', speed_scale=.20)
        self.assertEqual([v.text() for v in self.window.pose_values],
                         ['250.0', '0.0', '300.0', '0.0', '0.0', '0.0'])
        page = self.window.motion_panel.currentWidget()
        self.assertIn('末端位置（mm）', [label.text() for label in page.findChildren(QtWidgets.QLabel)])
        self.assertFalse(page.findChildren(QtWidgets.QAbstractButton))
        self.assertTrue(all(page.isAncestorOf(v) for v in self.window.pose_values))
        self.assertTrue(self.window.frame_label.isHidden())
        self.assertTrue(self.window.tcp_picker.isVisible())
        self.assertFalse(self.window.mapping.single)
        tip = self.window.speed_label.toolTip()
        for unit in ('mm/s', '°/s', '方向键'):
            self.assertIn(unit, tip)
        self.bridge.status['feedback']['age_s'] = 1.0
        self.refresh()
        self.assertEqual(self.window.feedback_state.text(), '反馈中断')
        self.assertTrue(all(v.text() == '—' for v in self.window.pose_values + self.window.joint_values))

    def test_cartesian_axis_tiles_follow_backend_axis_and_mouse_requests(self):
        self.window.mode_buttons['cartesian_axis'].click()
        self.assertEqual(self.bridge.selections, [('cartesian_axis', 1)])
        self.assertEqual(self.window.control_mode, 'single_axis')
        self.bridge.complete_selection()
        self.refresh(control_mode='cartesian_axis', selected_joint=3, selected_cartesian_axis=1)
        self.assertTrue(self.window.mode_buttons['cartesian_axis'].isChecked())
        self.assertEqual(self.window.selected_joint, 3)
        self.assertTrue(self.window.cartesian_axis_buttons[0].isChecked())
        self.assertEqual([v.text() for v in self.window.cartesian_axis_values],
                         ['250.0', '0.0', '300.0', '0.0', '0.0', '0.0'])
        labels = self.window.cartesian_axis_buttons[0].findChildren(QtWidgets.QLabel)
        self.assertIn('mm', [label.text().strip() for label in labels])
        self.assertTrue(self.window.mapping.single)
        self.assertIn('X · 按住 LB 使能', self.window.mapping.permission.text())
        self.assertIn('60 mm/s', self.window.speed_label.toolTip())
        tile = self.window.cartesian_axis_buttons[4]
        reading = self.window.cartesian_axis_values[4]
        point = reading.mapTo(tile, reading.rect().center())
        self.assertIs(self.window.childAt(tile.mapTo(self.window, point)), tile)
        QtTest.QTest.mouseClick(tile, QtCore.Qt.LeftButton, pos=point)
        self.assertEqual(self.bridge.selections[-1], ('cartesian_axis', 5))
        self.assertFalse(tile.isChecked())
        self.bridge.complete_selection()
        self.refresh(selected_cartesian_axis=5)
        self.assertTrue(tile.isChecked())
        self.assertIn('Pitch · 按住 LB 使能', self.window.mapping.permission.text())
        self.assertIn('17.2°/s', self.window.speed_label.toolTip())
        self.bridge.status['feedback']['age_s'] = 1.
        self.refresh()
        self.assertTrue(all(v.text() == '—' for v in self.window.cartesian_axis_values))

    def test_tcp_save_browse_and_selection_use_the_same_catalog_across_both_modes(self):
        self.refresh(control_mode='cartesian')
        window = self.window
        self.assertEqual(window.findChild(QtWidgets.QLabel, 'title').text(), 'PIPER-L手柄控制')
        self.assertEqual(window.tcp_picker.currentText(), FLANGE_TCP.name)
        window.tcp_picker.activated[int].emit(window.tcp_picker.findText('新建 TCP…'))
        dialog = window.tcp_dialog
        profile = TcpProfile('圆孔中心', (.035125, -.015, .11), (3., -5., 7.))
        xyz_mm = (35.125, -15., 110.)
        dialog.name.setText(profile.name)
        for field, value in zip(dialog.fields, xyz_mm + profile.rpy_deg):
            field.setText(str(value))
        dialog._save()
        self.assertIsNone(window.tcp_dialog)
        self.assertEqual(load_tcp_profiles(self.tcp_path), (profile,))
        self.assertEqual(window.tcp_picker.currentText(), FLANGE_TCP.name)

        window.tcp_picker.activated[int].emit(window.tcp_picker.findText('新建 TCP…'))
        duplicate = window.tcp_dialog
        duplicate.name.setText(profile.name)
        duplicate._save()
        self.assertIn('已有同名', duplicate.error.text())
        self.assertEqual(load_tcp_profiles(self.tcp_path), (profile,))
        duplicate.close()

        window.tcp_picker.activated[int].emit(window.tcp_picker.findText('查看 TCP 参数…'))
        details = window.tcp_dialog
        details.name.setCurrentText(profile.name)
        self.assertIn('平移 XYZ（mm）', [label.text() for label in details.findChildren(QtWidgets.QLabel)])
        self.assertEqual(tuple(float(field.text()) for field in details.fields),
                         xyz_mm + profile.rpy_deg)
        self.assertTrue(all(field.isReadOnly() for field in details.fields))
        self.assertEqual(self.bridge.tcp_requests, [])
        details.close()

        self.refresh(state='ACTIVE')
        create = window.tcp_picker.findText('新建 TCP…')
        self.assertFalse(window.tcp_picker.model().item(create).isEnabled())
        window.tcp_picker.activated[int].emit(create)
        self.assertIsNone(window.tcp_dialog)
        window.tcp_picker.activated[int].emit(window.tcp_picker.findText('查看 TCP 参数…'))
        self.assertTrue(window.tcp_dialog.fields[0].isReadOnly())
        window.tcp_dialog.close()
        index = window.tcp_picker.findData(profile.name)
        self.assertFalse(window.tcp_picker.model().item(index).isEnabled())
        window.tcp_picker.activated[int].emit(index)
        self.assertEqual(self.bridge.tcp_requests, [])
        self.refresh(state='ARMED')
        window.tcp_picker.activated[int].emit(index)
        self.assertEqual(self.bridge.tcp_requests, [profile.name])
        self.assertEqual(window.tcp_picker.currentText(), FLANGE_TCP.name)
        self.bridge.complete_selection()
        self.refresh(active_tcp=profile.as_dict(), builtin_tcps=[FLANGE_TCP.as_dict()])
        self.assertEqual(window.tcp_picker.currentText(), profile.name)
        self.refresh(control_mode='cartesian_axis')
        self.assertEqual(window.tcp_picker.currentText(), profile.name)

        updated = TcpProfile(profile.name, (.04, -.02, .13), (3., -5., 7.))
        save_tcp_profile(updated, self.tcp_path, replace_existing=profile)
        window.tcp_picker.activated[int].emit(window.tcp_picker.findText('查看 TCP 参数…'))
        details = window.tcp_dialog
        self.assertEqual(details.profiles[profile.name], updated)
        self.assertEqual(window.active_tcp, profile)
        self.assertIn('重新选择', window.tcp_picker.toolTip())
        self.assertEqual(self.bridge.tcp_requests, [profile.name])
        details.close()
        window.tcp_picker.activated[int].emit(window.tcp_picker.findData(profile.name))
        self.assertEqual(self.bridge.tcp_requests, [profile.name, profile.name])
        self.bridge.complete_selection()
        self.refresh(active_tcp=updated.as_dict())
        self.assertEqual(window.active_tcp, updated)

    def test_home_speed_is_separate_from_the_jog_setting(self):
        self.refresh(state='HOME_ARMING', home_hold_progress=.56)
        self.assertEqual(self.window.speed_label.text(), '10%')
        self.assertIn('56%', self.window.status.text())
        self.assertTrue(self.window.jog_slider.isHidden())
        self.assertIn('Y + LB', self.window.hint.text())
        self.refresh(state='ARMED')
        self.assertEqual(self.window.speed_label.text(), '20%')
        self.assertTrue(self.window.jog_slider.isVisible())
        self.assertEqual(self.bridge.speeds, [])

    def test_signed_angles_fit_resize_and_long_notice_keeps_stop_in_view(self):
        self.refresh(selected_joint=3)
        for width in (600, 900, 1100, 1280):
            self.window.resize(width, 580)
            self.application.processEvents()
            for value in self.window.joint_values:
                self.assertGreaterEqual(value.contentsRect().width(),
                                        value.fontMetrics().horizontalAdvance('-180.000') - 1)
        self.window.resize(600, 480)
        self.refresh(state='LOCKED', reason='输入反馈中断，请检查控制器连接。' * 40)
        self.assertGreater(self.window.body_scroll.verticalScrollBar().maximum(), 0)
        self.assertEqual(self.window.body_scroll.horizontalScrollBar().maximum(), 0)
        stop = self.window.stop
        rect = QtCore.QRect(stop.mapTo(self.window, QtCore.QPoint()), stop.size())
        self.assertTrue(self.window.rect().contains(rect))

    def test_demo_recovery_and_mode_speeds_are_local(self):
        demo = GamepadWindow('demo')
        try:
            demo.speed.setValue(35)
            demo.mode_buttons['cartesian'].click()
            self.assertEqual(demo.speed.value(), 35)
            demo.speed.setValue(25)
            demo.mode_buttons['cartesian_axis'].click()
            self.assertEqual(demo.speed.value(), 25)
            demo.speed.setValue(15)
            demo.cartesian_axis_buttons[5].click()
            demo.mode_buttons['single_axis'].click()
            self.assertEqual(demo.speed.value(), 15)
            demo.mode_buttons['cartesian_axis'].click()
            self.assertEqual(demo.speed.value(), 15)
            self.assertEqual(demo.selected_axis_name, 'Yaw')
            demo.mode_buttons['cartesian'].click()
            self.assertEqual(demo.speed.value(), 15)
            demo.stop.click()
            self.assertTrue(demo.recover.isHidden())
            self.assertEqual(demo.state, 'ARMED')
        finally:
            demo.close()

    def test_primary_action_changes_with_phase_and_stop_stays_visible(self):
        self.assertFalse(hasattr(self.window, 'start') or hasattr(self.window, 'end'))
        for phase in ('WAITING','ARMED','ACTIVE','PREPARING','STOPPING','TAKEOVER','ENABLING','LOCKED','STOP_UNKNOWN'):
            with self.subTest(phase=phase):
                self.refresh(state=phase)
                self.assertEqual(self.window.recover.isVisible(), phase in ('LOCKED','STOP_UNKNOWN'))
                self.assertTrue(self.window.stop.isVisible())
        self.refresh(state='LOCKED', stop_confirmed=False)
        self.assertFalse(self.window.recover.isEnabled())
        self.refresh(stop_confirmed=True)
        self.assertTrue(self.window.recover.isEnabled())

    def test_diagnostic_updates_preserve_selection_and_both_scrollbars(self):
        self.window.resize(720, 580)
        self.window.details_button.setChecked(True)
        table = self.window.diag
        with patch('time.monotonic', return_value=100.) as clock:
            self.refresh(state='ARMED', input_age_s=.012)
            age = table.cells['输入延迟（秒）']
            self.assertEqual(age.text(), '0.012')
            row = table.rowCount() - 3
            table.setCurrentCell(row, 1)
            inner, outer = table.verticalScrollBar(), self.window.body_scroll.verticalScrollBar()
            for scrollbar in (inner, outer):
                self.assertGreater(scrollbar.maximum(), 10)
                scrollbar.setValue(scrollbar.maximum() - 10)
            position = inner.value(), outer.value()
            self.bridge.status['feedback']['joints_rad'][2] = None
            for tick in range(1, 202):
                clock.return_value = 100. + .05 * tick
                self.refresh(input_age_s=tick * .001, neutral_seen=bool(tick % 2))
                self.assertEqual((inner.value(), outer.value()), position)
                self.assertEqual(table.currentRow(), row)
                self.assertTrue(table.item(row, 1).isSelected())
                if tick == 1:
                    self.assertEqual(age.text(), '0.012')
            self.assertGreater(float(age.text()), .19)
            self.assertIn('—', table.cells['关节角（rad）'].text())
            self.window.details_button.setChecked(False)
            clock.return_value += 1.
            last_age = age.text()
            self.refresh(input_age_s=1.)
            self.assertEqual(age.text(), last_age)
            self.window.details_button.setChecked(True)
            self.refresh()
            self.assertEqual(age.text(), '1.000')

    def test_footer_geometry_and_full_status_in_compact_and_wide_windows(self):
        for width in (600, 1280):
            with self.subTest(width=width):
                self.window.resize(width, 620)
                self.refresh(state='ARMED', neutral_seen=True)
                # Let the scroll area's queued layout finish changing orientation.
                QtTest.QTest.qWait(20)
                watched = (self.window.body_scroll, self.window.work_card, self.window.controls,
                           self.window.status_area, self.window.stop)
                geometry = [w.geometry() for w in watched]
                self.refresh(neutral_seen=False)
                self.assertEqual(self.window.status.text(), '等待回中')
                self.assertIn('摇杆和方向键回中', self.window.hint.text())
                self.assertEqual([w.geometry() for w in watched], geometry)
                reason = '反馈连接中断，请检查连接。' * 40
                self.refresh(state='LOCKED', reason=reason, stop_confirmed=False)
                self.assertIn('等待停稳确认', self.window.hint.text())
                self.assertEqual([w.geometry() for w in watched], geometry)
                QtTest.QTest.mouseClick(self.window.status_area, QtCore.Qt.LeftButton)
                dialog = self.window.status_area.dialog
                self.assertTrue(dialog.isVisible())
                self.assertFalse(dialog.isModal())
                self.assertIn(reason, self.window.status_area.detail_text.toPlainText())
                QtTest.QTest.mouseClick(self.window.stop, QtCore.Qt.LeftButton)
                self.assertEqual(self.bridge.requests[-1], 'stop')
                dialog.close()
                self.refresh(state='HOME_ARMING', home_hold_progress=.35)
                self.assertEqual([w.geometry() for w in watched], geometry)

    def test_mode_button_hover_leave_press_and_keyboard_follow_confirmed_mode(self):
        single, cartesian, cartesian_axis = self.window.mode_buttons.values()
        self.assertEqual(self.window.mapping.title.text(), '手柄映射')
        self.assertEqual(single.size(), cartesian.size())
        self.assertEqual(single.size(), cartesian_axis.size())
        self.assertEqual(cartesian.cursor().shape(), QtCore.Qt.PointingHandCursor)
        def fill(button):
            return button.grab().toImage().pixelColor(12, button.height() // 2)
        QtTest.QTest.mouseMove(self.window.stop)
        plain = fill(cartesian)
        QtTest.QTest.mouseMove(cartesian)
        hover = fill(cartesian)
        self.assertNotEqual(hover, plain)
        QtTest.QTest.mousePress(cartesian, QtCore.Qt.LeftButton)
        self.assertNotEqual(fill(cartesian), hover)
        self.assertTrue(single.isChecked())
        QtTest.QTest.mouseRelease(cartesian, QtCore.Qt.LeftButton, pos=QtCore.QPoint(-5, -5))
        QtTest.QTest.mouseMove(self.window.stop)
        self.assertEqual(fill(cartesian), plain)
        self.assertEqual(self.bridge.selections, [])
        cartesian.setFocus()
        QtTest.QTest.keyClick(cartesian, QtCore.Qt.Key_Space)
        self.assertEqual(self.bridge.selections, [('cartesian', 1)])
        self.assertTrue(single.isChecked())
        self.assertFalse(cartesian.isChecked())
        self.assertEqual(cartesian.cursor().shape(), QtCore.Qt.ArrowCursor)
        self.bridge.complete_selection()
        self.refresh(control_mode='cartesian')
        self.assertTrue(cartesian.isChecked())
        self.assertEqual(self.window.mapping.title.text(), '手柄映射')

    def test_raw_input_disconnect_clears_values_and_reports_error(self):
        frame = dict(self.bridge.input, device={'name': '测试手柄', 'path': '测试路径', 'connection': '蓝牙'},
                     guid='测试设备', link_verified=True)
        adapter = SimpleNamespace(latest=lambda: frame, error='', stop=lambda: None)
        window = GamepadWindow('input', input_adapter=adapter)
        try:
            window.show()
            window.timer.stop()
            window.refresh()
            self.application.processEvents()
            for line in (window.status, window.hint):
                self.assertGreaterEqual(line.height(), line.fontMetrics().height())
            self.assertEqual(window.diag.cells['GUID'].text(), '测试设备')
            self.assertEqual(window.diag.cells['连接方式'].text(), '蓝牙')
            self.assertIn('蓝牙已连接', window.device.text())
            self.assertEqual(window.diag.cells['连接失联验证'].text(), 'True')
            frame = None
            adapter.error = '设备已断开'
            window.next_diagnostic_update = 0.
            window.refresh()
            self.assertEqual(window.diag.cells['GUID'].text(), '—')
            self.assertEqual(window.diag.cells['摇杆'].text(), '—')
            self.assertEqual(window.diag.cells['输入错误'].text(), adapter.error)
        finally:
            window.close()

    def test_real_window_searches_then_keeps_bluetooth_online_across_lb_edges(self):
        frame = self.bridge.input
        self.bridge.input = None
        self.bridge.spin = lambda: None
        window = GamepadWindow('real', bridge=self.bridge, device_selector='bluetooth')
        window.timer.stop()
        try:
            window.refresh()
            self.assertEqual(window.device.text(), '正在查找蓝牙手柄')
            self.assertFalse(window._input_released())
            self.bridge.input = frame
            self.bridge.status.update(state='WAITING', servo_switched=True)
            with patch('time.monotonic', return_value=10.):
                self.bridge.status_received = self.bridge.guard_received = 10.
                for held in (False, True, True, False):
                    frame.update(lb=held, received_at=10., connection_type='蓝牙', device_name='Xbox')
                    window.refresh()
                    self.assertEqual(window.device.text(), '蓝牙已连接 · Xbox')
                    self.assertEqual(window._input_released(), not held)
                frame['connected'] = False
                window.refresh()
                self.assertIn('输入中断', window.device.text())
                self.assertFalse(window._input_released())
        finally:
            window.allow_close = True
            window.close()

    def test_stack_exit_reason_survives_control_refresh(self):
        self.window.report_stack_exit(1, 'logs/stack.log')
        self.refresh(state='ARMED')
        self.assertEqual(self.window.status.text(), '后端已退出')
        self.assertIn('logs/stack.log', self.window.hint.text())

    def test_large_fonts_and_small_screen_scrolling_keep_stop_fixed(self):
        self.assertGreaterEqual(self.window.status.font().pixelSize(), 18)
        self.assertGreaterEqual(self.window.hint.font().pixelSize(), 18)
        self.assertGreaterEqual(self.window.stop.font().pixelSize(), 22)
        self.window.resize(self.window.minimumWidth(), self.window.minimumHeight())
        self.window.details_button.setChecked(True)
        self.application.processEvents()
        self.assertGreater(self.window.body_scroll.verticalScrollBar().maximum(), 0)
        self.assertEqual(self.window.body_scroll.horizontalScrollBar().maximum(), 0)
        self.assertFalse(self.window.body_scroll.isAncestorOf(self.window.stop))
        for position in (0, self.window.body_scroll.verticalScrollBar().maximum()):
            self.window.body_scroll.verticalScrollBar().setValue(position)
            self.application.processEvents()
            self.assertTrue(self.window.stop.isVisible())
            rect = QtCore.QRect(self.window.stop.mapTo(self.window, QtCore.QPoint()), self.window.stop.size())
            self.assertTrue(self.window.rect().contains(rect), (self.window.size(), rect))


if __name__ == '__main__':
    unittest.main()
