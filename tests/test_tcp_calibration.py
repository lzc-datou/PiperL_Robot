"""Regression for the full six-pose math, archive and Qt workflow."""
from concurrent.futures import Future
from contextlib import redirect_stdout
from io import StringIO
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Lock
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.tools.tcp_calibration.__main__ import main
from scripts.tools.tcp_calibration.feedback import JOINT_TOPICS, JointReading, RosFeedback, StillWindow
from scripts.tools.tcp_calibration.session import (
    SessionFile, add_sample, calculate, new_document, profile_from_file, read_session,
)
from scripts.tools.tcp_calibration.solver import fit_pivot, moveit_offset


ROOT = Path(__file__).resolve().parents[1]
POINT = np.array([0.012, -0.021, 0.172])
FIXED_POINT = np.array([0.42, 0.11, 0.22])
TOOL_ROTATION = Rotation.from_euler('xyz', [0.30, -0.24, 0.43]).as_matrix()
ATTITUDES = Rotation.from_euler('xyz', [[12, 8, 10], [33, 8, 10], [12, -17, 12], [9, 19, 15],
                                       [22, 7, -18], [9, 18, 27]], degrees=True).as_matrix()
SOURCE = {'topic': '/test/joint_states', 'publisher': '/fixture',
          'ros_domain_id': 207, 'kinematics_sha256': 'synthetic'}


def sample(rotation, translation, number):
    return {'stamp_ns': number * 1_000_000_000, 'captured_at': '2026-11-23T21:00:00+08:00',
            'position_m': translation.tolist(), 'orientation_xyzw': Rotation.from_matrix(rotation).as_quat().tolist()}


def pivot_sample(index, delta=0.0):
    rotation = ATTITUDES[index]
    return sample(rotation, FIXED_POINT - rotation @ POINT + delta, index + 1)


def direction_samples():
    rotation = ATTITUDES[3]
    start = FIXED_POINT - rotation @ POINT
    in_base = rotation @ TOOL_ROTATION
    return [sample(rotation, start + 0.065 * in_base[:, col], count)
            for col, count in ((2, 7), (0, 8))]


def complete_document():
    document = new_document('test_tool', '测试工具')
    for index in range(4):
        add_sample(document, 'fit', pivot_sample(index), SOURCE)
    for kind, measurement in zip(('axis_z', 'axis_x'), direction_samples()):
        add_sample(document, kind, measurement, SOURCE)
    return document


class CalibrationTest(unittest.TestCase):
    def assert_pose(self, profile, point=POINT, matrix=TOOL_ROTATION):
        np.testing.assert_allclose(profile['position_m'], point, atol=1e-12)
        np.testing.assert_allclose(Rotation.from_quat(profile['orientation_xyzw']).as_matrix(), matrix, atol=1e-12)

    def test_four_plus_two_and_held_out_error(self):
        document = complete_document()
        add_sample(document, 'verify', pivot_sample(4, np.array([0.0003, 0, 0])), SOURCE)
        add_sample(document, 'verify', pivot_sample(5, np.array([0, 0.0004, 0])), SOURCE)
        result = calculate(document)
        self.assert_pose(result['profile'])
        np.testing.assert_allclose(result['fitting']['reference_in_base_m'], FIXED_POINT, atol=1e-12)
        self.assertAlmostEqual(result['verification']['rms_mm'], np.hypot(0.3, 0.4) / np.sqrt(2))
        self.assertAlmostEqual(result['verification']['max_mm'], 0.4)
        self.assertEqual(len(result['fitting']['per_sample_mm']), 4)

    def test_observability_and_invalid_axis_sample(self):
        same_axis = Rotation.from_euler('z', [0, 20, 40, 60], degrees=True).as_matrix()
        with self.assertRaisesRegex(ValueError, '秩为 2/3'):
            fit_pivot([sample(r, FIXED_POINT - r @ POINT, n) for n, r in enumerate(same_axis, 1)])
        pivot = fit_pivot([pivot_sample(i) for i in range(3)])
        np.testing.assert_allclose(pivot.flange_point, POINT, atol=1e-12)
        document = complete_document()
        wrong_attitude = sample(ATTITUDES[0], np.array([0.4, 0.3, 0.2]), 30)
        with self.assertRaisesRegex(ValueError, '保持朝向'):
            add_sample(document, 'axis_x', wrong_attitude, SOURCE)
        document['axis_reference_id'] = document['samples'][0]['id']
        with self.assertRaisesRegex(ValueError, '当前方向起点'):
            calculate(document)

    def test_reference_transfer_and_measured_axes(self):
        document = complete_document()
        document['position'] = {'mode': 'reference_offset', 'reference_in_tool_m': [0., 0., 0.036]}
        document['orientation'] = {'mode': 'axis_points', 'near_point_m': POINT.tolist(),
                                   'far_point_m': (POINT + 0.050 * TOOL_ROTATION[:, 2]).tolist(),
                                   'x_direction': TOOL_ROTATION[:, 0].tolist()}
        target = POINT - 0.036 * TOOL_ROTATION[:, 2]
        self.assert_pose(calculate(document)['profile'], target)
        document['position'] = {'mode': 'measured', 'position_m': target.tolist()}
        reference = ATTITUDES[3]
        document['orientation'] = {'mode': 'axes_base',
                                   'z_direction': (reference @ TOOL_ROTATION[:, 2]).tolist(),
                                   'x_direction': (reference @ TOOL_ROTATION[:, 0]).tolist()}
        self.assert_pose(calculate(document)['profile'], target)

    def test_repeatable_archive_and_cli(self):
        document = complete_document()
        document['result'] = calculate(document)
        with TemporaryDirectory(dir=ROOT / 'outputs', prefix='tcp-archive-test-') as directory:
            file = SessionFile.create(document, directory)
            try:
                self.assertEqual(file.path.parent.parent.name, 'test_tool')
                with self.assertRaisesRegex(ValueError, '已在另一个'):
                    SessionFile(file.path)
                self.assertEqual(document, read_session(file.path))
                self.assert_pose(profile_from_file(file.path))
                stdout = StringIO()
                with redirect_stdout(stdout):
                    self.assertEqual(main(['solve', str(file.path)]), 0)
                self.assertEqual(json.loads(stdout.getvalue()), document['result'])
                x = moveit_offset(profile_from_file(file.path))
                np.testing.assert_allclose(x[:3], POINT, atol=1e-12)
                np.testing.assert_allclose(Rotation.from_euler('xyz', x[3:]).as_matrix(),
                                           TOOL_ROTATION, atol=1e-12)
            finally:
                file.close()
            recovered = SessionFile(file.path)
            recovered.close()

    def test_feedback_stillness_with_gap_duplicate_and_age(self):
        window = StillWindow()
        ns = 100_000_000_000
        q = (0.0,) * 6
        for i in range(12):
            window.push(JointReading(ns + i * 50_000_000, 5.0 + i * 0.05, q))
        last, _, _ = window.stationary(ns + 560_000_000, 5.56)
        window.push(JointReading(last.stamp_ns, 5.80, q))
        with self.assertRaisesRegex(ValueError, '过期'):
            window.stationary(ns + 1_100_000_000, 6.10)
        window.push(JointReading(ns + 850_000_000, 5.85, q))
        with self.assertRaisesRegex(ValueError, '停稳窗口'):
            window.stationary(ns + 860_000_000, 5.86)
        for i in range(1, 13):
            moving = (0.0005 * i,) + (0.0,) * 5
            window.push(JointReading(ns + 850_000_000 + i * 50_000_000, 5.85 + i * 0.05, moving))
        with self.assertRaisesRegex(ValueError, '尚未停稳'):
            window.stationary(ns + 1_460_000_000, 6.46)


class WindowTest(unittest.TestCase):
    def test_capture_to_reopen_and_export_in_qt(self):
        os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
        from PyQt5 import QtWidgets
        from scripts.tools.gamepad_control import tcp_profiles
        from scripts.tools.tcp_calibration.app import Window

        class Replay:
            def __init__(self):
                self.inputs = iter([pivot_sample(i) for i in range(4)] + direction_samples() + [pivot_sample(4)])

            def status(self):
                return '测试源已停稳', True

            def capture(self):
                return next(self.inputs), SOURCE

            def close(self):
                pass

        application = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        with TemporaryDirectory(dir=ROOT / 'outputs', prefix='tcp-window-test-') as directory:
            window = Window(Replay(), directory)
            window._new_dialog = lambda **kwargs: new_document('qt_tool', '窗口测针')
            window._new()
            for _ in range(4):
                window.capture_contact.click()
            self.assertIn('从 4 号采样点', window.definition.reference_hint.text())
            window.direction_actions['axis_z'].trigger()
            window.direction_actions['axis_x'].trigger()
            window.solve_button.click()
            self.assertTrue(window.verify.isEnabled(), window.notice.text())
            window.verify.click()
            self.assertEqual(window.document['result']['verification_samples'], 1)
            self.assertEqual(window.export.text(), '保存 TCP 参数')
            window.export.click()
            self.assertTrue(window.file.path.with_name('profile.yaml').is_file())
            profile = profile_from_file(window.file.path.with_name('profile.yaml'))
            np.testing.assert_allclose(profile['position_m'], POINT, atol=1e-12)
            window.copy_offset.trigger()
            self.assertIn('tcp_offset:=', application.clipboard().text())
            registry = Path(directory) / 'tcp_profiles.yaml'
            registry.write_text('\n', encoding='utf-8')
            with patch.object(QtWidgets.QInputDialog, 'getText', return_value=('窗口测针', True)), \
                 patch.object(tcp_profiles, 'TCP_PROFILES_PATH', registry):
                window.publish.trigger()
            published, = tcp_profiles.load_tcp_profiles(registry)
            np.testing.assert_allclose(published.model_offset(), moveit_offset(profile), atol=1e-12)
            path = window.file.path
            window.close()
            reopened = Window(result_root=directory)
            reopened.open_session(path)
            self.assertEqual([label.text() for label in reopened.position_values], ['12.000', '-21.000', '172.000'])
            self.assertEqual(reopened.fit_rms.text(), '0.000 mm')
            self.assertEqual(reopened.verify_rms.text(), '0.000 mm')
            self.assertTrue(reopened.details_button.isEnabled())
            reports = []

            def read_details(dialog):
                reports.append(dialog.findChild(QtWidgets.QPlainTextEdit).toPlainText())
                return QtWidgets.QDialog.Rejected

            with patch.object(QtWidgets.QDialog, 'exec_', read_details):
                reopened.details_button.click()
            self.assertIn('条件数', reports[0])
            self.assertIn('复核最大误差', reports[0])
            reopened.tabs.setCurrentIndex(1)
            self.assertEqual(reopened.tabs.tabText(1), '工具坐标系定义')
            self.assertEqual(reopened.pages.currentIndex(), 1)
            self.assertFalse(reopened.verify.isEnabled())
            self.assertTrue(reopened.export.isEnabled())
            reopened.table.selectRow(1)
            reopened.use_reference.click()
            self.assertIn('从 2 号采样点', reopened.definition.reference_hint.text())
            self.assertIn('重新记录 +Z、+X 终点', reopened.definition.reference_hint.text())
            reopened.close()

    def test_publish_confirms_same_name_before_replacing(self):
        os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
        from PyQt5 import QtWidgets
        from scripts.tools.gamepad_control import tcp_profiles
        from scripts.tools.tcp_calibration.app import Window

        application = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        document = complete_document()
        document['result'] = calculate(document)
        old = tcp_profiles.TcpProfile('Tool', (.03, .04, .11), (0., 0., 0.))
        other = tcp_profiles.TcpProfile('Other', (.01, .02, .10), (0., 0., 0.))
        with TemporaryDirectory(dir=ROOT / 'outputs', prefix='tcp-overwrite-test-') as directory:
            registry = Path(directory) / 'tcp_profiles.yaml'
            tcp_profiles.save_tcp_profile(old, registry)
            tcp_profiles.save_tcp_profile(other, registry)
            original = registry.read_bytes()
            window = Window(result_root=directory)
            window._activate(SessionFile.create(document, directory), document)
            prompts = []

            def choose(prompt, button):
                prompts.append(prompt.text())
                self.assertEqual(prompt.defaultButton(), prompt.button(QtWidgets.QMessageBox.Cancel))
                self.assertEqual(prompt.button(QtWidgets.QMessageBox.Yes).text(), '覆盖')
                return button

            with patch.object(tcp_profiles, 'TCP_PROFILES_PATH', registry), \
                 patch.object(QtWidgets.QInputDialog, 'getText', return_value=('tool', True)):
                with patch.object(QtWidgets.QMessageBox, 'exec_',
                                  lambda prompt: choose(prompt, QtWidgets.QMessageBox.Cancel)):
                    window.publish.trigger()
                self.assertEqual(registry.read_bytes(), original)
                self.assertIn('已取消覆盖', window.notice.text())
                with patch.object(QtWidgets.QMessageBox, 'exec_',
                                  lambda prompt: choose(prompt, QtWidgets.QMessageBox.Yes)):
                    window.publish.trigger()
            self.assertEqual(len(prompts), 2)
            self.assertTrue(all('「Tool」' in prompt for prompt in prompts))
            updated, retained = tcp_profiles.load_tcp_profiles(registry)
            self.assertEqual(retained, other)
            self.assertEqual(updated.name, old.name)
            np.testing.assert_allclose(updated.model_offset(), document['result']['tcp_offset'], atol=1e-12)
            self.assertIn('已覆盖手柄 TCP', window.notice.text())
            with self.assertRaisesRegex(ValueError, '原有 TCP 已变化'):
                tcp_profiles.save_tcp_profile(old, registry, replace_existing=old)
            self.assertEqual(tcp_profiles.load_tcp_profiles(registry), (updated, other))
            window.close()
            application.processEvents()

    def test_return_uses_selected_record_and_checks_measured_stop(self):
        os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
        from PyQt5 import QtWidgets
        from scripts.tools.tcp_calibration.app import Window

        application = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        goal = [.2, .8, -.9, .3, .4, .2]
        reference = dict(pivot_sample(3), joints_rad=[.3, *goal[1:]])
        selected = dict(pivot_sample(4), joints_rad=goal)
        settled = dict(selected, position_m=[selected['position_m'][0]+.00025, *selected['position_m'][1:]])
        document = new_document('return_fixture', '回位测试')
        add_sample(document, 'reference', reference, SOURCE)
        add_sample(document, 'verify', selected, SOURCE)
        future = Future()
        probe = RosFeedback.__new__(RosFeedback)
        probe.lock = Lock()
        probe.endpoint = (JOINT_TOPICS[1], '/fixture', b'fixture')
        probe.status = Mock(return_value=('实测已停稳', True))
        probe.capture = Mock(side_effect=[ValueError('等待完整的停稳窗口'),
                                         (reference, SOURCE), (settled, SOURCE)])
        probe.return_client = Mock()
        probe.return_client.service_is_ready.return_value = False
        probe.return_client.call_async.return_value = future
        probe.return_message = SimpleNamespace(Request=SimpleNamespace)
        ready = {'mode': 'real', 'state': 'WAITING', 'servo_switched': True, 'selection_ready': True}
        probe.gamepad_status = Mock(return_value=ready)
        probe.keep_return_alive = Mock()
        probe.close = Mock()
        with TemporaryDirectory(dir=ROOT / 'outputs', prefix='tcp-return-test-') as directory:
            window = Window(probe, directory)
            window._activate(SessionFile.create(document, directory), document)
            self.assertFalse(window.return_button.isEnabled())
            window.table.selectRow(1)
            self.assertFalse(window.return_button.isEnabled())
            self.assertIn('实机手柄控制', window.return_hint.text())
            probe.return_client.service_is_ready.return_value = True
            window._refresh_actions()
            self.assertFalse(window.return_button.isEnabled())
            self.assertIn(JOINT_TOPICS[0], window.return_hint.text())

            probe.endpoint = (JOINT_TOPICS[0], '/fixture', b'fixture')
            probe.status.return_value = ('等待完整的停稳窗口', False)
            window._refresh_actions()
            self.assertFalse(window.return_button.isEnabled())
            self.assertIn('等待机械臂实测停稳', window.return_hint.text())

            probe.status.return_value = ('实测已停稳', True)
            window._refresh_actions()
            self.assertTrue(window.return_button.isEnabled())
            window.return_button.click()
            self.assertIn('等待完整的停稳窗口', window.notice.text())
            probe.return_client.call_async.assert_not_called()

            window.return_button.click()
            request_id = window.pending_return.request_id
            probe.return_client.call_async.assert_called_once_with(SimpleNamespace(request_id=request_id, joints=goal))
            self.assertFalse(window.capture_direction.isEnabled())
            self.assertFalse(window.direction_actions['axis_z'].isEnabled())

            future.set_result(SimpleNamespace(success=True))
            remote = {**ready, 'state': 'STOPPING', 'stop_confirmed': False,
                      'calibration_return': {'request_id': request_id, 'state': 'done'}}
            probe.gamepad_status.return_value = remote
            window._refresh_actions()
            self.assertEqual(probe.capture.call_count, 2)
            window.table.selectRow(0)
            remote.update(state='WAITING', stop_confirmed=True)
            window._refresh_actions()
            self.assertIsNone(window.pending_return)
            self.assertIn('第 2 条记录（复核点）', window.notice.text())
            self.assertIn('法兰位置偏差 0.250 mm', window.notice.text())
            self.assertEqual(len(window.document['samples']), 2)
            window.table.clearSelection()
            self.assertFalse(window.return_button.isEnabled())
            window.close()
            application.processEvents()

    def test_delete_selected_row_with_keyboard_and_persist(self):
        os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
        from PyQt5 import QtCore, QtGui, QtTest, QtWidgets
        from scripts.tools.tcp_calibration.app import Window

        application = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        document = complete_document()
        first, deleted, third = document['samples'][:3]
        document['axis_reference_id'] = deleted['id']
        with TemporaryDirectory(dir=ROOT / 'outputs', prefix='tcp-delete-test-') as directory:
            window = Window(result_root=directory)
            window._activate(SessionFile.create(document, directory), document)
            window.resize(1920, 1080)
            window.show()
            application.processEvents()
            wide_coordinates = window.table.columnWidth(2)
            self.assertEqual(window.coordinates.fields_per_line, 3)
            wide_button_font = window.capture_contact.font().pixelSize()
            wide_coordinate_font = window.coordinates.font.pixelSize()
            wide_result_font = window.position_values[0].font().pixelSize()
            self.assertGreaterEqual(wide_button_font, 28)
            self.assertEqual(window.table.item(0, 3).font().pixelSize(), wide_coordinate_font)
            last_row = window.table.rowCount() - 1
            window.table.selectRow(last_row)
            window.resize(1050, 680)
            window.findChild(QtWidgets.QSplitter).setSizes([530, 444])
            application.processEvents()
            self.assertLess(window.table.columnWidth(2), wide_coordinates)
            fields_per_line = window.coordinates.fields_per_line
            self.assertLess(fields_per_line, 3)
            lines = (3 + fields_per_line - 1) // fields_per_line
            metrics = QtGui.QFontMetrics(window.coordinates.font)
            self.assertGreaterEqual(window.table.rowHeight(0), lines * metrics.height())
            self.assertLess(window.capture_contact.font().pixelSize(), wide_button_font)
            self.assertLess(window.coordinates.font.pixelSize(), wide_coordinate_font)
            self.assertLess(window.position_values[0].font().pixelSize(), wide_result_font)
            last_rect = window.table.visualItemRect(window.table.item(last_row, 2))
            self.assertTrue(window.table.viewport().rect().contains(last_rect))
            window.table.selectRow(1)
            window.table.setFocus()
            coordinates = window.table.item(0, 2).text()
            self.assertEqual(window.table.horizontalHeaderItem(2).text(), '法兰坐标（mm）')
            self.assertEqual(coordinates.split(), [f'{axis}:{value * 1000:.3f}'
                                                   for axis, value in zip('XYZ', first['position_m'])])
            self.assertTrue(window.sample_detail.isHidden())
            window.pose_toggle.click()
            for axis in ('Roll', 'Pitch', 'Yaw'):
                self.assertIn(f'{axis}:', window.sample_detail.text())
            self.assertNotIn('/', window.sample_detail.text())
            self.assertFalse(window.sample_detail.isHidden())
            window.table.setFocus()
            QtTest.QTest.keyClick(window.table, QtCore.Qt.Key_Delete)
            stored = read_session(window.file.path)
            self.assertEqual(stored['samples'], [first, third, *document['samples'][3:]])
            self.assertIsNone(stored['axis_reference_id'])
            self.assertIsNone(window._selected())
            self.assertFalse(window.delete_shortcut.isEnabled())
            self.assertTrue(window.sample_detail.isHidden())
            self.assertFalse(window.delete_button.isEnabled())
            self.assertIn('Delete', window.delete_button.toolTip())
            window.table.selectRow(0)
            window.delete_button.click()
            self.assertEqual(read_session(window.file.path)['samples'], [third, *document['samples'][3:]])
            window.close()

    def test_definition_component_inputs_preserve_units_and_vector_paste(self):
        os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
        from PyQt5 import QtWidgets
        from scripts.tools.tcp_calibration.app import Definition

        application = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        definition = Definition()
        document = new_document('component_input', '分量输入')
        direction = [0.1234567890123, 0.0, 1.0]
        document['position'] = {'mode': 'measured', 'position_m': [0.012, -0.021, 0.172]}
        document['orientation'] = {'mode': 'axes_flange', 'z_direction': direction,
                                   'x_direction': [1.0, 0.0, 0.0]}
        definition.set_document(document)
        self.assertEqual([edit.text() for edit in definition.rows['position_m'][2]], ['12', '-21', '172'])
        for key, caption in (('z_direction', '+Z 方向'), ('x_direction', '+X 方向')):
            label, group, edits = definition.rows[key]
            self.assertEqual(label.text(), caption)
            self.assertFalse(group.isHidden())
            self.assertEqual(len(edits), 3)
        self.assertTrue(definition.rows['orientation_xyzw'][1].isHidden())
        definition.rows['position_m'][2][0].setText('[24，-21，172]')
        definition.update_document(document)
        self.assertEqual(document['position']['position_m'], [0.024, -0.021, 0.172])
        self.assertEqual(document['orientation']['z_direction'], direction)
        self.assertEqual([edit.text() for edit in definition.rows['position_m'][2]], ['24', '-21', '172'])
        definition.close()
        application.processEvents()


if __name__ == '__main__':
    unittest.main()
