"""Offscreen five-button UI test; demo mode cannot open a real socket."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import time
import unittest
from unittest.mock import patch
from PyQt5 import QtCore, QtWidgets, QtTest
from scripts.tools.control_panel.app import Panel
from scripts.tools.control_panel.backend import Backend


class PanelUITests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        cls.app.setQuitOnLastWindowClosed(False)

    def until(self,predicate):
        deadline=time.monotonic()+2
        while time.monotonic()<deadline:
            self.app.processEvents()
            if predicate(): return
            time.sleep(0.01)
        self.fail('GUI condition timed out')

    def test_five_buttons_auto_connection_and_direct_actions(self):
        with patch('socket.socket',side_effect=AssertionError('real socket forbidden')):
            backend=Backend('can0', demo=True, home_speed=5)
            panel=Panel(backend)
            panel.show()
            try:
                self.assertFalse(panel.art.image.isNull())
                self.assertTrue(panel.art.image.hasAlphaChannel())
                self.assertEqual(len(panel.findChildren(QtWidgets.QPushButton)),5)
                self.assertEqual(panel.home.text(), '回零')
                self.assertIn('5%', panel.home.toolTip())
                with patch.object(backend, 'snapshot', return_value=dict(backend.snapshot(), connected=True, coordinated=True)):
                    panel.refresh()
                    self.assertEqual(panel.home.text(), '协同回零')
                    self.assertFalse(panel.reset.isEnabled())
                    self.assertTrue(panel.stop.isEnabled())
                self.assertFalse(panel.findChildren(QtWidgets.QTableWidget))
                self.assertFalse(panel.findChildren(QtWidgets.QTabWidget))
                self.until(lambda: panel.reset.isEnabled())
                # Reset is a direct command, including before the first stop.
                for button, name, frames in (
                    (panel.reset, '重置', ['150#0200000000000000']),
                    (panel.enable, '使能', ['471#0702000000000000']),
                    (panel.stop, '阻尼急停', ['150#0100000000000000']),
                    (panel.home, '回零', ['151#0101050000000000', '155#0000000000000000',
                                          '156#0000000000000000', '157#0000000000000000']),
                ):
                    QtTest.QTest.mouseClick(button,QtCore.Qt.LeftButton)
                    self.until(lambda: panel.status.text() == f'{name}指令模拟发送')
                    self.assertTrue(panel.frames.isVisible())
                    self.assertEqual(panel.frames.text().splitlines(), frames)
                    self.until(lambda: not backend.busy)
                    panel.refresh()
                    self.assertEqual(len(panel.findChildren(QtWidgets.QPushButton)),5)
                self.until(lambda: panel.enable.isEnabled() and panel.reset.isEnabled())
                screen = self.app.primaryScreen().availableGeometry()
                self.assertLessEqual(panel.width(), screen.width())
                self.assertLessEqual(panel.height(), screen.height())
                panel.resize(800, 680)
                self.app.processEvents()
                for button in panel.findChildren(QtWidgets.QPushButton):
                    self.assertGreaterEqual(button.height(), 44)
                    rect = QtCore.QRect(button.mapTo(panel, QtCore.QPoint()), button.size())
                    self.assertTrue(panel.rect().contains(rect), (button.text(), rect))
                self.assertFalse(panel.body_scroll.isAncestorOf(panel.stop))
                for width, height in ((900, 720), (720, 640), (752, 552), (520, 480)):
                    with self.subTest(size=(width, height)):
                        panel.resize(width, height)
                        self.app.processEvents()
                        self.assertFalse(panel.body_scroll.verticalScrollBar().isVisible())
                        self.assertGreaterEqual(panel.status.font().pixelSize(), 28)
                        self.assertGreaterEqual(panel.frames.font().pixelSize(), 21)
                        self.assertGreaterEqual(panel.frames.width(), panel.frames.sizeHint().width())
                        self.assertGreaterEqual(panel.frames.height(), panel.frames.sizeHint().height())
                backend.note('发送失败，CAN 端口已被占用')
                panel.refresh()
                self.assertTrue(panel.status.property('error'))
                self.assertFalse(panel.frames.isVisible())
                self.assertEqual(panel.frames.text(), '')
            finally:
                panel.close()
                self.app.processEvents()

    def test_enable_after_stop_shows_reminder_in_place_of_can_frames(self):
        with patch('socket.socket', side_effect=AssertionError('real socket forbidden')):
            backend = Backend('can0', demo=True)
            panel = Panel(backend)
            panel.show()
            try:
                self.until(panel.enable.isEnabled)
                QtTest.QTest.mouseClick(panel.stop, QtCore.Qt.LeftButton)
                self.until(lambda: '150#01' in panel.frames.text())
                QtTest.QTest.mouseClick(panel.enable, QtCore.Qt.LeftButton)
                self.until(lambda: '先重置，再使能' in panel.status.text())
                self.assertIn('放稳', panel.status.text())
                self.assertTrue(panel.status.property('error'))
                self.assertFalse(panel.frames.isVisible())
                self.assertEqual(panel.frames.text(), '')
                self.assertTrue(panel.stop.isEnabled())
                self.assertTrue(panel.reset.isEnabled())
                QtTest.QTest.mouseClick(panel.reset, QtCore.Qt.LeftButton)
                self.until(lambda: '150#02' in panel.frames.text() and panel.enable.isEnabled())
                self.assertFalse(panel.status.property('error'))
                QtTest.QTest.mouseClick(panel.enable, QtCore.Qt.LeftButton)
                self.until(lambda: '471#07' in panel.frames.text())
            finally:
                panel.close()
                self.app.processEvents()

    def test_dropdown_selection_manual_activation_and_saved_preference(self):
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as directory, patch('socket.socket', side_effect=AssertionError('real socket forbidden')):
            settings = QtCore.QSettings(directory+'/panel.ini', QtCore.QSettings.IniFormat)
            backend = Backend(demo=True)
            panel = Panel(backend, settings)
            panel.show()
            try:
                self.until(lambda: panel.ports.count() == 3)
                self.assertIn('10%', panel.home.toolTip())
                self.assertFalse(panel.connect_button.isEnabled())
                self.assertFalse(panel.home.isEnabled())
                index = panel.ports.findData('can1')
                panel.ports.setCurrentIndex(index)
                panel.ports.activated.emit(index)
                self.until(lambda: panel.connect_button.isEnabled())
                self.assertEqual(settings.value('last_port'), 'can1')
                QtTest.QTest.mouseClick(panel.connect_button, QtCore.Qt.LeftButton)
                self.until(lambda: panel.home.isEnabled())
                index = panel.ports.findData('can0')
                panel.ports.setCurrentIndex(index)
                panel.ports.activated.emit(index)
                self.until(lambda: panel.home.isEnabled() and backend.channel == 'can0')
                self.assertEqual(settings.value('last_port'), 'can0')
                self.assertEqual(panel.connection_state.text(), '已连接')
                self.assertEqual(panel.rate.text(), '1 Mbps')
                self.assertFalse(panel.connect_button.isEnabled())
            finally:
                panel.close()
                self.app.processEvents()


if __name__ == '__main__':
    unittest.main()
