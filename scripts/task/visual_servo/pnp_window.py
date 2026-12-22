"""Capture-only Qt viewer. The original RGB buffer is never annotated."""
import os
import time

import cv2
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QImage, QPixmap, QKeySequence
from PyQt5.QtWidgets import QApplication, QLabel, QPushButton, QShortcut, QVBoxLayout, QWidget

from scripts.task.common.aruco import aruco_dictionary, corner_detector
from .pnp_capture import STAGES


class CaptureWindow:
    def __init__(self):
        if not os.getenv('DISPLAY') and os.getenv('QT_QPA_PLATFORM') != 'offscreen':
            raise RuntimeError('采集需要本机图形桌面，请在 Ubuntu 桌面终端运行')
        self.app = QApplication.instance() or QApplication(['D405'])
        self.window = QWidget()
        self.window.setWindowTitle('D405  ·  ArUco 彩色采集  ·  仅相机')
        self.window.setStyleSheet('QWidget {background:#111923;color:#eef6ff;font-size:17px;}'
                                  'QPushButton {background:#146952;border-radius:6px;padding:10px;}'
                                  'QPushButton:disabled {background:#334355;}')
        layout = QVBoxLayout(self.window)
        self.title = QLabel('正在连接 D405，等待同步彩色帧…')
        self.title.setStyleSheet('font-size:22px;font-weight:bold;padding:6px;')
        self.image = QLabel()
        self.image.setAlignment(Qt.AlignCenter)
        self.image.setMinimumSize(320, 180)
        self.image.setScaledContents(False)
        self.image.setSizePolicy(13, 13)
        self.status = QLabel('相机固定，只移动码板。请保持完整黑框和白边可见。')
        self.button = QPushButton('开始采集  ·  空格键')
        self.button.setEnabled(False)
        self.button.clicked.connect(self.begin)
        self.button.setFocusPolicy(Qt.NoFocus)
        self.start_key = QShortcut(QKeySequence('Space'), self.window, activated=self.begin)
        self.exit_key = QShortcut(QKeySequence('Esc'), self.window, activated=self.window.close)
        for widget in (self.title, self.image, self.status, self.button):
            layout.addWidget(widget)
        area = self.app.primaryScreen().availableGeometry()
        self.window.resize(min(1100, area.width()-60), min(790, area.height()-80))
        self.window.show()
        self.window.raise_()
        self.window.activateWindow()
        self.app.processEvents()
        self.armed = False
        self.read = corner_detector(aruco_dictionary('DICT_ARUCO_ORIGINAL'))
        self.last = 0.

    def begin(self):
        if self.button.isEnabled():
            self.armed = True
            self.button.setEnabled(False)
            self.button.setText('采集中  ·  Esc 提前结束并保存已有帧')

    def alive(self):
        self.app.processEvents()
        return self.window.isVisible()

    def display(self, rgb, metadata, started, count):
        now = time.monotonic()
        if now-self.last < .045:
            return
        self.last = now
        h, w = rgb.shape[:2]
        view = cv2.resize(rgb, (min(w, 800), round(h*min(1., 800/w))), interpolation=cv2.INTER_AREA)
        hits = self.read(cv2.cvtColor(view, cv2.COLOR_RGB2GRAY))
        for key, uv in hits:
            points = uv.round().astype('int32')
            color = (34, 245, 154) if key == 300 else (255, 175, 38)
            cv2.polylines(view, [points], True, color, 2)
            cv2.putText(view, f'ID {key}', tuple(points[0]), cv2.FONT_HERSHEY_SIMPLEX, .65, color, 2)
        frame = QImage(view.data, view.shape[1], view.shape[0], view.strides[0], QImage.Format_RGB888)
        self.image.setPixmap(QPixmap.fromImage(frame).scaled(self.image.size(), Qt.KeepAspectRatio))
        if started is None:
            self.title.setText('预览中  ·  将码板移到画面中央，准备好后按空格开始')
            self.button.setEnabled(not self.armed)
        else:
            elapsed = now-started
            i = min(int(elapsed/4), len(STAGES)-1)
            self.title.setText(f'{i+1}/5   {STAGES[i]}    本段剩余 {max(0., 4*(i+1)-elapsed):.1f} 秒')
        exposure = metadata.get('actual_exposure')
        timing = f'{float(exposure)/1000:.1f} ms' if exposure is not None else '未知'
        ids = ', '.join(str(k) for k, _ in hits) or '未检出'
        self.status.setText(f'{w} × {h}    曝光 {timing}    预览 ID {ids}    已采集 {count} 帧    Esc 退出')

    def close(self):
        self.window.close()
        self.app.processEvents()
