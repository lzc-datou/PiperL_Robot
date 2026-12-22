"""Readable CAN connection and preparation panel with a fixed stop action."""
import queue
from pathlib import Path

from PyQt5 import QtCore, QtGui, QtWidgets
from scripts.tools.ui.theme import InstrumentSurface, StatusIndicator, action_icon, apply_theme


# These overrides belong only to the CAN window. The pendant shares the base theme.
PANEL_STYLE = """
QLabel#title { font-size: 34px; }
QLabel#mode, QLabel#indicator, QLabel#caption { font-size: 21px; }
QLabel#portLabel, QComboBox, QComboBox QAbstractItemView, QPushButton#connect { font-size: 24px; }
QLabel#lastEvent { font-size: 36px; }
QLabel#lastEvent[error="true"] { color: #ffb7af; }
QLabel#frames { font: 26px "DejaVu Sans Mono", monospace; color: #bce8db; }
QPushButton#enable, QPushButton#home, QPushButton#reset { font-size: 28px; font-weight: 600; }
QPushButton#stop { font-size: 32px; }
QToolTip { font-size: 18px; }
"""

COMPACT_STYLE = """
QLabel#title { font-size: 28px; }
QLabel#mode, QLabel#indicator, QLabel#caption { font-size: 18px; }
QLabel#portLabel, QComboBox, QComboBox QAbstractItemView, QPushButton#connect { font-size: 20px; }
QLabel#lastEvent { font-size: 28px; }
QLabel#frames { font-size: 21px; }
QPushButton#enable, QPushButton#home, QPushButton#reset { font-size: 24px; min-height: 42px; }
QPushButton#stop { font-size: 27px; min-height: 44px; }
"""


class ArmSketch(QtWidgets.QWidget):
    """Approved PiPER-L model drawing. Its pose is illustrative."""
    def __init__(self):
        super().__init__()
        asset = Path(__file__).resolve().parents[3] / 'outputs/generated_images/control_panel/piper_l_sketch.png'
        self.image = QtGui.QPixmap(str(asset)).copy(124, 28, 754, 835)
        self.setAccessibleName('PiPER-L 本体静态线稿')
        self.setToolTip('PiPER-L 本体 · 静态结构示意')
        self.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Ignored)

    def paintEvent(self, event):
        if self.image.isNull():
            return
        bounds = self.rect().adjusted(8, 7, -8, -7)
        size = self.image.size().scaled(bounds.size(), QtCore.Qt.KeepAspectRatio)
        target = QtCore.QRect(QtCore.QPoint(), size)
        target.moveCenter(bounds.center())
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.SmoothPixmapTransform)
        painter.drawPixmap(target, self.image, self.image.rect())


class Panel(QtWidgets.QWidget):
    def __init__(self, backend, settings=None):
        super().__init__()
        self.backend = backend
        self.settings = settings
        self.port_signature = None
        self.compact = None
        self.setObjectName('panel')
        self.setWindowTitle('PiPER-L · CAN 控制'+(' · 演示' if backend.demo else ''))
        screen = QtWidgets.QApplication.primaryScreen()
        available = screen.availableGeometry() if screen else QtCore.QRect(0, 0, 948, 768)
        width = max(1, min(900, available.width()-48))
        height = max(1, min(720, available.height()-48))
        self.setMinimumSize(min(520, width), min(480, height))
        self.resize(width, height)
        apply_theme(self)
        self.base_style = self.styleSheet() + PANEL_STYLE
        layout = QtWidgets.QVBoxLayout(self)
        header = QtWidgets.QHBoxLayout()
        header.addWidget(QtWidgets.QLabel('PiPER-L    /    CAN 控制', objectName='title'))
        header.addStretch()
        header.addWidget(QtWidgets.QLabel('○  离线预览' if backend.demo else '实机 · SocketCAN', objectName='mode'))
        layout.addLayout(header)
        rule = QtWidgets.QFrame(objectName='rule')
        rule.setFixedHeight(1)
        layout.addWidget(rule)

        self.body_scroll = QtWidgets.QScrollArea()
        self.body_scroll.setWidgetResizable(True)
        self.body_scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        content = QtWidgets.QWidget()
        self.body_scroll.setWidget(content)
        body = QtWidgets.QVBoxLayout(content)
        body.setSizeConstraint(QtWidgets.QLayout.SetMinAndMaxSize)
        body.setContentsMargins(1, 1, 1, 1)
        layout.addWidget(self.body_scroll, 1)

        connection = QtWidgets.QHBoxLayout()
        connection.setSpacing(12)
        connection.addWidget(QtWidgets.QLabel('CAN 端口', objectName='portLabel'))
        self.ports = QtWidgets.QComboBox()
        self.ports.setAccessibleName('CAN 端口')
        self.ports.setMinimumContentsLength(5)
        self.ports.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.ports.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Fixed)
        self.ports.activated.connect(self.select_port)
        self.ports.setMaximumWidth(240)
        connection.addWidget(self.ports, 2)
        self.connection_state = StatusIndicator('待选择')
        self.rate = QtWidgets.QLabel('—', objectName='caption')
        connection.addWidget(self.connection_state)
        connection.addWidget(self.rate)
        connection.addStretch(1)
        self.connect_button = self.button('连接', 'connect', lambda: backend.submit('connect'))
        self.connect_button.setAccessibleName('CAN 连接')
        connection.addWidget(self.connect_button)
        body.addLayout(connection)

        hero = InstrumentSurface()
        hero_layout = QtWidgets.QHBoxLayout(hero)
        hero_layout.setContentsMargins(22, 8, 16, 8)
        hero_layout.setSpacing(10)
        info = QtWidgets.QVBoxLayout()
        info.setSpacing(8)
        info.addStretch()
        self.status = QtWidgets.QLabel('正在检测 CAN 端口', objectName='lastEvent')
        self.status.setWordWrap(True)
        self.frames = QtWidgets.QLabel(objectName='frames')
        self.frames.setAccessibleName('CAN 报文')
        self.frames.hide()
        for label in (self.status, self.frames):
            label.setTextFormat(QtCore.Qt.PlainText)
            label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
            info.addWidget(label)
        self.enable = self.button('机械臂使能', 'enable', lambda: backend.submit('enable'))
        self.enable.setMinimumWidth(204)
        info.addWidget(self.enable, 0, QtCore.Qt.AlignLeft)
        info.addStretch()
        hero_layout.addLayout(info, 6)
        self.art = ArmSketch()
        hero_layout.addWidget(self.art, 5)
        body.addWidget(hero, 1)

        operations = QtWidgets.QHBoxLayout()
        operations.setSpacing(14)
        self.home = self.button('回零', 'home', lambda: backend.submit('home'))
        self.reset = self.button('重置', 'reset', lambda: backend.submit('reset'))
        for button in (self.home, self.reset):
            button.setIcon(action_icon(button.objectName()))
            button.setIconSize(QtCore.QSize(28, 28))
            operations.addWidget(button, 1)
        body.addLayout(operations)
        self.stop = self.button('阻尼急停', 'stop', backend.emergency_stop)
        self.stop.setIcon(action_icon('stop'))
        self.stop.setIconSize(QtCore.QSize(32, 32))
        layout.addWidget(self.stop)
        self.home.setToolTip(f'独立使用时以 {backend.home_speed}% 发送 MoveJ。手柄协同时松开 LB 并回中，按 {min(10, backend.home_speed)}% 规划回零，B 停止。请先确认使能、静止、净空及物理急停。')
        self.enable.setToolTip('先支撑机械臂。手柄协同时松开 LB 并回中，等停稳后点击。仅发送一次六轴使能指令。')
        self.stop.setToolTip('阻尼急停可能随负载移动，不代替物理急停。发送 150#0100000000000000')
        self.reset.setToolTip('无支撑时严禁直接重置。先点「阻尼急停」，等机械臂降下并放稳后再重置。')
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(80)
        self.refresh()

    @staticmethod
    def button(text, name, callback):
        button = QtWidgets.QPushButton(text, objectName=name)
        button.setMinimumHeight(44)
        button.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Fixed)
        button.setCursor(QtCore.Qt.PointingHandCursor)
        button.clicked.connect(callback)
        return button

    def select_port(self, index):
        channel = self.ports.itemData(index)
        self.backend.select(channel)
        if self.settings is not None and channel:
            self.settings.setValue('last_port', channel)
        self.refresh()

    def refresh(self):
        state = self.backend.snapshot()
        signature = (tuple(state['interfaces'].items()), state['channel'])
        if signature != self.port_signature:
            self.port_signature = signature
            self.ports.blockSignals(True)
            self.ports.clear()
            self.ports.addItem('请选择 CAN 端口', None)
            for name, info in state['interfaces'].items():
                up, bitrate, health = info[:3]
                rate = f'{bitrate / 1000000:g} Mbps' if bitrate else '速率未设置'
                index = self.ports.count()
                self.ports.addItem(name, name)
                self.ports.setItemData(index, f'{name} · {"UP" if up else "DOWN"} · {rate} · {health}',
                                       QtCore.Qt.ToolTipRole)
            if state['channel'] and state['channel'] not in state['interfaces']:
                self.ports.addItem(state['channel'] + ' · 不存在', state['channel'])
            self.ports.setCurrentIndex(max(0, self.ports.findData(state['channel'])))
            self.ports.blockSignals(False)
            self.ports.setToolTip(self.ports.currentData(QtCore.Qt.ToolTipRole) or '选择实际 CAN 端口')
        interface = state['interfaces'].get(state['channel'])
        link = '未连接' if state['channel'] else '待选择'
        if interface and not state['connected']:
            link = '未启用' if not interface[0] else (interface[2] or link)
            if link == 'ERROR-ACTIVE':
                link = '未连接'
        self.connection_state.setText('已连接' if state['connected'] else link)
        self.connection_state.set_online(state['connected'])
        bitrate = interface[1] if interface else None
        self.rate.setText(f'{bitrate / 1000000:g} Mbps' if bitrate else '—')
        self.connect_button.setEnabled(state['can_connect'] and not state['connected'] and not state['busy'])
        self.enable.setEnabled(state['connected'] and not state['busy'])
        coordinated = state.get('coordinated', False)
        visual = state.get('visual_owner', False)
        self.enable.setText('视觉协同使能' if visual else '机械臂使能')
        self.home.setText('协同回零' if coordinated and not visual else '回零')
        self.reset.setEnabled(state['connected'] and not state['busy'] and not coordinated)
        self.home.setEnabled(state['connected'] and not state['busy'] and not visual)
        self.stop.setEnabled(state['connected'])
        while True:
            try:
                message = self.backend.events.get_nowait()
            except queue.Empty:
                break
            self.show_message(message)
            print(message, flush=True)

    def show_message(self, message):
        headline, _, frames = message.partition('\n')
        if not headline.endswith(('指令已发送', '指令模拟发送')):
            headline, frames = message, ''
        self.status.setText(headline)
        self.frames.setText(frames)
        self.frames.setVisible(bool(frames))
        error = any(word in headline for word in ('失败', '异常', '超时', 'BUS-OFF', '不存在', '中止', '中断', '未确认', '手柄忙', '先重置'))
        if self.status.property('error') != error:
            self.status.setProperty('error', error)
            self.status.style().unpolish(self.status)
            self.status.style().polish(self.status)
        self.art.setVisible(self.width() >= 650 and not error)

    def fit_layout(self, size):
        compact = size.width() < 720 or size.height() < 620
        if self.compact != compact:
            self.compact = compact
            self.setStyleSheet(self.base_style + (COMPACT_STYLE if compact else ''))
            margins = (12, 6, 12, 8) if compact else (20, 12, 20, 16)
            self.layout().setContentsMargins(*margins)
            self.layout().setSpacing(6 if compact else 10)
            self.body_scroll.widget().layout().setSpacing(8 if compact else 12)
        self.art.setVisible(size.width() >= 650 and not self.status.property('error'))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.fit_layout(event.size())

    def closeEvent(self, event):
        self.timer.stop()
        self.backend.close()
        event.accept()
