from scripts.tools.ui.components import ModeButton, SessionStatus, ValueTable
from PyQt5 import QtCore, QtGui, QtWidgets
from scripts.tools.ui.theme import InstrumentSurface, LineDrawing
from .core import CONTROL_MODE_LABELS


class GamepadWidget(QtWidgets.QWidget):
    """Read-only stick instruments and explicit LB/B/Y button states."""
    def __init__(self, parent=None):
        super().__init__(parent)
        self.frame = None
        self.control_mode = None
        self.selected_axis = None
        self.setMinimumSize(300, 220)

    def set_frame(self, frame):
        self.frame = frame
        self.update()

    def set_control(self, control_mode, axis_name=None):
        self.control_mode, self.selected_axis = control_mode, axis_name
        self.update()

    def paintEvent(self, event):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        palette = self.palette()
        ink, line = palette.color(QtGui.QPalette.Text), palette.color(QtGui.QPalette.Mid)
        accent = palette.color(QtGui.QPalette.Link)
        scale = self.height() / 220
        p.scale(scale, scale)
        width = self.width() / scale
        font = self.font(); font.setPixelSize(18); p.setFont(font)
        axes = self.frame['axes'] if self.frame else (0.,)*4
        mode = CONTROL_MODE_LABELS.get(self.control_mode)
        title = '手柄原始输入'
        if mode:
            title = ' · '.join(filter(None, (mode, self.selected_axis, '原始输入')))
        if self.frame is None:
            title = '等待新鲜输入'
        p.setPen(ink)
        p.drawText(QtCore.QRect(0, 0, int(width), 28), QtCore.Qt.AlignCenter, title)
        for index, name in enumerate(('左摇杆', '右摇杆')):
            x, y = int(width * (.25 if index == 0 else .75)), 91
            p.setPen(QtGui.QPen(line, 1.5))
            p.setBrush(palette.color(QtGui.QPalette.AlternateBase))
            p.drawEllipse(QtCore.QPoint(x,y), 35, 35)
            p.drawLine(x-35,y,x+35,y); p.drawLine(x,y-35,x,y+35)
            ax, ay = axes[index*2:index*2+2]
            p.setPen(QtCore.Qt.NoPen); p.setBrush(accent)
            p.drawEllipse(QtCore.QPointF(x+ax*25,y+ay*25), 7, 7)
            p.setPen(ink)
            p.drawText(QtCore.QRect(x-75,31,150,25),QtCore.Qt.AlignCenter,name)
            values=f'{ax:+.2f}  /  {ay:+.2f}' if self.frame else '—  /  —'
            p.drawText(QtCore.QRect(x-75,132,150,28),QtCore.Qt.AlignCenter,values)
        width = (width-16)/3
        for index, (key, name) in enumerate((('lb','LB'),('b','B'),('home','Y'))):
            down = bool(self.frame and self.frame.get(key, False))
            rect = QtCore.QRectF(index*(width+8),177,width,34)
            color = palette.color(QtGui.QPalette.BrightText) if key == 'b' else accent
            p.setPen(QtCore.Qt.NoPen)
            p.setBrush(color if down else palette.color(QtGui.QPalette.AlternateBase))
            p.drawRoundedRect(rect,5,5)
            p.setPen(palette.color(QtGui.QPalette.HighlightedText) if down else ink)
            state = ('使能' if key == 'lb' else '按下') if down else '松开' if self.frame else '—'
            p.drawText(rect,QtCore.Qt.AlignCenter,f'{name} {state}')
        p.end()


class MappingCard(InstrumentSurface):
    """Mode-specific reference diagram. Live button states remain in diagnostics."""
    _DRAWING = """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 360 198">
      <g stroke-linecap="round" stroke-linejoin="round" stroke-width="2" stroke="#ecf1ed">
        <path fill="#847fec" d="M54 40q3-24 16-26 17-4 44-1l9 10z"/>
        <path fill="#26302d" d="m238 23 8-11q23-2 42 3 15 4 17 26z"/>
        <path fill="#26302d" d="M61 33q27-12 55-10l22 11h83l23-11q33-2 57 10
          19 14 30 49 14 43 18 76 5 31-13 31-14 3-34-18l-26-25q-13-12-32-12H118
          q-19 0-31 12l-28 26q-19 21-33 17-15-2-13-25 2-41 19-86 12-33 29-45z"/>
        <g fill="none"><circle cx="86" cy="65" r="23"/><circle cx="86" cy="65" r="17" stroke="#928dff" stroke-width="3"/>
          <circle cx="231" cy="101" r="21"/><circle cx="231" cy="101" r="15.5" stroke="RIGHT" stroke-width="2.7"/>
          <circle cx="280" cy="44" r="8"/><circle cx="262" cy="61" r="8"/><circle cx="298" cy="61" r="8"/>
          <circle cx="280" cy="79" r="8"/><circle cx="154" cy="66" r="4"/><circle cx="186" cy="66" r="4"/>
        </g>
        <path fill="#7670d7" d="M121 91h12v12h12v12h-12v12h-12v-12h-12v-12h12z"/>
      </g>ARROWS</svg>"""
    _ARROWS = ('<path d="M86 36v-12m-4 4 4-4 4 4M86 95v12m-4-4 4 4 4-4" '
               'fill="none" stroke="#8bdac4" stroke-width="2" stroke-linecap="round"/>'
               '<path d="m124.5 98 2.5-2.5 2.5 2.5 M124.5 120l2.5 2.5 2.5-2.5 '
               'M116 106.5l-2.5 2.5 2.5 2.5 M138 106.5l2.5 2.5-2.5 2.5" '
               'fill="none" stroke="#f4f3ff" stroke-width="1.45" stroke-linecap="round" stroke-linejoin="round"/>')

    @classmethod
    def _svg(cls, single):
        return cls._DRAWING.replace('RIGHT', '#d4dcd7' if single else '#928dff').replace(
            'ARROWS', cls._ARROWS if single else '')

    def __init__(self):
        super().__init__()
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(18, 13, 18, 14)
        layout.setSpacing(8)
        header = QtWidgets.QHBoxLayout()
        self.title = QtWidgets.QLabel('手柄映射', objectName='instrumentTitle')
        header.addWidget(self.title)
        header.addStretch()
        self.permission = QtWidgets.QLabel('按住 LB 使能', objectName='onDark')
        header.addWidget(self.permission)
        layout.addLayout(header)
        self.diagram = LineDrawing(self._svg(True), '手柄按键映射示意')
        self.diagram.setMinimumHeight(122)
        layout.addWidget(self.diagram, 1)
        separator = QtWidgets.QFrame(objectName='mapRule')
        separator.setFixedHeight(1)
        layout.addWidget(separator)
        self.key = QtWidgets.QStackedWidget()
        for entries in (
            (('左摇杆', '上推  正向点动', '下拉  负向点动'),
             ('方向键', '左右  同行选轴', '上下  同列选轴'),
             ('选轴条件', '停稳、松开 LB/B/Y，摇杆回中')),
            (('左摇杆', '上下 移 X', '左右 移 Y'),
             ('右摇杆', '上下 移 Z', '左右 绕 Z'),
             ('方向键', '左右 绕 X', '上下 绕 Y')),
        ):
            page = QtWidgets.QWidget()
            grid = QtWidgets.QGridLayout(page)
            grid.setContentsMargins(1, 0, 1, 0)
            grid.setHorizontalSpacing(10)
            grid.setVerticalSpacing(4)
            for row, fields in enumerate(entries):
                for column, description in enumerate(fields):
                    span = 2 if len(fields) == 2 and column == 1 else 1
                    grid.addWidget(QtWidgets.QLabel(description, objectName='inputKey'), row, column, 1, span)
            self.key.addWidget(page)
        single_grid = self.key.widget(0).layout()
        single_grid.setHorizontalSpacing(12)
        for column, stretch in enumerate((2, 3, 3)):
            single_grid.setColumnStretch(column, stretch)
        layout.addWidget(self.key)
        self.single = None
        self.set_mode(True)

    def showEvent(self, event):
        super().showEvent(event)
        # Measure both legends after the window's stylesheet has reached their labels.
        self.key.setFixedHeight(self.key.sizeHint().height() + 4)

    def set_mode(self, single, axis=None):
        self.permission.setText(f'{axis} · 按住 LB 使能' if axis else '按住 LB 使能')
        if self.single == single:
            return
        self.single = single
        page = self.key.widget(0 if single else 1)
        self.key.setCurrentWidget(page)
        self.diagram.load(self._svg(single).encode())
        self.diagram.renderer().setAspectRatioMode(QtCore.Qt.KeepAspectRatio)


class DiagnosticTable(ValueTable):
    """Fixed-size rows and persistent items keep the reading position stable."""
    def __init__(self, input_only):
        if input_only:
            fields = ('设备', '连接方式', '蓝牙报告来源', '设备路径', 'GUID', '连接代数', '摇杆', '方向键', 'LB / B / Y',
                      '连接失联验证', '输入错误')
        else:
            fields = ('运行环境', '设备', '连接方式', '设备标识', '连接代数', '输入来源', '输入延迟（秒）',
                      '摇杆', '方向键', 'LB / B / Y', '连接失联验证', '输入错误',
                      '控制状态', '控制方式', '点动参考轴', '当前选轴', '选择版本', '方向受限',
                      '预测受限轴', '姿态策略', '预计到余量（秒）', '辅助速度（rad/s）',
                      '预计剩余（mm）', '实测线速度（mm/s）', '实测角速度（°/s）', '实测源时间（秒）',
                      'Guard 状态', '运动门关闭', '停稳确认', '回零确认进度',
                      '关节角（rad）', 'Guard 原因', '最近回复')
        super().__init__(fields, '输入诊断')
