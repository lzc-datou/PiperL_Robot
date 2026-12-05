"""Qt gamepad workspace with fixed actions and a shared desktop theme."""
import time
from datetime import datetime
from math import degrees, isfinite, radians
from pathlib import Path
from PyQt5 import QtCore, QtGui, QtWidgets
from scripts.task.servo_tracking.jog_increment import ANGULAR_STEPS, LINEAR_STEPS
from scripts.tools.ui.theme import StatusIndicator, action_icon, apply_theme
from .gamepad_widget import DiagnosticTable, GamepadWidget, MappingCard, ModeButton, SessionStatus
from .core import CARTESIAN_AXES, CONTROL_MODE_LABELS, CONTROL_MODES, REFERENCE_FRAMES, SELECTABLE_AXES, stop_confirmed_for_generation
from .settings import load_tool_config
from .window_scale import NameDialog, WindowScale, confirm_point
from .tcp_dialog import TcpDialog
from .teach_points import TeachPoint, load_points, update_point
from .teach_dialog import TeachDialog
from .workframe_dialog import WorkFrameDialog
from .workframes import load_workframes
from .tcp_profiles import FLANGE_TCP, TCP_PROFILES_PATH, TcpProfile, load_tcp_profiles, save_tcp_profile

HOME_STATES=('HOME_ARMING','HOME_PLANNING','HOMING')
TCP_ACTION_ROLE = QtCore.Qt.UserRole + 1


class NumericReading(QtWidgets.QLabel):
    """Fit signed telemetry to the tile without jumping as values change."""
    def __init__(self, name, widest):
        super().__init__('—', objectName='reading')
        self.setAccessibleName(name + ' 反馈')
        self.setAlignment(QtCore.Qt.AlignCenter)
        self.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Expanding)
        font = QtGui.QFont('DejaVu Sans Mono')
        font.setPixelSize(42)
        self.reference_width = QtGui.QFontMetricsF(font).horizontalAdvance(widest)
        self.reading_size = None

    def resizeEvent(self, event):
        super().resizeEvent(event)
        width = self.contentsRect().width()
        size = max(12, min(72, int(42 * width / self.reference_width), int(self.contentsRect().height() * .75)))
        if size != self.reading_size:
            self.reading_size = size
            self.setStyleSheet(f'font-size: {size}px;')


class SelectorPicker(QtWidgets.QComboBox):
    def __init__(self, standard_text):
        super().__init__()
        self.standard_text = standard_text
        self.setSizePolicy(QtWidgets.QSizePolicy.Fixed, QtWidgets.QSizePolicy.Fixed)

    def sizeHint(self):
        option = QtWidgets.QStyleOptionComboBox()
        self.initStyleOption(option)
        option.rect.setWidth(512)
        style = self.style()
        field = style.subControlRect(style.CC_ComboBox, option, style.SC_ComboBoxEditField, self)
        hint = super().sizeHint()
        hint.setWidth(option.fontMetrics.horizontalAdvance(self.standard_text) + 512 - field.width() + 8)
        return hint

    def minimumSizeHint(self):
        return self.sizeHint()

    def paintEvent(self, event):
        painter = QtWidgets.QStylePainter(self)
        option = QtWidgets.QStyleOptionComboBox()
        self.initStyleOption(option)
        style = self.style()
        label = style.subControlRect(style.CC_ComboBox, option, style.SC_ComboBoxEditField, self)
        option.currentText = option.fontMetrics.elidedText(option.currentText, QtCore.Qt.ElideRight, label.width())
        painter.drawComplexControl(style.CC_ComboBox, option)
        painter.drawControl(style.CE_ComboBoxLabel, option)


class GamepadWindow(WindowScale, QtWidgets.QWidget):
    def __init__(self, mode='demo', input_adapter=None, bridge=None, config=None, device_selector=None,
                 tcp_profiles_file=TCP_PROFILES_PATH):
        super().__init__()
        self.mode, self.input_adapter, self.bridge = mode, input_adapter, bridge
        self.search_text = {'bluetooth': '正在查找蓝牙手柄', 'usb': '正在查找 USB 手柄'}.get(device_selector, '正在查找手柄')
        self.config=load_tool_config() if config is None else config
        self.state='WAITING'; self.last_frame=None; self.close_requested_at=None; self.allow_close=False
        self.close_stop_requested=False
        self.close_stop_generation_required=None
        self.real_fallback_sent=False
        self.fallback_requests = {}
        self.fallback_active = False
        self.reply_error=None
        self.stack_failure = ''
        self.next_diagnostic_update = 0.0
        self.control_mode = 'single_axis'
        self.selected_joint = self.selected_cartesian_axis = 1
        self.reference_frame = 'base'
        self.workframe_name = ''
        self.workframes_file = Path(tcp_profiles_file).with_name('workframes.yaml')
        self.teach_file = Path(tcp_profiles_file).with_name("teach_points.yaml")
        self.teach_dialog = None
        self.workframes = ()
        self.workframe_dialog = None
        self.step_settings = dict(enabled=False, linear_m=.001, angular_rad=radians(1.))
        self.selection_request_pending=False
        self.tcp_profiles_file = Path(tcp_profiles_file)
        self.tcp_file_revision = ()
        self.next_tcp_check = 0.
        self.builtin_tcps = (FLANGE_TCP,)
        self.active_tcp = FLANGE_TCP
        self.saved_tcps, self.listed_tcps = (), ()
        self.tcp_profiles_error = ''
        self.tcp_dialog = None
        if mode != 'input':
            self._load_tcp_profiles()
        if mode == 'demo' and bridge is None:
            self.demo_speed = self.config['default_speed_scale']
        label={'demo':'离线演示 · 不连接机械臂','input':'输入检查 · 不连接机械臂',
               'sim':'仿真 · 不连接实机','real':'实机 · 手动使能'}[mode]
        self.setWindowTitle('PiPER-L · 手柄控制 · '+label)
        screen=QtWidgets.QApplication.primaryScreen()
        available=screen.availableGeometry().size() if screen else QtCore.QSize(1366,768)
        self.initial_size=QtCore.QSize(min(1280,available.width()-32),
                                      min(700 if mode=='input' else 820,available.height()-32))
        self.setMinimumSize(min(600, self.initial_size.width()), min(460, self.initial_size.height()))
        apply_theme(self)
        root = QtWidgets.QVBoxLayout(self)
        root.setContentsMargins(18, 10, 18, 14)
        root.setSpacing(8)
        header = QtWidgets.QHBoxLayout()
        header.addWidget(QtWidgets.QLabel('PIPER-L手柄控制', objectName='title'))
        header.addStretch()
        self.details_button = QtWidgets.QToolButton()
        self.details_button.setText('输入诊断')
        self.details_button.setCheckable(True)
        self.details_button.setToolButtonStyle(QtCore.Qt.ToolButtonTextBesideIcon)
        self.details_button.setArrowType(QtCore.Qt.RightArrow)
        self.details_button.toggled.connect(self._toggle_details)
        header.addWidget(self.details_button)
        self.mode_label = QtWidgets.QLabel({'demo':'○  离线预览', 'input':'输入检查',
                                           'sim':'仿真', 'real':'实机'}[mode], objectName='mode')
        self.mode_label.setProperty('real', mode == 'real')
        header.addWidget(self.mode_label)
        root.addLayout(header)
        rule = QtWidgets.QFrame(objectName='rule')
        rule.setFixedHeight(1)
        root.addWidget(rule)

        bar = QtWidgets.QHBoxLayout()
        self.selection_panel = QtWidgets.QWidget()
        tabs = QtWidgets.QHBoxLayout(self.selection_panel)
        tabs.setContentsMargins(0, 0, 0, 0)
        tabs.setSpacing(4)
        self.mode_buttons = {}
        for key, name in CONTROL_MODE_LABELS.items():
            button = ModeButton(name)
            button.clicked.connect(lambda checked, k=key: self._select_control(k))
            tabs.addWidget(button)
            self.mode_buttons[key] = button
        bar.addWidget(self.selection_panel)
        bar.addStretch(1)
        self.device = StatusIndicator('手柄未连接')
        self.device.setWordWrap(True)
        self.feedback_state = StatusIndicator('等待反馈')
        bar.addWidget(self.device)
        bar.addSpacing(12)
        bar.addWidget(self.feedback_state)
        root.addLayout(bar)

        self.body_scroll = QtWidgets.QScrollArea()
        self.body_scroll.setWidgetResizable(True)
        self.body_scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        content = QtWidgets.QWidget()
        self.body_scroll.setWidget(content)
        body = QtWidgets.QVBoxLayout(content)
        body.setSizeConstraint(QtWidgets.QLayout.SetMinAndMaxSize)
        body.setContentsMargins(1, 1, 1, 1)
        body.setSpacing(10)
        root.addWidget(self.body_scroll, 1)
        self.workspace = QtWidgets.QBoxLayout(QtWidgets.QBoxLayout.LeftToRight)
        self.workspace.setSpacing(12)
        self.work_card = self._build_feedback()
        self.mapping = MappingCard()
        self.workspace.addWidget(self.work_card, 3)
        self.workspace.addWidget(self.mapping, 2)
        body.addLayout(self.workspace, 1)

        self.details_panel = QtWidgets.QFrame(objectName='surface')
        self.details_layout = QtWidgets.QBoxLayout(QtWidgets.QBoxLayout.LeftToRight, self.details_panel)
        self.details_layout.setContentsMargins(14, 10, 14, 10)
        self.pad = GamepadWidget()
        self.pad.setFixedHeight(220)
        self.diag = DiagnosticTable(input_only=mode == 'input')
        self.details_layout.addWidget(self.pad, 1)
        diagnostic_column = QtWidgets.QVBoxLayout()
        diagnostic_column.addWidget(self.diag)
        self.step_controls = QtWidgets.QWidget()
        steps = QtWidgets.QHBoxLayout(self.step_controls)
        steps.setContentsMargins(0, 0, 0, 0)
        steps.addWidget(QtWidgets.QLabel('单轴微调'))
        self.step_group = QtWidgets.QButtonGroup(self)
        for index in range(4):
            button = QtWidgets.QRadioButton()
            self.step_group.addButton(button, index)
            steps.addWidget(button)
        self.step_group.idClicked.connect(self._select_step)
        steps.addStretch()
        diagnostic_column.addWidget(self.step_controls)
        self.details_layout.addLayout(diagnostic_column, 2)
        self.details_panel.hide()
        body.addWidget(self.details_panel)

        self.status_area = SessionStatus()
        self.status = self.status_area.title
        self.hint = self.status_area.hint
        self.controls = self._build_session_strip()
        root.addWidget(self.controls)
        self.stop = QtWidgets.QPushButton('停止 · B', objectName='stop')
        self.stop.setMinimumHeight(60)
        self.stop.setIcon(action_icon('stop'))
        self.stop.setIconSize(QtCore.QSize(25, 25))
        self.stop.clicked.connect(self._stop)
        root.addWidget(self.stop)
        if mode == 'input':
            self.work_card.hide()
            self.mapping.hide()
            self.selection_panel.hide()
            self.feedback_state.hide()
            self.controls.hide()
            self.stop.hide()
            root.addWidget(self.status_area)
            self._set_status('等待连接')
            self.details_button.setChecked(True)
            body.setStretch(0, 0)
            body.setStretch(body.indexOf(self.details_panel), 1)
            self.details_layout.setAlignment(self.pad, QtCore.Qt.AlignTop)
            close = QtWidgets.QPushButton('关闭')
            close.clicked.connect(self.close)
            root.addWidget(close)
        elif mode == 'demo' and not bridge:
            self.device.setText('示例手柄')
            self.feedback_state.setText('示例数据')
            for label, value in zip(self.joint_values, (0, 80.214, -68.755, 17.189, 57.296, 0)):
                label.setText(f'{value:.3f}')
            self._render_demo_pose()
        self._render_selection({})
        self._refresh_controls()
        self.setFocusPolicy(QtCore.Qt.StrongFocus)
        self.setFocus()
        self.resize(self.initial_size)
        self.enable_scaling(1280, 700 if mode == "input" else 820)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(50)

    def _build_feedback(self):
        card = QtWidgets.QFrame(objectName='surface')
        layout = QtWidgets.QVBoxLayout(card)
        layout.setContentsMargins(16, 12, 16, 14)
        heading = QtWidgets.QHBoxLayout()
        self.feedback_title = QtWidgets.QLabel(objectName='sectionTitle')
        self.frame_label = QtWidgets.QLabel(objectName='caption')
        heading.addWidget(self.feedback_title)
        heading.addWidget(self.frame_label)
        heading.addStretch()
        self.record_point = QtWidgets.QPushButton('记录当前点')
        self.point_list = QtWidgets.QPushButton('示教点列表')
        self.record_point.clicked.connect(self._record_point)
        self.point_list.clicked.connect(self._open_points)
        heading.addWidget(self.record_point)
        heading.addWidget(self.point_list)
        self.step_indicator = QtWidgets.QPushButton()
        self.step_indicator.setToolTip('停稳后点击，恢复连续点动')
        self.step_indicator.clicked.connect(lambda: self._select_step(0))
        heading.addWidget(self.step_indicator)
        layout.addLayout(heading)
        self.selector_row = QtWidgets.QWidget()
        selectors = QtWidgets.QHBoxLayout(self.selector_row)
        selectors.setContentsMargins(0, 0, 16, 0)
        selectors.addWidget(QtWidgets.QLabel('末端位姿', objectName='sectionTitle'))
        selectors.addStretch(1)
        selectors.setSpacing(6)
        self.axes_picker = SelectorPicker('基座轴')
        self.axes_picker.setAccessibleName('点动参考轴')
        self.axes_picker.setToolTip('选择平移与旋转的轴向。位姿读数相对基座。')
        self._load_workframes()
        self.axes_picker.setMinimumHeight(34)
        self.axes_picker.activated[int].connect(self._select_reference_frame)
        self.axes_picker.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.axes_picker.setMinimumContentsLength(5)
        self.axes_caption = QtWidgets.QLabel('参考轴')
        self.axes_caption.setBuddy(self.axes_picker)
        selectors.addWidget(self.axes_caption)
        selectors.addWidget(self.axes_picker)
        selectors.addSpacing(42)
        self.tcp_picker = SelectorPicker(FLANGE_TCP.name)
        self.tcp_picker.setAccessibleName('当前 TCP')
        self.tcp_picker.setMinimumContentsLength(12)
        self.tcp_picker.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.tcp_picker.setStyleSheet('QComboBox { min-height: 34px; padding: 0 22px 0 10px; }')
        self.tcp_picker.activated[int].connect(self._select_tcp_item)
        self.tcp_caption = QtWidgets.QLabel('TCP')
        self.tcp_caption.setBuddy(self.tcp_picker)
        selectors.addWidget(self.tcp_caption)
        selectors.addWidget(self.tcp_picker)
        layout.addWidget(self.selector_row)
        self.motion_panel = QtWidgets.QStackedWidget()
        layout.addWidget(self.motion_panel, 1)
        self.joint_panel, self.joint_values, self.joint_buttons = self._build_feedback_page('single_axis')
        self.pose_panel, self.pose_values, _ = self._build_feedback_page('cartesian')
        self.cartesian_axis_panel, self.cartesian_axis_values, self.cartesian_axis_buttons = (
            self._build_feedback_page('cartesian_axis'))
        self.motion_pages = {
            'single_axis': self.joint_panel,
            'cartesian': self.pose_panel,
            'cartesian_axis': self.cartesian_axis_panel,
        }
        self.axis_buttons = {'single_axis': self.joint_buttons, 'cartesian_axis': self.cartesian_axis_buttons}
        return card

    def _build_feedback_page(self, mode):
        page = QtWidgets.QWidget()
        self.motion_panel.addWidget(page)
        grid = QtWidgets.QGridLayout(page)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setSpacing(8)
        buttons, readings = [], []
        selectable = mode in SELECTABLE_AXES
        joint = mode == 'single_axis'
        if not joint:
            grid.addWidget(QtWidgets.QLabel('末端位置（mm）', objectName='caption'), 0, 0, 1, 3)
            grid.addWidget(QtWidgets.QLabel('末端姿态（°）', objectName='caption'), 2, 0, 1, 3)
        for index, name in enumerate(SELECTABLE_AXES.get(mode, CARTESIAN_AXES)):
            if selectable:
                tile = QtWidgets.QPushButton(objectName='jointTile')
                tile.setCheckable(True)
                tile.setAccessibleName(('选择关节 ' if joint else '选择笛卡尔轴 ') + name)
                tile.clicked.connect(lambda checked, n=index+1: self._select_control(mode, n))
                buttons.append(tile)
            else:
                tile = QtWidgets.QFrame(objectName='readout')
            tile.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Expanding)
            tile.setMinimumHeight(82)
            content = QtWidgets.QVBoxLayout(tile)
            content.setContentsMargins(10, 6, 10, 8)
            content.setSpacing(2)
            top = QtWidgets.QHBoxLayout()
            title = QtWidgets.QLabel(name, objectName='axisName')
            top.addWidget(title)
            top.addStretch()
            content.addLayout(top)
            value = NumericReading(name, '-180.000' if joint else '-1000.0')
            content.addWidget(value, 1)
            readings.append(value)
            if selectable:
                labels = [title, value]
                if not joint:
                    unit = QtWidgets.QLabel(' mm' if index < 3 else ' °', objectName='caption')
                    top.insertWidget(1, unit)
                    labels.append(unit)
                mark = QtWidgets.QLabel('✓', objectName='tileMark')
                top.addWidget(mark)
                mark.hide()
                labels.append(mark)
                for label in labels:
                    label.setAttribute(QtCore.Qt.WA_TransparentForMouseEvents)
                tile.toggled.connect(lambda checked, labels=labels: self._mark_selected(checked, labels))
            row = index // 3 if joint else 1 + 2 * (index // 3)
            grid.addWidget(tile, row, index % 3)
            grid.setRowStretch(row, 1)
            grid.setColumnStretch(index % 3, 1)
        return page, readings, buttons

    @staticmethod
    def _mark_selected(checked, labels):
        for label in labels:
            label.setProperty('selected', checked)
            label.style().unpolish(label)
            label.style().polish(label)
        labels[-1].setVisible(checked)

    def _build_session_strip(self):
        strip = QtWidgets.QFrame(objectName='strip')
        layout = QtWidgets.QBoxLayout(QtWidgets.QBoxLayout.LeftToRight, strip)
        self.session_layout = layout
        layout.setContentsMargins(14, 8, 14, 8)
        layout.setSpacing(14)
        speed_row = QtWidgets.QHBoxLayout()
        self.speed_caption = QtWidgets.QLabel('速度比例', objectName='caption')
        self.speed_label = QtWidgets.QLabel(objectName='speedValue')
        speed_row.addWidget(self.speed_caption)
        speed_row.addWidget(self.speed_label)
        self.jog_slider = QtWidgets.QWidget()
        policy = self.jog_slider.sizePolicy()
        policy.setRetainSizeWhenHidden(True)
        self.jog_slider.setSizePolicy(policy)
        slider = QtWidgets.QVBoxLayout(self.jog_slider)
        slider.setContentsMargins(0, 0, 0, 0)
        slider.setSpacing(0)
        self.speed = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.speed.setRange(5, 100)
        self.speed.setSingleStep(5)
        self.speed.setValue(round(self.config['default_speed_scale'] * 100))
        self.speed.setAccessibleName('点动速度比例')
        slider.addWidget(self.speed)
        bounds = QtWidgets.QHBoxLayout()
        bounds.addWidget(QtWidgets.QLabel('5%', objectName='caption'))
        bounds.addStretch()
        bounds.addWidget(QtWidgets.QLabel('100%', objectName='caption'))
        slider.addLayout(bounds)
        speed_row.addWidget(self.jog_slider, 1)
        layout.addLayout(speed_row, 4)
        actions = QtWidgets.QHBoxLayout()
        actions.addWidget(self.status_area, 1)
        self.start = QtWidgets.QPushButton('开始控制', objectName='primary')
        self.end = QtWidgets.QPushButton('结束控制')
        self.recover = QtWidgets.QPushButton('恢复控制', objectName='primary')
        for button, callback in ((self.start, self._start), (self.end, self._end),
                                 (self.recover, self._recover)):
            button.setFixedWidth(124)
            button.setMinimumHeight(44)
            button.clicked.connect(callback)
            actions.addWidget(button)
        layout.addLayout(actions, 5)
        self.speed.valueChanged.connect(self._speed_changed)
        return strip

    def resizeEvent(self, event):
        super().resizeEvent(event)
        width = event.size().width()
        row, column = QtWidgets.QBoxLayout.LeftToRight, QtWidgets.QBoxLayout.TopToBottom
        for button in self.mode_buttons.values():
            button.setFixedWidth(max(112 if width < 690 else 132, button.sizeHint().width()))
        for button in (self.start, self.end, self.recover):
            button.setFixedWidth(max(124, button.sizeHint().width()))
        self.mapping.key.setFixedHeight(self.mapping.key.sizeHint().height() + 4)
        self.diag.verticalHeader().setDefaultSectionSize(max(32, self.diag.fontMetrics().height() + 6))
        self.diag.setColumnWidth(0, max(144, self.diag.fontMetrics().horizontalAdvance('TCP 预测偏差（mm）') + 12))
        self.pad.setFixedHeight(round(220 * max(1, self._body_size / 19)))
        self.workspace.setDirection(column if width < 900 else row)
        self.details_layout.setDirection(column if width < 760 else row)
        self.session_layout.setDirection(column if width < 760 else row)

    def _toggle_details(self, show):
        self.details_panel.setVisible(show)
        self.details_button.setArrowType(QtCore.Qt.DownArrow if show else QtCore.Qt.RightArrow)
        self.layout().activate()
        if show:
            self.next_diagnostic_update = 0.0
            QtCore.QTimer.singleShot(0,lambda:self.body_scroll.ensureWidgetVisible(self.details_panel))

    def _set_status(self, text, tone='normal', hint=''):
        if self.stack_failure and self.close_requested_at is None:
            self.status_area.set_message('后端已退出', self.stack_failure, 'danger')
        else:
            self.status_area.set_message(text, hint, tone)

    def report_stack_exit(self, returncode, log):
        self.stack_failure = f'退出码 {returncode}。请结束控制并检查日志：{log}'
        self._set_status('后端已退出')

    def _refresh_diagnostics(self, frame):
        now = time.monotonic()
        if not self.details_panel.isVisible() or now < self.next_diagnostic_update:
            return
        self.next_diagnostic_update = now + 0.2
        self.pad.set_control(None if self.mode == 'input' else self.control_mode, self.selected_axis_name)
        self.pad.set_frame(frame)
        values = {}
        if frame:
            values.update({
                '摇杆': '  '.join(f'{v:+.3f}' for v in frame['axes']),
                '方向键': '  '.join(str(v) for v in frame['dpad']),
                'LB / B / Y': '   '.join(f'{key}={bool(frame.get(field))}'
                                       for key, field in (('LB', 'lb'), ('B', 'b'), ('Y', 'home'))),
            })
        if self.mode == 'input':
            raw = frame or {}
            device = raw.get('device') or {}
            values.update({'设备': device.get('name'), '连接方式': device.get('connection'), '蓝牙报告来源': device.get('report_source'),
                           '设备路径': device.get('path'),
                           'GUID': raw.get('guid'), '连接代数': raw.get('generation'),
                           '连接失联验证': raw.get('link_verified'),
                           '输入错误': getattr(self.input_adapter, 'error', None)})
        elif self.bridge:
            status, guard = self.bridge.status, self.bridge.guard
            age = status.get('input_age_s')
            progress = status.get('home_hold_progress')
            joints = (status.get('feedback') or {}).get('joints_rad')
            direction_limit = status.get('joint_bound_limited', False)
            if status.get('cartesian_direction_blocked'):
                direction_limit = status.get('cartesian_constraint') or True
            values.update({
                '运行环境': status.get('mode'), '设备': status.get('device_name'),
                '连接方式': frame.get('connection_type') if frame else status.get('connection_type'),
                '设备标识': status.get('device'), '连接代数': status.get('generation'),
                '输入来源': frame.get('source') if frame else None,
                '输入延迟（秒）': f'{age:.3f}' if age is not None and isfinite(age) else None,
                '连接失联验证': status.get('link_verified'), '输入错误': status.get('input_error'),
                '控制状态': status.get('state'), '控制方式': status.get('control_mode'),
                '当前选轴': self.selected_axis_name, '选择版本': status.get('selection_revision'),
                '点动参考轴': REFERENCE_FRAMES.get(self.reference_frame),
                '实测线速度（mm/s）': round(1000*(status['measured_tcp_speed']['linear_m_s']), 2) if status.get('measured_tcp_speed') else None,
                '实测角速度（°/s）': round(degrees(status['measured_tcp_speed']['angular_rad_s']), 2) if status.get('measured_tcp_speed') else None,
                '实测源时间（秒）': (status.get('feedback') or {}).get('source_stamp'),
                '方向受限': direction_limit, 'Guard 状态': guard.get('state'),
                '运动门关闭': guard.get('gate_closed'), '停稳确认': guard.get('stop_confirmed'),
                '回零确认进度': f'{progress:.0%}' if progress is not None and isfinite(progress) else None,
                '关节角（rad）': '  '.join(f'{v:.5f}' if v is not None and isfinite(v) else '—'
                                        for v in joints) if joints else None,
                'Guard 原因': guard.get('reason'), '最近回复': self.bridge.last_reply,
            })
        else:
            values.update({'运行环境': self.mode, '控制状态': self.state,
                           '控制方式': self.control_mode, '当前选轴': self.selected_axis_name})
        self.diag.display(values)

    def _speed_changed(self,value):
        if self.bridge and not self._input_released():
            self._render_selection(self.bridge.status); return
        self._render_speed(value)
        if self.bridge:
            self.bridge.set_speed(value / 100.)
        elif self.mode == 'demo':
            self.demo_speed = value / 100.

    def _render_speed(self,value):
        status=self.bridge.status if self.bridge else {}
        homing = status.get('state') in HOME_STATES
        self.jog_slider.setVisible(not homing)
        if homing:
            returning = status.get('calibration_return', {}).get('state') in ('waiting', 'moving')
            self.speed_caption.setText('回位速度' if returning else '回零速度')
            scale = status.get('calibration_return', {}).get('speed_scale', .1) if returning else .1
            self.speed_label.setText(f'{scale:.0%}')
            self.speed_label.setToolTip('本次回位的规划速度比例。' if returning else '回零使用独立的规划速度比例。')
            return
        limits=status.get('speed_limits',{})
        linear=limits.get('linear_m_s',self.config['linear_speed_max'])*1000*value/100
        angular=degrees(limits.get('angular_rad_s',self.config['angular_speed_max']))*value/100
        joint=degrees(limits.get('joint_rad_s',self.config['joint_speed']))*value/100
        self.speed_caption.setText('速度比例')
        self.speed_label.setText(f'{value}%')
        if self.control_mode == 'single_axis':
            tip = f'{self.selected_axis_name} 软件指令上限 {joint:.1f}°/s。'
        elif self.control_mode == 'cartesian_axis':
            limit = f'{linear:g} mm/s' if self.selected_cartesian_axis <= 3 else f'{angular:.1f}°/s'
            tip = f'{value}% · {self.selected_axis_name} 满杆 {limit}。'
        else:
            tip = f'{value}% · 平移 {linear:g} mm/s，旋转 {angular:.1f}°/s，满杆和方向键采用相同速度。'
        self.speed_label.setToolTip(tip + ' 松开 LB/B/Y 后调节。')

    def _selected_axis_index(self, mode):
        return self.selected_cartesian_axis if mode == 'cartesian_axis' else self.selected_joint

    @property
    def selected_axis_name(self):
        axes = SELECTABLE_AXES.get(self.control_mode)
        return axes[self._selected_axis_index(self.control_mode)-1] if axes else None

    def _render_selection(self,status):
        control_mode=status.get('control_mode',self.control_mode)
        if control_mode in CONTROL_MODES:
            self.control_mode=control_mode
        for key in ('selected_joint', 'selected_cartesian_axis'):
            axis = status.get(key)
            if type(axis) is int and 1 <= axis <= 6:
                setattr(self, key, axis)
        single=self.control_mode=='single_axis'
        for mode,button in self.mode_buttons.items():
            button.setChecked(mode==self.control_mode)
        for mode, buttons in self.axis_buttons.items():
            for index, button in enumerate(buttons, 1):
                button.setChecked(index == self._selected_axis_index(mode))
        self.frame_label.setText('(°)')
        self.selector_row.setVisible(not single)
        self.frame_label.setVisible(single)
        self.reference_frame = status.get('reference_frame', self.reference_frame)
        self.workframe_name = status.get('workframe_name', self.workframe_name)
        frame_key = 'work:' + self.workframe_name if self.reference_frame == 'work' else self.reference_frame
        self.axes_picker.setCurrentIndex(self.axes_picker.findData(frame_key))
        self.step_settings = status.get('step_settings', self.step_settings)
        self._render_step()
        self.axes_caption.setVisible(not single)
        self.tcp_caption.setVisible(not single)
        self.axes_picker.setVisible(not single)
        self.tcp_picker.setVisible(not single)
        if 'active_tcp' in status and 'builtin_tcps' in status:
            self.active_tcp = TcpProfile(**status['active_tcp'])
            self.builtin_tcps = tuple(TcpProfile(**item) for item in status['builtin_tcps'])
        self._render_tcp_picker()
        self.feedback_title.setText('关节角度')
        self.feedback_title.setVisible(single)
        for button in (self.record_point, self.point_list):
            button.setVisible(single and self.mode in ('sim', 'real'))
        axis = self.selected_axis_name if self.control_mode == 'cartesian_axis' else None
        self.mapping.set_mode(self.control_mode in SELECTABLE_AXES, axis)
        self.motion_panel.setCurrentWidget(self.motion_pages[self.control_mode])
        scale=status.get('speed_scale')
        if self.mode == 'demo' and self.bridge is None:
            scale = self.demo_speed
        if scale is not None and not self.speed.isSliderDown():
            self.speed.blockSignals(True); self.speed.setValue(round(float(scale)*100)); self.speed.blockSignals(False)
        self._render_speed(self.speed.value())

    def _select_control(self, control_mode, axis_index=None):
        selected = self._selected_axis_index(control_mode)
        if axis_index is None:
            axis_index = selected
        if control_mode == self.control_mode and axis_index == selected:
            self._render_selection(self.bridge.status if self.bridge else {})
            return
        if self.bridge:
            self.reply_error=None; self.selection_request_pending=True
            future=self.bridge.select_control(control_mode,axis_index,self._selection_reply)
            if future is None: self.selection_request_pending=False
        else:
            self.control_mode = control_mode
            if control_mode == 'cartesian_axis':
                self.selected_cartesian_axis = axis_index
            else:
                self.selected_joint = axis_index
        # Checked buttons always follow the latest backend snapshot.
        self._render_selection(self.bridge.status if self.bridge else {})
        self._refresh_controls()

    def _load_workframes(self):
        self.axes_picker.clear()
        self.axes_picker.addItem('基座轴', 'base')
        self.axes_picker.addItem('工具轴', 'tool')
        try:
            self.workframes = load_workframes(self.workframes_file)
            for frame in self.workframes:
                self.axes_picker.addItem(frame.name + ' · 工件轴', 'work:' + frame.name)
                self.axes_picker.setItemData(self.axes_picker.count()-1, frame.description(), QtCore.Qt.ToolTipRole)
        except (ValueError, OSError) as exc:
            self.reply_error = str(exc)
        self.axes_picker.insertSeparator(self.axes_picker.count())
        self.axes_picker.addItem('定义工件坐标系…', 'new')

    def teach_ready(self):
        status = self.bridge.status if self.bridge else {}
        return (self.mode in ('sim', 'real') and self.close_requested_at is None and
                self.control_mode == 'single_axis' and status.get('state') in ('WAITING', 'ARMED') and
                bool(status.get('selection_ready')) and not self.selection_request_pending and
                time.monotonic() - getattr(self.bridge, 'status_received', 0.) < .35 and
                self._fresh_feedback(status.get('feedback')) and self._input_released(neutral=True))

    def _open_points(self):
        if self.teach_dialog is None:
            self.teach_dialog = TeachDialog(self)
            self.teach_dialog.setAttribute(QtCore.Qt.WA_DeleteOnClose)
            self.teach_dialog.finished.connect(lambda _: setattr(self, 'teach_dialog', None))
        self.teach_dialog.show()
        self.teach_dialog.raise_()

    def _record_point(self):
        if not self.teach_ready():
            return
        try:
            angles = tuple(self.bridge.status['feedback'].get('joints_rad', ()))
            stamp = datetime.now().astimezone().isoformat(timespec='seconds')
            rows = load_points(self.teach_file, self.mode)
            names = {p.name.casefold(): p for p in rows}
            number = 1
            while f'点位 {number:03d}' in names:
                number += 1
            name, ok = NameDialog.prompt(self, '记录当前点', '点位名称', text=f'点位 {number:03d}')
            if not ok:
                return
            point = TeachPoint(name, angles, stamp)
            old = names.get(point.name.casefold())
            if old and not confirm_point(self, '覆盖示教点', f'覆盖“{old.name}”的六轴角度？'):
                return
            update_point(self.teach_file, self.mode, old, point)
            self._open_points()
            self.teach_dialog.reload()
            for index, saved in enumerate(self.teach_dialog.rows):
                if saved == point:
                    self.teach_dialog.table.selectRow(index)
                    break
            self.teach_dialog.notice.setText(f'已保存示教点 {point.name}')
        except (OSError, ValueError) as exc:
            self._reply(False, str(exc))

    def _capture_workpoint(self):
        status = self.bridge.status if self.bridge else {}
        feedback = status.get('feedback') or {}
        if (not status.get('selection_ready') or not self._fresh_feedback(feedback) or
                not self._input_released(neutral=True) or not self.bridge or
                time.monotonic()-getattr(self.bridge, 'status_received', 0.) > .35 or not feedback.get('xyz_m')):
            raise ValueError('需要新鲜反馈。请先停稳、松开 LB 并回中。')
        return status['active_tcp'], feedback['xyz_m']

    def _select_reference_frame(self, index):
        choice = self.axes_picker.itemData(index)
        self._render_selection(self.bridge.status if self.bridge else {})
        if not choice:
            return
        if choice == 'new':
            if self.workframe_dialog is None:
                self.workframe_dialog = WorkFrameDialog(self, self._capture_workpoint, self.workframes_file)
                self.workframe_dialog.finished.connect(self._workframe_closed)
            self.workframe_dialog.show()
            self.workframe_dialog.raise_()
            return
        work = choice.startswith('work:')
        frame, name = ('work', choice[5:]) if work else (choice, '')
        if frame == self.reference_frame and name == self.workframe_name:
            return
        if self.bridge:
            self.selection_request_pending = True
            submit = self.bridge.select_workframe if work else self.bridge.select_reference_frame
            if submit(name if work else frame, self._selection_reply) is None:
                self.selection_request_pending = False
        else:
            self.reference_frame, self.workframe_name = frame, name
        self._render_selection(self.bridge.status if self.bridge else {})
        self._refresh_controls()

    def _workframe_closed(self, _):
        self.workframe_dialog = None
        self._load_workframes()
        self._render_selection(self.bridge.status if self.bridge else {})

    def _render_step(self):
        angular = self.selected_cartesian_axis > 3
        key = 'angular_rad' if angular else 'linear_m'
        choices = ANGULAR_STEPS if angular else LINEAR_STEPS
        self.step_group.button(0).setText('连续')
        for index, value in enumerate(choices, 1):
            label = f'{degrees(value):g}°' if angular else f'{value*1000:g} mm'
            self.step_group.button(index).setText(label)
        selected = (1 + min(range(len(choices)), key=lambda i: abs(choices[i] - self.step_settings[key]))
                    if self.step_settings['enabled'] else 0)
        self.step_group.button(selected).setChecked(True)
        single_axis = self.control_mode == 'cartesian_axis'
        self.step_controls.setVisible(single_axis)
        self.step_indicator.setText('步进 ' + self.step_group.button(selected).text())
        self.step_indicator.setVisible(single_axis and selected != 0)

    def _select_step(self, index):
        choices = ANGULAR_STEPS if self.selected_cartesian_axis > 3 else LINEAR_STEPS
        value = float(choices[index-1]) if index else 0.
        settings = dict(self.step_settings, enabled=bool(value))
        if value:
            settings['angular_rad' if self.selected_cartesian_axis > 3 else 'linear_m'] = value
        if self.bridge:
            self.selection_request_pending = True
            if self.bridge.set_step(**settings, callback=self._selection_reply) is None:
                self.selection_request_pending = False
        else:
            self.step_settings = settings
        self._render_step()
        self._refresh_controls()

    def _selection_reply(self,ok,message):
        self.selection_request_pending=False
        self._reply(ok,message)

    def _load_tcp_profiles(self):
        try:
            self.saved_tcps = load_tcp_profiles(self.tcp_profiles_file)
            self.tcp_profiles_error = ''
        except (OSError, ValueError) as exc:
            self.tcp_profiles_error = str(exc)

    def _refresh_external_tcps(self):
        now = time.monotonic()
        if self.mode == 'input' or now < self.next_tcp_check:
            return
        self.next_tcp_check = now + .4
        try:
            stat = self.tcp_profiles_file.stat()
            revision = (stat.st_dev, stat.st_ino, stat.st_mtime_ns, stat.st_size)
        except FileNotFoundError:
            revision = None
        except OSError as exc:
            self.tcp_profiles_error = str(exc)
            self.tcp_file_revision = ()
            return
        if revision != self.tcp_file_revision:
            self.tcp_file_revision = revision
            self._load_tcp_profiles()
            self._render_tcp_picker()

    def _render_tcp_picker(self):
        profiles = {profile.name: profile for profile in self.builtin_tcps + self.saved_tcps}
        listed_active = profiles.setdefault(self.active_tcp.name, self.active_tcp)
        catalog = tuple(profiles.values())
        if catalog != self.listed_tcps:
            self.tcp_picker.clear()
            for profile in catalog:
                self.tcp_picker.addItem(profile.name, profile.name)
            self.tcp_picker.insertSeparator(self.tcp_picker.count())
            for title, action in (('查看 TCP 参数…', 'view'), ('新建 TCP…', 'create')):
                self.tcp_picker.addItem(title)
                self.tcp_picker.setItemData(self.tcp_picker.count()-1, action, TCP_ACTION_ROLE)
            self.listed_tcps = catalog
        self.tcp_picker.setCurrentIndex(self.tcp_picker.findData(self.active_tcp.name))
        tip = f'当前遥控 TCP · {self.active_tcp.name}'
        if listed_active != self.active_tcp:
            tip += '。参数已更新，停稳后重新选择以应用'
        if self.tcp_profiles_error:
            tip += f'。TCP 列表读取失败：{self.tcp_profiles_error}'
        self.tcp_picker.setToolTip(tip)

    def _select_tcp_item(self, index):
        chosen = self.tcp_picker.itemData(index)
        action = self.tcp_picker.itemData(index, TCP_ACTION_ROLE)
        self._render_tcp_picker()
        item = self.tcp_picker.model().item(index)
        if item is None or not item.isEnabled():
            return
        if action:
            self._show_tcp_dialog(editing=action == 'create')
            return
        profile = next((item for item in self.listed_tcps if item.name == chosen), None)
        if profile is None or profile == self.active_tcp:
            return
        if self.bridge:
            self.reply_error = None
            self.selection_request_pending = True
            if self.bridge.select_tcp(chosen, self._selection_reply) is None:
                self.selection_request_pending = False
        else:
            self.active_tcp = profile
            self._render_demo_pose()
            self._render_tcp_picker()
        self._refresh_controls()

    def _show_tcp_dialog(self, editing=False):
        if self.tcp_dialog is not None:
            self.tcp_dialog.raise_()
            self.tcp_dialog.activateWindow()
            return
        self._load_tcp_profiles()
        self._render_tcp_picker()
        self._refresh_controls()
        self.tcp_dialog = TcpDialog(self, self.listed_tcps, self.active_tcp.name,
                                    save=self._save_tcp if editing else None, read_error=self.tcp_profiles_error)
        self.tcp_dialog.finished.connect(self._tcp_dialog_closed)
        self.tcp_dialog.show()

    def _tcp_dialog_closed(self, _result):
        self.tcp_dialog = None

    def _save_tcp(self, profile):
        self.saved_tcps = save_tcp_profile(profile, self.tcp_profiles_file)
        self.tcp_profiles_error = ''
        self._render_tcp_picker()
        self._refresh_controls()

    def _input_connected(self):
        if not self.bridge: return True
        frame=self.bridge.input
        return bool(frame and frame.get('connected',True) and
                    time.monotonic()-frame.get('received_at',0.)<=self.config['input_timeout_s'])

    def _input_released(self,neutral=False):
        if not self.bridge: return True
        frame=self.bridge.input
        if not self._input_connected() or frame.get('lb') or frame.get('b') or frame.get('home',False):
            return False
        return not neutral or (all(abs(value)<=self.config['deadzone'] for value in frame['axes']) and
                               not any(frame['dpad']))

    def _request(self,name):
        self.reply_error=None
        if self.bridge:
            return self.bridge.request(name,lambda ok,msg:self._reply(ok,msg))
        return None
    def _reply(self,ok,message):
        if not ok and message:
            self.reply_error=(self.bridge.status.get('state','WAITING'), message)
            self._set_status(self.status.text(), self.status.property('tone'), message)

    def _start(self):
        if self.bridge: self._request('start')
        else: self.state='ARMED'; self._set_status('按住 LB 操作')
        self._refresh_controls()
    def _end(self):
        if self.bridge: self._request('end')
        else: self.state='WAITING'; self._set_status('会话已结束')
        self._refresh_controls()
    def _recover(self):
        if self.bridge: self._request('recover')
        else: self.state='ARMED'; self._set_status('按住 LB 操作')
        self._refresh_controls()
    def _stop(self):
        if self.bridge: self._request('stop')
        else: self.state='LOCKED'; self._set_status('已锁定', 'danger', '可点击“恢复控制”。')
        self._refresh_controls()
    def _refresh_controls(self):
        if self.mode == 'input':
            for button in (self.start, self.end, self.recover, self.stop):
                button.setEnabled(False)
            self.speed.setEnabled(False)
            return
        status=self.bridge.status if self.bridge else {}
        state=status.get('state',self.state)
        return_pending = status.get('calibration_return', {}).get('state') in ('waiting', 'moving')
        self.start.setVisible(state=='WAITING')
        self.recover.setVisible(state in ('LOCKED','STOP_UNKNOWN'))
        self.end.setVisible(state not in ('WAITING','LOCKED','STOP_UNKNOWN'))
        self.start.setEnabled(state=='WAITING' and not return_pending and
                              (not self.bridge or (status.get('servo_switched') is True and self._input_connected())))
        self.end.setText('结束控制')
        self.end.setEnabled(state in ('ARMED','ACTIVE','PREPARING','STOPPING','STOP_UNKNOWN')+HOME_STATES)
        stopped = (self.mode == 'demo' and self.bridge is None) or bool(status.get('stop_confirmed'))
        self.recover.setEnabled(state in ('LOCKED','STOP_UNKNOWN') and stopped and self._input_released(neutral=True))
        self.record_point.setEnabled(bool(self.teach_ready()))
        self.speed.setEnabled(not return_pending and state in ('WAITING','ARMED') and self._input_released())
        choose=(state in ('WAITING','ARMED') and self._input_released(neutral=True) and
                (not self.bridge or bool(status.get('selection_ready'))) and not self.selection_request_pending)
        selection_buttons = (*self.mode_buttons.values(), *self.joint_buttons, *self.cartesian_axis_buttons)
        for button in selection_buttons:
            button.setEnabled(choose)
            button.setToolTip('停稳后，松开 LB/B/Y 并让摇杆、方向键回中，再切换模式或选轴。')
        tcp_selectable = choose and (not self.bridge or hasattr(self.bridge, 'select_tcp'))
        step_ready = choose and (not self.bridge or hasattr(self.bridge, 'set_step'))
        self.step_controls.setEnabled(step_ready)
        self.step_indicator.setEnabled(step_ready)
        self.axes_picker.setEnabled(choose and (not self.bridge or hasattr(self.bridge, 'select_reference_frame')))
        for index in range(len(self.listed_tcps)):
            self.tcp_picker.model().item(index).setEnabled(tcp_selectable)
        create_index = self.tcp_picker.findData('create', TCP_ACTION_ROLE)
        if create_index >= 0:
            self.tcp_picker.model().item(create_index).setEnabled(
                state in ('WAITING', 'ARMED') and not self.selection_request_pending)
        self.stop.setEnabled(state!='WAITING' or bool(self.bridge))
        if self.close_requested_at is not None:
            for widget in (self.start,self.end,self.recover,self.speed): widget.setEnabled(False)
            for button in selection_buttons: button.setEnabled(False)
            self.tcp_picker.setEnabled(False)
            self.axes_picker.setEnabled(False)
            self.step_controls.setEnabled(False)
            self.step_indicator.setEnabled(False)

    def _render_pose_values(self, values):
        for index, (readout, tile, value) in enumerate(zip(self.pose_values, self.cartesian_axis_values, values)):
            display_value = value * 1000. if index < 3 else value
            text = f'{display_value:.1f}' if isfinite(display_value) else '—'
            readout.setText(text)
            tile.setText(text)

    def _render_demo_pose(self):
        from scipy.spatial.transform import Rotation
        flange = Rotation.from_euler('xyz', (2.1, -14.3, 35.), degrees=True)
        xyz = flange.apply(self.active_tcp.position_m) + (.2486, -.0324, .3068)
        tcp = flange * Rotation.from_euler('xyz', self.active_tcp.rpy_deg, degrees=True)
        self._render_pose_values((*xyz, *tcp.as_euler('xyz', degrees=True)))

    @staticmethod
    def _fresh_feedback(snapshot):
        if not snapshot:
            return False
        source_age = time.time() - snapshot.get('source_stamp', 0.)
        return -.1 <= source_age <= .25 and 0. <= snapshot.get('age_s', 999.) <= .25

    def _render_feedback(self,status):
        snapshot=status.get('feedback')
        age=max(snapshot.get('age_s',999.), time.time()-snapshot.get('source_stamp',0.)) if snapshot else float('inf')
        if not self._fresh_feedback(snapshot):
            self._render_pose_values((float('nan'),)*6)
            for value in self.joint_values: value.setText('—')
            self.feedback_state.set_online(False)
            self.feedback_state.setToolTip('未收到新鲜反馈')
            self.feedback_state.setText('反馈中断'); return
        xyz=snapshot['xyz_m']; rpy=snapshot['rpy_rad']
        self._render_pose_values((*xyz, *[degrees(v) for v in rpy]))
        joints=snapshot.get('joints_rad',[])
        for index,label in enumerate(self.joint_values):
            value=joints[index] if len(joints)==6 else None
            label.setText(f'{degrees(value):.3f}' if value is not None and isfinite(value) else '—')
        self.feedback_state.set_online(True)
        self.feedback_state.setText('反馈在线')
        self.feedback_state.setToolTip(f'关节反馈距今 {age*1000:.0f} ms。位姿为当前 TCP 相对 base_link 的正运动学结果。')

    def _render_control_status(self, status):
        state=status.get('state','WAITING')
        return_info = status.get('calibration_return', {})
        returning = return_info.get('state') in ('waiting', 'moving')
        action = ('示教点回位' if return_info.get('purpose') == 'teach_return' else '标定回位') if returning else '回零'
        titles={'WAITING':'等待开始','ARMED':'按住 LB 操作','PREPARING':'正在准备',
                'ACTIVE':'控制中','STOPPING':'正在停止','LOCKED':'已锁定','STOP_UNKNOWN':'停稳未知',
                'HOME_ARMING':f'正在确认{action}','HOME_PLANNING':f'正在规划{action}','HOMING':f'{action}中'}
        tone='active' if state in ('ACTIVE','HOMING') else 'danger' if state in ('LOCKED','STOP_UNKNOWN') else 'normal'
        title=titles.get(state,'等待状态'); hint=''
        step = status.get('step') if self.control_mode == 'cartesian_axis' else None
        if step and (status.get('step_settings') or {}).get('enabled'):
            factor, unit = (degrees(1.), '°') if step['rotational'] else (1000., ' mm')
            step_hint = f"已走 {step['progress']*factor:.2f}{unit} · 设定 {step['length']*factor:g}{unit}"
        else:
            step_hint = ''
        if state=='WAITING' and not status.get('servo_switched'):
            title='正在准备'
        elif state=='ARMED':
            if step_hint and status.get('neutral_seen'):
                title, hint = step['status'], step_hint
            if not status.get('neutral_seen'):
                title, hint = '等待回中', status.get('permit_hint') or '松键并让摇杆和方向键回中。'
                if status.get('input_lb'):
                    title, hint = '等待松开 LB', '松开 LB 后可重新点动。'
            last_stop = status.get('last_stop_reason', '')
            if last_stop.startswith('实测 TCP 位置锁定偏差'):
                hint = '上次暂停 · ' + last_stop + ('。' + hint if hint else '')
            if status.get('reason','').startswith(('回零', '已回零', '保持 Y', '请先松开 LB/Y')):
                hint=status['reason']
            if status.get('prepare_rejection'):
                title, tone = '上次点动未获许可', 'warning'
                hint = status['prepare_rejection'] + '。排除原因后，松键回中再按 LB。'
        elif state=='ACTIVE' and step_hint:
            title, hint = step['status'], step_hint
        elif state=='ACTIVE' and (status.get('joint_bound_limited') or status.get('joint_limit_direction')):
            joint = status.get('joint_limit_direction', 0)
            title = f'J{abs(joint)} {"正向" if joint > 0 else "负向"}受限' if joint else '方向受限'
            tone, hint = 'warning', '可直接反向退回。'
        elif state=='ACTIVE' and status.get('cartesian_direction_blocked'):
            title, tone, hint = '笛卡尔方向受限', 'warning', '可直接改推可行方向。'
            if status.get('cartesian_constraint'):
                hint = status['cartesian_constraint'] + '。' + hint
        elif state=='ACTIVE' and status.get('cartesian_constraint') and (status.get('cartesian_speed_fraction', 1.) < .99 or status['cartesian_constraint'] == '腕部奇异，仅执行平移'):
            joint = status.get('speed_limiting_joint', 0)
            title, tone = '点动限速', 'warning'
            hint = (f'J{joint} ' if joint else '') + status['cartesian_constraint']
        elif (state == 'ACTIVE' and
              any(status.get('requested_tcp_velocity', ())[3:])):
            title = '自由旋转'
        elif state=='HOME_ARMING':
            progress=float(status.get('home_hold_progress',0.))
            progress=max(0.,min(1.,progress)) if isfinite(progress) else 0.
            title=f'{action}确认 {progress:.0%}'
        elif state in ('LOCKED','STOP_UNKNOWN','STOPPING'):
            hint=status.get('reason','')
        if returning and state in ('WAITING', 'ARMED'):
            title, hint = f'等待{action}', return_info['message']
        speed = (status.get('measured_tcp_speed') or {}).get('angular_rad_s')
        if state == 'ACTIVE' and speed is not None and title == '自由旋转':
            hint = ' · '.join(filter(None, (hint, f'实测 {degrees(speed):.1f}°/s')))
        if state in ('LOCKED', 'STOP_UNKNOWN'):
            if not status.get('stop_confirmed'):
                recovery = '等待停稳确认。'
            elif not self._input_released(neutral=True):
                recovery = '恢复前请连接手柄，松键并回中。'
            else:
                recovery = '可点击“恢复控制”。'
            hint = recovery + ('锁定原因：' + hint if hint else '')
        if not hint and state == 'WAITING':
            if not self._input_released(neutral=True):
                hint = '切换模式前，确认手柄已连接、松键并回中。'
            elif not status.get('selection_ready'):
                hint = '等待后台确认可切换模式。'
        if state in HOME_STATES:
            hint=(f"回位窗口可取消，B 停止 · 速度 {return_info.get('speed_scale', .1):.0%}" if returning else '保持 Y + LB · 松开取消 · 回零 10%')
        if self.reply_error is not None:
            if self.reply_error[0]==state: hint=self.reply_error[1]
            else: self.reply_error=None
        if self.selection_request_pending:
            hint='正在确认控制选择。'
        self._set_status(title, tone, hint)

    def refresh(self):
        self._refresh_external_tcps()
        diagnostic_frame = None
        if self.teach_dialog is not None:
            self.teach_dialog.refresh()
        if self.bridge:
            self.bridge.spin(); self.bridge.heartbeat()
            status=self.bridge.status; state=status.get('state','WAITING')
            self.state=state; self._render_selection(status)
            guard_lost = (self.mode=='real' and self.bridge.guard_received and
                    time.monotonic()-self.bridge.guard_received>.35 and
                    (self.fallback_active or state in ('ACTIVE','PREPARING','STOPPING')+HOME_STATES or
                     self.bridge.guard.get('state')=='running'))
            if guard_lost:
                self.fallback_active = True
                self.real_fallback_sent = self.bridge.real_stop_fallback(self.fallback_requests)
            elif self.mode == 'real' and self.bridge.guard_received and time.monotonic() - self.bridge.guard_received <= .35:
                self.fallback_requests.clear()
                self.fallback_active = False
                self.real_fallback_sent = False
            self._render_feedback(status)
            frame=self.bridge.input
            if self._input_connected():
                diagnostic_frame = frame
                self.device.set_online(frame['source'] != 'fixture')
                name=frame.get('device_name') or status.get('device_name') or '手柄'
                prefix = '蓝牙已连接 · ' if frame.get('connection_type') == '蓝牙' else '已连接 · '
                self.device.setText('模拟输入 · 非实体手柄' if frame['source']=='fixture' else prefix + name)
                self.device.setToolTip(str(status.get('device') or name))
            else:
                self.device.set_online(False)
                self.device.setText(self.search_text if frame is None and self.mode == 'real' else '手柄未连接或输入中断')
                self.device.setToolTip(status.get('input_error') or '未收到新鲜手柄输入')
            guard=self.bridge.guard
            if self.close_requested_at is not None:
                self._set_status('正在退出', hint='正在停止机械臂，等待停稳确认。')
                if not self.close_stop_requested:
                    future=self._request('shutdown')
                    self.close_stop_requested=future is not None
                stop_confirmed=stop_confirmed_for_generation(
                    guard, self.close_stop_generation_required)
                if stop_confirmed:
                    self.allow_close=True; self.close()
                elif time.monotonic()-self.close_requested_at > 8.:
                    self._set_status('停稳未知','danger')
                    self.allow_close=True; self.close()
            elif guard_lost:
                self._set_status('控制连接中断', 'danger', '已请求停止，等待真实反馈确认停稳。'
                                 if self.real_fallback_sent else '正在请求停止，请检查机械臂状态。')
            else:
                self._render_control_status(status)
        elif self.mode=='input' and self.input_adapter:
            frame=self.input_adapter.latest()
            self.device.set_online(bool(frame))
            if frame:
                self.last_frame = diagnostic_frame = frame
                prefix = '蓝牙已连接 · ' if frame['device'].get('connection') == '蓝牙' else '已连接 · '
                self.device.setText(prefix + frame['device']['name'])
                self.device.setToolTip(frame['device']['path'])
                if self.input_adapter.error:
                    self._set_status('手柄输入提示', 'warning', self.input_adapter.error)
                else:
                    self._set_status('手柄已连接', 'active')
            else:
                self.device.setText('手柄未连接' if self.last_frame else self.search_text)
                self._set_status('等待连接', hint=self.input_adapter.error or '连接并开启手柄，程序会自动识别。')
        self._refresh_diagnostics(diagnostic_frame)
        self._refresh_controls()

    def closeEvent(self,event):
        if self.bridge and not self.allow_close:
            event.ignore()
            if self.close_requested_at is None:
                self.close_requested_at=time.monotonic()
                if self.teach_dialog:
                    self.teach_dialog.cancel()
                status=self.bridge.status
                guard=self.bridge.guard
                guard_generation=int(guard.get('stop_generation',0))
                if status.get('state') in ('STOPPING','STOP_UNKNOWN'):
                    self.close_stop_generation_required=int(
                        status.get('stop_generation_required',guard_generation+1))
                elif status.get('state')=='LOCKED' and guard.get('stop_confirmed'):
                    self.close_stop_generation_required=guard_generation
                else:
                    self.close_stop_generation_required=guard_generation+1
                self._set_status('正在退出', hint='正在停止机械臂，等待停稳确认。')
                self.close_stop_requested=self._request('shutdown') is not None
            return
        self.timer.stop()
        if self.input_adapter: self.input_adapter.stop()
        event.accept()
