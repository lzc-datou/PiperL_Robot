"""PiPER-L desktop TCP calibration workstation."""
from copy import deepcopy
from dataclasses import dataclass
from functools import partial
import json
from math import degrees, dist
from pathlib import Path
import re
import shlex
import sys
import time
from uuid import uuid4

from PyQt5 import QtCore, QtGui, QtWidgets as Qt

from scripts.task.common.pose import rpy_deg_from_quaternion
from scripts.task.common.schema import vector
from scripts.tools.ui.theme import apply_theme
from .feedback import RosFeedback
from .session import (RESULT_ROOT, SessionFile, add_sample, atomic_yaml, calculate, new_document,
                      profile_from_file, read_session, reference_sample, samples_of)


POSITION_MODES = {
    'fixed_point': '固定点标定', 'reference_offset': '从参考点换算', 'measured': '录入外测位置',
}
ORIENTATION_MODES = {
    'axis_moves': '两轴平移', 'flange_axes': '沿用法兰轴', 'quaternion': '录入四元数',
    'rpy': '录入 RPY', 'axes_flange': '输入法兰方向',
    'axes_base': '输入基座方向', 'axis_points': '用两个基准点定 +Z',
}
XYZ = ('X', 'Y', 'Z')
RPY = ('Roll', 'Pitch', 'Yaw')
FIELDS = {
    'position_m': ('法兰下的位置（mm）', XYZ, 1000.0),
    'reference_in_tool_m': ('参考点在工具系中的位置（mm）', XYZ, 1000.0),
    'orientation_xyzw': ('四元数', tuple('xyzw'), 1.0),
    'rpy_deg': ('工具姿态（°）', RPY, 1.0),
    'near_point_m': ('近侧基准点（法兰下，mm）', XYZ, 1000.0),
    'far_point_m': ('远侧基准点（法兰下，mm）', XYZ, 1000.0),
    'z_direction': ('+Z 方向', XYZ, 1.0),
    'x_direction': ('+X 方向', XYZ, 1.0),
}
POSITION_FIELDS = {'measured': ('position_m',), 'reference_offset': ('reference_in_tool_m',)}
DIRECTIONS = ('z_direction', 'x_direction')
ORIENTATION_FIELDS = {
    'quaternion': ('orientation_xyzw',), 'rpy': ('rpy_deg',), 'axes_flange': DIRECTIONS,
    'axes_base': DIRECTIONS, 'axis_points': ('near_point_m', 'far_point_m', 'x_direction'),
}
SAMPLE_LABELS = {
    'fit': '接触点', 'verify': '复核点', 'reference': '方向起点', 'axis_z': '+Z 终点', 'axis_x': '+X 终点',
}
BASE_FONT_PX = 21
MAX_FONT_PX = 42
FONT_SIZE_RULE = re.compile(r'(font-size:\s*)(\d+)px')

CALIBRATION_STYLE = """
QWidget#tcpCalibration, QDialog { background: #f5f7fa; }
QWidget { color: #192331; font-size: 21px; }
QLabel#caption { font-size: 18px; color: #525f71; }
QLabel#title { font-size: 34px; }
QLabel#sectionTitle { font-size: 25px; font-weight: 700; }
QLabel#connectionStatus { color: #525f71; background: #e9edf3; border-radius: 8px;
    padding: 4px 11px; font-size: 18px; font-weight: 600; }
QLabel#connectionStatus[ready="true"] { color: #19654a; background: #eaf6ef; }
QFrame#surface { background: white; border: 1px solid #dce2eb; border-radius: 14px; }
QFrame#measureTile { background: #f4f6fa; border: 0; border-radius: 8px; min-height: 59px; }
QLabel#measureValue { font-size: 25px; font-weight: 600; min-height: 37px; }
QFrame#rule { background: #e1e6ee; }
QTabBar::tab { background: transparent; color: #525f71; padding: 7px 10px;
    margin-right: 20px; border: 0; border-bottom: 3px solid transparent; }
QTabBar::tab:selected { color: #4749b8; font-weight: 600; border-bottom-color: #4749b8; }
QTabBar::tab:hover:!selected { color: #4749b8; }
QPushButton, QComboBox { background: white; border: 1px solid #d6deea; border-radius: 8px;
    padding: 4px 12px; }
QComboBox { padding-right: 27px; }
QPushButton[menu="true"] { padding-right: 27px; }
QPushButton::menu-indicator { subcontrol-position: right center; image: url(@ASSET@/chevron-down.svg);
    right: 9px; width: 13px; height: 13px; }
QPushButton#moreSession::menu-indicator { image: none; width: 0; }
QPushButton:hover, QComboBox:hover { background: #f6f7fd; border-color: #a5afd1; }
QPushButton:focus, QPushButton#primary:focus, QComboBox:focus, QLineEdit:focus { border-color: #7476cf; }
QPushButton#primary { background: #4749b8; border-color: #4749b8; }
QPushButton#primary:hover { background: #3f41a7; border-color: #3f41a7; }
QPushButton#secondary { color: #4749b8; background: #f2f3ff; border-color: #dadef6; }
QPushButton#secondary:hover { background: #e9ebfc; border-color: #b9bfec; }
QPushButton#compactAction { font-size: 18px; min-height: 25px; }
QPushButton:disabled, QPushButton#primary:disabled, QPushButton#secondary:disabled {
    color: #6b7585; background: #f1f3f7; border-color: #e0e5ed; }
QPushButton#textAction { border: 1px solid transparent; color: #4749b8; background: transparent;
    padding-left: 4px; padding-right: 4px; }
QPushButton#textAction:hover, QPushButton#textAction:focus { border-color: #dadef6; background: #f2f3ff; }
QPushButton#textAction:disabled { color: #7b8594; }
QMenu { background: white; border: 1px solid #dce2eb; padding: 4px; }
QMenu::item { padding: 7px 16px; }
QMenu::item:selected { background: #eef0fc; color: #373a91; }
QMenu::item:disabled { color: #7b8594; }
QTableWidget#samples { background: white; border: 0; font-size: 20px;
    selection-background-color: #eef0fc; selection-color: #343886; }
QTableWidget#samples::item { border-bottom: 1px solid #e9edf3; padding: 0 6px; }
QTableWidget#samples::item:selected { background: #eef0fc; color: #343886; }
QHeaderView::section { border: 0; background: #f3f5f9; color: #525f71; padding: 7px 5px;
    font-size: 19px; font-weight: 600; }
QLabel#notice, QLabel#poseDetail { color: #364258; background: #eef2f8; border-radius: 8px;
    padding: 5px 10px; font-size: 18px; }
QLabel#resultMessage { font-size: 18px; color: #525f71; }
QLabel#resultMessage[warning="true"] { color: #854807; }
QLineEdit { background: white; border: 1px solid #d6deea; border-radius: 8px; padding: 6px 8px; }
QToolTip { font-size: 18px; }
"""


@dataclass
class ReturnRequest:
    request_id: int
    sample: dict
    label: str
    future: object
    requested_at: float
    completed_at: float = 0.


def plain_label(text='', name=''):
    label = Qt.QLabel(text, objectName=name)
    label.setTextFormat(QtCore.Qt.PlainText)
    return label


def position_mm(position):
    return ' '.join(f'{axis}:{value * 1000.:.3f}' for axis, value in zip(XYZ, position))


def horizontal_rule():
    line = Qt.QFrame(objectName='rule')
    line.setFixedHeight(1)
    return line


class SampleTable(Qt.QTableWidget):
    def resizeEvent(self, event):
        super().resizeEvent(event)
        rows = self.selectionModel().selectedRows()
        if rows:
            self.scrollTo(rows[0])


class CoordinatesDelegate(Qt.QStyledItemDelegate):
    """Align XYZ within a single column and wrap the group on narrow tables."""
    column = 2

    def __init__(self, table):
        super().__init__(table)
        self.table = table
        self.font = QtGui.QFont('DejaVu Sans Mono')
        self.font.setPixelSize(19)
        self.longest_field = 'X:000.000'
        self.minimum_row_height = 48
        self.line_height = 0
        self.field_width = 1
        self.fields_per_line = len(XYZ)
        table.horizontalHeader().sectionResized.connect(self._resized)

    def set_positions(self, formatted_positions):
        self.longest_field = max(
            (field for position in formatted_positions for field in position.split()),
            key=len, default='X:000.000',
        )
        self._measure_cells()

    def set_scale(self, scale):
        self.font.setPixelSize(round(19 * scale))
        self.minimum_row_height = round(48 * scale)
        for row in range(self.table.rowCount()):
            error_cell = self.table.item(row, 3)
            if error_cell is not None:
                error_cell.setFont(self.font)
        self._measure_cells()
        self.table.viewport().update()

    def _measure_cells(self):
        metrics = QtGui.QFontMetrics(self.font)
        self.line_height = metrics.height() + 2
        self.field_width = metrics.horizontalAdvance(self.longest_field) + 6
        self._resized(self.column, 0, self.table.columnWidth(self.column))

    def _resized(self, column, _old_width, width):
        if column != self.column:
            return
        self.fields_per_line = max(1, min(len(XYZ), width // self.field_width))
        lines = (len(XYZ) + self.fields_per_line - 1) // self.fields_per_line
        height = max(self.minimum_row_height, lines * self.line_height + 12)
        self.table.verticalHeader().setDefaultSectionSize(height)

    def paint(self, painter, option, index):
        option = Qt.QStyleOptionViewItem(option)
        self.initStyleOption(option, index)
        fields = option.text.split()
        option.text = ''
        self.table.style().drawControl(Qt.QStyle.CE_ItemViewItem, option, painter, self.table)

        count = self.fields_per_line
        lines = (len(fields) + count - 1) // count
        slot_width = min(option.rect.width() // count, self.field_width + 42)
        left = option.rect.x() + (option.rect.width() - count * slot_width) // 2
        top = option.rect.y() + (option.rect.height() - lines * self.line_height) // 2
        painter.save()
        painter.setClipRect(option.rect, QtCore.Qt.IntersectClip)
        painter.setFont(self.font)
        selected = bool(option.state & Qt.QStyle.State_Selected)
        painter.setPen(QtGui.QColor('#343886' if selected else '#192331'))
        for i, field in enumerate(fields):
            row, column = divmod(i, count)
            slot = QtCore.QRect(left + column * slot_width, top + row * self.line_height,
                                slot_width, self.line_height)
            painter.drawText(slot, QtCore.Qt.AlignCenter, field)
        painter.restore()


class Definition(Qt.QWidget):
    edited = QtCore.pyqtSignal()

    def __init__(self):
        super().__init__()
        layout = Qt.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(16)
        self.position = Qt.QComboBox()
        self.orientation = Qt.QComboBox()
        self.rows = {}
        self.component_headers = {}
        self.original_components = {}
        self.contact_count = plain_label(name='caption')
        self.reference_hint = plain_label(name='caption')
        self.reference_hint.setWordWrap(True)
        self.reference_number = None
        self.axes_to_recapture = ()
        layout.addWidget(self._card('工具点位置', self.position, POSITION_MODES, POSITION_FIELDS,
                                    self.contact_count))
        layout.addWidget(self._card('工具轴方向', self.orientation, ORIENTATION_MODES, ORIENTATION_FIELDS,
                                    self.reference_hint))
        layout.addStretch()
        self._visibility()

    def _card(self, title, combo, modes, fields, hint):
        card = Qt.QFrame(objectName='surface')
        form = Qt.QGridLayout(card)
        form.setContentsMargins(22, 18, 22, 18)
        form.setHorizontalSpacing(16)
        form.setVerticalSpacing(10)
        form.setColumnStretch(0, 4)
        form.setColumnStretch(1, 6)
        heading = plain_label(title, 'sectionTitle')
        heading.setBuddy(combo)
        form.addWidget(heading, 0, 0)
        for key, label in modes.items():
            combo.addItem(label, key)
        form.addWidget(combo, 0, 1)
        combo.currentIndexChanged.connect(self._mode_changed)

        rule = horizontal_rule()
        form.addWidget(rule, 1, 0, 1, 2)
        captions = [plain_label(name='caption') for _ in range(4)]
        for caption in captions:
            caption.setAlignment(QtCore.Qt.AlignCenter)
        header = self._field_group(captions)
        form.addWidget(header, 2, 1)
        self.component_headers[combo] = rule, header, captions

        field_keys = {key for names in fields.values() for key in names}
        keys = [key for key in FIELDS if key in field_keys]
        for row, key in enumerate(keys, 3):
            name, components, _ = FIELDS[key]
            label = plain_label(name)
            label.setWordWrap(True)
            edits = tuple(Qt.QLineEdit() for _ in components)
            for axis, edit in zip(components, edits):
                edit.setAlignment(QtCore.Qt.AlignCenter)
                edit.setAccessibleName(f'{name} {axis}')
                edit.textEdited.connect(partial(self._component_edited, edit))
            label.setBuddy(edits[0])
            edits[0].editingFinished.connect(partial(self._expand_vector, key))
            group = self._field_group(edits)
            form.addWidget(label, row, 0)
            form.addWidget(group, row, 1)
            self.rows[key] = label, group, edits
        form.addWidget(hint, 3 + len(keys), 0, 1, 2)
        return card

    @staticmethod
    def _field_group(widgets):
        group = Qt.QWidget()
        layout = Qt.QHBoxLayout(group)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)
        for widget in widgets:
            layout.addWidget(widget, 1)
        return group

    def set_sample_context(self, count, reference_number, axes_to_recapture):
        self.contact_count.setText(f'已记录 {count} 个接触点')
        self.reference_number = reference_number
        self.axes_to_recapture = axes_to_recapture
        self._update_reference_hint()

    def _update_reference_hint(self):
        mode = self.orientation.currentData()
        number = self.reference_number
        hint = ''
        if mode == 'axis_moves':
            hint = '请记录或选定两轴平移的起点'
            if number is not None:
                hint = f'从 {number} 号采样点分别沿 +Z 和 +X 平移，保持法兰朝向'
                if self.axes_to_recapture:
                    axes = '、'.join(self.axes_to_recapture)
                    hint += f'。请从这里重新记录 {axes} 终点'
        elif mode == 'axes_base':
            hint = '请记录测得工具轴方向时的法兰姿态'
            if number is not None:
                hint = f'用 {number} 号采样点的法兰姿态把方向从基座换算到法兰'
        self.reference_hint.setText(hint)
        self.reference_hint.setVisible(bool(hint))

    def _visibility(self):
        position, orientation = self.position.currentData(), self.orientation.currentData()
        position_keys = POSITION_FIELDS.get(position, ())
        orientation_keys = ORIENTATION_FIELDS.get(orientation, ())
        for combo, keys in ((self.position, position_keys), (self.orientation, orientation_keys)):
            rule, header, captions = self.component_headers[combo]
            components = FIELDS[keys[0]][1] if keys else ()
            rule.setVisible(bool(components))
            header.setVisible(bool(components))
            for index, caption in enumerate(captions):
                caption.setVisible(index < len(components))
                caption.setText(components[index] if index < len(components) else '')
        for key, (label, group, _) in self.rows.items():
            visible = key in position_keys or key in orientation_keys
            label.setVisible(visible)
            group.setVisible(visible)
        self.contact_count.setVisible(position in ('fixed_point', 'reference_offset'))
        self._update_reference_hint()

    def _mode_changed(self):
        self._visibility()
        self.edited.emit()

    def set_document(self, document):
        self.original_components.clear()
        for _, _, edits in self.rows.values():
            for edit in edits:
                edit.clear()
                edit.setToolTip('')
        for combo, field in ((self.position, 'position'), (self.orientation, 'orientation')):
            blocker = QtCore.QSignalBlocker(combo)
            combo.setCurrentIndex(combo.findData(document[field]['mode']))
            del blocker
        self.update_displayed_components(document)
        self._visibility()

    def _display_components(self, key, values):
        scale = FIELDS[key][2]
        edits = self.rows[key][2]
        digits = 4 if len(edits) == 4 else 6
        for edit, value in zip(edits, values):
            displayed_text = format(value * scale, f'.{digits}g')
            edit.setText(displayed_text)
            edit.setCursorPosition(0)
            edit.setToolTip(str(value * scale))
            self.original_components[edit] = displayed_text, value

    def _forget_component(self, edit):
        self.original_components.pop(edit, None)
        edit.setToolTip('')

    def _component_edited(self, edit, _text):
        self._forget_component(edit)
        self.edited.emit()

    def _expand_vector(self, key):
        edits = self.rows[key][2]
        parts = re.split(r'[,，\s]+', edits[0].text().strip().strip('[]()').strip())
        if len(parts) == len(edits):
            for edit, value in zip(edits, parts):
                edit.setText(value)
                self._forget_component(edit)

    def _values(self, mode, fields):
        result = {'mode': mode}
        for key in fields.get(mode, ()):
            label, components, scale = FIELDS[key]
            self._expand_vector(key)
            values = []
            for axis, edit in zip(components, self.rows[key][2]):
                entered = edit.text().strip()
                shown, original = self.original_components.get(edit, ('', None))
                if original is not None and entered == shown:
                    values.append(original)
                    continue
                try:
                    values.append(float(entered) / scale)
                except ValueError as exc:
                    raise ValueError(f'{label} · {axis} 需要数值') from exc
            result[key] = vector(values, len(components), label)
        return result

    def update_document(self, document):
        document['position'] = self._values(self.position.currentData(), POSITION_FIELDS)
        document['orientation'] = self._values(self.orientation.currentData(), ORIENTATION_FIELDS)

    def update_displayed_components(self, document):
        for config in (document['position'], document['orientation']):
            for key in self.rows.keys() & config.keys():
                self._display_components(key, config[key])


class Window(Qt.QWidget):
    def __init__(self, feedback=None, result_root=RESULT_ROOT):
        super().__init__(objectName='tcpCalibration')
        self.feedback, self.result_root = feedback, Path(result_root)
        self.file, self.document = None, None
        self.pending_return = None
        self.definition_dirty = False
        self.setWindowTitle('PiPER-L 工具坐标系标定')
        available = self.screen().availableGeometry()
        self.setMinimumSize(min(940, available.width()), min(580, available.height()))
        self.resize(min(1600, available.width() - 32), min(960, available.height() - 48))
        apply_theme(self)
        assets = (Path(__file__).resolve().parents[1] / 'ui').as_posix()
        self._base_stylesheet = self.styleSheet() + CALIBRATION_STYLE.replace('@ASSET@', assets)
        self.setStyleSheet(self._base_stylesheet)
        self._layout()
        self._font_px = BASE_FONT_PX
        self._resize_fonts()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._refresh_actions)
        self.timer.start(200)
        self._refresh()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, '_font_px'):
            self._resize_fonts()

    def _resize_fonts(self):
        scale = min(self.width() / 1320, self.height() / 750)
        font_px = max(BASE_FONT_PX, min(MAX_FONT_PX, round(BASE_FONT_PX * scale)))
        if font_px == self._font_px:
            return
        self._font_px = font_px
        scale = font_px / BASE_FONT_PX
        stylesheet = FONT_SIZE_RULE.sub(
            lambda match: f'{match[1]}{round(int(match[2]) * scale)}px', self._base_stylesheet,
        )
        self.setStyleSheet(stylesheet)
        self.result_area.setMinimumWidth(round(364 * scale))
        self.coordinates.set_scale(scale)
        self._display_session_name()

    def _button(self, label, callback, layout, *, name=''):
        button = Qt.QPushButton(label, objectName=name)
        button.clicked.connect(lambda _checked=False: self._attempt(callback))
        layout.addWidget(button)
        return button

    def _menu_button(self, label, layout, *, name=''):
        button = Qt.QPushButton(label, objectName=name)
        button.setProperty('menu', True)
        menu = Qt.QMenu(button)
        button.setMenu(menu)
        layout.addWidget(button)
        return button, menu

    def _menu_action(self, menu, label, callback):
        action = menu.addAction(label)
        action.triggered.connect(lambda _checked=False: self._attempt(callback))
        return action

    def _layout(self):
        main = Qt.QVBoxLayout(self)
        main.setContentsMargins(24, 20, 24, 18)
        main.setSpacing(12)
        header = Qt.QHBoxLayout()
        header.addWidget(plain_label('PiPER-L 工具坐标系标定', 'title'), 1)
        self._button('新建会话', self._new, header)
        self._button('打开会话', self._open, header)
        session_menu, menu = self._menu_button('⋯', header, name='moreSession')
        session_menu.setProperty('menu', False)
        session_menu.setAccessibleName('会话菜单')
        session_menu.setToolTip('会话菜单')
        self._menu_action(menu, '导入工具参数', self._import)
        main.addLayout(header)

        status_line = Qt.QHBoxLayout()
        status_line.setSpacing(12)
        self.tabs = Qt.QTabBar()
        self.tabs.setExpanding(False)
        self.tabs.setDrawBase(False)
        self.tabs.addTab('标定点采样')
        self.tabs.addTab('工具坐标系定义')
        status_line.addWidget(self.tabs)
        status_line.addStretch()
        self.tool_name = plain_label(name='caption')
        status_line.addWidget(self.tool_name)
        self.connection = plain_label(name='connectionStatus')
        status_line.addWidget(self.connection, 0, QtCore.Qt.AlignVCenter)
        navigation = Qt.QVBoxLayout()
        navigation.setSpacing(0)
        navigation.addLayout(status_line)
        navigation.addWidget(horizontal_rule())
        main.addLayout(navigation)

        splitter = Qt.QSplitter(QtCore.Qt.Horizontal)
        splitter.setHandleWidth(16)
        main.addWidget(splitter, 1)
        self.pages = Qt.QStackedWidget()
        self.pages.addWidget(self._sampling_tab())
        self.definition = Definition()
        self.definition.edited.connect(self._changed_definition)
        definition_scroll = Qt.QScrollArea()
        definition_scroll.setWidgetResizable(True)
        definition_scroll.setWidget(self.definition)
        self.pages.addWidget(definition_scroll)
        self.tabs.currentChanged.connect(self.pages.setCurrentIndex)
        splitter.addWidget(self.pages)
        self.result_area = self._result_panel()
        splitter.addWidget(self.result_area)
        splitter.setChildrenCollapsible(False)
        splitter.setStretchFactor(0, 1)
        splitter.setStretchFactor(1, 1)
        splitter.setSizes([1040, 414])
        self.notice = plain_label(name='notice')
        self.notice.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        self.notice.setWordWrap(True)
        self.notice.hide()
        main.addWidget(self.notice)

    def _sampling_tab(self):
        sampling = Qt.QFrame(objectName='surface')
        capture_layout = Qt.QVBoxLayout(sampling)
        capture_layout.setContentsMargins(18, 15, 18, 15)
        capture_layout.setSpacing(10)
        capture_layout.addWidget(plain_label('采样点记录', 'sectionTitle'))

        capture_row = Qt.QHBoxLayout()
        self.capture_contact = self._button('记录接触点', partial(self._capture, 'fit'), capture_row, name='secondary')
        self.verify = self._button('记录复核点', partial(self._capture, 'verify'), capture_row)
        self.verify.setToolTip('用新的接触姿态检查已求出的 TCP')
        self.capture_direction, direction_menu = self._menu_button('记录方向', capture_row)
        self.direction_actions = {
            kind: self._menu_action(direction_menu, label, partial(self._capture, kind))
            for kind, label in (('reference', '记录方向起点'), ('axis_z', '记录 +Z 终点'), ('axis_x', '记录 +X 终点'))
        }
        capture_row.addStretch()
        capture_layout.addLayout(capture_row)

        self.table = SampleTable(0, 4, objectName='samples')
        self.table.setHorizontalHeaderLabels(['编号', '记录类型', '法兰坐标（mm）', '误差（mm）'])
        self.table.setAccessibleName('采样点记录')
        self.table.setSelectionBehavior(Qt.QAbstractItemView.SelectRows)
        self.table.setSelectionMode(Qt.QAbstractItemView.SingleSelection)
        self.table.setEditTriggers(Qt.QAbstractItemView.NoEditTriggers)
        self.table.setShowGrid(False)
        self.table.setTextElideMode(QtCore.Qt.ElideNone)
        self.table.setWordWrap(False)
        self.table.setHorizontalScrollMode(Qt.QAbstractItemView.ScrollPerPixel)
        self.table.setVerticalScrollMode(Qt.QAbstractItemView.ScrollPerItem)
        self.table.verticalHeader().hide()
        header_view = self.table.horizontalHeader()
        header_view.setSectionResizeMode(Qt.QHeaderView.ResizeToContents)
        self.coordinates = CoordinatesDelegate(self.table)
        header_view.setSectionResizeMode(self.coordinates.column, Qt.QHeaderView.Stretch)
        self.table.setItemDelegateForColumn(self.coordinates.column, self.coordinates)
        self.table.horizontalHeaderItem(1).setTextAlignment(QtCore.Qt.AlignLeft | QtCore.Qt.AlignVCenter)
        for col in (2, 3):
            self.table.horizontalHeaderItem(col).setTextAlignment(QtCore.Qt.AlignCenter)
        self.table.itemSelectionChanged.connect(self._selection_changed)
        self.delete_shortcut = Qt.QShortcut(QtGui.QKeySequence(QtCore.Qt.Key_Delete), self.table)
        self.delete_shortcut.setContext(QtCore.Qt.WidgetWithChildrenShortcut)
        self.delete_shortcut.setAutoRepeat(False)
        self.delete_shortcut.activated.connect(lambda: self._attempt(self._remove))

        capture_layout.addWidget(self.table, 1)
        self.sample_detail = plain_label(name='poseDetail')
        self.sample_detail.setWordWrap(True)
        self.sample_detail.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        capture_layout.addWidget(self.sample_detail)
        row = Qt.QHBoxLayout()
        capture_layout.addLayout(row)
        self.return_button = self._button('回到选中点', self._request_return, row, name='secondary')
        self.use_reference = self._button('设为方向起点', self._use_reference, row)
        self.pose_toggle = Qt.QPushButton('查看姿态', objectName='textAction', checkable=True)
        self.pose_toggle.toggled.connect(self._show_sample_pose)
        row.addWidget(self.pose_toggle)
        row.addStretch()
        self.delete_button = self._button('删除', self._remove, row)
        self.delete_button.setToolTip('删除选中采样点。焦点在表格内时可按 Delete')
        self.return_hint = plain_label(name='caption')
        self.return_hint.setWordWrap(True)
        capture_layout.addWidget(self.return_hint)
        return sampling

    def _result_panel(self):
        result_area = Qt.QFrame(objectName='surface')
        result_area.setMinimumWidth(364)
        result_layout = Qt.QVBoxLayout(result_area)
        result_layout.setContentsMargins(18, 18, 18, 18)
        result_layout.setSpacing(12)
        heading = Qt.QHBoxLayout()
        heading.addWidget(plain_label('求解结果', 'sectionTitle'), 1)
        self.details_button = self._button('详情', self._show_result_details, heading, name='compactAction')
        result_layout.addLayout(heading)
        result_layout.addWidget(plain_label('相对法兰 link6', 'caption'))

        scroll = Qt.QScrollArea()
        scroll.setWidgetResizable(True)
        readout_area = Qt.QWidget()
        readouts = Qt.QVBoxLayout(readout_area)
        readouts.setContentsMargins(0, 0, 0, 0)
        readouts.setSpacing(12)
        self.position_values = self._readouts(readouts, '位置（mm）', XYZ)
        self.orientation_values = self._readouts(readouts, '姿态（°）', RPY)
        readouts.addWidget(horizontal_rule())

        metrics = Qt.QHBoxLayout()
        self.fit_rms = self._metric(metrics, '拟合 RMS')
        self.verify_rms = self._metric(metrics, '复核 RMS')
        readouts.addLayout(metrics)
        self.result_message = plain_label(name='resultMessage')
        self.result_message.setWordWrap(True)
        readouts.addWidget(self.result_message)
        readouts.addStretch()
        scroll.setWidget(readout_area)
        result_layout.addWidget(scroll, 1)

        result_layout.addWidget(horizontal_rule())
        self.solve_button = self._button('求解工具坐标系', self.solve, result_layout, name='primary')
        export_row = Qt.QHBoxLayout()
        self.export = self._button('保存 TCP 参数', self._export, export_row)
        export_row.setStretch(0, 1)
        self.export_menu, menu = self._menu_button('更多', export_row)
        self.copy_offset = self._menu_action(menu, '复制 MoveIt 参数', self._copy_offset)
        self.publish = self._menu_action(menu, '添加到手柄 TCP 列表', self._publish)
        result_layout.addLayout(export_row)
        return result_area

    @staticmethod
    def _readouts(layout, title, axes):
        layout.addWidget(plain_label(title, 'caption'))
        row = Qt.QHBoxLayout()
        row.setSpacing(6)
        values = []
        for axis in axes:
            tile = Qt.QFrame(objectName='measureTile')
            tile_layout = Qt.QVBoxLayout(tile)
            tile_layout.setContentsMargins(3, 4, 3, 5)
            tile_layout.setSpacing(0)
            name, value = plain_label(axis, 'caption'), plain_label('—', 'measureValue')
            for label in (name, value):
                label.setAlignment(QtCore.Qt.AlignCenter)
                tile_layout.addWidget(label)
            value.setAccessibleName(f'{title} {axis}')
            values.append(value)
            row.addWidget(tile, 1)
        layout.addLayout(row)
        return values

    @staticmethod
    def _metric(row, label):
        column = Qt.QVBoxLayout()
        column.setSpacing(3)
        column.addWidget(plain_label(label, 'caption'))
        value = plain_label('—', 'measureValue')
        value.setAccessibleName(label)
        column.addWidget(value)
        row.addLayout(column, 1)
        return value

    def _attempt(self, func):
        try:
            func()
        except (ValueError, OSError, KeyError) as exc:
            self._notify(str(exc))

    def _notify(self, message, detail=''):
        self.notice.setText(message)
        self.notice.setToolTip(detail)
        self.notice.setVisible(bool(message))

    def _new_dialog(self, tool_id='', name=''):
        dialog = Qt.QDialog(self)
        dialog.setWindowTitle('建立工具标定会话')
        form = Qt.QFormLayout(dialog)
        tool_name = Qt.QLineEdit(name)
        identifier = Qt.QLineEdit(tool_id)
        identifier.setPlaceholderText('例如 probe_200')
        form.addRow('工具名称', tool_name)
        form.addRow('工具 ID', identifier)
        box = Qt.QDialogButtonBox(Qt.QDialogButtonBox.Ok | Qt.QDialogButtonBox.Cancel)
        box.button(Qt.QDialogButtonBox.Ok).setText('创建会话')
        box.button(Qt.QDialogButtonBox.Cancel).setText('取消')
        box.accepted.connect(dialog.accept)
        box.rejected.connect(dialog.reject)
        form.addRow(box)
        tool_name.setFocus()
        if dialog.exec_() == Qt.QDialog.Accepted:
            return new_document(identifier.text().strip(), tool_name.text())
        return None

    def _activate(self, file, document):
        self._cancel_return()
        if self.file is not None:
            self.file.close()
        self.file, self.document = file, document
        self.definition_dirty = False
        self.definition.set_document(document)
        self.table.clearSelection()
        self._notify('已打开会话', str(file.path))
        self._refresh()

    def _new(self):
        document = self._new_dialog()
        if document is not None:
            self._activate(SessionFile.create(document, self.result_root), document)
            self.tabs.setCurrentIndex(0)

    def open_session(self, path):
        path = Path(path).resolve()
        if self.file is not None and self.file.path == path:
            return
        file = SessionFile(path)
        try:
            document = read_session(file.path)
        except Exception:
            file.close()
            raise
        self._activate(file, document)

    def _open(self):
        path, _ = Qt.QFileDialog.getOpenFileName(self, '打开标定会话', str(self.result_root), 'YAML (*.yaml *.yml)')
        if path:
            self.open_session(path)

    def _import(self):
        path, _ = Qt.QFileDialog.getOpenFileName(self, '导入工具参数', str(self.result_root), 'YAML (*.yaml *.yml)')
        if not path:
            return
        profile = profile_from_file(path)
        document = self._new_dialog(profile.get('tool_id', ''), profile.get('name', '外测工具'))
        if document is None:
            return
        document['position'] = {'mode': 'measured', 'position_m': profile['position_m']}
        document['orientation'] = {'mode': 'quaternion', 'orientation_xyzw': profile['orientation_xyzw']}
        document['imported_from'] = str(Path(path).resolve())
        self._activate(SessionFile.create(document, self.result_root), document)
        self.tabs.setCurrentIndex(1)

    def _changed_definition(self):
        self.definition_dirty = True
        self._display_result()
        self._refresh_actions()

    def _write(self, updated):
        self.file.save(updated)
        self.document = updated
        self._refresh()

    def _capture(self, kind):
        if self.feedback is None:
            raise ValueError('请在在线模式连接实测反馈')
        measurement, source = self.feedback.capture()
        updated = deepcopy(self.document)
        add_sample(updated, kind, measurement, source)
        if kind == 'verify' and self.document['result'] is not None and not self.definition_dirty:
            updated['result'] = calculate(updated)
        self._write(updated)
        self._notify(f'已记录{SAMPLE_LABELS[kind]}', measurement['captured_at'])

    def _selected_row(self):
        rows = self.table.selectionModel().selectedRows()
        return rows[0].row() if rows else None

    def _selected(self):
        index = self._selected_row()
        if self.document is not None and index is not None:
            return self.document['samples'][index]
        return None

    def _selection_changed(self):
        selected = self._selected()
        self.pose_toggle.setEnabled(selected is not None)
        if selected is None:
            self.pose_toggle.setChecked(False)
        self._show_sample_pose(self.pose_toggle.isChecked())
        self._refresh_actions()

    def _show_sample_pose(self, expanded):
        sample = self._selected()
        visible = expanded and sample is not None
        if visible:
            rpy = rpy_deg_from_quaternion(sample['orientation_xyzw'])
            values = '    '.join(f'{axis}:{value:.3f}' for axis, value in zip(RPY, rpy))
            self.sample_detail.setText(f'法兰姿态（°）    {values}')
        self.sample_detail.setVisible(visible)
        self.pose_toggle.setText('收起姿态' if visible else '查看姿态')

    def _use_reference(self):
        sample = self._selected()
        if sample is None or sample['kind'] not in ('fit', 'reference'):
            raise ValueError('请选择一条接触点或方向起点记录')
        updated = deepcopy(self.document)
        updated['axis_reference_id'] = sample['id']
        updated['result'] = None
        self._write(updated)
        self._notify('已设为方向起点')

    def _request_return(self):
        if self.pending_return is not None:
            self._cancel_return()
            self._notify('已请求取消回位')
            self._refresh_actions()
            return
        sample = self._selected()
        if self.feedback is None or sample is None:
            raise ValueError('请在在线模式选中一条记录')
        try:
            goal = vector(sample.get('joints_rad'), 6, '记录点的关节角')
        except ValueError as exc:
            raise ValueError('选中记录缺少有效六轴关节角，请重新采集该点') from exc
        label = f'第 {self._selected_row() + 1} 条记录（{SAMPLE_LABELS[sample["kind"]]}）'
        live = self._return_feedback()
        if list(live['joints_rad']) == goal:
            self._show_return_error(sample, label, live)
            return
        request_id = (uuid4().int >> 64) or 1
        future = self.feedback.request_return(request_id, goal)
        self.pending_return = ReturnRequest(request_id, sample, label, future, time.monotonic())
        self._notify(f'正在提交回位请求 · {label}')
        self._refresh_actions()

    def _cancel_return(self):
        pending, self.pending_return = self.pending_return, None
        if pending is not None:
            self.feedback.cancel_return(pending.request_id)

    def _return_feedback(self):
        sample, source = self.feedback.capture()
        if source != self.document['capture_source']:
            raise ValueError('当前反馈来源或机器人模型与这份会话的采样记录不一致')
        return sample

    def _show_return_error(self, target, label, live):
        joint_error = max(abs(value - goal) for value, goal in zip(live['joints_rad'], target['joints_rad']))
        distance_mm = 1000. * dist(live['position_m'], target['position_m'])
        self._notify(f'已到达{label} · 最大关节偏差 {degrees(joint_error):.3f}°'
                     f' · 法兰位置偏差 {distance_mm:.3f} mm')

    def _poll_return(self, stationary):
        pending = self.pending_return
        if pending is None:
            return
        now = time.monotonic()
        try:
            if pending.future is not None:
                if not pending.future.done():
                    if now-pending.requested_at > 3.:
                        raise ValueError('手柄回位请求超时')
                    return
                response = pending.future.result()
                if not response.success:
                    self.pending_return = None
                    self._notify(response.message)
                    return
                pending.future = None
            status = self.feedback.gamepad_status()
            info = status.get('calibration_return', {})
            if info.get('request_id') != pending.request_id:
                if now-pending.requested_at > 3.:
                    raise ValueError('等待手柄回位状态超时')
                self.feedback.keep_return_alive(pending.request_id)
            elif info.get('state') == 'stopped':
                self.pending_return = None
                self._notify(info['message'])
            elif info.get('state') == 'done':
                pending.completed_at = pending.completed_at or now
                if status.get('state') in ('WAITING', 'ARMED') and status.get('stop_confirmed') and stationary:
                    sample = self._return_feedback()
                    self.pending_return = None
                    self._show_return_error(pending.sample, pending.label, sample)
                elif now-pending.completed_at > 3.:
                    raise ValueError('关节回位结束，等待实测停稳确认超时')
                else:
                    self._notify('已回位，等待实测停稳')
            else:
                if info.get('state') == 'waiting' and now-pending.requested_at > 3.:
                    raise ValueError('Guard 回位准备超时，请停稳后重新点击')
                self.feedback.keep_return_alive(pending.request_id)
                moving_reason = status.get('reason') if info.get('state') == 'moving' else None
                self._notify(f'{pending.label} · {moving_reason or info["message"]}')
        except (ValueError, RuntimeError) as exc:
            self._cancel_return()
            self._notify(str(exc))

    def _remove(self):
        index = self._selected_row()
        if index is None or self.pending_return is not None:
            return
        updated = deepcopy(self.document)
        removed = updated['samples'].pop(index)
        if removed['id'] == updated['axis_reference_id']:
            updated['axis_reference_id'] = None
        updated['result'] = None
        self._write(updated)
        self._notify(f'已删除第 {index + 1} 条记录')

    def solve(self):
        updated = deepcopy(self.document)
        self.definition.update_document(updated)
        updated['result'] = calculate(updated)
        self.file.save(updated)
        self.definition.update_displayed_components(updated)
        self.definition_dirty = False
        self.document = updated
        self._refresh()
        self._notify('求解完成')

    def _result(self):
        if self.document is None or self.document.get('result') is None or self.definition_dirty:
            raise ValueError('请先求解当前会话')
        return self.document['result']

    def _export(self):
        result = self._result()
        destination = self.file.path.with_name('profile.yaml')
        atomic_yaml(destination, result['profile'])
        self._notify('已保存 TCP 参数', str(destination))

    def _copy_offset(self):
        offset = json.dumps(self._result()['tcp_offset'], separators=(',', ':'))
        Qt.QApplication.clipboard().setText(shlex.quote(f'tcp_offset:={offset}'))
        self._notify('已复制 MoveIt 参数')

    def _publish(self):
        try:
            from scripts.tools.gamepad_control.tcp_profiles import (
                TCP_PROFILES_PATH, TcpProfile, TcpProfileExists, save_tcp_profile,
            )
        except ImportError as exc:
            raise ValueError('当前手柄工具缺少 TCP 列表接口，可先保存 TCP 参数') from exc

        profile = self._result()['profile']
        name, accepted = Qt.QInputDialog.getText(self, '添加到手柄', '手柄下拉菜单名称', text=profile['name'])
        if not accepted:
            return
        entry = TcpProfile(name, profile['position_m'], rpy_deg_from_quaternion(profile['orientation_xyzw']))
        try:
            save_tcp_profile(entry, TCP_PROFILES_PATH)
        except TcpProfileExists as conflict:
            name = conflict.existing.name
            prompt = Qt.QMessageBox(Qt.QMessageBox.Question, '覆盖手柄 TCP', f'已有「{name}」',
                                    Qt.QMessageBox.Yes | Qt.QMessageBox.Cancel, self)
            prompt.setTextFormat(QtCore.Qt.PlainText)
            prompt.setInformativeText('用本次结果覆盖？')
            prompt.button(Qt.QMessageBox.Yes).setText('覆盖')
            prompt.button(Qt.QMessageBox.Cancel).setText('取消')
            prompt.setDefaultButton(Qt.QMessageBox.Cancel)
            prompt.setEscapeButton(Qt.QMessageBox.Cancel)
            if prompt.exec_() != Qt.QMessageBox.Yes:
                self._notify('已取消覆盖手柄 TCP')
                return
            save_tcp_profile(entry, TCP_PROFILES_PATH, replace_existing=conflict.existing)
            self._notify(f'已覆盖手柄 TCP · {name}', str(TCP_PROFILES_PATH))
        else:
            self._notify('已添加到手柄 TCP 列表', str(TCP_PROFILES_PATH))

    def _display_result(self):
        result = self.document.get('result') if self.document and not self.definition_dirty else None
        if result:
            profile = result['profile']
            position = tuple(value * 1000.0 for value in profile['position_m'])
            rotation = rpy_deg_from_quaternion(profile['orientation_xyzw'])
        else:
            position = rotation = (None,) * 3
        for labels, values in ((self.position_values, position), (self.orientation_values, rotation)):
            for label, value in zip(labels, values):
                label.setText(f'{value:.3f}' if value is not None else '—')
        for key, label in (('fitting', self.fit_rms), ('verification', self.verify_rms)):
            metric = result.get(key) if result else None
            label.setText(f'{metric["rms_mm"]:.3f} mm' if metric else '—')

        warnings = result['warnings'] if result else []
        if self.definition_dirty:
            message = '定义已修改，请重新求解'
        elif warnings:
            message = '有求解提示，见详情'
        elif self.document is not None and result is None:
            message = '等待求解'
        else:
            message = ''
        self.result_message.setProperty('warning', bool(warnings))
        self.result_message.style().unpolish(self.result_message)
        self.result_message.style().polish(self.result_message)
        self.result_message.setText(message)
        self.result_message.setToolTip('\n'.join(warnings))
        self.result_message.setVisible(bool(message))

    def _show_result_details(self):
        result = self._result()
        profile = result['profile']
        lines = [f'工具点位置  {POSITION_MODES[self.document["position"]["mode"]]}',
                 f'工具轴方向  {ORIENTATION_MODES[profile["orientation_source"]]}']
        fit = result['fitting']
        verification = result['verification']
        if fit:
            lines += ['', f'拟合 RMS  {fit["rms_mm"]:.3f} mm', f'拟合最大误差  {fit["max_mm"]:.3f} mm',
                      f'秩  {fit["rank"]}', f'条件数  {fit["condition_number"]:.2f}']
        lines += ['', f'复核点  {result["verification_samples"]} 个']
        if verification:
            basis = '相对拟合固定点' if verification['basis'] == 'fitted_pivot' else '相对复核均值'
            lines += [f'复核 RMS  {verification["rms_mm"]:.3f} mm',
                      f'复核最大误差  {verification["max_mm"]:.3f} mm', f'误差基准  {basis}']
        if result['warnings']:
            lines += ['', *result['warnings']]

        dialog = Qt.QDialog(self)
        dialog.setWindowTitle('求解详情')
        scale = self._font_px / BASE_FONT_PX
        dialog.resize(round(475 * scale), round(400 * scale))
        layout = Qt.QVBoxLayout(dialog)
        report = Qt.QPlainTextEdit('\n'.join(lines), readOnly=True)
        layout.addWidget(report)
        buttons = Qt.QDialogButtonBox(Qt.QDialogButtonBox.Close)
        buttons.button(Qt.QDialogButtonBox.Close).setText('关闭')
        buttons.rejected.connect(dialog.reject)
        layout.addWidget(buttons)
        dialog.exec_()

    def _refresh(self):
        document = self.document
        rows = document['samples'] if document else ()
        result = document.get('result') if document else None
        errors = {}
        if result:
            for key in ('fitting', 'verification'):
                if result[key]:
                    errors.update(result[key]['per_sample_mm'])
        selected_row = self._selected_row()
        selected_item = self.table.item(selected_row, 0) if selected_row is not None else None
        selected_id = selected_item.data(QtCore.Qt.UserRole) if selected_item is not None else None
        scrollbar = self.table.verticalScrollBar()
        scroll_position = scrollbar.value()
        positions = [position_mm(sample['position_m']) for sample in rows]
        sample_numbers = {sample['id']: number for number, sample in enumerate(rows, 1)}
        reference = reference_sample(document) if document else None
        reference_number = sample_numbers[reference['id']] if reference is not None else None
        axes_to_recapture = []
        blocker = QtCore.QSignalBlocker(self.table)
        self.table.clearSelection()
        self.table.setRowCount(len(rows))
        for index, sample in enumerate(rows):
            kind = sample['kind']
            reference_tip = ''
            if kind in ('axis_z', 'axis_x'):
                start = sample_numbers.get(sample.get('reference_id'))
                reference_tip = f'从 {start} 号采样点出发' if start is not None else '该终点的起点记录已删除'
                if reference_number is not None and start != reference_number:
                    axes_to_recapture.append(SAMPLE_LABELS[kind].split()[0])
            residual = f"{errors[sample['id']]:.3f}" if sample['id'] in errors else '—'
            values = (f'{index + 1}', SAMPLE_LABELS[kind], positions[index], residual)
            for col, value in enumerate(values):
                item = Qt.QTableWidgetItem(value)
                if col != 1:
                    item.setTextAlignment(QtCore.Qt.AlignCenter)
                if col == 0:
                    item.setData(QtCore.Qt.UserRole, sample['id'])
                if col == 1:
                    item.setToolTip(reference_tip)
                elif col == 2:
                    item.setToolTip(value)
                elif col == 3:
                    item.setFont(self.coordinates.font)
                self.table.setItem(index, col, item)
            if sample['id'] == selected_id:
                self.table.selectRow(index)
        self.coordinates.set_positions(positions)
        scrollbar.setValue(scroll_position)
        del blocker
        count = len(samples_of(document, 'fit')) if document else 0
        self.definition.set_sample_context(count, reference_number, axes_to_recapture)
        self._display_session_name()
        self.definition.setEnabled(document is not None)
        self._display_result()
        self._selection_changed()

    def _display_session_name(self):
        name = self.document['name'] if self.document else '未打开会话'
        width = round(220 * self._font_px / BASE_FONT_PX)
        self.tool_name.setText(self.tool_name.fontMetrics().elidedText(name, QtCore.Qt.ElideRight, width))
        self.tool_name.setToolTip(name)

    def _refresh_actions(self):
        if self.feedback is None:
            badge, status, ready = '离线', '离线模式，可打开会话、录入或复算', False
        else:
            status, ready = self.feedback.status()
            badge = '已停稳' if ready else '反馈未就绪'
        if self.connection.text() != badge:
            self.connection.setText(badge)
            self.connection.setProperty('ready', ready)
            self.connection.style().unpolish(self.connection)
            self.connection.style().polish(self.connection)
        if self.connection.toolTip() != status:
            self.connection.setToolTip(status)
            self.connection.setAccessibleDescription(status)
        self._poll_return(ready)
        pending = self.pending_return is not None
        active = self.document is not None and not pending
        selected = self._selected()
        return_blocker = ''
        if not pending:
            if selected is None:
                return_blocker = '先选中一个采样点'
            elif self.feedback is None:
                return_blocker = '在线打开会话后可回位'
            else:
                return_blocker = self.feedback.return_unavailable_reason()
                if not return_blocker and not ready:
                    return_blocker = '等待机械臂实测停稳'
        self.return_button.setText('取消回位' if pending else '回到选中点')
        self.return_button.setEnabled(not return_blocker)
        tip = '取消本次回位' if pending else (return_blocker or '按该点保存的六轴关节角规划回位')
        self.return_button.setToolTip(tip)
        self.return_hint.setText(return_blocker)
        self.return_hint.setVisible(bool(return_blocker and selected is not None and self.feedback is not None))
        capture_ready = active and ready
        for action in (self.capture_contact, self.capture_direction, *self.direction_actions.values()):
            action.setEnabled(capture_ready)
        result = active and bool(self.document.get('result')) and not self.definition_dirty
        self.verify.setEnabled(ready and result)
        self.solve_button.setEnabled(active)
        for action in (self.export, self.export_menu, self.copy_offset, self.publish, self.details_button):
            action.setEnabled(result)
        can_delete = active and selected is not None
        self.delete_button.setEnabled(can_delete)
        self.delete_shortcut.setEnabled(can_delete)
        self.use_reference.setEnabled(active and selected is not None and selected['kind'] in ('fit', 'reference'))

    def closeEvent(self, event):
        self.timer.stop()
        self._cancel_return()
        if self.file is not None:
            self.file.close()
        if self.feedback is not None:
            self.feedback.close()
        super().closeEvent(event)


def run(*, topic=None, offline=False, path=None):
    app = Qt.QApplication(sys.argv[:1])
    app.setFont(QtGui.QFont('Noto Sans CJK SC', 12))
    feedback = None if offline else RosFeedback(topic)
    window = Window(feedback)
    if path is not None:
        window._attempt(lambda: window.open_session(path))
    window.show()
    return app.exec_()
