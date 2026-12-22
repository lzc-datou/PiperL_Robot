"""Joint point list and operator-owned, cancellable return request."""
from dataclasses import replace
from datetime import datetime
from math import degrees
import time
from uuid import uuid4

from PyQt5 import QtCore, QtGui, QtWidgets as W
from .window_scale import NameDialog, confirm_point
from .point_editor import PointEditor
from .teach_points import load_points, update_point


class PointNameDelegate(W.QStyledItemDelegate):
    def paint(self, painter, option, index):
        super().paint(painter, option, index)
        if option.state & W.QStyle.State_Selected:
            stripe = QtCore.QRect(option.rect)
            stripe.setWidth(3)
            painter.fillRect(stripe, QtGui.QColor('#4548b9'))


class TeachDialog(W.QDialog):
    STYLE = """
            QLabel, QPushButton, QTableWidget, QHeaderView { font-size: %(body)dpx; }
            QDialog { background: #f5f7fa; }
            QLabel { color: #17263b; }
            QLabel#listTitle { font-size: %(title)dpx; font-weight: bold; }
            QLabel#environment { background: #e2ece7; color: #28644a; border-radius: 6px; padding: 4px 10px; }
            QTableWidget { background: white; color: #17263b; border: 1px solid #d9dfeb;
                border-radius: 7px; selection-background-color: #edeeff; selection-color: #17263b; }
            QTableWidget::item { padding: 0 8px; border-bottom: 1px solid #edf0f5; }
            QHeaderView::section { background: #eaf0f6; color: #58677a; padding: 8px; border: none; }
            QPushButton { padding: 6px 16px; min-height: 28px; background: white; color: #17263b;
                border: 1px solid #cbd3e0; border-radius: 6px; }
            QPushButton#returnAction { background: #4548b9; color: white; }
            QPushButton:disabled, QPushButton#returnAction:disabled { background: #e7eaf0; color: #677383; }
    """

    def __init__(self, window):
        super().__init__(window)
        self.window = window
        self.owner = None
        self.goal = None
        self.setWindowTitle('示教点列表 · ' + ('实机' if window.mode == 'real' else '仿真'))
        self.resize(1060, 420)
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(22, 18, 22, 16)
        layout.setSpacing(12)
        heading = W.QHBoxLayout()
        heading.addWidget(W.QLabel('示教点列表', objectName='listTitle'))
        heading.addWidget(W.QLabel('实机' if window.mode == 'real' else '仿真', objectName='environment'))
        heading.addStretch()
        self.count = W.QLabel()
        heading.addWidget(self.count)
        self.new_button = W.QPushButton('新建示教点')
        self.modify_button = W.QPushButton('修改示教点')
        for button in (self.new_button, self.modify_button):
            button.setAutoDefault(False)
            heading.addWidget(button)
        self.new_button.clicked.connect(lambda: self.open_editor())
        self.modify_button.clicked.connect(lambda: self.open_editor(modify=True))
        layout.addLayout(heading)
        self.table = W.QTableWidget(0, 8)
        self.table.setHorizontalHeaderLabels(['点位名称', *[f'J{i} (°)' for i in range(1, 7)], '记录时间'])
        self.table.setSelectionBehavior(W.QAbstractItemView.SelectRows)
        self.table.setSelectionMode(W.QAbstractItemView.SingleSelection)
        self.table.setEditTriggers(W.QAbstractItemView.NoEditTriggers)
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(W.QHeaderView.Stretch)
        header.setSectionResizeMode(0, W.QHeaderView.Fixed)
        header.setSectionResizeMode(7, W.QHeaderView.Fixed)
        self.table.verticalHeader().hide()
        self.table.setItemDelegateForColumn(0, PointNameDelegate(self.table))
        for column in range(8):
            align = QtCore.Qt.AlignRight if column else QtCore.Qt.AlignLeft
            if column == 7:
                align = QtCore.Qt.AlignHCenter
            self.table.horizontalHeaderItem(column).setTextAlignment(QtCore.Qt.AlignVCenter | align)
        self.table.setShowGrid(False)
        layout.addWidget(self.table)
        row = W.QHBoxLayout()
        layout.addLayout(row)
        self.buttons = []
        for text, fn in [('重命名', self.rename), ('删除', self.remove),
                         ('回到选中点', self.start_return), ('取消回位', self.cancel)]:
            if text == '回到选中点':
                row.addStretch()
                self.speed_label = W.QLabel()
                row.addWidget(self.speed_label)
            button = W.QPushButton(text)
            if text in ('回到选中点', '取消回位'):
                button.setObjectName('returnAction')
                button.setMinimumWidth(150)
            button.setAutoDefault(False)
            button.clicked.connect(fn)
            row.addWidget(button)
            self.buttons.append(button)
        self.notice = W.QLabel()
        layout.addWidget(self.notice)
        self.table.cellDoubleClicked.connect(lambda *_: self.open_editor(modify=True))
        self.table.itemSelectionChanged.connect(self.refresh)
        self.body_px = None
        self._scale_text()
        self.reload()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._scale_text()

    def _scale_text(self):
        # Width limits the eight columns; height leaves room for the action row.
        scale = min(self.width() / 1060, (self.height() / 420) ** 0.5)
        size = max(18, min(34, round(22 * scale)))
        if size == self.body_px:
            return
        self.body_px = size
        self.setStyleSheet(self.STYLE % {'body': size, 'title': round(size * 1.4)})
        self.table.ensurePolished()
        metrics = self.table.fontMetrics()
        header = self.table.horizontalHeader()
        header.setMinimumSectionSize(metrics.horizontalAdvance('-180.000') + 18)
        header.resizeSection(0, metrics.horizontalAdvance('点位名称') + 58)
        header.resizeSection(7, metrics.horizontalAdvance('0000-00-00 00:00:00') + 28)
        self.table.verticalHeader().setDefaultSectionSize(metrics.height() + 16)

    def reload(self):
        try:
            self.rows = load_points(self.window.teach_file, self.window.mode)
        except (OSError, ValueError) as exc:
            self.rows = []
            self.notice.setText(str(exc))
        self.count.setText(f'{len(self.rows)} 个点位')
        self.table.setRowCount(len(self.rows))
        for i, point in enumerate(self.rows):
            try:
                stamp = datetime.fromisoformat(point.recorded_at).strftime('%Y-%m-%d %H:%M:%S')
            except ValueError:
                stamp = point.recorded_at
            values = [point.name, *[f'{degrees(v):.3f}' for v in point.joints_rad], stamp]
            for j, value in enumerate(values):
                item = W.QTableWidgetItem(value)
                item.setToolTip(point.recorded_at if j == 7 else value)
                if j == 7:
                    item.setTextAlignment(QtCore.Qt.AlignCenter)
                elif j:
                    item.setTextAlignment(QtCore.Qt.AlignVCenter | QtCore.Qt.AlignRight)
                self.table.setItem(i, j, item)
        self.refresh()

    def edit(self, old, new):
        try:
            update_point(self.window.teach_file, self.window.mode, old, new)
        except (ValueError, OSError) as exc:
            self.notice.setText(str(exc))
        self.reload()

    def open_editor(self, modify=False):
        row = self.table.currentRow()
        if self.owner or (modify and row not in range(len(self.rows))):
            return
        editor = PointEditor(self, self.rows[row] if modify else None)
        try:
            if editor.exec_() == W.QDialog.Accepted:
                self.reload()
                for index, point in enumerate(self.rows):
                    if point == editor.saved:
                        self.table.selectRow(index)
                        self.notice.setText(f'已保存示教点 {point.name}，未发起回位')
                        break
        finally:
            editor.deleteLater()

    def rename(self):
        point = self.rows[self.table.currentRow()]
        name, ok = NameDialog.prompt(self, '重命名', '点位名称', text=point.name)
        if ok:
            try:
                self.edit(point, replace(point, name=name))
            except ValueError as exc:
                self.notice.setText(str(exc))

    def remove(self):
        point = self.rows[self.table.currentRow()]
        if confirm_point(self, '删除示教点', f'删除“{point.name}”？'):
            self.edit(point, None)

    def start_return(self):
        if self.owner or not self.window.teach_ready():
            return
        self.goal = self.rows[self.table.currentRow()]
        owner = self.owner = uuid4().int >> 64 or 1
        scale = self.window.speed.value() / 100.
        self.return_scale = scale
        self.started = time.monotonic()
        self.accepted = False
        self.notice.setText(f'正在请求回到 {self.goal.name} · {scale:.0%}')
        def reply(ok, message):
            if self.owner == owner:
                self.accepted = ok
                if not ok:
                    self.owner = None
                self.notice.setText(message)
        self.window.bridge.teach_return(owner, self.goal.joints_rad, scale, reply)
        self.refresh()

    def cancel(self):
        owner, self.owner = self.owner, None
        if owner:
            self.window.bridge.cancel_teach_return(owner)
            self.notice.setText('已撤销回位许可，等待停稳')

    def done(self, result):
        self.cancel()
        super().done(result)

    def refresh(self):
        bridge = self.window.bridge
        if self.owner:
            info = bridge.status.get('calibration_return', {})
            fresh = time.monotonic() - getattr(bridge, 'status_received', 0.) < .35
            if fresh and info.get('request_id') == self.owner:
                state = info.get('state')
                self.notice.setText(info['message'])
                if state in ('done', 'stopped'):
                    self.owner = None
                elif self.accepted:
                    bridge.keep_teach_alive(self.owner)
                    self.notice.setText(f"{self.goal.name} · {info['speed_scale']:.0%} · {bridge.status.get('reason', '')}")
            elif time.monotonic() - self.started > 1.:
                self.cancel()
                self.notice.setText('未收到当前回位状态，已撤销许可')
        selected = self.table.currentRow() in range(len(self.rows))
        self.new_button.setEnabled(not self.owner)
        self.modify_button.setEnabled(selected and not self.owner)
        for b in self.buttons[:2]:
            b.setEnabled(selected and not self.owner)
        self.buttons[2].setEnabled(selected and not self.owner and self.window.teach_ready())
        self.buttons[2].setVisible(not self.owner)
        self.buttons[3].setVisible(bool(self.owner))
        scale = self.return_scale if self.owner else self.window.speed.value() / 100.
        self.speed_label.setText(f'回位速度  {scale:.0%}')
