"""Manual point entry in degrees. No motion requests are issued here."""
from datetime import datetime
from math import degrees, isfinite

from PyQt5 import QtWidgets as W

from .teach_points import TeachPoint, degree_fields, degree_value, update_point


class PointEditor(W.QDialog):
    def __init__(self, parent, old=None):
        super().__init__(parent)
        self.window = parent.window
        self.old = old
        self.saved = None
        action = '修改示教点' if old else '新建示教点'
        environment = '实机' if self.window.mode == 'real' else '仿真'
        self.setWindowTitle(f'{action} · {environment}')
        self.setMinimumWidth(560)
        self.setStyleSheet("""
            QLabel, QLineEdit, QPushButton { font-size: 18px; color: #17263b; }
            QLabel#hint { font-size: 15px; color: #58677a; }
            QLabel#error { font-size: 16px; color: #ae3427; }
            QLineEdit { padding: 8px; background: white; border: 1px solid #cbd3e0; border-radius: 5px; }
            QLineEdit:focus { border: 1px solid #4548b9; }
            QPushButton#save { background: #4548b9; color: white; }
        """)
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(22, 20, 22, 18)
        layout.setSpacing(12)
        layout.addWidget(W.QLabel('点位名称'))
        self.name = W.QLineEdit(old.name if old else '')
        self.name.setPlaceholderText('输入名称，最多 60 个字符')
        layout.addWidget(self.name)
        row = W.QHBoxLayout()
        row.addWidget(W.QLabel('关节角度（°）'))
        row.addStretch()
        self.paste_button = W.QPushButton('粘贴六轴角度')
        self.paste_button.setAutoDefault(False)
        self.paste_button.clicked.connect(self.paste)
        row.addWidget(self.paste_button)
        layout.addLayout(row)
        layout.addWidget(W.QLabel('按 J1 至 J6 排列，可用空格、逗号或换行分隔。', objectName='hint'))
        grid = W.QGridLayout()
        self.fields = []
        self.original = [f'{degrees(v):.9f}'.rstrip('0').rstrip('.') for v in old.joints_rad] if old else [''] * 6
        for i, text in enumerate(self.original):
            field = W.QLineEdit(text)
            field.setPlaceholderText('角度')
            label = W.QLabel(f'J{i+1}')
            label.setBuddy(field)
            grid.addWidget(label, i//3*2, i%3)
            grid.addWidget(field, i//3*2+1, i%3)
            self.fields.append(field)
        layout.addLayout(grid)
        layout.addWidget(W.QLabel(f'仅保存到{environment}列表，不会移动机械臂。回位前请核对末端和路径。', objectName='hint'))
        self.error = W.QLabel(objectName='error')
        self.error.setWordWrap(True)
        layout.addWidget(self.error)
        buttons = W.QDialogButtonBox()
        buttons.addButton('取消', W.QDialogButtonBox.RejectRole)
        self.save_button = buttons.addButton('保存', W.QDialogButtonBox.AcceptRole)
        self.save_button.setObjectName('save')
        buttons.rejected.connect(self.reject)
        buttons.accepted.connect(self.save)
        layout.addWidget(buttons)
        self.save_button.setDefault(True)

    def paste(self):
        try:
            values = degree_fields(W.QApplication.clipboard().text())
        except ValueError as exc:
            self.error.setText(str(exc))
            return
        for field, value in zip(self.fields, values):
            field.setText(value)
        self.error.clear()

    def save(self):
        try:
            # Keep full precision on axes the user has not changed.
            angles = tuple(self.old.joints_rad[i] if self.old and f.text() == self.original[i]
                           else degree_value(f.text(), i) for i, f in enumerate(self.fields))
            limits = self.window.bridge.status.get('joint_limits_rad')
            if limits:
                lower, upper = limits.get('lower', []), limits.get('upper', [])
                if len(lower) != 6 or len(upper) != 6:
                    raise ValueError('当前模型的关节范围不完整')
                for i, (v, lo, hi) in enumerate(zip(angles, lower, upper)):
                    if not (isfinite(lo) and isfinite(hi) and lo <= v <= hi):
                        raise ValueError(f'J{i+1} 超出当前模型范围 {degrees(lo):.4f}° 至 {degrees(hi):.4f}°')
            stamp = datetime.now().astimezone().isoformat(timespec='seconds')
            point = TeachPoint(self.name.text(), angles, stamp)
            update_point(self.window.teach_file, self.window.mode, self.old, point)
        except (OSError, ValueError) as exc:
            self.error.setText(str(exc))
            return
        self.saved = point
        self.accept()
