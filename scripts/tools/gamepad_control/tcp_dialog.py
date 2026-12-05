"""The gamepad's flange-relative TCP editor and read-only parameter view."""
from .window_scale import ScaledDialog
from PyQt5 import QtCore, QtWidgets

from scripts.tools.ui.theme import apply_theme
from .tcp_profiles import TcpProfile


class TcpDialog(ScaledDialog):
    def __init__(self, parent, profiles, active_name, save=None, read_error=''):
        super().__init__(parent)
        self.save_profile = save
        self.setAttribute(QtCore.Qt.WA_DeleteOnClose)
        self.setWindowFlag(QtCore.Qt.WindowContextHelpButtonHint, False)
        self.setWindowTitle('新建 TCP' if save else 'TCP 参数')
        self.setMinimumWidth(460)
        apply_theme(self)
        self.setStyleSheet(self.styleSheet() + """
            QLineEdit { background: #ffffff; border: 1px solid #bdc0d0; border-radius: 6px;
                        padding: 7px 10px; font-size: 17px; }
            QLineEdit[readOnly="true"] { background: #f4f6f3; border-color: #ccd2cc; }
        """)
        self.profiles = {profile.name: profile for profile in profiles}

        content = QtWidgets.QVBoxLayout(self)
        content.setContentsMargins(22, 18, 22, 18)
        content.setSpacing(10)
        content.addWidget(QtWidgets.QLabel(self.windowTitle(), objectName='sectionTitle'))
        content.addWidget(QtWidgets.QLabel('相对法兰坐标系 · link6', objectName='caption'))
        content.addSpacing(4)
        content.addWidget(QtWidgets.QLabel('名称' if save else '查看工具点', objectName='caption'))
        if save:
            self.name = QtWidgets.QLineEdit()
            self.name.setPlaceholderText('例如 圆孔中心')
        else:
            self.name = QtWidgets.QComboBox()
            self.name.addItems(self.profiles)
            self.name.setCurrentText(active_name)
        content.addWidget(self.name)

        self.fields = []
        for title, labels, initial in (('平移 XYZ（mm）', ('X', 'Y', 'Z'), '0.000'),
                                       ('旋转 RPY（°）', ('Roll', 'Pitch', 'Yaw'), '0.0')):
            content.addWidget(QtWidgets.QLabel(title, objectName='tcpSection'))
            row = QtWidgets.QHBoxLayout()
            for label in labels:
                column = QtWidgets.QVBoxLayout()
                column.setSpacing(4)
                column.addWidget(QtWidgets.QLabel(label, objectName='caption'))
                field = QtWidgets.QLineEdit(initial)
                field.setAccessibleName(label)
                field.setMinimumWidth(90)
                field.setReadOnly(save is None)
                self.fields.append(field)
                column.addWidget(field)
                row.addLayout(column, 1)
            content.addLayout(row)
        self.error = QtWidgets.QLabel(read_error, objectName='notice')
        self.error.setWordWrap(True)
        self.error.setVisible(bool(read_error))
        content.addWidget(self.error)
        actions = QtWidgets.QHBoxLayout()
        actions.addStretch()
        close = QtWidgets.QPushButton('取消' if save else '关闭')
        close.clicked.connect(self.reject)
        actions.addWidget(close)
        if save:
            submit = QtWidgets.QPushButton('保存', objectName='primary')
            submit.clicked.connect(self._save)
            actions.addWidget(submit)
            self.name.setFocus()
        else:
            self.name.currentTextChanged.connect(self._show_profile)
            self._show_profile(self.name.currentText())
        content.addLayout(actions)
        self.resize(self.sizeHint())
        self.enable_scaling(self.width(), self.height())

    def _show_profile(self, name):
        profile = self.profiles[name]
        for field, value in zip(self.fields[:3], profile.position_m):
            field.setText(f'{value * 1000.:.3f}')
        for field, value in zip(self.fields[3:], profile.rpy_deg):
            field.setText(str(value))

    def _save(self):
        try:
            values = [float(field.text().replace('−', '-')) for field in self.fields]
        except ValueError:
            self.error.setText('请为 XYZ 和 RPY 填写数值')
            self.error.show()
            return
        try:
            position_m = tuple(value / 1000. for value in values[:3])
            self.save_profile(TcpProfile(self.name.text(), position_m, values[3:]))
        except (OSError, ValueError) as exc:
            self.error.setText(str(exc))
            self.error.show()
        else:
            self.accept()
