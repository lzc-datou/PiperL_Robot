"""Standalone Qt controls. No ROS imports, application-global styles or timers."""
from PyQt5 import QtCore, QtGui, QtWidgets
from .scaling import ScaledDialog


def action_button(label, role=''):
    if role not in ('', 'primary', 'stop'):
        raise ValueError('未知操作样式')
    button = QtWidgets.QPushButton(label, objectName=role)
    button.setAccessibleName(label)
    return button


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


class ModeButton(QtWidgets.QPushButton):
    """The confirmed control mode owns the checked state."""
    def __init__(self, name):
        super().__init__(name, objectName='modeTab')
        self.setCheckable(True)
        self.setFocusPolicy(QtCore.Qt.StrongFocus)
        self.setFixedWidth(132)
        self.setCursor(QtCore.Qt.PointingHandCursor)

    def nextCheckState(self):
        # The click requests a switch; the backend snapshot selects the button.
        pass

    def changeEvent(self, event):
        super().changeEvent(event)
        if event.type() == QtCore.QEvent.EnabledChange:
            self.setCursor(QtCore.Qt.PointingHandCursor if self.isEnabled() else QtCore.Qt.ArrowCursor)


class StatusLine(QtWidgets.QLabel):
    """Paint one line while keeping the full text available to assistive technology."""
    def __init__(self, name):
        super().__init__(objectName=name)
        self.setTextFormat(QtCore.Qt.PlainText)
        self.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Expanding)
        self.setAttribute(QtCore.Qt.WA_TransparentForMouseEvents)

    def paintEvent(self, event):
        rect = self.contentsRect()
        summary = ' '.join(self.text().splitlines())
        text = self.fontMetrics().elidedText(summary, QtCore.Qt.ElideRight, rect.width())
        painter = QtGui.QPainter(self)
        painter.setPen(self.palette().color(self.foregroundRole()))
        painter.drawText(rect, QtCore.Qt.AlignVCenter | QtCore.Qt.AlignLeft, text)


class SessionStatus(QtWidgets.QPushButton):
    def __init__(self, title='状态详情'):
        super().__init__(objectName='sessionStatus')
        self.details_title = title
        self.setAccessibleName('查看完整会话状态')
        self.setToolTip('查看完整状态说明')
        self.setCursor(QtCore.Qt.PointingHandCursor)
        self.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Fixed)
        layout = QtWidgets.QGridLayout(self)
        layout.setContentsMargins(5, 2, 5, 2)
        layout.setSpacing(0)
        self.title = StatusLine('status')
        self.hint = StatusLine('notice')
        layout.addWidget(self.title, 0, 0)
        layout.addWidget(self.hint, 1, 0)
        layout.setRowStretch(0, 1)
        layout.setRowStretch(1, 1)
        arrow = QtWidgets.QLabel('›', objectName='caption')
        arrow.setAttribute(QtCore.Qt.WA_TransparentForMouseEvents)
        layout.addWidget(arrow, 0, 1, 2, 1)
        layout.setColumnStretch(0, 1)
        self.dialog = None
        self.clicked.connect(self.show_details)
        self.set_message('等待开始')

    def set_message(self, title, hint='', tone='normal'):
        if (self.title.text(), self.hint.text(), self.title.property('tone')) == (title, hint, tone):
            return
        self.title.setText(title)
        self.hint.setText(hint)
        if self.title.property('tone') != tone:
            self.title.setProperty('tone', tone)
            self.title.style().unpolish(self.title)
            self.title.style().polish(self.title)
        self.setAccessibleDescription(self.full_text())
        if self.dialog and self.dialog.isVisible():
            self.detail_text.setPlainText(self.full_text())

    def full_text(self):
        return '\n\n'.join(filter(None, (self.title.text(), self.hint.text())))

    def show_details(self):
        if self.dialog is None:
            self.dialog = ScaledDialog(self, QtCore.Qt.Tool)
            self.dialog.setWindowTitle(self.details_title)
            layout = QtWidgets.QVBoxLayout(self.dialog)
            self.detail_text = QtWidgets.QPlainTextEdit()
            self.detail_text.setReadOnly(True)
            layout.addWidget(self.detail_text)
            close = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Close)
            close.rejected.connect(self.dialog.close)
            layout.addWidget(close)
            self.dialog.resize(480, 210)
            self.dialog.enable_scaling(480, 210)
        self.detail_text.setPlainText(self.full_text())
        self.dialog.show()
        self.dialog.raise_()


class ValueTable(QtWidgets.QTableWidget):
    def __init__(self, fields, label):
        super().__init__(len(fields), 2)
        self.setObjectName('diagnostics')
        self.setAccessibleName(label)
        self.setHorizontalHeaderLabels(('字段', '当前值'))
        self.horizontalHeader().setDefaultAlignment(QtCore.Qt.AlignLeft | QtCore.Qt.AlignVCenter)
        self.horizontalHeader().setSectionResizeMode(0, QtWidgets.QHeaderView.Fixed)
        self.setColumnWidth(0, 144)
        self.horizontalHeader().setSectionResizeMode(1, QtWidgets.QHeaderView.Stretch)
        self.verticalHeader().hide()
        self.verticalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Fixed)
        self.verticalHeader().setDefaultSectionSize(32)
        self.setShowGrid(False)
        self.setWordWrap(False)
        self.setAlternatingRowColors(True)
        self.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.setSelectionMode(QtWidgets.QAbstractItemView.SingleSelection)
        self.setVerticalScrollMode(QtWidgets.QAbstractItemView.ScrollPerPixel)
        self.setMinimumHeight(220)
        self.cells = {}
        for row, name in enumerate(fields):
            self.setItem(row, 0, QtWidgets.QTableWidgetItem(name))
            value = QtWidgets.QTableWidgetItem('—')
            self.setItem(row, 1, value)
            self.cells[name] = value

    def display(self, values):
        for name, cell in self.cells.items():
            value = values.get(name)
            text = str(value) if value is not None and value != '' else '—'
            if cell.text() != text:
                cell.setText(text)
                cell.setToolTip(text)
