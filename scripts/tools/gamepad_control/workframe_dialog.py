"""Modeless three-point acquisition for a stationary workpiece."""
from .window_scale import ScaledDialog
from PyQt5 import QtWidgets

from .workframes import WorkFrame, save_workframe


class WorkFrameDialog(ScaledDialog):
    def __init__(self, parent, read_point, path):
        super().__init__(parent)
        self.read_point, self.path = read_point, path
        self.points = [None] * 3
        self.tool = None
        self.setWindowTitle('定义工件坐标系')
        layout = QtWidgets.QVBoxLayout(self)
        self.name = QtWidgets.QLineEdit(placeholderText='工件名称')
        layout.addWidget(self.name)
        layout.addWidget(QtWidgets.QLabel('使用同一 TCP，在每个点停稳、松开 LB 后记录。'))
        self.labels = []
        for index, label in enumerate(('原点', '+X 点', 'XY 平面点（偏向 +Y）')):
            row = QtWidgets.QHBoxLayout()
            button = QtWidgets.QPushButton('记录' + label)
            button.clicked.connect(lambda _, i=index: self.capture(i))
            row.addWidget(button)
            reading = QtWidgets.QLabel('—')
            self.labels.append(reading)
            row.addWidget(reading)
            layout.addLayout(row)
        self.preview = QtWidgets.QLabel()
        layout.addWidget(self.preview)
        self.save = QtWidgets.QPushButton('保存工件坐标系')
        self.save.clicked.connect(self.commit)
        layout.addWidget(self.save)
        self.name.textChanged.connect(self.refresh)
        self.resize(self.sizeHint())
        self.enable_scaling(self.width(), self.height())
        self.refresh()

    def capture(self, index):
        try:
            tool, point = self.read_point()
            if self.tool is not None and self.tool != tool:
                raise ValueError('采样期间 TCP 已变更，请重新打开窗口采样')
            self.tool = tool
            self.points[index] = tuple(point)
            self.labels[index].setText('  '.join(f'{v*1000:.2f}' for v in point) + ' mm')
            self.refresh()
        except ValueError as exc:
            self.preview.setText(str(exc))

    def refresh(self):
        self.save.setEnabled(False)
        if any(point is None for point in self.points):
            self.preview.clear()
            return
        try:
            frame = WorkFrame(self.name.text(), *self.points)
            self.preview.setText(frame.description())
            self.save.setEnabled(True)
        except ValueError as exc:
            self.preview.setText(str(exc))

    def commit(self):
        try:
            save_workframe(WorkFrame(self.name.text(), *self.points), self.path)
            self.accept()
        except (ValueError, OSError) as exc:
            self.preview.setText(str(exc))
