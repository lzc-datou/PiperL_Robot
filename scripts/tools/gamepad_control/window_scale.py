"""Scale the pendant's Qt typography from each window's own dimensions."""
import re

from PyQt5 import QtCore, QtWidgets as W

from scripts.tools.ui.theme import stylesheet


class WindowScale:
    def enable_scaling(self, width, height):
        self._design_size = width, height
        self._original_style = self.styleSheet() or stylesheet()
        self._body_size = None
        if isinstance(self, W.QDialog) and self.layout():
            # Keep the minimum at its initial size. A large font must not
            # lock the dialog at the minimum calculated while maximized.
            minimum = self.minimumSizeHint().expandedTo(self.minimumSize())
            self.layout().setSizeConstraint(W.QLayout.SetNoConstraint)
            self.setMinimumSize(minimum)
        self.update_window_scale()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, '_design_size'):
            self.update_window_scale()

    def update_window_scale(self):
        width, height = self._design_size
        ratio = .75 * self.width() / width + .25 * self.height() / height
        body = max(17, min(34, round(21 * ratio)))
        if body == self._body_size:
            return
        self._body_size = body
        factor = body / 19

        def scale(match):
            return f'{match[1]}: {round(int(match[2]) * factor)}px'

        self.setStyleSheet(re.sub(r'(font-size|min-height|max-height):\s*(\d+)px',
                                  scale, self._original_style))


class ScaledDialog(WindowScale, W.QDialog):
    pass


class NameDialog(WindowScale, W.QInputDialog):
    @classmethod
    def prompt(cls, parent, title, label, text):
        dialog = cls(parent)
        dialog.setWindowTitle(title)
        dialog.setLabelText(label)
        dialog.setTextValue(text)
        dialog.resize(440, 180)
        dialog.enable_scaling(440, 180)
        ok = dialog.exec_() == W.QDialog.Accepted
        result = dialog.textValue()
        dialog.deleteLater()
        return result, ok


def confirm_point(parent, title, message):
    dialog = ScaledDialog(parent)
    dialog.setWindowTitle(title)
    layout = W.QVBoxLayout(dialog)
    label = W.QLabel(message)
    label.setTextFormat(QtCore.Qt.PlainText)
    label.setWordWrap(True)
    layout.addWidget(label)
    buttons = W.QDialogButtonBox(W.QDialogButtonBox.Yes | W.QDialogButtonBox.No)
    no = buttons.button(W.QDialogButtonBox.No)
    no.setDefault(True)
    no.setFocus()
    buttons.accepted.connect(dialog.accept)
    buttons.rejected.connect(dialog.reject)
    layout.addWidget(buttons)
    dialog.resize(440, 180)
    dialog.enable_scaling(440, 180)
    ok = dialog.exec_() == W.QDialog.Accepted
    dialog.deleteLater()
    return ok
