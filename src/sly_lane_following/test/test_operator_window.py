"""Exercise real Qt key and focus events without a display or an actuator."""
import os
import sys
from pathlib import Path
import pytest

os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
Qt = pytest.importorskip('PyQt5.QtCore')
QtTest = pytest.importorskip('PyQt5.QtTest')
Widgets = pytest.importorskip('PyQt5.QtWidgets')
sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'scripts'))
from e4_operator import make_window


class InputLog:
    def __init__(self):
        self.events = []
        self.peer = None
        self.pending = False
        self.message = ''

    def enable(self):
        self.peer = True
        self.events.append('E')

    def brake(self):
        self.events.append('S')

    def withdraw(self, message):
        self.peer = None
        self.events.append('U')

    def tick(self, keys):
        self.events.append(frozenset(keys & set('WASD')))


def test_key_release_brake_focus_and_revoke():
    app = Widgets.QApplication.instance() or Widgets.QApplication([])
    log = InputLog()
    window = make_window(log, lambda:'offline test')
    window.show()
    window.activateWindow()
    app.processEvents()
    try:
        QtTest.QTest.keyPress(window, Qt.Qt.Key_W)
        QtTest.QTest.keyClick(window, Qt.Qt.Key_E)
        assert 'E' not in log.events
        QtTest.QTest.keyRelease(window, Qt.Qt.Key_W)
        QtTest.QTest.keyClick(window, Qt.Qt.Key_E)
        assert log.events.count('E') == 1
        QtTest.QTest.keyPress(window, Qt.Qt.Key_A)
        assert log.events[-1] == {'A'}
        QtTest.QTest.keyRelease(window, Qt.Qt.Key_A)
        assert log.events[-1] == set()
        QtTest.QTest.keyClick(window, Qt.Qt.Key_S)
        assert log.events.count('S') == 1 and log.events.count('E') == 1
        QtTest.QTest.keyClick(window, Qt.Qt.Key_U)
        assert log.peer is None
        QtTest.QTest.keyClick(window, Qt.Qt.Key_E)
        assert log.peer is True
        app.sendEvent(window, Qt.QEvent(Qt.QEvent.WindowDeactivate))
        assert log.peer is None and not window.keys
    finally:
        window.close()
