"""Window chrome and shortcuts to existing console controls. No ROS commands here."""
import os
from pathlib import Path

from PyQt5.QtCore import QEvent, Qt, QTimer
from PyQt5.QtGui import QColor, QPainter, QPen, QWindow
from PyQt5.QtWidgets import (QDialog, QHBoxLayout, QLabel, QMenuBar, QSizePolicy,
                             QTextBrowser, QToolButton, QVBoxLayout, QWidget)

ROOT = Path(__file__).resolve().parent
ICON = ROOT / "assets" / "ranger-nav.png"

STYLE = """
QWidget#consoleHeader {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
        stop:0 #f9fcff, stop:0.38 #e5f2ff, stop:0.65 #d4e9ff, stop:1 #eaf4ff);
    border-bottom: 1px solid #d1e6fb;
}
#consoleHeader QLabel, #consoleHeader QMenuBar {
    background: transparent; color: #18365a;
}
#consoleHeader QMenuBar, #consoleHeader QMenu {
    font-family: "Noto Sans CJK SC", sans-serif; font-size: 14px;
}
#consoleHeader QMenuBar::item { padding: 6px 12px; border-radius: 5px; }
#consoleHeader QMenu { background: white; padding: 5px; border: 1px solid #d4deeb; }
#consoleHeader QMenu::item { padding: 6px 25px 6px 16px; border-radius: 4px; }
#consoleHeader QMenu::separator { height: 1px; margin: 4px 8px; background: #e4eaf2; }
#consoleHeader QMenuBar::item:selected, #consoleHeader QMenu::item:selected {
    color: #145dcd; background: #d7eaff;
}
#consoleHeader QMenu::item:disabled { color: #8896a7; }
#consoleHeader QToolButton { background: transparent; border: none; color: #364861; }
#consoleHeader QToolButton:hover { background: #cee4ff; }
#consoleHeader QToolButton#closeWindow:hover { background: #cf2936; color: white; }
"""


class PixelSkyBanner(QWidget):
    """Pixel sky in the flexible title-bar space. The header still handles dragging."""

    def __init__(self, parent):
        super().__init__(parent)
        self.setAttribute(Qt.WA_TransparentForMouseEvents)
        self.tick = 0
        self.timer = QTimer(self, interval=180)
        self.timer.timeout.connect(self._step)

    def showEvent(self, event):
        self.timer.start()

    def hideEvent(self, event):
        self.timer.stop()

    def _step(self):
        self.tick += 1
        self.update()

    @staticmethod
    def _cloud(p, x, y, s):
        white = QColor("#ffffff")
        p.fillRect(x + 3*s, y, 4*s, s, white)
        p.fillRect(x + s, y + s, 8*s, s, white)
        p.fillRect(x, y + 2*s, 11*s, s, white)
        p.fillRect(x + 2*s, y + 3*s, 7*s, s, QColor("#bfdcff"))

    def paintEvent(self, event):
        w, h = self.width(), self.height()
        if w < 54:
            return
        p = QPainter(self)
        # Leave clear space around the sun and the menu labels at any window size.
        span = w - 54
        p.save()
        p.setClipRect(6, 0, span, h)
        count = max(1, round(span / 142))
        for i in range(count):
            x = round(((i + .38) * (span + 36) / count + self.tick * .7) % (span + 36)) - 30
            self._cloud(p, x, (6, 19, 9)[i % 3], (3, 2, 2)[i % 3])
            sx = round((i + .71) * span / count)
            sy = (27, 8, 25)[i % 3]
            size = 2 if i % 2 else 3
            color = QColor("#65a8f7" if (self.tick // 4 + i) % 3 == 0 else "#91c3ff")
            p.fillRect(sx, sy, 3*size, size, color)
            p.fillRect(sx + size, sy - size, size, 3*size, color)
        p.restore()

        # Pixel sun with a warm lower edge and eight detached rays.
        p.translate(w - 28, h // 2)
        for _ in range(4):
            p.fillRect(-1, -14, 3, 4, QColor("#ffb527"))
            p.fillRect(8, -10, 3, 3, QColor("#ffca41"))
            p.rotate(90)
        p.fillRect(-5, -7, 11, 15, QColor("#ffab19"))
        p.fillRect(-7, -5, 15, 11, QColor("#ffbc22"))
        p.fillRect(-5, -7, 11, 10, QColor("#ffcf38"))
        p.fillRect(-4, -5, 5, 2, QColor("#fff394"))


class WindowButton(QToolButton):
    def __init__(self, parent, name, callback):
        super().__init__(parent)
        self.setFixedSize(44, 38)
        self.setFocusPolicy(Qt.NoFocus)
        self.clicked.connect(callback)
        self.describe(name)

    def describe(self, name):
        self.setAccessibleName(name)
        self.setToolTip(name)
        self.update()

    def paintEvent(self, event):
        super().paintEvent(event)
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setPen(QPen(self.palette().buttonText().color(), 1.3))
        p.translate(self.width() / 2, self.height() / 2)
        name = self.accessibleName()
        if name == "最小化":
            p.drawLine(-5, 0, 5, 0)
        elif name == "最大化":
            p.drawRect(-5, -5, 10, 10)
        elif name == "还原":
            p.drawRect(-6, -3, 9, 9)
            p.drawLine(-3, -6, 6, -6)
            p.drawLine(6, -6, 6, 3)
        else:
            p.drawLine(-5, -5, 5, 5)
            p.drawLine(-5, 5, 5, -5)


class ResizeEdge(QWidget):
    """Delegate resizing to the compositor, including the four corners."""
    def __init__(self, window, x, y):
        super().__init__(window)
        self.x_side, self.y_side = x, y
        self.edges = ({-1: Qt.LeftEdge, 0: Qt.Edges(), 1: Qt.RightEdge}[x] |
                      {-1: Qt.TopEdge, 0: Qt.Edges(), 1: Qt.BottomEdge}[y])
        self.setCursor(Qt.SizeVerCursor if not x else Qt.SizeHorCursor if not y
                       else Qt.SizeFDiagCursor if x == y else Qt.SizeBDiagCursor)

    def place(self, window):
        def span(side, size):
            return {-1: (0, 5), 0: (5, size-10), 1: (size-5, 5)}[side]
        x, width = span(self.x_side, window.width())
        y, height = span(self.y_side, window.height())
        self.setGeometry(x, y, width, height)
        self.setVisible(not (window.isMaximized() or window.isFullScreen()))
        self.raise_()

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.window().windowHandle().startSystemResize(self.edges)


class ConsoleHeader(QWidget):
    def __init__(self, window, buttons):
        super().__init__(window)
        self.setObjectName("consoleHeader")
        self.setAttribute(Qt.WA_StyledBackground)
        self.setStyleSheet(STYLE)
        self.setFixedHeight(42)
        self.custom_frame = (hasattr(QWindow, "startSystemMove")
                             and hasattr(QWindow, "startSystemResize")
                             and os.environ.get("ROS2_NAV_NATIVE_FRAME") != "1")
        if self.custom_frame:
            window.setWindowFlag(Qt.FramelessWindowHint)
        row = QHBoxLayout(self)
        row.setContentsMargins(15, 2, 4, 2)
        row.setSpacing(0)
        logo = QLabel()
        logo.setPixmap(window.windowIcon().pixmap(26, 26))
        logo.setToolTip(window.windowTitle())
        row.addWidget(logo)
        row.addSpacing(10)
        self.bar = QMenuBar(self)
        self.bar.setNativeMenuBar(False)
        self.bar.setSizePolicy(QSizePolicy.Fixed, QSizePolicy.Preferred)
        row.addWidget(self.bar)
        self.sky = PixelSkyBanner(self)
        row.addWidget(self.sky, 1)
        self._add_menus(window, buttons)
        if self.custom_frame:
            row.addWidget(WindowButton(self, "最小化", window.showMinimized))
            self.max_button = WindowButton(self, "最大化", self.toggle_maximized)
            row.addWidget(self.max_button)
            close = WindowButton(self, "关闭", window.close)
            close.setObjectName("closeWindow")
            row.addWidget(close)
            self.edges = [ResizeEdge(window, x, y) for x in (-1, 0, 1)
                          for y in (-1, 0, 1) if x or y]
            window.installEventFilter(self)

    def eventFilter(self, window, event):
        if event.type() in (QEvent.Resize, QEvent.Show, QEvent.WindowStateChange):
            for edge in self.edges:
                edge.place(window)
            self.max_button.describe("还原" if window.isMaximized() else "最大化")
        return False

    def toggle_maximized(self):
        win = self.window()
        win.showNormal() if win.isMaximized() else win.showMaximized()

    def mouseDoubleClickEvent(self, event):
        if self.custom_frame and event.button() == Qt.LeftButton:
            self.toggle_maximized()

    def mousePressEvent(self, event):
        if self.custom_frame and event.button() == Qt.LeftButton:
            self.window().windowHandle().startSystemMove()

    def _add_menus(self, win, buttons):
        # Forward to the original buttons so room locks and validation still apply.
        def command(menu, text, button):
            item = menu.addAction(text, button.click)
            menu.aboutToShow.connect(lambda: item.setEnabled(button.isEnabled()))

        pages = {win.tabs.tabText(i): win.tabs.widget(i) for i in range(win.tabs.count())}

        def page(menu, title):
            widget = pages[title]
            item = menu.addAction(title, lambda: win.tabs.setCurrentWidget(widget))
            menu.aboutToShow.connect(lambda: item.setEnabled(widget.isEnabled()))

        files = self.bar.addMenu("文件")
        for label in ("新建房间 / 地图", "导入房间包", "导出当前房间"):
            command(files, label + "…", buttons[label])
        files.addSeparator()
        files.addAction("退出控制台", win.close)
        edit = self.bar.addMenu("编辑")
        page(edit, "点位管理")
        page(edit, "地图区域")
        command(edit, "打开 2D 地图编辑器…", buttons["修图"])
        view = self.bar.addMenu("视图")
        page(view, "实时地图")
        page(view, "三维定位")
        page(view, "系统中心")
        view.addSeparator()
        view.addAction("最大化 / 还原", self.toggle_maximized)
        jobs = self.bar.addMenu("作业")
        for title in ("导航作业", "多点巡航", "地图构建"):
            page(jobs, title)
        devices = self.bar.addMenu("设备")
        command(devices, "刷新状态", buttons["刷新"])
        page(devices, "设备与调试")
        if "手眼标定" in pages:
            page(devices, "手眼标定")
        help_menu = self.bar.addMenu("帮助")
        help_menu.addAction("控制台操作说明", self.show_guide).setShortcut("F1")

    def show_guide(self):
        if not hasattr(self, "guide"):
            self.guide = QDialog(self.window())
            self.guide.setWindowTitle("控制台操作说明")
            self.guide.resize(750, 560)
            body = QTextBrowser()
            body.setOpenLinks(False)
            try:
                body.setMarkdown((ROOT / "CONSOLE_GUIDE.md").read_text(encoding="utf-8"))
            except OSError as exc:
                body.setPlainText(str(exc))
            QVBoxLayout(self.guide).addWidget(body)
        self.guide.showNormal()
        self.guide.raise_()
        self.guide.activateWindow()
