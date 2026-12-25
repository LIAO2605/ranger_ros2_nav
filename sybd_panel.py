"""Native hand-eye panel for the existing ROS2 navigation console (PyQt5)."""

import json
from math import isclose
from pathlib import Path

from PyQt5.QtCore import (
    QByteArray,
    QProcess,
    QProcessEnvironment,
    QRect,
    Qt,
    QUrl,
    pyqtSignal,
)
from PyQt5.QtGui import QColor, QDesktopServices, QKeySequence, QPainter, QPen, QPixmap
from PyQt5.QtWidgets import (
    QAbstractItemView,
    QApplication,
    QCheckBox,
    QComboBox,
    QDialog,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMenu,
    QMessageBox,
    QPlainTextEdit,
    QProgressBar,
    QScrollArea,
    QShortcut,
    QSizePolicy,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

HAND = Path.home() / "Documents/ChatGPT/hand"
BLUE = "#175CD3"
GREEN = "#067647"
MUTED = "#667085"
AMBER = "#B54708"


def label(text="", color=None, wrap=False):
    item = QLabel(text)
    item.setTextFormat(Qt.PlainText)
    item.setWordWrap(wrap)
    if color:
        item.setStyleSheet(f"color:{color};background:transparent;font-size:14px;")
    if wrap:
        item.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Minimum)
    return item


def strip(*items):
    row = QHBoxLayout()
    row.setSpacing(8)
    for x in items:
        if x is None:
            row.addStretch(1)
        else:
            row.addWidget(x)
    return row


class MillimeterBox(QDoubleSpinBox):
    def wheelEvent(self, event):
        # Scroll the panel without editing the board length or tolerance.
        event.ignore()

    def millimeters(self):
        return round(self.value(), self.decimals())

    def matches(self, value):
        return isclose(self.millimeters(), value, rel_tol=0, abs_tol=1e-9)


class View(QWidget):
    picked = pyqtSignal(list)
    enlarge = pyqtSignal()

    def __init__(self, text):
        super().__init__()
        self.empty = text
        self.pix = None
        self.target = None
        self.setMinimumSize(230, 155)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def picture(self, encoded=""):
        self.target = None
        self.pix = None
        if encoded:
            pix = QPixmap()
            if pix.loadFromData(QByteArray.fromBase64(encoded.encode("ascii"))):
                self.pix = pix
        self.update()

    def bounds(self):
        rect = QRect(self.rect())
        if self.pix:
            rect.setSize(self.pix.size().scaled(self.size(), Qt.KeepAspectRatio))
        rect.moveCenter(self.rect().center())
        return rect

    def mouseDoubleClickEvent(self, event):
        if event.button() == Qt.LeftButton and self.cursor().shape() == Qt.PointingHandCursor:
            self.enlarge.emit()
        else:
            super().mouseDoubleClickEvent(event)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#182230" if self.pix else "#EEF4FF"))
        p.drawRoundedRect(self.rect(), 7, 7)
        if self.pix:
            p.setRenderHint(QPainter.SmoothPixmapTransform)
            rect = self.bounds()
            p.drawPixmap(rect, self.pix)
            if self.target:
                x = rect.x() + round(self.target[0] * rect.width())
                y = rect.y() + round(self.target[1] * rect.height())
                p.setPen(QPen(QColor("#FEC84B"), 2))
                p.setBrush(Qt.NoBrush)
                p.drawEllipse(x - 6, y - 6, 12, 12)
        else:
            p.setPen(QColor("#475467"))
            p.drawText(
                self.rect().adjusted(10, 10, -10, -10), Qt.AlignCenter | Qt.TextWordWrap, self.empty
            )
        p.end()

    def mousePressEvent(self, event):
        rect = self.bounds()
        if (
            self.pix
            and rect.contains(event.pos())
            and event.button() == Qt.LeftButton
            and self.cursor().shape() == Qt.CrossCursor
        ):
            x = (event.x() - rect.left() + 0.5) / rect.width()
            y = (event.y() - rect.top() + 0.5) / rect.height()
            self.target = (x, y)
            self.picked.emit([x * 1920 - 0.5, y * 1080 - 0.5])
            self.update()


class LargePreview(QDialog):
    """A second view of the same pixmap. The console remains in charge of capture."""

    def __init__(self, panel):
        super().__init__(
            panel,
            Qt.Window
            | Qt.WindowTitleHint
            | Qt.WindowMinMaxButtonsHint
            | Qt.WindowCloseButtonHint
            | Qt.WindowSystemMenuHint,
        )
        self.panel = panel
        self.setWindowTitle("手眼标定   ·   RealSense D435")
        self.setMinimumSize(640, 400)
        self.was_maximized = False
        self.setStyleSheet("QPushButton {min-height:28px; padding:3px 12px;}")
        box = QVBoxLayout(self)
        box.setContentsMargins(12, 8, 12, 10)
        box.setSpacing(8)
        self.title = label("", BLUE)
        self.quality = label("", MUTED)
        self.full = panel.btn("全屏   F11", self.toggle_full)
        self.collapse = panel.btn("收起预览", self.reject)
        box.addLayout(strip(self.title, self.quality, None, self.full, self.collapse))
        self.view = View("")
        self.view.setCursor(Qt.PointingHandCursor)
        self.view.setToolTip("双击切换全屏")
        self.view.enlarge.connect(self.toggle_full)
        box.addWidget(self.view, 1)
        self.count = label("", BLUE)
        self.state = label("", GREEN)
        self.details = label("", MUTED)
        self.details.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        line = strip(self.count, self.state, self.details)
        line.setStretch(2, 1)
        box.addLayout(line)
        self.feedback = label("", BLUE, True)
        self.feedback.setMinimumHeight(38)
        self.trigger = panel.btn("", panel.take, True)
        self.back = panel.btn("返回实时", lambda: panel.send("live"))
        line = strip(self.feedback, self.back, self.trigger)
        line.setStretch(0, 1)
        box.addLayout(line)
        for button in (self.trigger, self.back, self.collapse, self.full):
            button.setAutoDefault(False)
        for key, callback in (("F8", panel.take), ("F11", self.toggle_full)):
            shortcut = QShortcut(QKeySequence(key), self)
            shortcut.setAutoRepeat(False)
            shortcut.activated.connect(callback)

    def toggle_full(self):
        if self.isFullScreen():
            if self.was_maximized:
                self.showMaximized()
            else:
                self.showNormal()
        else:
            self.was_maximized = self.isMaximized()
            self.showFullScreen()
        self.full.setText("退出全屏   F11" if self.isFullScreen() else "全屏   F11")

    def keyPressEvent(self, event):
        if event.key() == Qt.Key_Escape and self.panel.pending:
            self.panel.send("cancel")
        elif event.key() == Qt.Key_Escape and self.isFullScreen():
            self.toggle_full()
        elif event.key() == Qt.Key_Escape:
            self.reject()
        else:
            super().keyPressEvent(event)

    def sync(self):
        p = self.panel
        self.view.pix = p.view.pix
        self.view.empty = p.view.empty
        self.view.update()
        mode = "样本回看" if p.reviewing else "照片预览" if p.frozen else "实时预览"
        self.title.setText(f"D435   ·   {mode}")
        self.quality.setText(p.quality.text() if not p.frozen else "")
        self.count.setText(p.count.text())
        link = p.r1.text().split("·")[0].strip()
        self.state.setText(p.state.text() if p.frozen else f"{link}    {p.state.text()}")
        self.state.setMaximumWidth(max(180, self.width() // 2))
        self.state.setToolTip(self.state.text())
        self.details.setText(p.metrics.text())
        self.feedback.setText(p.hint.text())
        if self.feedback.styleSheet() != p.hint.styleSheet():
            self.feedback.setStyleSheet(p.hint.styleSheet())
        self.back.setVisible(p.frozen)
        self.trigger.setVisible(not p.frozen)
        self.trigger.setEnabled(not p.pending and not p.busy)
        self.trigger.setText(p.trigger.text())


class HandEyePanel(QScrollArea):
    def __init__(self, button_type):
        super().__init__()
        self.button_type = button_type
        self.setObjectName("sybd")
        self.setFrameShape(QFrame.NoFrame)
        self.setWidgetResizable(True)
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        content = QWidget()
        content.setObjectName("sybdBody")
        self.setWidget(content)
        self.body = QVBoxLayout(content)
        self.body.setContentsMargins(0, 8, 6, 8)
        self.body.setSpacing(12)
        self.setStyleSheet("""
        #sybdBody QPushButton { min-height:27px; padding:3px 12px; }
        #sybdBody QPushButton#take { min-height:38px; font-size:17px; }
        #sybdBody QComboBox, #sybdBody QLineEdit, #sybdBody QDoubleSpinBox { min-height:27px; }
        #sybdBody QGroupBox { padding:13px 14px 14px; }
        #sybdBody QCheckBox { background: transparent; }
        #sybdBody QTableWidget { border:1px solid #E1E7EF; border-radius:7px; background:white; gridline-color:#EEF2F7; selection-background-color:#EAF2FF; selection-color:#175CD3; }
        #sybdBody QHeaderView::section { background:#F5F7FA; color:#475467; border:none; padding:5px; font-size:14px; }
        #sybdBody QProgressBar { min-height:6px; max-height:6px; border:0; border-radius:3px; background:#EAF0F8; }
        #sybdBody QProgressBar::chunk { background:#1769E0; border-radius:3px; }
        """)
        self.busy = False
        self.frozen = False
        self.pending = False
        self.rows = []
        self.folder = HAND / "sessions" / "R1-D435-263922074519"
        self.report = None
        self.visible = False
        self.reviewing = False
        self.large = None
        self.buffer = bytearray()
        self.err = ""
        self.build_capture()
        self.build_samples()
        self.build_export()
        self.build_checks()
        self.body.addStretch()
        self.process = QProcess(self)
        self.process.setWorkingDirectory(str(HAND))
        env = QProcessEnvironment.systemEnvironment()
        for key in (
            "PYTHONHOME",
            "PYTHONPATH",
            "VIRTUAL_ENV",
            "QT_PLUGIN_PATH",
            "QT_QPA_PLATFORM_PLUGIN_PATH",
        ):
            env.remove(key)
        env.insert("OPENBLAS_NUM_THREADS", "1")
        env.insert("SYBD_CAMERA", "D435")
        env.insert("PYTHONUTF8", "1")
        self.process.setProcessEnvironment(env)
        self.process.readyReadStandardOutput.connect(self.receive)
        self.process.readyReadStandardError.connect(self.stderr)
        self.process.errorOccurred.connect(self.failed)
        self.process.finished.connect(self.stopped)
        QApplication.instance().aboutToQuit.connect(self.shutdown)
        for key, fn in [("F8", self.take), ("Esc", lambda: self.send("cancel"))]:
            shortcut = QShortcut(QKeySequence(key), self)
            shortcut.setContext(Qt.WindowShortcut)
            shortcut.setAutoRepeat(False)
            shortcut.activated.connect(fn)
        self.update_report()

    def btn(self, text, fn, primary=False):
        b = self.button_type(text)
        if primary:
            b.setProperty("primary", True)
        b.clicked.connect(lambda checked=False: fn())
        return b

    def group(self, title):
        box = QGroupBox(title)
        layout = QVBoxLayout(box)
        layout.setContentsMargins(0, 4, 0, 0)
        layout.setSpacing(9)
        self.body.addWidget(box)
        return layout

    def build_capture(self):
        top = self.group("1   左臂手眼采集")
        left = QVBoxLayout()
        self.camera = label("RealSense D435", BLUE)
        self.quality = label("等待相机", MUTED)
        self.expand = self.btn("放大预览", self.open_preview)
        left.addLayout(strip(self.camera, None, self.quality, self.expand))
        self.view = View("正在连接 D435")
        self.view.setCursor(Qt.PointingHandCursor)
        self.view.setToolTip("双击放大预览")
        self.view.enlarge.connect(self.open_preview)
        self.view.setMinimumHeight(264)
        left.addWidget(self.view, 1)
        self.metrics = label("CC200-15-11.25    ·    12 × 9 格", MUTED)
        left.addWidget(self.metrics)
        right = QVBoxLayout()
        right.setSpacing(8)
        self.r1 = label("天机 R1", BLUE)
        self.link = label("等待位姿", MUTED)
        self.link.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.link.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        line = strip(self.r1, self.link)
        line.setStretch(1, 1)
        right.addLayout(line)
        grid = QGridLayout()
        grid.setSpacing(5)
        self.fields = []
        for i, name in enumerate(("X", "Y", "Z", "Rx", "Ry", "Rz")):
            v = label(name + "    —")
            v.setAlignment(Qt.AlignCenter)
            v.setStyleSheet(
                "background:#F5F7FA; color:#344054; font-size:14px; padding:6px 0; border-radius:5px;"
            )
            grid.addWidget(v, i // 3, i % 3)
            grid.setColumnStretch(i % 3, 1)
            self.fields.append(v)
        right.addLayout(grid)
        self.count = label("已采集 0 / 25 组", BLUE)
        self.split = label("训练 0    验证 0", MUTED)
        right.addLayout(strip(self.count, None, self.split))
        self.progress = QProgressBar()
        self.progress.setRange(0, 25)
        self.progress.setTextVisible(False)
        right.addWidget(self.progress)
        self.auto = QCheckBox("自动获取 R1 并保存")
        self.auto.setChecked(True)
        self.auto.toggled.connect(self.capture_mode)
        self.state = label("等待画面", MUTED)
        self.state.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.state.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        line = strip(self.auto, self.state)
        line.setStretch(1, 1)
        right.addLayout(line)
        self.trigger = self.btn("拍照并保存    F8", self.take, True)
        self.trigger.setObjectName("take")
        right.addWidget(self.trigger)
        self.back = self.btn("返回实时", lambda: self.send("live"))
        self.back.hide()
        self.waiting = QComboBox()
        self.waiting.setMinimumContentsLength(4)
        self.waiting.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.waiting.activated.connect(self.select_pending)
        self.batch_button = self.button_type("批次")
        menu = QMenu(self)
        menu.addAction("新建批次", lambda: self.send("new"))
        menu.addAction("打开已有批次", self.open_batch)
        menu.addAction("查看批次文件夹", lambda: self.open_dir(self.folder))
        self.batch_button.setMenu(menu)
        right.addLayout(
            strip(
                self.back,
                self.waiting,
                self.batch_button,
                self.btn("导入", self.import_files),
                self.btn("重连", self.resume),
            )
        )
        self.hint = label(
            "固定标定板，退出示教后停稳。按一次 F8，等保存完成再换姿态。", MUTED, True
        )
        self.hint.setMinimumHeight(42)
        right.addWidget(self.hint)
        main = QHBoxLayout()
        main.setSpacing(18)
        main.addLayout(left, 57)
        main.addLayout(right, 43)
        top.addLayout(main)
        self.manual = QWidget()
        manual = QHBoxLayout(self.manual)
        manual.setContentsMargins(0, 3, 0, 3)
        self.pose = QLineEdit()
        self.pose.setPlaceholderText("拍摄时的 R1 位姿，米和弧度")
        manual.addWidget(self.pose, 1)
        manual.addWidget(self.btn("粘贴 R1", self.paste))
        self.verify = self.btn("再次粘贴并复核保存", lambda: self.pair(True))
        manual.addWidget(self.verify)
        manual.addWidget(self.btn("保存本组", lambda: self.pair(False)))
        top.addWidget(self.manual)
        self.manual.hide()

    def spin(self, start, low, high, precision):
        widget = MillimeterBox()
        widget.setDecimals(precision)
        widget.setRange(low, high)
        widget.setSingleStep(0.01)
        widget.setValue(start)
        widget.setSuffix(" mm")
        widget.setFocusPolicy(Qt.StrongFocus)
        return widget

    def build_samples(self):
        area = self.group("2   样本与手眼标定")
        self.batch = label("当前批次", MUTED)
        self.batch.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.toggle = self.btn("排除 / 恢复", self.toggle_row)
        self.review = self.btn("查看样本", self.review_row)
        line = strip(self.batch, self.review, self.toggle)
        line.setStretch(0, 1)
        area.addLayout(line)
        self.table = QTableWidget(0, 7)
        self.table.setHorizontalHeaderLabels(
            ["序号", "分组", "角点", "融合帧", "重投影 px", "三维 mm", "最大 mm"]
        )
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.table.verticalHeader().hide()
        self.table.verticalHeader().setDefaultSectionSize(29)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setFixedHeight(154)
        self.table.doubleClicked.connect(lambda _: self.review_row())
        self.table.setShowGrid(False)
        tiles = QGridLayout()
        tiles.setSpacing(3)
        self.cells = []
        for i in range(12):
            cell = label("0")
            cell.setAlignment(Qt.AlignCenter)
            tiles.addWidget(cell, i // 4, i % 4)
            self.cells.append(cell)
        self.angle = label("补拍浅色区域", MUTED)
        cover = QVBoxLayout()
        cover.addWidget(label("训练覆盖次数", BLUE))
        cover.addLayout(tiles, 1)
        cover.addWidget(self.angle)
        row = QHBoxLayout()
        row.setSpacing(14)
        row.addWidget(self.table, 4)
        row.addLayout(cover, 1)
        area.addLayout(row)
        self.span = self.spin(150, 145, 155, 3)
        self.goal = self.spin(0.1, 0.001, 100, 3)
        self.span.valueChanged.connect(self.update_report)
        self.goal.valueChanged.connect(self.update_report)
        self.solve = self.btn("一键标定", lambda: self.run("solve", "正在标定并核验留出组…"), True)
        area.addLayout(
            strip(label("十格长度"), self.span, label("验收目标"), self.goal, None, self.solve)
        )
        self.summary = label("", MUTED, True)
        self.summary.setTextInteractionFlags(Qt.TextSelectableByMouse)
        area.addWidget(self.summary)

    def build_export(self):
        area = self.group("3   转换为 robot_llm 参数")
        self.convert = self.btn("转换并校验", lambda: self.run("convert", "正在回读配置…"), True)
        self.copy = self.btn("复制视觉参数", self.copy_config)
        self.export = self.btn("导出文件", lambda: self.run("export", "正在导出…"))
        self.install = self.btn("另存到原项目", self.install_copy)
        area.addLayout(strip(self.convert, self.copy, self.export, self.install, None))
        self.config = QPlainTextEdit()
        self.config.setReadOnly(True)
        self.config.setFixedHeight(126)
        self.config.setPlaceholderText(
            "完成标定并校验后在这里显示视觉参数。导出不会替换正在运行的配置。"
        )
        area.addWidget(self.config)
        self.export_info = label(
            "D435   ·   相机到左臂末端 T_E_C，平移单位为米。未启用自动抓取。", MUTED, True
        )
        area.addWidget(self.export_info)

    def build_checks(self):
        area = self.group("4   抓取点三维验收")
        row = QHBoxLayout()
        self.check_view = View("冻结当前画面后\n点选目标像素读取深度")
        self.check_view.setCursor(Qt.CrossCursor)
        self.check_view.picked.connect(self.pick)
        row.addWidget(self.check_view, 4)
        forms = QVBoxLayout()
        self.mode = QComboBox()
        self.mode.addItems(["相机 XYZ → 世界 XYZ", "像素和深度 → 世界 XYZ", "实测 TCP 与目标点"])
        self.mode.currentIndexChanged.connect(self.change_mode)
        forms.addLayout(strip(self.mode, self.btn("冻结当前画面", lambda: self.send("freeze"))))
        self.check_pose = QLineEdit()
        self.check_pose.setPlaceholderText("拍照时的 R1 位姿，米和弧度")
        self.check_pose.setClearButtonEnabled(True)
        forms.addLayout(
            strip(
                self.check_pose,
                self.btn(
                    "粘贴 R1", lambda: self.check_pose.setText(QApplication.clipboard().text())
                ),
            )
        )
        self.xyz = QLineEdit()
        self.xyz.setPlaceholderText("相机 X, Y, Z   (mm)")
        self.reference = QLineEdit()
        self.reference.setPlaceholderText("独立测得的参考点 X, Y, Z   (mm)")
        forms.addWidget(self.xyz)
        forms.addWidget(self.reference)
        forms.addLayout(
            strip(
                self.btn("计算坐标", lambda: self.calculate(False)),
                self.btn("核验并记录", lambda: self.calculate(True), True),
            )
        )
        row.addLayout(forms, 5)
        area.addLayout(row)
        self.result = label(
            "请用独立测量的参考坐标验证。板面误差不能代表实际抓取误差。", MUTED, True
        )
        self.result.setTextInteractionFlags(Qt.TextSelectableByMouse)
        area.addWidget(self.result)

    def open_preview(self):
        if self.large is None:
            self.large = LargePreview(self)
            self.large.finished.connect(self.close_preview)
            screen = self.window().screen().availableGeometry()
            height = int(screen.height() * 0.88)
            width = min(int(screen.width() * 0.92), int((height - 125) * 16 / 9) + 24)
            self.large.resize(max(640, width), height)
            rect = self.large.geometry()
            rect.moveCenter(screen.center())
            self.large.move(rect.topLeft())
        self.large.sync()
        self.large.show()
        self.large.raise_()
        self.large.activateWindow()
        if self.process.state() == QProcess.Running:
            self.send("preview_size", large=True)

    def close_preview(self, result):
        dialog, self.large = self.large, None
        if dialog is not None:
            dialog.deleteLater()
        if self.visible and self.process.state() == QProcess.Running:
            self.send("preview_size", large=False)

    def showEvent(self, event):
        super().showEvent(event)
        if not self.visible:
            self.visible = True
            self.resume()

    def hideEvent(self, event):
        if self.visible:
            self.visible = False
            if self.large:
                self.large.reject()
            if self.process.state() != QProcess.NotRunning:
                self.send("pause")
            self.clear_live()
        super().hideEvent(event)

    def shutdown(self):
        self.visible = False
        if self.process.state() != QProcess.NotRunning:
            self.send("quit")
            self.process.closeWriteChannel()
            if not self.process.waitForFinished(4500):
                self.process.terminate()
                self.process.waitForFinished(700)

    def clear_live(self):
        self.pending = False
        self.view.empty = "正在连接 D435"
        self.view.picture()
        self.live_mode()
        self.clear_verification()
        self.state.setText("等待画面")
        self.quality.setText("等待相机")
        self.link.setText("等待 R1")
        self.r1.setText("天机 R1")
        self.fields_text(None)

    def resume(self):
        self.clear_live()
        self.notice("等待 D435 与原程序的 R1 反馈…")
        if self.process.state() == QProcess.NotRunning:
            self.buffer.clear()
            self.err = ""
            self.process.start(str(HAND / ".venv/bin/python"), ["-u", str(HAND / "ros_worker.py")])
        self.send("resume")
        if self.large:
            self.send("preview_size", large=True)

    def failed(self, *args):
        self.notice("标定后台未启动，请检查 " + str(HAND) + " 及其虚拟环境。", True)

    def stderr(self):
        self.err = (self.err + bytes(self.process.readAllStandardError()).decode(errors="replace"))[
            -768:
        ]

    def stopped(self, *args):
        self.busy = False
        if self.large:
            self.large.reject()
        self.clear_live()
        if self.visible:
            self.notice("标定后台已停止，点重连恢复。" + self.err[-145:], True)

    def send(self, op, **values):
        if self.process.state() == QProcess.NotRunning:
            self.notice("请点击重连启动手眼标定", True)
            return
        data = dict(op=op, span=self.span.millimeters(), goal=self.goal.millimeters(), **values)
        self.process.write((json.dumps(data, ensure_ascii=False) + "\n").encode())

    def run(self, op, text):
        if self.busy or self.pending:
            return
        if self.process.state() == QProcess.NotRunning:
            return self.notice("请先重连", True)
        self.busy = True
        self.notice(text)
        (self.summary if op == "solve" else self.export_info).setText(text)
        self.send(op)

    def notice(self, text, bad=False):
        self.hint.setText(text)
        self.hint.setToolTip(text)
        self.hint.setStyleSheet(
            "font-size:14px;color:" + ("#B42318" if bad else BLUE) + ";background:transparent;"
        )

    def receive(self):
        self.buffer.extend(bytes(self.process.readAllStandardOutput()))
        while b"\n" in self.buffer:
            end = self.buffer.index(b"\n")
            raw = self.buffer[:end]
            del self.buffer[: end + 1]
            try:
                message = json.loads(raw)
                self.handle(message)
            except (ValueError, KeyError, TypeError, IndexError, RuntimeError) as exc:
                self.notice("标定后台数据异常，" + str(exc), True)
        if self.large:
            self.large.sync()

    def fields_text(self, pose):
        for i, x in enumerate(self.fields):
            name = ("X", "Y", "Z", "Rx", "Ry", "Rz")[i]
            val = (
                "—"
                if not pose
                else (f"{pose[i] * 1000:.2f}" if i < 3 else f"{pose[i] * 57.295779513:.2f}°")
            )
            x.setText(f"{name}   {val}")

    def handle(self, d):
        kind = d["kind"]
        if kind == "done":
            if d["op"] in ("solve", "export", "install", "convert"):
                self.busy = False
            return
        if kind == "batch":
            self.render_batch(d)
        elif kind == "frame" and self.visible:
            self.pending = d["pending"] or d["saving"]
            self.trigger.setEnabled(not self.pending)
            self.auto.setEnabled(not self.pending and not self.frozen)
            self.trigger.setText(
                "正在保存…"
                if d["saving"]
                else "复核中，请保持静止"
                if d["pending"]
                else self.take_text()
            )
            if not self.frozen:
                if d["image"]:
                    self.view.picture(d["image"])
                elif not d["camera"]:
                    self.view.empty = "D435 未就绪\n请关闭占用相机的独立 SYBD 后点重连"
                    self.view.picture()
                self.quality.setText(f"标记 {d['markers']}/54    角点 {d['corners']}/88")
                q = d["q"]
                text = (
                    f"覆盖 {q['coverage']:.1%}    清晰度 {q['sharpness']:.0f}    抖动 {q['jitter_p95_px']:.2f} px    {q['frames']} 帧"
                    if q
                    else "CC200-15-11.25    ·    12 × 9 格"
                )
                self.metrics.setText(text)
                self.metrics.setToolTip(str(q))
                status = d["state"]
                if d["ready"] and not self.pending:
                    status = "可以拍照" if d["pose"] or not self.auto.isChecked() else "等待 R1"
                self.state.setText(status)
                self.state.setToolTip(status)
                if not d["camera"]:
                    self.metrics.setText(status[:44])
                    self.metrics.setToolTip(status)
            if not self.reviewing:
                self.r1.setText("R1 已连接   ·   mm" if d["pose"] else "天机 R1")
                self.link.setText(d["status"] if len(d["status"]) < 17 else "请检查 R1 反馈")
                self.link.setToolTip(d["status"])
                self.fields_text(d["pose"])
            if self.hint.text().startswith("等待 D435") and d["camera"]:
                self.notice("保持 robot-llm 运行并退出示教。停稳后按一次 F8，看到已保存再换姿态。")
        elif kind == "saved":
            self.pending = False
            self.trigger.setEnabled(True)
            self.capture_mode()
            self.live_mode()
            self.notice(f"已保存第 {self.n} 组。" + d["text"])
        elif kind in ("notice", "error"):
            self.notice(d["text"], kind == "error")
            op = d.get("op")
            if op == "solve":
                self.summary.setText(d["text"])
            if op in ("export", "convert", "install"):
                self.export_info.setText(d["text"])
            if op in ("check", "pick", "freeze"):
                self.result.setText(d["text"])
        elif kind in ("review", "photo"):
            self.frozen = True
            self.reviewing = kind == "review"
            self.view.picture(d["image"])
            self.quality.setText("样本回看" if kind == "review" else "待配对照片")
            self.metrics.setText(d["name"])
            self.auto.setEnabled(False)
            self.pose.clear()
            self.manual.setVisible(kind == "photo")
            self.verify.setEnabled(d.get("fresh", False))
            self.back.show()
            self.trigger.hide()
            self.state.setText("预览中")
            self.verticalScrollBar().setValue(0)
            if kind == "review":
                r = next((r for r in self.rows if r["name"] == d["name"]), None)
                if r:
                    self.r1.setText("拍照时 R1  ·  mm")
                    self.link.setText(
                        "自动配对" if r["source"].startswith("tianji/") else "手动配对"
                    )
                    self.link.setToolTip(r["source"])
                    self.fields_text(r["pose"])
                    self.notice(
                        "拍照时的 R1（米、弧度）  " + json.dumps([round(v, 6) for v in r["pose"]])
                    )
            else:
                self.notice(
                    "请保持静止并粘贴 R1。"
                    if d.get("fresh")
                    else "历史照片仅可配对拍照当时记录的位姿。"
                )
        elif kind == "live":
            self.live_mode()
            self.notice("已返回实时画面")
        elif kind == "config":
            self.config.setPlainText(d["text"])
            self.copy.setEnabled(True)
            self.export_info.setText(
                "配置加载器回读通过。" + ("" if d["cv"] else "原项目环境还缺少 cv2。")
            )
        elif kind == "export":
            self.export_info.setText("已生成独立文件  " + d["path"])
            self.notice("已导出独立配置，运行配置未变。")
        elif kind == "frozen":
            self.clear_verification()
            self.check_view.picture(d["image"])
            self.mode.setCurrentIndex(1)
            self.result.setText("画面已冻结，请保持静止，等待 R1 复核。")
        elif kind == "freeze_pose":
            if self.check_view.pix:
                self.check_pose.setText(json.dumps(d["pose"]))
                self.result.setText("已填入冻结时的 R1 位姿，请点选目标。")
        elif kind == "picked":
            self.xyz.setText(d["xyz"])
        elif kind == "check":
            self.result.setText(d["text"])

    def render_batch(self, d):
        self.folder = Path(d["folder"])
        if d["changed"]:
            self.live_mode()
            self.clear_verification()
            self.span.setValue(d["span"])
            self.goal.setValue(d["goal"])
        self.batch.setText("批次    " + self.folder.name)
        self.batch.setToolTip(str(self.folder))
        self.rows = d["rows"]
        self.n = d["train"] + d["hold"]
        self.count.setText(f"已采集 {self.n} / 25 组")
        self.progress.setValue(min(25, self.n))
        self.split.setText(f"训练 {d['train']}    验证 {d['hold']}")
        self.waiting.clear()
        self.waiting.addItem(f"待配对 {len(d['waiting'])}")
        for path in d["waiting"]:
            self.waiting.addItem(path, path)
        self.waiting.view().setMinimumWidth(290)
        self.table.setRowCount(len(self.rows))
        for i, r in enumerate(self.rows):
            info = r["detail"]
            group = (
                "已排除" if r["omit"] else "验证" if r["hold"] else info.get("rejected") or "训练"
            )
            vals = [i + 1, group, r["corners"], r["frames"]] + [
                f"{info[k]:.3f}" if k in info else "—"
                for k in ("reprojection_px", "point_mm", "max_mm")
            ]
            for j, v in enumerate(vals):
                cell = QTableWidgetItem(str(v))
                cell.setTextAlignment(Qt.AlignCenter)
                if j == 1:
                    cell.setForeground(
                        QColor(GREEN if group == "验证" else BLUE if group == "训练" else AMBER)
                    )
                cell.setToolTip(r["name"] + "\n" + r["source"] + "\n" + str(r["pose"]))
                self.table.setItem(i, j, cell)
        if self.rows:
            self.table.scrollToBottom()
        for i, cell in enumerate(self.cells):
            count = d["coverage"][i // 4][i % 4]
            color = ("#F2F4F7", "#DFEBFF", "#B2D2FF", "#84ADFF", "#1769E0")[min(4, count)]
            cell.setText(str(count))
            cell.setStyleSheet(
                "font-size:13px;border-radius:4px;background:"
                + color
                + ";color:"
                + ("#FFFFFF" if count >= 4 else "#1849A9")
                + ";"
            )
        self.angle.setText("补拍浅色区域" if d["angle"] is None else f"第二转轴  {d['angle']:.1f}°")
        self.report = d
        self.update_report()

    def update_report(self, *args):
        d = self.report
        current = bool(
            d and d["summary"] and self.goal.matches(d["goal"]) and self.span.matches(d["span"])
        )
        self.summary.setText(
            d["summary"]
            if current
            else (
                f"上次标定使用十格长度 {d['span']:.3f} mm、验收目标 {d['goal']:.3f} mm。"
                "请恢复原值或点「一键标定」重新计算。"
            )
            if d and d["summary"]
            else "至少需要 12 组训练、3 组验证。建议采集 25–35 组，改变观察角度和距离。"
        )
        self.config.clear()
        self.export_info.setText("D435   ·   相机到左臂末端 T_E_C，平移单位为米。未启用自动抓取。")
        self.copy.setEnabled(False)
        for btn in (self.convert, self.export, self.install):
            btn.setEnabled(current)

    def open_dir(self, path):
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(path)))

    def open_batch(self):
        path = QFileDialog.getExistingDirectory(self, "打开 SYBD 批次", str(self.folder.parent))
        if path:
            self.send("open", path=path)

    def import_files(self):
        names, _ = QFileDialog.getOpenFileNames(
            self, "导入 D435 原始照片", "", "照片 (*.png *.jpg *.jpeg *.bmp)"
        )
        if names:
            self.send("import", paths=names)

    def select_pending(self, index):
        if index > 0:
            self.send("photo", name=self.waiting.itemData(index))

    def take_text(self):
        return "拍照并保存    F8" if self.auto.isChecked() else "拍照    F8"

    def capture_mode(self):
        self.trigger.setText(self.take_text())

    def take(self):
        if self.visible and not self.frozen and not self.pending and not self.busy:
            self.send("take", auto=self.auto.isChecked())

    def live_mode(self):
        self.frozen = False
        self.reviewing = False
        self.manual.hide()
        self.pose.clear()
        self.trigger.show()
        self.back.hide()
        self.auto.setEnabled(True)
        self.waiting.setCurrentIndex(0)

    def paste(self):
        self.pose.setText(QApplication.clipboard().text())
        self.send("first", pose=self.pose.text())

    def pair(self, verify):
        if verify:
            self.pose.setText(QApplication.clipboard().text())
        self.send("pair", pose=self.pose.text(), verify=verify)

    def selected(self):
        idx = self.table.currentRow()
        if 0 <= idx < len(self.rows):
            return self.rows[idx]
        self.summary.setText("请先点选表格中的一组样本。")

    def toggle_row(self):
        r = self.selected()
        if not r:
            return
        if (
            r["hold"]
            and not r["omit"]
            and QMessageBox.question(
                self,
                "排除验证组",
                "仅在确认错配时排除验证组。确定已核对？",
                QMessageBox.Yes | QMessageBox.No,
                QMessageBox.No,
            )
            != QMessageBox.Yes
        ):
            return
        self.send("toggle", name=r["name"])

    def review_row(self):
        r = self.selected()
        if r:
            self.send("review", name=r["name"])

    def copy_config(self):
        if self.config.toPlainText():
            QApplication.clipboard().setText(self.config.toPlainText())
            self.export_info.setText("已复制视觉参数片段。")

    def install_copy(self):
        if (
            QMessageBox.question(
                self,
                "另存配置",
                "将向 robot_llm_fork/config 新增独立入口，不覆盖现用配置。确认另存？",
                QMessageBox.Yes | QMessageBox.No,
                QMessageBox.No,
            )
            == QMessageBox.Yes
        ):
            self.run("install", "正在回读并另存…")

    def clear_verification(self):
        self.check_view.picture()
        self.check_pose.clear()
        self.xyz.clear()
        self.reference.clear()
        self.result.setText("请用独立测量的参考坐标验证。板面误差不能代表实际抓取误差。")

    def pick(self, uv):
        self.mode.setCurrentIndex(1)
        self.xyz.clear()
        self.send("pick", uv=uv)

    def change_mode(self, index):
        self.xyz.clear()
        self.xyz.setPlaceholderText(
            ["相机 X, Y, Z   (mm)", "像素 u, v，光轴深度 Z (mm)", "实测 TCP 世界 X, Y, Z  (mm)"][
                index
            ]
        )
        self.check_pose.setEnabled(index != 2)
        self.result.clear()

    def calculate(self, record):
        self.send(
            "check",
            mode=self.mode.currentIndex(),
            xyz=self.xyz.text(),
            pose=self.check_pose.text(),
            ref=self.reference.text(),
            record=record,
        )
