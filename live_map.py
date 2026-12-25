"""PyQt map view. ROS coordinates use metres, image coordinates start at top left."""
import base64
from collections import deque
import json
import math
from pathlib import Path
import shlex
import time
import zlib

import numpy as np
import yaml
from PyQt5.QtCore import QPointF, QProcess, QRectF, QSignalBlocker, Qt, QThreadPool, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPolygonF, QTransform
from PyQt5.QtWidgets import (
    QDoubleSpinBox, QGroupBox, QHBoxLayout, QLabel, QMessageBox, QPushButton, QSizePolicy,
    QVBoxLayout, QWidget,
)
from nav_cloud import OBLIQUE, ReadCloud, fingerprint


class Grid:
    def __init__(self, cells, resolution, origin):
        self.res = float(resolution)
        self.x, self.y, self.yaw = map(float, origin)
        if self.res <= 0 or not all(map(math.isfinite, (self.res, self.x, self.y, self.yaw))):
            raise ValueError("地图原点或分辨率无效")
        self.cos, self.sin = math.cos(self.yaw), math.sin(self.yaw)
        self.h, self.w = cells.shape
        self.cells = cells
        occupied = cells >= 65
        rows = np.flatnonzero(occupied.any(axis=1))
        cols = np.flatnonzero(occupied.any(axis=0))
        self.bounds = None
        if rows.size and cols.size:
            self.bounds = QRectF(int(cols[0]), int(self.h - rows[-1] - 1),
                                 int(cols[-1] - cols[0] + 1), int(rows[-1] - rows[0] + 1))
        data = np.flipud(cells).tobytes()
        image = QImage(data, self.w, self.h, self.w, QImage.Format_Indexed8)
        image.setColorTable([QColor(color).rgb() for color in (
            ["#ffffff"] + ["#8fa2b9"] * 64 + ["#35475e"] * 36 + ["#d9e1eb"] * 155
        )])
        self.image = image.convertToFormat(QImage.Format_RGB32)

    @classmethod
    def preview(cls, path):
        spec = yaml.safe_load(Path(path).read_text(encoding="utf8"))
        if not isinstance(spec, dict):
            raise ValueError("地图配置为空")
        img = QImage(str(Path(path).parent / spec["image"])).convertToFormat(QImage.Format_Grayscale8)
        if img.isNull():
            raise ValueError("地图图像无法读取")
        pixels = np.frombuffer(img.constBits().asstring(img.sizeInBytes()), np.uint8)
        pixels = pixels.reshape(img.height(), img.bytesPerLine())[:, :img.width()]
        values = np.arange(256) / 255
        prob = values if int(spec.get("negate", 0)) else 1 - values
        colors = np.where(prob > spec.get("occupied_thresh", .65), 100,
                          np.where(prob < spec.get("free_thresh", .25), 0, -1))
        return cls(colors.astype(np.int8)[pixels[::-1]], spec["resolution"], spec["origin"])

    @classmethod
    def live(cls, event):
        cells = np.frombuffer(zlib.decompress(base64.b64decode(event["cells"])), dtype=np.int8)
        return cls(cells.reshape(event["height"], event["width"]), event["resolution"], event["origin"])

    def matches(self, other):
        return (self.cells.shape == other.cells.shape and
                np.allclose([self.res, self.x, self.y, self.yaw],
                            [other.res, other.x, other.y, other.yaw], rtol=0, atol=1e-5)
                and np.array_equal(self.cells >= 65, other.cells >= 65))

    def pixel(self, x, y):
        dx, dy = x - self.x, y - self.y
        return QPointF((dx*self.cos + dy*self.sin) / self.res,
                       self.h - (dy*self.cos - dx*self.sin) / self.res)

    def world(self, pt):
        u, v = pt.x()*self.res, (self.h - pt.y())*self.res
        return self.x + u*self.cos - v*self.sin, self.y + u*self.sin + v*self.cos

    def free(self, x, y):
        p = self.pixel(x, y)
        col, row = math.floor(p.x()), math.floor(self.h - p.y())
        return 0 <= col < self.w and 0 <= row < self.h and self.cells[row, col] == 0


class MapCanvas(QWidget):
    selected = pyqtSignal()
    invalid = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.setMinimumSize(360, 240)
        self.setCursor(Qt.CrossCursor)
        self.trail = deque(maxlen=1200)
        self.recorded = []
        self.overlay = None
        self.cloud = self.scan = self.orbit = self.hover = None
        self.follow = self.busy = False
        self.set_grid(None)

    def set_grid(self, grid):
        self.grid = grid
        self.orbit = self.hover = None
        self.empty_text = "当前房间暂无二维地图，请先在「地图构建」页转图"
        self.goal = self.pose = self.drag = self.pan = None
        self.plan = []
        self.trail.clear()
        self.fit()
        self.initial_view = True

    def fit(self):
        self.initial_view = False
        self.zoom = 1.0
        self.center = QPointF(self.grid.w/2, self.grid.h/2) if self.grid else QPointF()
        if self.cloud and self.grid:
            self.center = self.grid.pixel(*self.cloud.fit())
            if self.follow and self.pose:
                self.center = self.grid.pixel(*self.pose[:2])
        self.update()

    def focus_map(self):
        # Large PCD padding can leave the actual room tiny. Keep full view a click away.
        self.initial_view = False
        box = self.grid.bounds
        if self.cloud or not box or self.follow:
            return
        zoom = min(self.width()/box.width(), self.height()/box.height()) * .84 / self.scale()
        if zoom > 1.3:
            self.zoom = min(zoom, 5)
            self.center = box.center()

    def focus_recording(self):
        if not self.grid or not self.recorded or self.follow:
            return
        bounds = QPolygonF([self.grid.pixel(x, y) for x, y, _ in self.recorded]).boundingRect()
        self.initial_view = False
        self.center = bounds.center()
        self.zoom = 1.
        width = max(bounds.width(), 3. / self.grid.res)
        height = max(bounds.height(), 2. / self.grid.res)
        self.zoom = max(1., min(32., .68 * min(self.width()/width, self.height()/height)/self.scale()))
        self.update()

    def scale(self):
        if self.cloud:
            return self.zoom * self.grid.res * self.cloud.scale(self.width(), self.height())
        return self.zoom * min((self.width()-24)/self.grid.w, (self.height()-24)/self.grid.h)

    def ground(self):
        """Map image pixels to the screen on the z=0 navigation plane."""
        transform = QTransform()
        transform.translate(self.width()/2, self.height()/2)
        if self.cloud:
            transform.scale(1., math.sin(self.cloud.tilt))
            transform.rotate(-math.degrees(self.cloud.angle + self.grid.yaw))
        scale = self.scale()
        transform.scale(scale, scale)
        transform.translate(-self.center.x(), -self.center.y())
        return transform

    def pick(self, pt):
        return self.grid.world(self.ground().inverted()[0].map(pt))

    def screen(self, x, y):
        if self.cloud:
            return self.ground().map(self.grid.pixel(x, y))
        return self.mid() + (self.grid.pixel(x, y) - self.center) * self.scale()

    def mid(self):
        return QPointF(self.width()/2, self.height()/2)

    def wheelEvent(self, event):
        if not self.grid or self.drag is not None or self.orbit is not None:
            return
        before = self.ground().inverted()[0].map(event.position())
        self.zoom = min(32, max(.5, self.zoom * 1.2 ** (event.angleDelta().y()/120)))
        if not self.follow:
            self.center += before - self.ground().inverted()[0].map(event.position())
        self.update()

    def mousePressEvent(self, event):
        if not self.grid or self.drag is not None or self.pan is not None or self.orbit is not None:
            return
        pt = event.localPos()
        if self.cloud and (event.button() == Qt.MiddleButton or
                           (event.button() == Qt.LeftButton and event.modifiers() & Qt.ShiftModifier)):
            self.orbit = pt
            self.hover = None
            self.setCursor(Qt.ClosedHandCursor)
        elif event.button() == Qt.RightButton and not self.follow:
            self.pan = pt
        elif event.button() == Qt.LeftButton and not self.busy:
            x, y = self.pick(pt)
            if not self.grid.free(x, y):
                self.goal = None
                self.selected.emit()
                self.invalid.emit()
                self.update()
                return
            self.drag = pt
            self.goal = (x, y, self.pose[2] if self.pose else 0.0)
            self.selected.emit()
            self.update()

    def mouseMoveEvent(self, event):
        pt = event.localPos()
        if self.orbit is not None:
            delta = pt - self.orbit
            self.orbit = pt
            self.cloud.angle += delta.x()*.009
            self.cloud.tilt = min(math.pi/2, max(.4, self.cloud.tilt + delta.y()*.009))
        elif self.pan is not None:
            inv = self.ground().inverted()[0]
            self.center += inv.map(self.pan) - inv.map(pt)
            self.pan = pt
        elif self.drag is not None:
            delta = pt - self.drag
            if delta.manhattanLength() > 6:
                x, y = self.pick(pt)
                self.goal = (*self.goal[:2], math.atan2(y-self.goal[1], x-self.goal[0]))
                self.selected.emit()
        elif self.cloud:
            self.hover = pt
        self.update()

    def leaveEvent(self, event):
        self.hover = None
        self.update()

    def mouseReleaseEvent(self, event):
        if self.orbit is not None:
            self.mouseMoveEvent(event)
            self.orbit = None
            self.setCursor(Qt.CrossCursor)
            return
        if self.drag is not None:
            self.mouseMoveEvent(event)
            self.drag = None
            self.selected.emit()
        self.pan = None

    def set_pose(self, pose):
        self.pose = pose
        if pose and self.grid:
            if not self.trail or math.dist(pose[:2], self.trail[-1]) >= .04:
                self.trail.append(pose[:2])
            if self.follow and self.drag is None:
                self.center = self.grid.pixel(*pose[:2])
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor("#e8eef6"))
        if not self.grid:
            painter.setPen(QColor("#475467"))
            painter.drawText(self.rect(), Qt.AlignCenter, self.empty_text)
            return
        g = self.grid
        if self.initial_view:
            self.focus_map()
        scale = self.scale()
        ground = self.ground()
        if self.cloud:
            self.cloud.paint(painter, self, ground, self.scan)
        else:
            corner = self.mid() - self.center*scale
            painter.setRenderHint(QPainter.SmoothPixmapTransform, scale < 1)
            painter.drawImage(QRectF(corner.x(), corner.y(), g.w*scale, g.h*scale), g.image)
        painter.setRenderHint(QPainter.Antialiasing)
        if self.overlay:
            painter.save()
            painter.setTransform(ground)
            self.overlay(painter)
            painter.restore()
        if len(self.trail) > 1:
            painter.setPen(QPen(QColor("#4ce7b6" if self.cloud else "#13866b"), 3, Qt.DashLine, Qt.RoundCap, Qt.RoundJoin))
            painter.drawPolyline(QPolygonF([self.screen(x, y) for x, y in self.trail]))
        if self.recorded:
            path = QPolygonF([self.screen(x, y) for x, y, _ in self.recorded])
            painter.setPen(QPen(QColor("#ca94ff" if self.cloud else "#903dec"), 5, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
            painter.drawPolyline(path)
            for point, text in ((path.first(), "起"), (path.last(), "终")):
                painter.setPen(QPen(Qt.white, 2))
                painter.setBrush(QColor("#7837bd"))
                painter.drawEllipse(point, 12, 12)
                painter.drawText(QRectF(point.x()-12, point.y()-12, 24, 24), Qt.AlignCenter, text)
            painter.setBrush(Qt.NoBrush)
        if len(self.plan) > 1:
            painter.setPen(QPen(QColor("#499bff" if self.cloud else "#1769e0"), 3, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
            painter.drawPolyline(QPolygonF([self.screen(x, y) for x, y in self.plan]))
        for pose, color in ((self.goal, "#e46b12"), (self.pose, "#1159ca")):
            if pose is None:
                continue
            painter.save()
            point = self.screen(*pose[:2])
            tip = self.screen(pose[0]+math.cos(pose[2]), pose[1]+math.sin(pose[2]))
            painter.translate(point)
            painter.rotate(math.degrees(math.atan2(tip.y()-point.y(), tip.x()-point.x())))
            painter.setPen(QPen(Qt.white, 2))
            painter.setBrush(QColor(color))
            painter.drawEllipse(QPointF(), 10, 10)
            painter.drawPolygon(QPolygonF([QPointF(19, 0), QPointF(-5, -7),
                                           QPointF(-1, 0), QPointF(-5, 7)]))
            painter.restore()
        if self.cloud:
            self.cloud.hud(painter, self, self.scan)
            if self.hover is not None and not self.busy and self.drag is None and self.pan is None:
                x, y = self.pick(self.hover)
                free = g.free(x, y)
                painter.setBrush(Qt.NoBrush)
                painter.setPen(QPen(QColor("#ffd390" if free else "#ff7373"), 2))
                painter.drawEllipse(self.hover, 7, 7)
                label = f"地面  {x:.2f}, {y:.2f} m" if free else "不可选区域"
                painter.fillRect(QRectF(10, self.height()-39, 190, 30), QColor(9, 23, 39, 225))
                painter.drawText(19, self.height()-18, label)
                return
        unit = 10 ** math.floor(math.log10(100*g.res/scale))
        length = max(n*unit for n in (1, 2, 5) if n*unit*scale/g.res <= 101)
        painter.setPen(QPen(QColor("#d6eaff" if self.cloud else "#253854"), 2))
        y = self.height()-14
        painter.fillRect(QRectF(8, y-30, 122, 39), QColor(9, 23, 39, 190) if self.cloud else
                         QColor(255, 255, 255, 215))
        painter.drawText(16, y-9, f"{length:g} m")
        painter.drawLine(16, y, 16 + round(length*scale/g.res), y)


class LiveMapPage(QWidget):
    sampled = pyqtSignal()
    grid_changed = pyqtSignal()
    localization_changed = pyqtSignal(str, str)
    log = pyqtSignal(str)
    started = pyqtSignal()
    completed = pyqtSignal(str, str)
    resetting = pyqtSignal()
    dock_event = pyqtSignal(dict)
    correction_result = pyqtSignal(str, bool)
    reserved = False

    def __init__(self, can_drive):
        super().__init__()
        self.can_drive = can_drive
        self.auto_pause = False
        self.session = "amcl"
        self.distance_limit = .03
        self.cloud_mode = False
        self.cloud_layer = self.cloud_key = self.room = None
        self.proc = None
        self.watch = QTimer(self)
        self.watch.setSingleShot(True)
        self.watch.timeout.connect(self.stale)
        self.reply_timer = QTimer(self)
        self.reply_timer.setSingleShot(True)
        self.reply_timer.timeout.connect(self.reply_late)
        self.refresh = QTimer(self)
        self.refresh.timeout.connect(self.update_controls)
        self.refresh.start(300)
        self.canvas = MapCanvas()
        self.status = QLabel()
        self.status.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.status.setStyleSheet("color:#175CD3;font-weight:bold")
        self.fit_btn = QPushButton("全图")
        self.follow_btn = QPushButton("跟随机器人")
        self.follow_btn.setCheckable(True)
        self.follow_btn.setStyleSheet("QPushButton:checked {background:#e3eeff;color:#175cd3;}")
        self.follow_btn.toggled.connect(self.toggle_follow)
        self.fit_btn.clicked.connect(self.fit)
        top = QHBoxLayout()
        top.addWidget(self.status, 1)
        self.view_btn = QPushButton("平面图")
        self.view_btn.setToolTip("切换三维点云与二维栅格，只改变视图，不切换定位方式")
        self.view_btn.clicked.connect(self.toggle_cloud)
        self.top_btn = QPushButton("俯视")
        self.top_btn.clicked.connect(self.toggle_top)
        for control in (self.view_btn, self.top_btn):
            control.hide()
            top.addWidget(control)
        top.addWidget(self.follow_btn)
        top.addWidget(self.fit_btn)
        view = QVBoxLayout()
        view.addLayout(top)
        self.track_bar = QWidget()
        QHBoxLayout(self.track_bar).setContentsMargins(0, 0, 0, 0)
        self.track_bar.hide()
        view.addWidget(self.track_bar)
        view.addWidget(self.canvas, 1)
        self.instructions = QLabel()
        self.instructions.setObjectName("subTitle")
        view.addWidget(self.instructions)
        panel = QGroupBox("导航任务")
        panel.setFixedWidth(250)
        side = QVBoxLayout(panel)
        self.robot = QLabel()
        self.target = QLabel()
        self.task = QLabel()
        self.task.setWordWrap(True)
        self.task.setStyleSheet("font-weight:bold;color:#175cd3")
        self.stats = QLabel()
        self.go = QPushButton("开始导航")
        self.go.setProperty("primary", True)
        self.go.clicked.connect(self.start_goal)
        self.go.setToolTip("默认向前行驶。目标在车后时先转向，不自动倒车。")
        self.reverse = QPushButton("本次倒车")
        self.reverse.setToolTip("仅当前目标以车尾朝行驶方向低速导航，到达后按指定车头方向停车。")
        self.reverse.clicked.connect(self.confirm_reverse)
        self.reverse_dialog = None
        self.cancel = QPushButton("取消导航")
        self.cancel.setProperty("danger", True)
        self.cancel.clicked.connect(self.cancel_goal)
        for title, value, color in (("机器人位置", self.robot, "#1159ca"),
                                    ("目标位置", self.target, "#c25108")):
            label = QLabel("●  " + title)
            label.setStyleSheet(f"color:{color};font-weight:bold")
            side.addWidget(label)
            side.addWidget(value)
        direction = QHBoxLayout()
        direction.addWidget(QLabel("车头朝向"))
        self.heading = QDoubleSpinBox()
        self.heading.setRange(-180, 180)
        self.heading.setDecimals(1)
        self.heading.setSuffix("°")
        self.heading.setWrapping(True)
        self.heading.setKeyboardTracking(False)
        self.heading.setMinimumHeight(32)
        self.heading.setToolTip("地图坐标系中，0° 沿 X 正方向，90° 沿 Y 正方向。逆时针为正。")
        self.heading.valueChanged.connect(self.change_heading)
        self._displayed_goal = None
        direction.addWidget(self.heading, 1)
        side.addLayout(direction)
        side.addWidget(self.task)
        side.addWidget(self.stats)
        side.addStretch()
        side.addWidget(QLabel('<span style="color:#1769e0">━ 规划</span>　'
                              '<span style="color:#13866b">┄ 已走</span>　'
                              '<span style="color:#7837bd">━ 录制</span>'))
        drive = QHBoxLayout()
        drive.addWidget(self.go, 1)
        drive.addWidget(self.reverse, 1)
        side.addLayout(drive)
        side.addWidget(self.cancel)
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 8, 0, 0)
        layout.setSpacing(12)
        layout.addLayout(view, 1)
        layout.addWidget(panel)
        self.canvas.selected.connect(self.on_selection)
        self.canvas.invalid.connect(lambda: self.task.setText("请选择地图内的空闲区域"))
        self.preview = None
        self.reset()
        self.set_cloud_mode(False)

    def set_cloud_mode(self, enabled):
        self.cloud_mode = enabled
        self.canvas.scan = None
        self.cloud_layer = self.cloud_key = None
        self.load_cloud()

    def load_cloud(self):
        """Use the actual room for PCD, even when a zone mask supplies a temporary YAML."""
        if not self.cloud_mode or not self.preview or self.room is None:
            self.cloud_key = self.cloud_layer = None
            self.show_cloud(False)
            return
        try:
            key = fingerprint(self.room / "scans.pcd")
        except OSError:
            self.cloud_key = self.cloud_layer = None
            self.show_cloud(False)
            self.instructions.setText("当前房间缺少 scans.pcd，暂时显示平面图。请核对房间或补存点云。")
            return
        if key == self.cloud_key:
            return
        self.cloud_key, self.cloud_layer = key, None
        self.show_cloud(False)
        self.instructions.setText("正在加载当前房间的三维点云…")
        job = ReadCloud(key)
        job.result.loaded.connect(self.cloud_ready)
        QThreadPool.globalInstance().start(job)

    def cloud_ready(self, key, layer, error):
        if not self.cloud_mode or key != self.cloud_key:
            return
        self.cloud_layer = layer
        if layer is None:
            self.cloud_key = None
            self.instructions.setText("三维点云加载失败，暂时显示平面图。请检查当前房间的 scans.pcd。")
            self.log.emit("三维地图加载失败：" + error)
            return
        self.show_cloud(True)

    def toggle_cloud(self):
        self.show_cloud(self.canvas.cloud is None)

    def show_cloud(self, show):
        c = self.canvas
        if c.drag is not None:
            c.drag = c.goal = None
            self.on_selection()
        c.cloud = self.cloud_layer if show else None
        c.orbit = c.pan = c.hover = None
        c.setCursor(Qt.CrossCursor)
        c.setMouseTracking(c.cloud is not None)
        self.view_btn.setVisible(self.cloud_layer is not None)
        self.view_btn.setText("平面图" if c.cloud else "三维图")
        self.top_btn.setVisible(c.cloud is not None)
        self.instructions.setText(
            "左键选地面，拖动定朝向  ·  Shift + 左键旋转  ·  右键平移  ·  滚轮缩放"
            if c.cloud else "单击沿用当前朝向，拖动指定车头方向   ·   右键平移   ·   滚轮缩放")
        self.fit()
        c.initial_view = True

    def toggle_top(self):
        layer = self.canvas.cloud
        if layer:
            layer.angle, layer.tilt = (OBLIQUE if layer.tilt == math.pi/2 else (0., math.pi/2))
            self.canvas.fit()
            self.update_controls()

    def set_scan(self, scan):
        self.canvas.scan = scan if self.cloud_mode and self.cloud_key is not None else None
        if self.canvas.cloud:
            self.canvas.update()

    def fit(self):
        self.follow_btn.setChecked(False)
        if self.canvas.cloud:
            self.canvas.cloud.angle, self.canvas.cloud.tilt = OBLIQUE
        self.canvas.fit()
        self.top_btn.setText("俯视")

    def toggle_follow(self, checked):
        self.canvas.follow = checked
        self.canvas.set_pose(self.canvas.pose)

    def load_room(self, path, room=None):
        self.room = Path(room) if room is not None else Path(path).parent
        self.preview = None
        error = None
        if Path(path).is_file():
            try:
                self.preview = Grid.preview(path)
            except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
                error = str(exc)
        self.reset()
        self.load_cloud()
        if error:
            self.canvas.empty_text = "无法预览地图，请检查 map.yaml 和图像文件"
            self.log.emit("地图预览失败：" + error)

    def reset(self):
        self.canvas.scan = None
        if self.reverse_dialog is not None:
            self.reverse_dialog.reject()
        self.reverse_active = False
        if getattr(self, "correcting", False):
            self.correction_result.emit("地图连接已重置，校正未确认", False)
        self.correcting = False
        self.correction_block = "等待底盘状态"
        self.resetting.emit()
        self.route_active = False
        self.rates = {}
        self.guard = {}
        self.watch.stop()
        self.reply_timer.stop()
        self.ready = self.canceling = self.canvas.busy = False
        self.revision = None
        self.map_error = ""
        self.canvas.set_grid(self.preview)
        self.follow_btn.setChecked(False)
        self.task.setText("等待选择目标")
        self.show_stats(None)
        self.update_controls()

    def start_client(self):
        self.stop_client()
        proc = QProcess(self)
        self.proc = proc
        proc.setProcessChannelMode(QProcess.ForwardedErrorChannel)
        proc.readyReadStandardOutput.connect(lambda: self.read(proc))
        proc.finished.connect(lambda *_: self.disconnected(proc))
        proc.errorOccurred.connect(lambda err: self.disconnected(proc) if err == QProcess.FailedToStart else None)
        script = shlex.quote(str(Path(__file__).with_name("nav_map_client.py")))
        proc.start("bash", ["-lc", f"source /opt/ros/humble/setup.bash && exec /usr/bin/python3 -u {script} "
                           f"--ros-args -p localization_auto_pause:={str(self.auto_pause).lower()} "
                           f"-p distance_limit:={self.distance_limit} -p primary_session:={self.session}"])

    def disconnected(self, proc):
        if self.proc is not proc:
            return
        self.proc = None
        proc.deleteLater()
        busy = self.canvas.busy
        self.reset()
        message = "地图连接中断，任务状态未知" if busy else "地图连接中断，请重启 Nav2"
        self.task.setText(message)
        self.log.emit(message)

    def stop_client(self):
        proc, self.proc = self.proc, None
        if proc is not None:
            proc.closeWriteChannel()
            if proc.state() != QProcess.NotRunning:
                QTimer.singleShot(800, proc.kill)
                proc.finished.connect(proc.deleteLater)
            else:
                proc.deleteLater()
        self.reset()

    def read(self, proc):
        while proc is self.proc and proc.canReadLine():
            line = bytes(proc.readLine())
            try:
                event = json.loads(line)
                if isinstance(event, dict) and "kind" in event:
                    self.handle(event)
            except (ValueError, TypeError, KeyError, zlib.error) as exc:
                self.log.emit("地图数据异常：" + str(exc))

    def handle(self, event):
        kind = event["kind"]
        if kind == "correction":
            self.correcting = False
            if event["success"]:
                self.canvas.trail.clear()
            self.correction_result.emit(event["message"], event["success"])
            self.update_controls()
            return
        if kind in ("dock_reply", "charging"):
            self.dock_event.emit(event)
            return
        if kind == "grid":
            self.revision = None
            live = Grid.live(event)
            if self.preview is None or not self.preview.matches(live):
                self.map_error = "实时地图与房间不匹配"
                self.canvas.set_grid(self.preview)
            else:
                self.revision = event["revision"]
                self.map_error = ""
                self.canvas.set_grid(live)
                if not self.canvas.busy:
                    self.task.setText("等待选择目标")
            self.grid_changed.emit()
        elif kind == "guard":
            self.guard = event["guard"]
        elif kind == "state":
            age = time.monotonic() - event["stamp"]
            if age > 1:
                return
            self.watch.start(max(1, round(1200 - 1000*age)))
            self.ready = event["ready"]
            self.correction_block = event.get("correction_block", "等待底盘状态")
            self.rates = event.get("rates", {})
            self.guard = event.get("guard", {})
            if self.revision is not None:
                self.canvas.set_pose(event["pose"])
                self.canvas.plan = event["plan"]
                self.sampled.emit()
            if self.canvas.busy:
                self.show_stats(event["feedback"])
                fb = event["feedback"]
                if (self.route_active and fb and "remaining" in fb and not self.canceling
                        and self.task.text().startswith("轨迹回放中")):
                    self.task.setText(f"轨迹回放中 · 还剩 {fb['remaining']}/{fb['total']} 点")
        elif kind == "accepted":
            if not self.canceling:
                self.reply_timer.stop()
                self.task.setText("轨迹回放中" if self.route_active else
                                  "本次倒车中" if self.reverse_active else "导航中")
        elif kind == "align_check":
            if not self.canceling:
                self.task.setText("正在核对停车后的位置和朝向")
        elif kind == "cancel_rejected":
            self.reply_timer.stop()
            self.canceling = False
            self.task.setText("取消被拒绝，等待任务结果")
        elif kind == "done":
            self.reverse_active = False
            self.reply_timer.stop()
            self.canvas.busy = self.canceling = False
            self.canvas.plan = []
            paused = self.auto_pause and not self.reserved and (
                event.get("result") == "localization_lost" or
                (event.get("result") == "canceled" and self.guard.get("state") in ("lost", "offline")))
            if not paused or self.route_active:
                self.canvas.goal = None
            self.canvas.update()
            paused_text = ("轨迹已暂停，重新定位后请重新回放" if self.route_active
                           else "导航暂停，重新定位后可再次点击开始导航")
            self.route_active = False
            self.task.setText(paused_text if paused else event["message"])
            self.show_stats(None)
            self.log.emit(event["message"])
            self.completed.emit(event.get("result", "failed"), event["message"])
        self.update_controls()

    def stale(self):
        self.canvas.set_pose(None)
        self.canvas.plan = []
        self.ready = False
        self.guard = {}
        self.show_stats(None)
        if self.canvas.busy:
            self.task.setText("反馈中断，请核实任务状态")
        self.update_controls()

    def reply_late(self):
        if self.canvas.busy:
            action = "取消" if self.canceling else "目标"
            self.task.setText(f"{action}未确认，请核实任务状态")
            self.log.emit(self.task.text())

    def show_stats(self, feedback):
        dist = eta = elapsed = "—"
        if feedback:
            dist = f'{feedback["distance"]:.2f} m'
            if feedback["eta"] > 0:
                eta = f'{feedback["eta"]:.0f} 秒'
            elapsed = f'{feedback["elapsed"]:.0f} 秒'
        self.stats.setText(f"剩余距离　{dist}\n预计剩余　{eta}\n已用时间　{elapsed}")

    def on_selection(self):
        if not self.canvas.busy:
            self.task.setText("目标已选，等待确认" if self.canvas.goal else "等待选择目标")
            self.show_stats(None)
        self.update_controls()

    def change_heading(self, degrees):
        c = self.canvas
        if c.goal is not None and not c.busy and not self.reserved and c.drag is None:
            c.goal = (*c.goal[:2], math.radians(degrees))
            c.update()
            self.on_selection()

    def localization_text(self):
        report = self.guard
        prefix = "" if self.auto_pause else "仅提醒 · "
        if not report or time.monotonic() - report.get("stamp", 0) > .85:
            return prefix + "未收到定位监测反馈"
        score = report.get("score")
        label = report.get("message", "等待定位")
        if label == "定位监测通信中断":
            label = "定位监测通信曾中断"
        if score is not None and report.get("state") != "rechecking" and not (
                self.session != "amcl" and report.get("state") == "lost"):
            label += (f"，当前匹配 {score:.0%}" if report.get("state") == "lost" else f" {score:.0%}")
        if report.get("ready"):
            label += f"   ·   到点容差 {report['distance_limit']*100:.0f} 厘米"
        elif not self.auto_pause and report.get("state") in ("lost", "rechecking", "offline"):
            label += "   ·   保留最后校正，继续使用轮速里程计"
        return prefix + label

    def blocked(self):
        if self.correcting:
            return "正在核对三维车位" if self.session != "amcl" else "正在核对 AMCL 校正结果"
        if not self.proc:
            return "离线预览 · 请启动 Nav2" if self.preview else "暂无地图"
        if self.map_error:
            return self.map_error
        if self.revision is None:
            return "等待 Nav2 地图"
        if not self.watch.isActive():
            return "地图连接无反馈"
        if self.auto_pause and (not self.guard.get("ready") or time.monotonic() - self.guard.get("stamp", 0) > .85):
            return self.localization_text()
        if not self.canvas.pose:
            return "等待定位 · 请先确认初始位姿"
        if not self.ready:
            return "等待导航服务"
        return self.can_drive()

    def update_controls(self):
        reason = self.blocked()
        c = self.canvas
        state = self.guard.get("state", "offline")
        if time.monotonic() - self.guard.get("stamp", 0) > .85:
            state = "offline"
        if not self.auto_pause and state != "valid":
            state = "advisory"
        self.localization_changed.emit(state if self.proc else "off", self.localization_text())
        self.status.setText(reason or self.localization_text())
        self.status.setToolTip(self.status.text())
        if c.cloud:
            self.top_btn.setText("斜视" if c.cloud.tilt == math.pi/2 else "俯视")
        self.follow_btn.setEnabled(c.pose is not None or c.follow)
        self.fit_btn.setEnabled(c.grid is not None)
        self.robot.setText(f"{c.pose[0]:.2f}, {c.pose[1]:.2f} m   {math.degrees(c.pose[2]):.1f}°"
                           if c.pose else "—")
        self.target.setText(f"{c.goal[0]:.2f}, {c.goal[1]:.2f} m" if c.goal else "—")
        if self._displayed_goal != c.goal:
            self._displayed_goal = c.goal
            with QSignalBlocker(self.heading):
                self.heading.setValue(math.degrees(math.remainder(c.goal[2], 2*math.pi)) if c.goal else 0)
        self.heading.setEnabled(c.goal is not None and c.drag is None and not c.busy and not self.reserved)
        self.go.setEnabled(not self.reserved and not reason and not c.busy and c.goal is not None and c.drag is None)
        self.reverse.setEnabled(self.go.isEnabled() and self.reverse_dialog is None)
        self.cancel.setEnabled((c.busy or self.reserved) and not self.canceling)

    def correct_pose(self, pose, scan_ns, *, automatic=False):
        if automatic and (self.session == "amcl" or self.guard.get("session") != self.session
                          or not self.guard.get("auto_ready") or self.can_drive()):
            return False
        if (self.correcting or self.correction_block or self.canvas.busy or self.reserved
                or self.revision is None or not self.watch.isActive() or (self.session == "amcl" and not self.ready)
                or self.canvas.grid is None or not self.canvas.grid.free(*pose[:2])):
            return False
        self.correcting = self.write(cmd="correct_pose", revision=self.revision,
                                     epoch=self.guard.get("epoch"), pose=pose, scan_ns=scan_ns,
                                     **({"automatic": True} if automatic else {}))
        self.update_controls()
        return self.correcting

    def write(self, **cmd):
        if cmd.get("cmd") == "go" or (cmd.get("cmd") == "dock" and cmd.get("action") == "start"):
            cmd.update(epoch=self.guard.get("epoch"), revision=self.revision)
        line = json.dumps(dict(cmd, stamp=time.monotonic())) + "\n"
        if not self.proc or self.proc.state() != QProcess.Running or self.proc.write(line.encode()) < 0:
            self.log.emit("地图客户端未连接，请核实车辆状态")
            return False
        return True

    def start_route(self, points):
        if not points or self.canvas.busy or self.reserved or self.blocked():
            return False
        return self._submit(dict(route=points, goal=points[-1]))

    def confirm_reverse(self):
        if not self.reverse.isEnabled() or self.reverse_dialog is not None or self.blocked():
            return
        self.heading.interpretText()
        target = self.canvas.goal
        if target is None:
            return
        context = self.proc, self.revision, self.guard.get("epoch")
        box = QMessageBox(QMessageBox.Question, "本次倒车",
                          f"倒车前往 ({target[0]:.2f}, {target[1]:.2f}) 米？",
                          QMessageBox.Yes | QMessageBox.Cancel, self)
        box.setInformativeText("请确认车后与转向空间安全。仅此目标低速倒车，途中可能原地转向。"
                               "下一次普通导航仍向前行驶。")
        box.button(QMessageBox.Yes).setText("确认倒车")
        box.button(QMessageBox.Cancel).setText("取消")
        box.setDefaultButton(QMessageBox.Cancel)
        self.reverse_dialog = box

        def finish(result):
            self.reverse_dialog = None
            box.deleteLater()
            self.update_controls()
            if result != QMessageBox.Yes:
                return
            if (context != (self.proc, self.revision, self.guard.get("epoch"))
                    or self.canvas.goal != target or not self.reverse.isEnabled()):
                self.log.emit("导航条件已变化，未发送倒车目标")
                return
            self.start_goal(reverse=True)

        box.finished.connect(finish)
        box.open()

    def start_goal(self, owned=False, *, reverse=False):
        if self.reserved and not owned:
            return False
        c = self.canvas
        if not owned and self.heading.isEnabled() and c.goal == self._displayed_goal:
            self.heading.interpretText()
        if c.busy or not c.goal or c.drag is not None or self.blocked():
            self.update_controls()
            return
        if not c.grid.free(*c.goal[:2]):
            self.task.setText("请选择地图内的空闲区域")
            return
        if reverse:
            if owned or self.reserved:
                return False
            return self._submit(dict(goal=c.goal, reverse=True))
        return self._submit(dict(goal=c.goal), owned)

    def _submit(self, target, owned=False):
        c = self.canvas
        if self.write(cmd="go", revision=self.revision, **target):
            self.route_active = "route" in target
            self.reverse_active = target.get("reverse") is True
            c.goal = target["goal"]
            c.drag = None
            c.busy = True
            self.started.emit()
            c.plan = []
            if not owned:
                c.trail.clear()
            self.task.setText("等待 Nav2 接受目标")
            self.reply_timer.start(5000)
            self.show_stats(None)
            self.update_controls()
            return True
        return False

    def cancel_goal(self):
        if self.canvas.busy and not self.canceling and self.write(cmd="cancel"):
            self.canceling = True
            self.task.setText("正在取消，等待结果")
            self.reply_timer.start(5000)
            self.update_controls()
