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
from PyQt5.QtCore import QPointF, QProcess, QRectF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import (
    QGroupBox, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget,
)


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
        self.overlay = None
        self.follow = self.busy = False
        self.set_grid(None)

    def set_grid(self, grid):
        self.grid = grid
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
        self.update()

    def focus_map(self):
        # Large PCD padding can leave the actual room tiny. Keep full view a click away.
        self.initial_view = False
        box = self.grid.bounds
        if not box or self.follow:
            return
        zoom = min(self.width()/box.width(), self.height()/box.height()) * .84 / self.scale()
        if zoom > 1.3:
            self.zoom = min(zoom, 5)
            self.center = box.center()

    def scale(self):
        return self.zoom * min((self.width()-24)/self.grid.w, (self.height()-24)/self.grid.h)

    def screen(self, x, y):
        return self.mid() + (self.grid.pixel(x, y) - self.center) * self.scale()

    def mid(self):
        return QPointF(self.width()/2, self.height()/2)

    def wheelEvent(self, event):
        if not self.grid or self.drag:
            return
        delta = event.position() - self.mid()
        before = delta / self.scale()
        self.zoom = min(32, max(.5, self.zoom * 1.2 ** (event.angleDelta().y()/120)))
        if not self.follow:
            self.center += before - delta / self.scale()
        self.update()

    def mousePressEvent(self, event):
        if not self.grid:
            return
        pt = event.localPos()
        if event.button() == Qt.RightButton and not self.follow:
            self.pan = pt
        elif event.button() == Qt.LeftButton and not self.busy:
            x, y = self.grid.world(self.center + (pt - self.mid()) / self.scale())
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
        if self.pan is not None:
            self.center -= (pt - self.pan) / self.scale()
            self.pan = pt
        elif self.drag is not None:
            delta = pt - self.drag
            if delta.manhattanLength() > 6:
                a = self.grid.yaw + math.atan2(-delta.y(), delta.x())
                self.goal = (*self.goal[:2], math.atan2(math.sin(a), math.cos(a)))
                self.selected.emit()
        self.update()

    def mouseReleaseEvent(self, event):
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
        corner = self.mid() - self.center*scale
        painter.setRenderHint(QPainter.SmoothPixmapTransform, scale < 1)
        painter.drawImage(QRectF(corner.x(), corner.y(), g.w*scale, g.h*scale), g.image)
        painter.setRenderHint(QPainter.Antialiasing)
        if self.overlay:
            painter.save()
            painter.translate(corner)
            painter.scale(scale, scale)
            self.overlay(painter)
            painter.restore()
        for points, color, style in ((self.trail, "#13866b", Qt.DashLine), (self.plan, "#1769e0", Qt.SolidLine)):
            if len(points) > 1:
                painter.setPen(QPen(QColor(color), 3, style, Qt.RoundCap, Qt.RoundJoin))
                painter.drawPolyline(QPolygonF([self.screen(x, y) for x, y in points]))
        for pose, color in ((self.goal, "#e46b12"), (self.pose, "#1159ca")):
            if pose is None:
                continue
            painter.save()
            painter.translate(self.screen(*pose[:2]))
            painter.rotate(math.degrees(g.yaw - pose[2]))
            painter.setPen(QPen(Qt.white, 2))
            painter.setBrush(QColor(color))
            painter.drawEllipse(QPointF(), 10, 10)
            painter.drawPolygon(QPolygonF([QPointF(19, 0), QPointF(-5, -7),
                                           QPointF(-1, 0), QPointF(-5, 7)]))
            painter.restore()
        unit = 10 ** math.floor(math.log10(100*g.res/scale))
        length = max(n*unit for n in (1, 2, 5) if n*unit*scale/g.res <= 101)
        painter.setPen(QPen(QColor("#253854"), 2))
        y = self.height()-14
        painter.fillRect(QRectF(8, y-30, 122, 39), QColor(255, 255, 255, 215))
        painter.drawText(16, y-9, f"{length:g} m")
        painter.drawLine(16, y, 16 + round(length*scale/g.res), y)


class LiveMapPage(QWidget):
    log = pyqtSignal(str)
    started = pyqtSignal()
    completed = pyqtSignal(str, str)
    resetting = pyqtSignal()
    dock_event = pyqtSignal(dict)
    reserved = False

    def __init__(self, can_drive):
        super().__init__()
        self.can_drive = can_drive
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
        self.status.setStyleSheet("color:#175CD3;font-weight:bold")
        self.fit_btn = QPushButton("全图")
        self.follow_btn = QPushButton("跟随机器人")
        self.follow_btn.setCheckable(True)
        self.follow_btn.setStyleSheet("QPushButton:checked {background:#e3eeff;color:#175cd3;}")
        self.follow_btn.toggled.connect(self.toggle_follow)
        self.fit_btn.clicked.connect(self.fit)
        top = QHBoxLayout()
        top.addWidget(self.status, 1)
        top.addWidget(self.follow_btn)
        top.addWidget(self.fit_btn)
        view = QVBoxLayout()
        view.addLayout(top)
        view.addWidget(self.canvas, 1)
        view.addWidget(QLabel("左键选点或拖动定向   ·   右键平移   ·   滚轮缩放"))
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
        self.cancel = QPushButton("取消导航")
        self.cancel.setProperty("danger", True)
        self.cancel.clicked.connect(self.cancel_goal)
        for title, value, color in (("机器人位置", self.robot, "#1159ca"),
                                    ("目标位置", self.target, "#c25108")):
            label = QLabel("●  " + title)
            label.setStyleSheet(f"color:{color};font-weight:bold")
            side.addWidget(label)
            side.addWidget(value)
        side.addSpacing(6)
        side.addWidget(self.task)
        side.addWidget(self.stats)
        side.addStretch()
        side.addWidget(QLabel('<span style="color:#1769e0">━ 规划路径</span>　'
                              '<span style="color:#13866b">┄ 行驶轨迹</span>'))
        side.addWidget(self.go)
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

    def fit(self):
        self.follow_btn.setChecked(False)
        self.canvas.fit()

    def toggle_follow(self, checked):
        self.canvas.follow = checked
        self.canvas.set_pose(self.canvas.pose)

    def load_room(self, path):
        self.preview = None
        error = None
        if Path(path).is_file():
            try:
                self.preview = Grid.preview(path)
            except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
                error = str(exc)
        self.reset()
        if error:
            self.canvas.empty_text = "无法预览地图，请检查 map.yaml 和图像文件"
            self.log.emit("地图预览失败：" + error)

    def reset(self):
        self.resetting.emit()
        self.rates = {}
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
        proc.start("bash", ["-lc", f"source /opt/ros/humble/setup.bash && exec /usr/bin/python3 -u {script}"])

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
        elif kind == "state":
            age = time.monotonic() - event["stamp"]
            if age > 1:
                return
            self.watch.start(max(1, round(1200 - 1000*age)))
            self.ready = event["ready"]
            self.rates = event.get("rates", {})
            if self.revision is not None:
                self.canvas.set_pose(event["pose"])
                self.canvas.plan = event["plan"]
            if self.canvas.busy:
                self.show_stats(event["feedback"])
        elif kind == "accepted":
            if not self.canceling:
                self.reply_timer.stop()
                self.task.setText("导航中")
        elif kind == "cancel_rejected":
            self.reply_timer.stop()
            self.canceling = False
            self.task.setText("取消被拒绝，等待任务结果")
        elif kind == "done":
            self.reply_timer.stop()
            self.canvas.busy = self.canceling = False
            self.canvas.plan = []
            self.canvas.goal = None
            self.canvas.update()
            self.task.setText(event["message"])
            self.show_stats(None)
            self.log.emit(event["message"])
            self.completed.emit(event.get("result", "failed"), event["message"])
        self.update_controls()

    def stale(self):
        self.canvas.set_pose(None)
        self.canvas.plan = []
        self.ready = False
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

    def blocked(self):
        if not self.proc:
            return "离线预览 · 请启动 Nav2" if self.preview else "暂无地图"
        if self.map_error:
            return self.map_error
        if self.revision is None:
            return "等待 Nav2 地图"
        if not self.watch.isActive():
            return "地图连接无反馈"
        if not self.canvas.pose:
            return "等待定位 · 请先确认初始位姿"
        if not self.ready:
            return "等待导航服务"
        return self.can_drive()

    def update_controls(self):
        reason = self.blocked()
        c = self.canvas
        self.status.setText(reason or "实时地图 · 位姿已更新")
        self.follow_btn.setEnabled(c.pose is not None or c.follow)
        self.fit_btn.setEnabled(c.grid is not None)
        for label, pose in ((self.robot, c.pose), (self.target, c.goal)):
            label.setText(f"{pose[0]:.2f}, {pose[1]:.2f} m   {math.degrees(pose[2]):.0f}°" if pose else "—")
        self.go.setEnabled(not self.reserved and not reason and not c.busy and c.goal is not None and c.drag is None)
        self.cancel.setEnabled((c.busy or self.reserved) and not self.canceling)

    def write(self, **cmd):
        line = json.dumps(dict(cmd, stamp=time.monotonic())) + "\n"
        if not self.proc or self.proc.state() != QProcess.Running or self.proc.write(line.encode()) < 0:
            self.log.emit("地图客户端未连接，请核实车辆状态")
            return False
        return True

    def start_goal(self, owned=False):
        if self.reserved and not owned:
            return False
        c = self.canvas
        if c.busy or not c.goal or c.drag is not None or self.blocked():
            self.update_controls()
            return
        if not c.grid.free(*c.goal[:2]):
            self.task.setText("请选择地图内的空闲区域")
            return
        if self.write(cmd="go", revision=self.revision, goal=c.goal):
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
