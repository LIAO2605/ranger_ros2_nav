"""Room-scoped recordings. Playback always goes through the live Nav2 client."""
from dataclasses import dataclass, field
from datetime import datetime
import json
import math
from pathlib import Path
from uuid import uuid4

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import (QComboBox, QGridLayout, QGroupBox, QInputDialog,
                             QLabel, QMessageBox, QSizePolicy)

from console_common import button, save


def geometry(grid):
    return [grid.w, grid.h, grid.res, grid.x, grid.y, grid.yaw]


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def clear_segment(grid, a, b):
    # The actual footprint and dynamic obstacles are handled by Nav2.
    count = max(1, math.ceil(distance(a, b) / (grid.res * .5)))
    return all(grid.free(a[0] + i/count*(b[0]-a[0]), a[1] + i/count*(b[1]-a[1]))
               for i in range(1, count))


def deviation(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = ((p[0]-a[0])*dx + (p[1]-a[1])*dy) / max(dx*dx + dy*dy, 1e-12)
    t = min(1., max(0., t))
    return math.hypot(p[0]-a[0]-t*dx, p[1]-a[1]-t*dy)


@dataclass
class Track:
    file: Path
    name: str
    grid: list = field(default_factory=list)
    points: list = field(default_factory=list)
    length: float = 0.

    @classmethod
    def load(cls, file):
        data = json.loads(file.read_text(encoding="utf-8"))
        if not isinstance(data, dict) or data.get("frame_id", "map") != "map":
            raise ValueError("轨迹坐标系无效")
        name = data.get("name") or ("原有轨迹" if file.name == "recorded_path.json" else file.stem)
        if not isinstance(name, str) or not isinstance(data.get("points"), list) or not data["points"]:
            raise ValueError("轨迹为空或格式错误")
        track = cls(file, name, data.get("geometry", []))
        for item in data["points"]:
            if not isinstance(item, dict):
                raise ValueError("轨迹点无效")
            point = (float(item["x"]), float(item["y"]), float(item.get("yaw", 0.)))
            if not all(map(math.isfinite, point)):
                raise ValueError("轨迹点无效")
            track.append(point)
        return track

    def append(self, point):
        if self.points:
            self.length += distance(self.points[-1], point)
        self.points.append(point)

    def write(self):
        save(self.file, dict(frame_id="map", name=self.name, geometry=self.grid,
                             points=[dict(x=x, y=y, yaw=a) for x, y, a in self.points]))

    def ordered(self, reverse):
        if not reverse:
            return self.points
        return [(x, y, math.remainder(a + math.pi, math.tau)) for x, y, a in reversed(self.points)]

    def route(self, grid, reverse=False):
        """Validate *before* reducing points. Keep endpoints, curves and corners."""
        if self.grid and (not isinstance(self.grid, list) or len(self.grid) != 6 or not all(
                type(a) in (float, int) and math.isclose(a, b, abs_tol=1e-5)
                for a, b in zip(self.grid, geometry(grid)))):
            raise ValueError("地图尺寸、原点或分辨率已变化，请重新录制")
        if len(self.points) < 2 or self.length < .05:
            raise ValueError("轨迹太短，请移动车辆后再保存")
        for i, p in enumerate(self.points):
            if not grid.free(*p[:2]):
                raise ValueError(f"第 {i+1} 点不在当前地图的可通行区域内")
            if i and not clear_segment(grid, self.points[i-1], p):
                raise ValueError(f"第 {i} 至 {i+1} 点之间不通，请检查地图和禁行区")
        pts = self.ordered(reverse)
        # Collapse near-identical rotation samples and straight runs. Avoid
        # large shortcuts across bends, unknown cells or virtual walls.
        result = [pts[0]]
        i = 0
        while i < len(pts)-1:
            j = i+1
            while j+1 < len(pts) and j-i < 40 and distance(pts[i], pts[j+1]) <= 1.2:
                if any(deviation(p, pts[i], pts[j+1]) > .06 for p in pts[i+1:j+1]):
                    break
                if not clear_segment(grid, pts[i], pts[j+1]):
                    break
                j += 1
            if len(result) > 1 and distance(result[-1], pts[j]) < .05 and j == len(pts)-1 \
                    and clear_segment(grid, result[-2], pts[j]):
                result[-1] = pts[j]
            else:
                result.append(pts[j])
            i = j
        return result


class TrajectoryPanel(QGroupBox):
    def __init__(self, host):
        super().__init__("3  轨迹录制与回放")
        self.host, self.live = host, host.live_map
        self.room = None
        self.tracks = []
        self.recording = self.playing = False
        self.current = None
        self.dialog = None
        self.combo = QComboBox()
        self.combo.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.combo.setMinimumContentsLength(12)
        self.combo.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.combo.currentIndexChanged.connect(self.select)
        self.record = button("开始录制轨迹", self.toggle_record)
        self.preview = button("地图预览", self.show_preview)
        self.rename = button("重命名", self.name_dialog)
        self.delete = button("删除", self.confirm_delete, "danger")
        self.forward = button("正向回放", self.play, "primary")
        self.reverse = button("反向回放", lambda: self.play(True))
        layout = QGridLayout(self)
        layout.setSpacing(8)
        layout.addWidget(self.combo, 0, 0, 1, 3)
        layout.addWidget(self.preview, 0, 3)
        layout.addWidget(self.rename, 0, 4)
        layout.addWidget(self.delete, 0, 5)
        for col, b in enumerate((self.record, self.forward, self.reverse)):
            layout.addWidget(b, 1, 2*col, 1, 2)
        for col in range(6):
            layout.setColumnStretch(col, 1)

        self.label = QLabel()
        self.label.setTextFormat(Qt.PlainText)
        self.label.setStyleSheet("font-weight:bold;color:#7837bd")
        self.label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.action = button("正向回放", self.map_action, "primary")
        self.back = button("反向回放", lambda: self.play(True))
        self.hide_path = button("隐藏轨迹", self.clear_preview)
        bar = self.live.track_bar.layout()
        bar.addWidget(self.label, 1)
        for b in (self.action, self.back, self.hide_path):
            bar.addWidget(b)
        self.live.sampled.connect(self.sample)
        self.live.resetting.connect(self.reset)
        self.live.completed.connect(self.result)
        self.live.grid_changed.connect(self.map_changed)
        self.flush = QTimer(self)
        self.flush.setInterval(1000)
        self.flush.timeout.connect(self.checkpoint)
        self.dirty = False
        self.controls()

    def report(self, text):
        self.host.append_log("轨迹", text)
        if self.live.track_bar.isVisible():
            self.label.setText(text)
            self.label.setToolTip(text)

    def controls(self):
        available = bool(self.current)
        idle = not (self.recording or self.playing)
        self.combo.setEnabled(idle and available and not self.dialog)
        self.record.setEnabled(not self.playing)
        self.record.setText("停止并保存" if self.recording else "开始录制轨迹")
        self.forward.setEnabled(available and not self.recording)
        self.forward.setText("停止回放" if self.playing else "正向回放")
        self.reverse.setEnabled(available and idle)
        self.rename.setEnabled(available and idle)
        self.delete.setEnabled(available and idle)
        self.preview.setEnabled(available)
        self.action.setText("停止并保存" if self.recording else "停止回放" if self.playing else "正向回放")
        self.back.setVisible(idle)
        self.hide_path.setVisible(idle)

    def load_room(self, room, selected=None):
        self.reset()
        self.room = Path(room)
        self.tracks = []
        for path in [self.room/"recorded_path.json", *self.room.glob("trajectory_*.json")]:
            if not path.is_file() or path.is_symlink():
                continue
            try:
                self.tracks.append(Track.load(path))
            except (ValueError, TypeError, OSError, KeyError, OverflowError) as exc:
                self.host.append_log("轨迹", f"{path.name} 无法读取，已保留原文件：{exc}")
        self.tracks.sort(key=lambda t: t.file.name if t.file.name != "recorded_path.json" else "", reverse=True)
        self.fill(selected)

    def fill(self, selected):
        self.combo.blockSignals(True)
        self.combo.clear()
        index = 0
        for i, track in enumerate(self.tracks):
            if selected == track.file:
                index = i
            self.combo.addItem(f"{track.name}   ·   {track.length:.2f} 米   ·   {len(track.points)} 点")
        if not self.tracks:
            self.combo.addItem("暂无轨迹，请先录制")
        self.combo.setCurrentIndex(index)
        self.combo.blockSignals(False)
        self.current = self.tracks[index] if self.tracks else None
        self.controls()

    def select(self, index):
        if self.recording or self.playing or not 0 <= index < len(self.tracks):
            return
        self.current = self.tracks[index]
        self.display()

    def display(self, reverse=False):
        if not self.current:
            return
        self.live.track_bar.show()
        self.live.canvas.recorded = self.current.ordered(reverse)
        self.live.canvas.update()
        if self.live.proc and self.live.revision is not None:
            self.live.write(cmd="preview", points=self.live.canvas.recorded)
        self.caption()

    def caption(self):
        t = self.current
        mode = "录制中" if self.recording else "回放中" if self.playing else "轨迹"
        label = f"{mode} · {t.name}   {t.length:.2f} 米  {len(t.points)} 点"
        self.label.setText(label)
        self.label.setToolTip(label)

    def show_preview(self):
        if self.current:
            if not (self.recording or self.playing):
                self.display()
                self.live.follow_btn.setChecked(False)
                QTimer.singleShot(0, self.live.canvas.focus_recording)
            self.host.tabs.setCurrentWidget(self.live)

    def clear_preview(self):
        self.live.track_bar.hide()
        self.live.canvas.recorded = []
        self.live.canvas.update()
        if self.live.proc and self.live.revision is not None:
            self.live.write(cmd="preview", points=[])

    def reset(self):
        if self.dialog:
            self.dialog.reject()
        if self.recording:
            self.stop_record(prompt=False)
        self.playing = False
        self.clear_preview()
        self.controls()

    def map_changed(self):
        if self.recording:
            self.stop_record(prompt=False)
            self.report("地图已更新，录制已结束")
        if self.live.canvas.recorded and self.live.proc:
            self.live.write(cmd="preview", points=self.live.canvas.recorded)

    def map_action(self):
        if self.recording:
            self.stop_record()
        else:
            self.play()

    def toggle_record(self):
        if self.recording:
            self.stop_record()
            return
        if self.playing or self.dialog:
            return
        m = self.live
        if not (m.proc and m.revision is not None and not m.map_error and m.watch.isActive() and m.canvas.pose):
            self.report("请先启动 Nav2 并确认实时地图和定位，再开始录制")
            return
        now = datetime.now()
        name = now.strftime("轨迹 %m-%d %H-%M-%S")
        if any(t.name == name for t in self.tracks):
            name += f" {now.microsecond:06d}"
        file = self.room / f"trajectory_{now:%Y%m%d%H%M%S%f}_{uuid4().hex}.json"
        self.current = Track(file, name, geometry(m.preview))
        self.recording = True
        self.moved = False
        self.combo.insertItem(0, name + " · 录制中")
        self.combo.setCurrentIndex(0)
        self.epoch = m.guard.get("epoch")
        self.current.append(tuple(m.canvas.pose))
        self.latest = self.current.points[-1]
        self.dirty = True
        self.controls()
        self.display()
        if not m.canvas.follow:
            m.fit()
            m.canvas.initial_view = True
        self.host.tabs.setCurrentWidget(m)
        self.flush.start()
        self.host.append_log("轨迹", "开始录制，紫色线为当前轨迹")

    def sample(self):
        if not self.recording:
            return
        m = self.live
        pose = m.canvas.pose
        if not pose:
            self.label.setText("暂时没有定位，等待新位姿")
            return
        epoch = m.guard.get("epoch")
        if (self.epoch and epoch and epoch != self.epoch) or distance(self.latest, pose) > 1.0:
            self.stop_record(prompt=False)
            self.report("位姿发生跳变，已停止录制，请检查轨迹")
            return
        if epoch:
            self.epoch = epoch
        self.latest = tuple(pose)
        self.moved |= distance(self.current.points[0], pose) >= .05
        last = self.current.points[-1]
        if distance(last, pose) < .10 and abs(math.remainder(last[2]-pose[2], math.tau)) < math.radians(12):
            return
        self.current.append(self.latest)
        self.dirty = True
        self.caption()
        m.canvas.update()
        m.write(cmd="preview", points=[self.latest], append=True)

    def checkpoint(self):
        if not self.dirty or not self.moved or len(self.current.points) < 2:
            return
        try:
            self.current.write()
            self.dirty = False
        except OSError as exc:
            self.report(f"保存失败，请检查存储空间：{exc}")

    def stop_record(self, prompt=True):
        if not self.recording:
            return
        self.flush.stop()
        t = self.current
        if self.latest != t.points[-1]:
            t.append(self.latest)
            self.dirty = True
        self.checkpoint()
        if self.moved and self.dirty and prompt:
            self.flush.start()
            return
        self.recording = False
        if not self.moved or self.dirty:
            self.clear_preview()
            self.fill(None)
            self.report("未采集到移动轨迹，原文件已保留" if not self.moved else "保存失败，请检查存储空间")
            return
        self.tracks.insert(0, t)
        self.fill(t.file)
        self.display()
        self.host.append_log("轨迹", f"已保存「{t.name}」，{t.length:.2f} 米，{len(t.points)} 点")
        if prompt:
            self.name_dialog(new=True)

    def name_dialog(self, new=False):
        if self.dialog or self.recording or self.playing or not self.current:
            return
        track = self.current
        dialog = QInputDialog(self.host)
        self.dialog = dialog
        self.controls()
        dialog.setWindowTitle("保存轨迹" if new else "重命名轨迹")
        dialog.setLabelText("轨迹名称（已自动保存，可直接使用默认名称）" if new else "轨迹名称")
        dialog.setTextValue(track.name)
        dialog.setOkButtonText("保存")
        dialog.setCancelButtonText("保留原名")
        dialog.setWindowModality(Qt.NonModal)
        dialog.setAttribute(Qt.WA_DeleteOnClose)

        def accept(name):
            name = name.strip()
            if not name or len(name) > 40 or any(c in name for c in "\r\n\x00"):
                self.report("名称需为 1 至 40 个字符，已保留原名")
                return
            if any(other is not track and other.name == name for other in self.tracks):
                self.report("已有同名轨迹，已保留原名")
                return
            if self.current is not track or name == track.name:
                return
            old = track.name
            track.name = name
            try:
                track.write()
            except OSError as exc:
                track.name = old
                self.report(f"重命名失败：{exc}")
                return
            self.fill(track.file)
            self.caption()
            self.host.append_log("轨迹", f"已保存「{name}」")

        dialog.textValueSelected.connect(accept)
        def closed():
            self.dialog = None
            self.controls()

        dialog.finished.connect(closed)
        dialog.show()

    def confirm_delete(self):
        if self.dialog or self.recording or self.playing or not self.current:
            return
        track = self.current
        dialog = QMessageBox(QMessageBox.Question, "删除轨迹",
                             f"从当前房间删除「{track.name}」？",
                             QMessageBox.Yes | QMessageBox.No, self.host)
        self.dialog = dialog
        self.controls()
        dialog.setDefaultButton(QMessageBox.No)
        dialog.setTextFormat(Qt.PlainText)
        dialog.setWindowModality(Qt.NonModal)
        dialog.setAttribute(Qt.WA_DeleteOnClose)

        def finish(answer):
            self.dialog = None
            self.controls()
            if answer != QMessageBox.Yes or self.current is not track:
                return
            try:
                # Keep a recoverable local copy outside the list of active files.
                track.file.rename(self.room/f".deleted-{uuid4().hex}.json")
            except OSError as exc:
                self.report(f"删除失败：{exc}")
                return
            self.clear_preview()
            self.tracks.remove(track)
            self.fill(None)
            self.host.append_log("轨迹", f"已删除「{track.name}」")

        dialog.finished.connect(finish)
        dialog.show()

    def play(self, reverse=False):
        if self.playing:
            self.live.cancel_goal()
            return
        if self.recording or self.dialog or not self.current:
            return
        if self.live.canvas.busy or self.live.reserved or self.host.center.pending_return:
            self.report("请先结束当前导航、巡航或返航任务")
            return
        error = self.live.blocked()
        if error:
            self.report(error)
            return
        try:
            route = self.current.route(self.live.canvas.grid, reverse)
        except ValueError as exc:
            self.report(str(exc))
            return
        self.playing = True
        self.controls()
        self.display(reverse)
        self.host.tabs.setCurrentWidget(self.live)
        if not self.live.start_route(route):
            self.playing = False
            self.controls()
            self.report("未能提交回放，请核实地图连接和定位")

    def result(self, state, message):
        if self.playing:
            self.playing = False
            self.controls()
            self.display()
            self.report(message)
