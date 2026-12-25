"""Qt controls for a separate, read-only 3D localization process."""
import base64
from collections import deque
import csv
import json
import math
import time
from pathlib import Path

import numpy as np
from PyQt5.QtCore import QPointF, QProcess, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import (QFileDialog, QGroupBox, QHBoxLayout, QLabel, QSizePolicy,
                             QVBoxLayout, QWidget)

from PyQt5.QtWidgets import QMessageBox
from console_common import button, row
from pose_correction import StableFix, close_pose


def decode(value):
    return np.frombuffer(base64.b64decode(value, validate=True), "<f4").reshape(-1, 3)


class CloudView(QWidget):
    """Orthographic point projection. Mouse gestures never select navigation goals."""
    def __init__(self):
        super().__init__()
        self.setMinimumSize(340, 210)
        self.drag = None
        self.set_map(None)
        self.setCursor(Qt.OpenHandCursor)

    def set_map(self, points):
        self.points = points
        self.scan = self.amcl = self.pose = None
        self.center = np.zeros(3)
        self.extent = 1.
        if points is not None and len(points):
            lo, hi = np.percentile(points, [1, 99], axis=0)
            self.center = (lo+hi)*.5
            self.extent = max(1., *(hi-lo))
        self.fit()

    def fit(self, top=False):
        self.angle, self.tilt = (0., math.pi/2) if top else (-.39, .95)
        self.zoom = 1.
        self.pan = np.zeros(2)
        self.update()

    def wheelEvent(self, event):
        old = self.zoom
        self.zoom = float(np.clip(old * 1.2**(event.angleDelta().y()/120), .3, 30))
        anchor = np.array([event.x()-self.width()/2, event.y()-(self.height()-27)/2])
        self.pan = anchor + (self.pan-anchor)*self.zoom/old
        self.update()

    def mousePressEvent(self, event):
        self.drag = event.pos()
        self.setCursor(Qt.ClosedHandCursor)

    def mouseMoveEvent(self, event):
        if self.drag is None:
            return
        diff = event.pos()-self.drag
        self.drag = event.pos()
        if event.buttons() & Qt.RightButton:
            self.pan += [diff.x(), diff.y()]
        else:
            self.angle += diff.x()*.009
            self.tilt = min(math.pi/2, max(.05, self.tilt + diff.y()*.009))
        self.update()

    def mouseReleaseEvent(self, event):
        self.drag = None
        self.setCursor(Qt.OpenHandCursor)

    def paintEvent(self, event):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor("#102033"))
        p.setPen(QColor("#b9cde0"))
        if self.points is None:
            p.drawText(self.rect(), Qt.AlignCenter, "选择有三维点云的房间，点击「预览地图」或「启动对照」")
            return
        w, h = self.width(), self.height()
        c, s = math.cos(self.angle), math.sin(self.angle)
        a, b = math.sin(self.tilt), math.cos(self.tilt)
        scale = self.zoom * min(w*.74, (h-27)*.88) / self.extent
        basis = np.array([[c, -s*a], [-s, -c*a], [0, -b]], dtype=np.float32)*scale
        origin = (self.pan + [w/2, (h-27)/2] - self.center @ basis).astype(np.float32)
        pixels = np.full((h, w), 0xff102033, dtype=np.uint32)
        for pts, color in ((self.points, 0xff86a2be), (self.scan, 0xff4cf0c8)):
            if pts is None:
                continue
            coords = (pts @ basis + origin).astype(int)
            x, y = coords.T
            ok = (x >= 0) & (x < w-1) & (y >= 0) & (y < h-1)
            x, y = x[ok], y[ok]
            pixels[y, x] = color
            if pts is self.scan:
                pixels[y+1, x] = pixels[y, x+1] = pixels[y+1, x+1] = color
        p.drawImage(0, 0, QImage(pixels.data, w, h, w*4, QImage.Format_RGB32))
        p.setRenderHint(QPainter.Antialiasing)
        for pose, color, length in ((self.amcl, "#ffb849", 22), (self.pose, "#2be0b8", 15)):
            if pose is None:
                continue
            x, y, yaw = pose
            center = np.array([x, y, 0.]) @ basis + origin
            direction = np.array([math.cos(yaw), math.sin(yaw)]) @ basis[:2]
            p.save()
            p.translate(*center)
            p.rotate(math.degrees(math.atan2(direction[1], direction[0])))
            p.setPen(QPen(QColor("#102033"), 2))
            p.setBrush(QColor(color))
            p.drawPolygon(QPolygonF([QPointF(length, 0), QPointF(-length*.6, length*.55),
                                     QPointF(-length*.3, 0), QPointF(-length*.6, -length*.55)]))
            p.restore()
        p.fillRect(0, h-27, w, 27, QColor(16, 32, 51, 218))
        p.setPen(QColor("#d5e5fa"))
        p.drawText(12, h-8, "左键旋转   ·   右键平移   ·   滚轮缩放")


def pose_text(pose):
    if pose is None:
        return "—"
    return f"{pose[0]:.2f},  {pose[1]:.2f} m    {math.degrees(pose[2]):.1f}°"


class ShadowPanel(QWidget):
    log = pyqtSignal(str)
    live_scan = pyqtSignal(object)

    def __init__(self, host=None):
        super().__init__()
        self.host = host
        self.primary = None
        self.skipped_epoch = None
        self.fix = StableFix()
        self.confirmation = None
        self.result_until = 0
        self.path = self.proc = None
        self.preview_only = False
        self.records = deque(maxlen=18000)
        self.watch = QTimer(self)
        self.watch.setSingleShot(True)
        self.watch.timeout.connect(lambda: self.status("数据中断，等待新点云", "lost"))
        self.view = CloudView()
        self.preview = button("预览地图", lambda: self.start(True))
        self.run = button("启动对照", self.toggle, "primary")
        self.restart = button("重新搜索", self.restart_search)
        self.export = button("导出记录", self.save_csv)
        self.state = QLabel()
        self.state.setTextFormat(Qt.PlainText)
        self.state.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.state.setStyleSheet("font-weight:bold")
        self.match = QLabel()
        self.match.setStyleSheet("font-size:24px;font-weight:bold;color:#087968")
        self.match.setToolTip("未参与拟合的雷达点中，距地图点不超过 15 cm 的比例。不能代表车体精度。")
        self.details = QLabel()
        self.pose, self.baseline, self.gap = QLabel(), QLabel(), QLabel()
        self.gap.setStyleSheet("font-weight:bold")
        self.correct = button("使用三维定位校正二维位置", self.ask_correction, "primary")
        self.correct.setEnabled(False)
        self.note = QLabel("启动对照后可校正二维位置")
        self.note.setStyleSheet("color:#50647b;font-size:13px")
        self.note.setWordWrap(True)
        self.note.setFixedHeight(41)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 10, 0, 0)
        header = row(self.state, self.preview, self.run, self.restart, self.export)
        header.setStretch(0, 1)
        layout.addLayout(header)
        body = QHBoxLayout()
        layout.addLayout(body, 1)
        left = QVBoxLayout()
        left.addWidget(self.view, 1)
        self.info = QLabel()
        self.info.setObjectName("subTitle")
        self.info.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        tools = row(self.info, button("俯视", lambda: self.view.fit(True)), button("复位", self.view.fit))
        tools.setStretch(0, 1)
        left.addLayout(tools)
        body.addLayout(left, 1)
        group = self.group = QGroupBox("定位对照  ·  AMCL 导航")
        group.setFixedWidth(282)
        side = QVBoxLayout(group)
        side.setSpacing(4)
        for title, value, color in (("点云匹配率", self.match, "#475467"),
                                    ("三维位置与朝向", self.pose, "#087968"),
                                    ("二维位置与朝向", self.baseline, "#ac6000"),
                                    ("两者相差", self.gap, "#475467")):
            label = QLabel(title)
            if value is self.baseline:
                self.baseline_label = label
            label.setStyleSheet(f"font-size:13px;color:{color}")
            side.addWidget(label)
            side.addWidget(value)
            if value is self.match:
                self.details.setObjectName("subTitle")
                side.addWidget(self.details)
            side.addStretch()
        side.addWidget(self.note)
        side.addWidget(self.correct)
        body.addWidget(group)
        self.controls()
        self.poll = QTimer(self)
        self.poll.timeout.connect(self.refresh_correction)
        if host:
            host.live_map.correction_result.connect(self.correction_result)
            self.poll.start(180)

    def set_primary(self, session):
        self.stop()
        self.primary = session
        self.skipped_epoch = None
        self.result_until = 0
        self.group.setTitle("三维主定位  ·  Nav2" if session else "定位对照  ·  AMCL 导航")
        self.baseline_label.setText("导航 TF 位置与朝向" if session else "二维位置与朝向")
        self.correct.setText("确认三维车位" if session else "使用三维定位校正二维位置")
        self.controls()
        if session:
            self.start()

    def correction_block(self):
        h = self.host
        if not h:
            return "校正需要桌面控制台"
        m = h.live_map
        if m.correcting:
            return "正在核对三维位置和地图…" if self.primary else "已发送，等待 AMCL 和 TF 验证…"
        if not self.proc or self.preview_only:
            return "三维定位已停止，请重启定位" if self.primary else "启动对照后可校正二维位置"
        if self.primary and m.watch.isActive() and m.guard.get("state") == "rechecking":
            return "复核中，通过后自动继续原任务"
        if not self.watch.isActive():
            return "等待三维定位通过复核"
        if self.primary and m.guard.get("primary_active") and m.watch.isActive():
            if m.guard.get("ready") and m.guard.get("primary_recheck"):
                return "三维定位中，短时自动复核已开启"
            return "三维定位已接管，失位自动暂停" if m.guard.get("ready") else "正在核对三维定位与二维地图"
        if not m.proc or not m.watch.isActive() or (not self.primary and not m.ready):
            return "等待 Nav2 和实时地图连接"
        if m.map_error or m.revision is None or not m.canvas.grid:
            return m.map_error or "等待房间地图核对"
        if not self.path or self.path != Path(h.current_map_dir())/"scans.pcd":
            return "房间已切换，请重新启动对照"
        if (m.canvas.busy or m.reserved or m.canceling or h.patrol.active or h.center.pending_return
                or h.center.docking or h.center.charging or h.trajectories.playing or h._room_jobs):
            return "请先结束导航、巡航或其他作业"
        if h.trajectories.recording:
            return "请先保存当前录制的轨迹"
        if m.correction_block:
            return m.correction_block
        reason = self.fix.blocked()
        if reason:
            return reason
        if self.primary and m.guard.get("confirm_ready") is False:
            return "等待车位与里程计连续稳定"
        if not m.canvas.grid.free(*self.fix.samples[-1][1][:2]):
            return "三维位置不在二维地图空闲区"
        return ""

    def auto_skipped(self):
        return self.skipped_epoch is not None and self.skipped_epoch == self.host.live_map.guard.get("epoch")

    def try_auto_locate(self, reason):
        m = self.host.live_map
        g = m.guard
        if (not self.primary or self.confirmation or self.auto_skipped() or m.correcting
                or not g.get("auto_locate") or g.get("primary_active")
                or g.get("state") not in ("waiting", "lost") or g.get("session") != self.primary
                or m.session != self.primary or type(g.get("epoch")) is not int
                or not 0 <= time.monotonic()-g.get("stamp", 0) < .55):
            return reason
        if reason:
            return reason
        if (self.host.patrol.daily.isChecked() or self.host.center.auto.isChecked()):
            return "已开启定时任务或自动返航，请手动核对"
        blocked = m.can_drive()
        if blocked:
            return blocked
        if g.get("auto_ready") is not True:
            return g.get("auto_note") or "等待自动定位核对"
        self.skipped_epoch = g["epoch"]
        ns, pose = self.fix.samples[-1]
        if m.correct_pose(pose, ns, automatic=True):
            self.log.emit("三维车位与朝向已自动匹配，等待导航地图复核")
            return "正在核对三维位置和地图…"
        return "自动定位未发送，请手动核对"

    def refresh_correction(self):
        reason = self.correction_block()
        self.correct.setEnabled(not reason and self.confirmation is None)
        self.correct.setToolTip(reason or "仅确认位置与车头朝向，不发送导航目标")
        if self.primary:
            m = self.host.live_map
            self.restart.setEnabled(bool(self.proc and not m.correcting and not m.canvas.busy
                                         and not m.guard.get("primary_active")))
        if self.confirmation and reason:
            self.confirmation.reject()
        if self.primary:
            reason = self.try_auto_locate(reason)
            if self.host.live_map.correcting:
                self.correct.setEnabled(False)
        if self.primary and (not self.watch.isActive() or self.host.live_map.guard.get("state") in ("lost", "rechecking")):
            self.result_until = 0
        if time.monotonic() >= self.result_until:
            self.note.setText(reason or "已停稳，请核对现场和绿色箭头")
            self.note.setStyleSheet("color:#50647b;font-size:13px")

    def correction_result(self, text, success):
        self.result_until = time.monotonic() + 5
        self.note.setText(text)
        color = "#087968" if success else "#b54708"
        self.note.setStyleSheet(f"color:{color};font-size:13px")
        self.log.emit(text)
        self.refresh_correction()

    def context(self):
        m = self.host.live_map
        return (self.proc, self.path, self.fix.generation, m.proc, m.revision, m.guard.get("epoch"))

    def ask_correction(self):
        if self.correction_block() or self.confirmation:
            return
        if self.primary:
            self.skipped_epoch = self.host.live_map.guard.get("epoch")
        context = self.context()
        pose = self.fix.samples[-1][1]
        old = self.view.amcl
        current = pose_text(old) if old else "尚未初始化"
        change = self.gap.text() if old else "将设置初始位置"
        box = QMessageBox(QMessageBox.Question, "确认三维车位" if self.primary else "校正二维位置",
                          f"房间　{self.host.current_map_name()}\n"
                          f"当前二维　{current}\n三维车位　{pose_text(pose)}\n"
                          f"两者相差　{change}\n匹配率　{self.match.text()}",
                          QMessageBox.Yes | QMessageBox.Cancel, self)
        box.setTextFormat(Qt.PlainText)
        box.setInformativeText("请确认车已停稳，绿色箭头与实际位置、车头方向一致。"
                               "仅向 AMCL 发送一次初始位姿，不会启动导航。")
        if self.primary:
            box.setText(f"房间　{self.host.current_map_name()}\n三维车位　{pose_text(pose)}\n"
                        f"匹配率　{self.match.text()}")
            box.setInformativeText("请核实绿色箭头与实际车位、车头方向一致。确认后将持续使用三维定位，"
                                   "不会自动下发导航目标。")
        box.button(QMessageBox.Yes).setText("确认启用" if self.primary else "确认校正")
        box.button(QMessageBox.Cancel).setText("取消")
        box.setDefaultButton(QMessageBox.Cancel)
        # Keep the console and its emergency controls accessible during review.
        box.setWindowModality(Qt.NonModal)
        self.confirmation = box
        self.correct.setEnabled(False)

        def finish(answer):
            self.confirmation = None
            box.deleteLater()
            if answer != QMessageBox.Yes:
                self.refresh_correction()
                return
            reason = self.correction_block()
            if reason or context != self.context():
                self.correction_result(reason or "房间或定位已变化，未发送", False)
                return
            ns, latest = self.fix.samples[-1]
            baseline_changed = (old is not None or self.view.amcl is not None) and not close_pose(
                old, self.view.amcl, .10, 4)
            if not close_pose(pose, latest, .03, 1.5) or baseline_changed:
                self.correction_result("位置或朝向已变化，请重新确认", False)
                return
            if not self.host.live_map.correct_pose(latest, ns):
                self.correction_result("未发送，请检查地图和连接", False)
                return
            self.result_until = 0
            self.refresh_correction()

        box.finished.connect(finish)
        box.show()

    def load_room(self, room):
        new = Path(room)/"scans.pcd"
        if new != self.path:
            self.stop()
            self.records.clear()
            self.view.set_map(None)
            self.path = new
            self.info.setText("灰蓝  地图      绿色  三维      橙色  二维")
        if not self.proc:
            self.status("请先启动导航雷达、底盘和 Nav2" if new.is_file()
                        else "当前房间缺少 scans.pcd，请选已保存三维地图的房间")
        self.controls()

    def controls(self):
        self.preview.setEnabled(self.proc is None and not self.primary)
        self.restart.setEnabled(self.proc is not None and not self.preview_only)
        self.export.setEnabled(bool(self.records))
        self.run.setEnabled(not self.primary or not self.proc)
        if self.primary:
            self.run.setText("三维导航模式" if self.proc else "重启定位")
        else:
            self.run.setText("停止对照" if self.proc else "启动对照")

    def toggle(self):
        if self.proc:
            self.stop()
        else:
            self.start()

    def restart_search(self):
        self.skipped_epoch = None
        self.stop()
        self.start()

    def start(self, preview=False):
        if self.proc:
            return
        if not self.path or not self.path.is_file():
            self.status("未找到 scans.pcd，请先为当前房间保存三维地图", "error")
            return
        self.preview_only = preview
        self.view.set_map(None)
        self.status("正在读取当前房间的三维地图…")
        self.proc = proc = QProcess(self)
        self.failure = ""
        proc.readyReadStandardOutput.connect(lambda: self.read(proc))
        proc.finished.connect(lambda code, _: self.finished(proc, code))
        proc.errorOccurred.connect(lambda err: self.finished(proc, -1) if err == QProcess.FailedToStart else None)
        self.controls()
        script = str(Path(__file__).with_name("shadow_client.py"))
        args = [script, str(self.path)] + (["--preview"] if preview else [])
        if self.primary:
            args.extend(["--primary-session", self.primary])
        if preview:
            proc.start("/usr/bin/python3", ["-u", *args])
        else:
            proc.start("/bin/bash", ["-c", 'source /opt/ros/humble/setup.bash && export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 && exec nice -n 15 /usr/bin/python3 -u "$@"',
                                     "shadow", *args])

    def read(self, proc):
        while proc is self.proc and proc.canReadLine():
            line = bytes(proc.readLine())
            if not line.startswith(b"{"):
                continue
            try:
                self.handle(json.loads(line))
            except (ValueError, KeyError, TypeError, IndexError) as exc:
                self.failure = f"数据格式错误：{exc}"
                proc.kill()
                break

    def handle(self, data):
        state = data["state"]
        if state == "map":
            self.view.set_map(decode(data["cloud"]))
            self.info.setText(f'地图 {data["total"]:,} 点    ·    绿色 三维    ·    橙色 二维')
            self.status("三维地图预览" if self.preview_only else "已加载点云，等待雷达和 TF")
            return
        self.status(data["message"], state)
        if state == "tracking":
            self.fix.observe(data)
        if state == "error":
            self.failure = data["message"]
            return
        if "stamp" not in data:
            return
        if "score" in data:
            self.match.setText(f'{data["score"]:.1%}')
            mode = "运动补偿" if data["compensated"] else "未补偿"
            if data.get("inertial"):
                mode = "IMU 补偿"
            self.details.setText(f'点距中位数 {data["median"]*100:.1f} cm   ·   {mode}')
        pose, amcl, gap = data.get("pose"), data.get("amcl"), data.get("difference")
        if self.primary:
            amcl = data.get("navigation")
        if state == "tracking":
            self.watch.start(1200)
            self.view.scan = decode(data["scan"])
            if self.primary:
                self.live_scan.emit(self.view.scan)
            self.view.pose, self.view.amcl = pose, amcl
            self.pose.setText(pose_text(pose))
            self.baseline.setText(pose_text(amcl) if amcl else "等待同一时刻的地图 TF")
            if gap:
                self.gap.setText(f"{gap[0]:.3f} m    {gap[1]:.1f}°")
                if not self.primary and (gap[0] > .3 or gap[1] > 10):
                    self.state.setText("两种定位偏差较大，请核对地图和朝向")
                    self.state.setToolTip(self.state.text())
                    self.state.setStyleSheet("color:#b54708;font-weight:bold")
            self.view.update()
        self.records.append([data["stamp"], state, data.get("score"), data.get("median"),
                             *(pose or [None]*3), *(amcl or [None]*3), *(gap or [None]*2),
                             data["compensated"], data["elapsed_ms"]])
        self.export.setEnabled(True)

    def status(self, text, state="idle"):
        self.watch.stop()
        if state != "tracking":
            self.live_scan.emit(None)
            self.fix.clear()
            self.correct.setEnabled(False)
            if self.confirmation:
                self.confirmation.reject()
        self.state.setText(text)
        self.state.setToolTip(text)
        color = {"lost":"#b54708", "error":"#b42318", "tracking":"#087968"}.get(state, "#175cd3")
        self.state.setStyleSheet(f"color:{color};font-weight:bold")
        self.view.pose = self.view.amcl = self.view.scan = None
        self.view.update()
        for item in (self.pose, self.baseline, self.match, self.gap, self.details):
            item.setText("—")

    def finished(self, proc, code):
        if self.proc is not proc:
            proc.deleteLater()
            return
        self.read(proc)
        errors = bytes(proc.readAllStandardError()).decode(errors="replace").strip().splitlines()
        self.proc = None
        proc.deleteLater()
        self.controls()
        if self.failure or code or not self.preview_only:
            message = self.failure or (errors[-1] if errors else f"对照进程退出 ({code})")
            self.status(message, "error")
            self.log.emit(message)

    def stop(self):
        proc, self.proc = self.proc, None
        if proc:
            # Do not block the console's stop-all or emergency controls on native GICP.
            proc.terminate()
            timeout = QTimer(proc)
            timeout.setSingleShot(True)
            timeout.timeout.connect(proc.kill)
            timeout.start(500)
        self.status("三维定位已停止" if self.primary else "已停止三维对照")
        self.controls()

    def save_csv(self):
        path, _ = QFileDialog.getSaveFileName(self, "保存定位对照记录", "定位对照.csv", "CSV (*.csv)")
        if not path:
            return
        try:
            with open(path, "w", encoding="utf-8-sig", newline="") as out:
                writer = csv.writer(out)
                writer.writerow("stamp_ns,state,hit_15cm,median_m,x3_m,y3_m,yaw3_rad,nav_x_m,nav_y_m,nav_yaw_rad,"
                                "gap_m,gap_deg,deskew,elapsed_ms".split(","))
                writer.writerows(self.records)
            self.log.emit(f"已保存 {len(self.records)} 条对照记录")
        except OSError as exc:
            self.log.emit(f"导出失败：{exc}")
