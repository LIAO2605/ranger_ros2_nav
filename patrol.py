"""Room-scoped task editor and sequential navigation state machine."""
import json
import math
from pathlib import Path
import time
from datetime import datetime
from PyQt5.QtCore import Qt, QTimer, QTime
from PyQt5.QtWidgets import (QDialog, QWidget, QVBoxLayout, QHBoxLayout, QLabel, QListWidget,
    QComboBox, QGroupBox, QLineEdit, QMessageBox, QCheckBox, QTimeEdit, QProgressBar)
from console_common import save, row, button, spin


def point(wp):
    return [wp["label"] or f'点位 {wp["id"]}', wp["x"], wp["y"], wp["yaw"]]


def valid_step(step):
    return (isinstance(step, list) and len(step) == 5 and isinstance(step[0], str)
            and all(type(v) in (int, float) and math.isfinite(v) for v in step[1:4])
            and type(step[4]) is int and 0 <= step[4] <= 3600)


class Patrol(QWidget):
    def __init__(self, host):
        super().__init__()
        self.host, self.live = host, host.live_map
        self.mode = "idle"
        self.localization_pause = False
        self.plans = {}
        self.steps = []
        self.schedule = None
        self.recharge = False
        self.notice = QLabel("从左侧添加点位，可重复添加同一点位")
        self.notice.setWordWrap(True)
        self.notice.setStyleSheet("color:#175cd3;font-weight:bold")
        self.editor = QGroupBox("路线编排")
        left = QVBoxLayout(self.editor)
        self.saved = QComboBox()
        self.saved.activated.connect(self.load_selected)
        self.name = QLineEdit()
        self.name.setPlaceholderText("任务名称")
        self.name.setMaxLength(40)
        self.name.setMinimumHeight(36)
        self.delete_btn = button("删除任务", self.delete)
        left.addLayout(row(self.saved, button("新建", self.new), self.delete_btn))
        left.addLayout(row(self.name, button("保存任务", self.store, "primary")))
        self.points = QComboBox()
        self.wait = spin(0, 3600, 5, " 秒")
        left.addLayout(row(self.points, QLabel("停留"), self.wait, button("添加", self.add)))
        self.list = QListWidget()
        self.list.setMinimumHeight(80)
        self.list.currentRowChanged.connect(self.choose)
        left.addWidget(self.list, 1)
        left.addLayout(row(button("上移", lambda: self.move(-1)), button("下移", lambda: self.move(1)),
                           button("移除", self.remove), None, button("更新停留", self.change_wait)))
        controls = QGroupBox("任务执行")
        controls.setFixedWidth(320)
        right = QVBoxLayout(controls)
        self.repeat = spin(0, 999, 1, " 轮")
        self.repeat.setSpecialValueText("持续循环")
        self.clock = QTimeEdit(QTime.currentTime().addSecs(600))
        self.clock.setDisplayFormat("HH:mm")
        self.clock.setMinimumHeight(32)
        self.daily = QCheckBox("每日执行")
        self.daily.toggled.connect(self.arm)
        right.addLayout(row(QLabel("循环"), self.repeat, None))
        right.addLayout(row(self.daily, self.clock, None))
        right.addWidget(self.notice)
        self.progress = QProgressBar()
        self.progress.setValue(0)
        right.addWidget(self.progress)
        self.detail = QLabel()
        right.addWidget(self.detail)
        right.addStretch()
        self.start_btn = button("开始巡航", self.begin, "primary")
        self.pause_btn = button("暂停", self.pause)
        self.stop_btn = button("结束任务", self.stop, "danger")
        right.addWidget(self.start_btn)
        right.addLayout(row(self.pause_btn, self.stop_btn))
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 8, 0, 0)
        layout.addWidget(self.editor, 1)
        layout.addWidget(controls)
        self._build_new_dialog()
        self.live.completed.connect(self.result)
        self.live.resetting.connect(self.lost)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(200)
        self.controls()

    @property
    def active(self):
        return self.mode != "idle"

    def load_room(self, folder):
        if self.new_dialog.isVisible():
            self.new_dialog.reject()
        self.daily.setChecked(False)
        self.path = Path(folder) / "patrol.json"
        self.plans = {}
        self.error = False
        try:
            if self.path.exists():
                plans = json.loads(self.path.read_text(encoding="utf8"))
                if not isinstance(plans, dict):
                    raise ValueError()
                for plan in plans.values():
                    if (type(plan["repeat"]) is not int or not 0 <= plan["repeat"] <= 999
                            or not isinstance(plan["steps"], list) or not plan["steps"]
                            or not all(map(valid_step, plan["steps"]))):
                        raise ValueError()
                self.plans = plans
        except (ValueError, KeyError, TypeError, OSError, OverflowError):
            self.error = True
        self._populate_saved()
        if self.error:
            self.notice.setText("任务文件异常，已禁止覆盖 patrol.json")

    def update_points(self, items):
        self.points.clear()
        for wp in items:
            self.points.addItem(f'[{wp["id"]}] {point(wp)[0]}', point(wp))

    def _build_new_dialog(self):
        # Keep the main window's emergency stop accessible while naming a route.
        self.new_dialog = QDialog(self)
        self.new_dialog.setWindowTitle("新建巡航任务")
        self.new_dialog.setMinimumWidth(380)
        layout = QVBoxLayout(self.new_dialog)
        layout.setContentsMargins(20, 18, 20, 18)
        layout.setSpacing(10)
        layout.addWidget(QLabel("任务名称"))
        self.new_name = QLineEdit()
        self.new_name.setMinimumHeight(36)
        layout.addWidget(self.new_name)
        self.new_hint = QLabel()
        self.new_hint.setWordWrap(True)
        layout.addWidget(self.new_hint)
        self.create_btn = button("创建草稿", self._create_draft, "primary")
        self.create_btn.setDefault(True)
        layout.addLayout(row(None, button("取消", self.new_dialog.reject), self.create_btn))
        self.new_name.textChanged.connect(self._validate_name)
        self.new_dialog.finished.connect(self.controls)

    def _populate_saved(self, name=None):
        self.saved.clear()
        self.saved.addItems(self.plans.keys())
        # With a placeholder, Qt leaves the selection empty even after adding items.
        if self.plans:
            self.saved.setCurrentIndex(self.saved.findText(name) if name else 0)
        self.load_selected()

    def new(self):
        if self.active or self.schedule is not None:
            return
        if self.error:
            self.notice.setText("任务文件异常，请先检查当前房间的 patrol.json")
            return
        number = 1
        while f"巡航任务 {number}" in self.plans or f"巡航任务 {number}" == self.name.text().strip():
            number += 1
        self.new_name.setText(f"巡航任务 {number}")
        self._validate_name()
        self.new_dialog.show()
        self.controls()
        self.new_name.setFocus()
        self.new_name.selectAll()

    def _validate_name(self):
        name = self.new_name.text().strip()
        error = ""
        if not name:
            error = "请输入任务名称"
        elif len(name.encode("utf-16-le")) // 2 > self.name.maxLength():
            error = "任务名称最多 40 个字符"
        elif name in self.plans:
            error = "当前房间已有同名任务，请换一个名称"
        current = self.saved.currentText()
        original = self.plans.get(current, {"repeat": 1, "steps": []})
        dirty = (current != self.name.text().strip() or self.steps != original["steps"]
                 or self.repeat.value() != original["repeat"])
        self.create_btn.setEnabled(not error)
        self.create_btn.setText("放弃修改并新建" if dirty else "创建草稿")
        self.new_hint.setText(error or ("当前路线有未保存的修改。若要保留，请取消并先保存任务。"
                                        if dirty else "创建后请选择点位，点击「添加」，再保存任务。"))
        return not error

    def _create_draft(self):
        if not self.new_dialog.isVisible() or self.active or self.schedule is not None:
            return
        if not self._validate_name():
            return
        name = self.new_name.text().strip()
        self.new_dialog.accept()
        self.saved.setCurrentIndex(-1)
        self.load_selected()
        self.saved.setPlaceholderText("新任务 · 未保存")
        self.name.setText(name)
        self.wait.setValue(5)
        self.notice.setText("已新建草稿，请选择点位并点击「添加」" if self.points.count()
                            else "已新建草稿，请先在「点位管理」记录点位")
        self.points.setFocus()

    def load_selected(self):
        name = self.saved.currentText()
        self.saved.setPlaceholderText("选择已保存任务" if self.plans else "暂无已保存任务")
        self.delete_btn.setEnabled(bool(name))
        plan = self.plans.get(name, {"repeat": 1, "steps": []})
        self.name.setText(name)
        self.repeat.setValue(plan["repeat"])
        self.steps = [s.copy() for s in plan["steps"]]
        self.refresh(0)
        self.notice.setText("可直接执行，修改后请保存" if self.steps else "请先添加点位")
        self.progress.setValue(0)

    def persist(self, plans, name):
        if self.error:
            self.notice.setText("原文件异常，未覆盖")
            return
        try:
            save(self.path, plans)
        except (OSError, ValueError) as exc:
            self.notice.setText(str(exc))
            return
        self.plans = plans
        self._populate_saved(name)
        self.notice.setText("任务已保存" if name else "任务已删除")

    def store(self):
        name = self.name.text().strip()
        if not name or not self.steps:
            self.notice.setText("请填写任务名称" if not name else "请选择点位并点击「添加」后再保存")
            return
        if name in self.plans and QMessageBox.question(self, "保存", f"覆盖「{name}」？",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
            return
        self.persist({**self.plans, name: dict(repeat=self.repeat.value(), steps=self.steps)}, name)

    def delete(self):
        name = self.saved.currentText()
        if name and QMessageBox.question(self, "删除", f"删除「{name}」？",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No) == QMessageBox.Yes:
            self.persist({k:v for k,v in self.plans.items() if k != name}, "")

    def choose(self, i):
        if 0 <= i < len(self.steps):
            self.wait.setValue(self.steps[i][4])

    def refresh(self, selected):
        self.list.clear()
        for i, (label, x, y, _, delay) in enumerate(self.steps):
            self.list.addItem(f"{i+1:02}    {label}     ({x:.2f}, {y:.2f})     停留 {delay} 秒")
        self.list.setCurrentRow(min(selected, len(self.steps)-1))

    def add(self):
        wp = self.points.currentData()
        if wp:
            self.steps.append([*wp, self.wait.value()])
            self.refresh(len(self.steps)-1)
            self.notice.setText(f"已添加第 {len(self.steps)} 站，可继续添加或点击「保存任务」")
        else:
            self.notice.setText("请先在点位管理中记录点位")

    def move(self, offset):
        i = self.list.currentRow()
        j = i + offset
        if i >= 0 and 0 <= j < len(self.steps):
            self.steps[i], self.steps[j] = self.steps[j], self.steps[i]
            self.refresh(j)

    def change_wait(self):
        i = self.list.currentRow()
        if i >= 0:
            self.steps[i][4] = self.wait.value()
            self.refresh(i)

    def remove(self):
        i = self.list.currentRow()
        if i >= 0:
            self.steps.pop(i)
            self.refresh(i)
            self.notice.setText(f"剩余 {len(self.steps)} 站，修改后请保存" if self.steps else "请先添加点位")

    def controls(self):
        armed = self.schedule is not None
        if (self.active or armed) and self.new_dialog.isVisible():
            self.new_dialog.reject()
        naming = self.new_dialog.isVisible()
        self.editor.setEnabled(not self.active and not armed and not naming)
        self.repeat.setEnabled(not self.active and not armed and not naming)
        self.daily.setEnabled(not naming)
        self.clock.setEnabled(not self.active and not armed)
        self.start_btn.setEnabled(not self.active and not naming)
        self.pause_btn.setText("继续" if self.mode.startswith("paused") else "暂停")
        self.pause_btn.setEnabled(self.mode in ("moving", "waiting", "paused", "paused_wait"))
        self.stop_btn.setEnabled(self.active)

    def arm(self, checked):
        if checked and (not self.steps or self.active):
            self.daily.setChecked(False)
            self.notice.setText("请先编排任务并结束当前作业")
            return
        self.schedule = self.clock.time().toString("HH:mm") if checked else None
        self.last_day = datetime.now().date() if datetime.now().strftime("%H:%M") == self.schedule else None
        if checked:
            self.notice.setText("本次会话每日 " + self.schedule + " 执行，未就绪时跳过")
        self.controls()

    def check(self, steps):
        if not steps:
            return "请先添加点位"
        if self.live.canvas.busy or self.active:
            return "已有任务执行中"
        if self.live.blocked():
            return self.live.blocked()
        current = [self.points.itemData(i) for i in range(self.points.count())]
        for step in steps:
            if not valid_step(step) or step[:4] not in current:
                return f"点位 {step[0]} 已变化，请重新添加"
            if not self.live.canvas.grid.free(*step[1:3]):
                return f"点位 {step[0]} 不在空闲区"
        return ""

    def begin(self, dock=None, plan=None, name=None):
        if self.active:
            return False
        steps = [[*dock, 0]] if dock else (plan["steps"] if plan else self.steps)
        reason = self.check(steps)
        if reason:
            self.notice.setText(reason)
            self.host.append_log("任务", reason)
            return False
        self.route = [s.copy() for s in steps]
        self.localization_pause = False
        self.loops = 1 if dock else (plan["repeat"] if plan else self.repeat.value())
        self.title = "返回充电点" if dock else (name or self.name.text().strip() or "临时巡航")
        self.recharge = bool(dock)
        self.started = time.monotonic()
        self.revision = self.live.revision
        self.index, self.lap = 0, 1
        self.live.reserved = True
        self.live.canvas.trail.clear()
        self.dispatch()
        return self.active

    def dispatch(self):
        reason = self.live.blocked()
        if reason or self.revision != self.live.revision:
            self.finish(reason or "地图发生变化")
            return
        step = self.route[self.index]
        self.mode = "moving"
        self.live.canvas.goal = tuple(step[1:4])
        self.live.canvas.update()
        if not self.live.start_goal(owned=True):
            self.finish("目标下发失败")
            return
        self.controls()
        self.progress.setValue(int(100*self.index/len(self.route)))
        self.notice.setText(f"{self.title} · 第 {self.lap} 轮\n{self.index+1}/{len(self.route)}  前往 {step[0]}")
        self.host.append_log("任务", self.notice.text())
        if not self.recharge and self.route == self.steps:
            self.list.setCurrentRow(self.index)

    def result(self, state, message):
        if not self.active:
            return
        if self.mode == "stopping":
            self.finish(self.stop_reason)
        elif (self.mode == "pausing" and state == "canceled") or (
                state == "localization_lost" and self.mode in ("moving", "pausing")
                and not self.recharge and self.revision == self.live.revision):
            if state == "localization_lost":
                self.localization_pause = True
            self.mode = "paused"
            self.notice.setText("已暂停，继续时重新前往当前点")
            self.controls()
        elif state == "success" and self.mode in ("moving", "pausing"):
            paused = self.mode == "pausing"
            self.mode = "paused_wait" if paused else "waiting"
            self.remaining = self.route[self.index][4]
            self.deadline = time.monotonic() + self.remaining
            self.progress.setValue(int(100*(self.index+1)/len(self.route)))
            self.notice.setText("已暂停" if paused else "已到达 " + self.route[self.index][0])
            self.controls()
        else:
            self.finish(message)

    def pause_for_localization(self):
        if self.active and self.mode != "stopping":
            self.localization_pause = True
            if self.mode in ("moving", "waiting"):
                self.pause()
            self.notice.setText("定位异常，等待停车确认。重新定位后请手动继续。")

    def pause(self):
        if self.mode == "moving":
            self.mode = "pausing"
            self.notice.setText("请求暂停，等待 Nav2 确认")
            self.live.cancel_goal()
        elif self.mode == "waiting":
            self.remaining = max(0, self.deadline-time.monotonic())
            self.mode = "paused_wait"
            self.notice.setText("已暂停停留计时")
        elif self.mode.startswith("paused"):
            if self.live.blocked():
                self.notice.setText(self.live.blocked())
                return
            self.localization_pause = False
            if self.mode == "paused":
                self.dispatch()
            else:
                self.mode = "waiting"
                self.deadline = time.monotonic()+self.remaining
        self.controls()

    def stop(self, reason="任务已取消"):
        if not self.active:
            return
        if self.live.canvas.busy:
            self.mode = "stopping"
            self.stop_reason = reason
            self.live.cancel_goal()
            self.notice.setText("等待 Nav2 确认结束，请核实车辆状态")
            self.controls()
        else:
            self.finish(reason)

    def lost(self):
        if self.active:
            self.finish("连接中断，任务状态未知")

    def finish(self, message, success=False):
        self.host.center.record(self.title, message, time.monotonic()-self.started, success)
        self.mode = "idle"
        self.localization_pause = False
        self.live.reserved = False
        self.live.update_controls()
        self.notice.setText(message)
        self.live.task.setText(message)
        self.host.append_log("任务", message)
        self.detail.clear()
        self.controls()
        if self.recharge:
            self.recharge = False
            self.host.center.arrived(success, message)

    def tick(self):
        now = datetime.now()
        if self.schedule == now.strftime("%H:%M") and self.last_day != now.date():
            self.last_day = now.date()
            if not self.begin():
                self.host.append_log("定时任务", "本次未执行")
        if not self.active:
            return
        if (self.localization_pause and self.mode in ("pausing", "paused", "paused_wait")
                and self.revision == self.live.revision):
            return
        if self.mode != "stopping" and (self.revision != self.live.revision or self.live.blocked()):
            self.stop(self.live.blocked() or "地图变化，任务结束")
        if self.mode == "moving":
            self.detail.setText(self.live.task.text() + " · " + self.live.stats.text().splitlines()[0])
        if self.mode != "waiting":
            return
        remaining = self.deadline - time.monotonic()
        self.detail.setText(f"停留剩余 {max(0, math.ceil(remaining))} 秒")
        self.live.task.setText("巡航 · " + self.detail.text())
        if remaining > 0:
            return
        self.index += 1
        if self.index == len(self.route):
            if self.loops and self.lap >= self.loops:
                self.finish("任务完成", True)
                return
            self.index = 0
            self.lap += 1
        self.dispatch()
