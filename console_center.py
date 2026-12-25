"""Diagnostics, local preferences, statistics, charging and the paired mobile UI."""
from datetime import datetime
import hashlib
import ipaddress
import json
from pathlib import Path
import re
import subprocess
import time

from PyQt5.QtCore import QTimer, Qt
from PyQt5.QtNetwork import QNetworkInterface
from PyQt5.QtWidgets import (QTabWidget, QWidget, QVBoxLayout, QFormLayout, QLabel, QLineEdit,
                             QCheckBox, QComboBox, QPlainTextEdit, QFileDialog)
from console_common import save, button, row, spin
from remote_console import Remote
from patrol import point


def load(path, default):
    try:
        obj = json.loads(path.read_text(encoding="utf8"))
        if isinstance(obj, type(default)):
            return obj
    except (ValueError, OSError):
        pass
    return default


def preferences(directory):
    defaults = dict(ip="192.168.1.162", can="can0", network="有线连接 2",
                    threshold=20, rviz=True, port=8443, fine_position=False, localization_auto_pause=False,
                    # In 3D GICP mode, brief message/TF gaps should first hold
                    # the speed command and verify the pose again.  A full
                    # manual relocalization remains required for real loss.
                    primary_recheck=True, primary_auto_locate=True)
    cfg = {**defaults, **load(directory/"settings.json", {})}
    cfg["localization_auto_pause"] = cfg["localization_auto_pause"] is not False
    cfg["primary_recheck"] = cfg["primary_recheck"] is True
    cfg["primary_auto_locate"] = cfg["primary_auto_locate"] is True
    return cfg


class Center(QTabWidget):
    def __init__(self, host):
        super().__init__()
        self.host, self.live, self.patrol = host, host.live_map, host.patrol
        self.files = host.console_dir
        self.remote = Remote(self)
        self.remote.request.connect(self.command)
        self.history = load(self.files/"history.json", [])
        self.response = ""
        self.low_count = 0
        self.pending_return = False
        self.docking = False
        self.charging = False
        self.last_charging = 0
        self.last_dock = 0
        self.goal_start = None
        self.live.dock_event.connect(self.dock_event)
        self.live.resetting.connect(self.disconnected)
        self.live.completed.connect(self.goal_result)
        self.live.started.connect(self.goal_started)
        self.diag = QPlainTextEdit()
        self.diag.setReadOnly(True)
        v = self.page("故障诊断")
        v.addWidget(self.diag)
        v.addLayout(row(button("重新检测", host.refresh_hardware_status),
                        button("导出诊断报告", self.export), None))
        v = self.page("运行统计")
        self.summary = QLabel()
        self.history_view = QPlainTextEdit()
        self.history_view.setReadOnly(True)
        v.addWidget(self.summary)
        v.addWidget(self.history_view)
        self.show_history()
        v = self.page("配置中心")
        form = QFormLayout()
        cfg = host.cfg
        self.ip = QLineEdit(cfg["ip"])
        self.can = QLineEdit(cfg["can"])
        self.network = QLineEdit(cfg["network"])
        self.rviz = QCheckBox("启动 Nav2 时打开 RViz2")
        self.rviz.setChecked(cfg["rviz"])
        self.fine = QCheckBox("1 厘米精调（实验）")
        self.fine.setChecked(cfg.get("fine_position") is True)
        self.fine.setToolTip("默认容差 3 厘米。精调会增加计算负担，定位读数不代表实车绝对精度。重启 Nav2 后生效。")
        self.auto_pause = QCheckBox("定位异常时自动暂停（关闭后继续导航）")
        self.auto_pause.setChecked(cfg["localization_auto_pause"])
        self.auto_pause.setToolTip("关闭后，匹配偏低或定位监测通信中断只提醒，保留最后一次三维校正并继续使用轮速里程计导航。请现场看护车辆。")
        self.auto_locate = QCheckBox("自动三维定位（停稳后核对车位和朝向，不发车）")
        self.auto_locate.setChecked(cfg["primary_auto_locate"])
        self.auto_locate.setToolTip("仅三维 GICP。启动或三维反馈中断后自动搜索，定位不确定时请手动核对。已取消的任务不会恢复。")
        self.primary_recheck = QCheckBox("短时波动自动复核（先停车，复核通过后自动继续当前任务）")
        self.primary_recheck.setChecked(cfg["primary_recheck"])
        self.primary_recheck.setToolTip("仅三维 GICP。短时中断或轻微失配时拦截导航速度，最多复核至上次可靠定位后 1.2 秒。"
                                        "严重失配、跳变或超时仍取消任务，需停稳后手动确认。")
        self.threshold = spin(5, 60, cfg["threshold"], " %")
        self.port = spin(1024, 65535, cfg["port"], "")
        for title, widget in (("雷达 IP", self.ip), ("雷达网络连接名", self.network),
                              ("底盘 CAN 接口", self.can), ("低电量阈值", self.threshold),
                              ("手机端口", self.port), ("可视化", self.rviz), ("到点容差", self.fine),
                              ("二维定位", self.auto_pause), ("三维定位", self.auto_locate),
                              ("三维导航", self.primary_recheck)):
            widget.setMinimumHeight(30)
            form.addRow(title, widget)
        v.addLayout(form)
        self.config_info = QLabel("定位保护更改后，请在车停稳时点「全部停止」，再启动导航。")
        self.config_info.setWordWrap(True)
        save_row = row(button("保存配置", self.store, "primary"), self.config_info)
        save_row.setStretch(1, 1)
        v.addLayout(save_row)
        v.addStretch()
        v = self.page("自动回充")
        self.dock = QComboBox()
        self.auto = QCheckBox("本次会话启用低电量自动返航")
        self.enable_driver = QCheckBox("已接入充电桩，抵达后调用 /dock/start")
        self.dock_status = QLabel()
        self.dock_status.setWordWrap(True)
        self.dock_status.setStyleSheet("color:#175cd3;font-weight:bold")
        v.addLayout(row(QLabel("回充等待点"), self.dock, button("保存回充点", self.save_dock)))
        v.addWidget(self.auto)
        v.addWidget(self.enable_driver)
        hint = QLabel("请选充电桩前的等待点。连续两次有效电量低于或等于阈值才触发。"
                      "未接入对接服务时只返回等待点。充电需 /dock/charging 反馈确认。")
        hint.setWordWrap(True)
        v.addWidget(hint)
        v.addWidget(self.dock_status)
        v.addLayout(row(button("立即返回", self.request_return, "primary"),
                        button("取消回充", self.abort_return, "danger"), None))
        v.addStretch()
        self.auto.toggled.connect(self.arm_return)
        v = self.page("手机控制")
        self.address = QComboBox()
        self.address.setEditable(True)
        self.address.addItems(sorted({a.toString() for a in QNetworkInterface.allAddresses()
                              if a.toIPv4Address() and ":" not in a.toString() and
                              ipaddress.IPv4Address(a.toString()).is_private and not a.isLoopback()}))
        self.address.addItem("127.0.0.1")
        self.web_btn = button("开启手机控制", self.toggle_web, "primary")
        v.addLayout(row(QLabel("监听本机地址"), self.address, self.web_btn))
        self.web_info = QPlainTextEdit()
        self.web_info.setReadOnly(True)
        self.web_info.setPlainText("默认关闭。选择与手机在同一局域网的本机地址。127.0.0.1 仅限电脑本机。")
        v.addWidget(self.web_info)
        tip = QLabel("仅在可信局域网内使用。浏览器首次连接需核对自签名证书指纹。"
                     "关闭远控会使配对码失效，已开始的导航仍需单独取消。")
        tip.setWordWrap(True)
        v.addWidget(tip)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(500)

    def page(self, title):
        panel = QWidget()
        self.addTab(panel, title)
        return QVBoxLayout(panel)

    def store(self):
        try:
            ip = str(ipaddress.IPv4Address(self.ip.text().strip()))
            interface = self.can.text().strip()
            if not re.fullmatch("[a-zA-Z][a-zA-Z0-9_]{0,14}", interface):
                raise ValueError("请填写有效的 CAN 接口名")
            cfg = dict(ip=ip, can=interface, network=self.network.text().strip(),
                       threshold=self.threshold.value(), port=self.port.value(), rviz=self.rviz.isChecked(),
                       fine_position=self.fine.isChecked(), localization_auto_pause=self.auto_pause.isChecked(),
                       primary_recheck=self.primary_recheck.isChecked(),
                       primary_auto_locate=self.auto_locate.isChecked())
            save(self.files/"settings.json", cfg)
            self.host.cfg = cfg
            self.host._init_service_specs()
            if self.host.primary_session:
                mode = "自动暂停" if cfg["localization_auto_pause"] else "仅提醒"
                self.config_info.setText(f"已保存为「{mode}」。停稳后点「全部停止」，重新启动 Nav2 生效。")
            elif self.host.auto_pause != cfg["localization_auto_pause"]:
                current = "自动暂停" if self.host.auto_pause else "仅提醒"
                self.config_info.setText(f"已保存。当前仍为「{current}」，停稳后点「全部停止」，再启动导航生效。")
            else:
                self.config_info.setText("配置已保存，下一次启动相关服务时生效。")
        except (ValueError, OSError) as exc:
            self.config_info.setText(str(exc))

    def record(self, title, message, duration, success):
        self.history = self.history[-499:] + [dict(at=datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
             room=self.host.current_map_name(), task=title, result=message,
             elapsed=round(duration, 1), success=success)]
        try:
            save(self.files/"history.json", self.history)
        except OSError as exc:
            self.host.append_log("统计", str(exc))
        self.show_history()

    def goal_started(self):
        if not self.patrol.active:
            self.goal_title = "轨迹回放" if self.live.route_active else "单点导航"
            self.goal_start = time.monotonic()

    def goal_result(self, state, message):
        if self.goal_start is not None:
            self.record(self.goal_title, message, time.monotonic()-self.goal_start, state == "success")
            self.goal_start = None
        if self.pending_return and state not in ("success", "canceled"):
            self.pending_return = False
            self.dock_status.setText("原任务结果异常，未返航")

    def show_history(self):
        total = len(self.history)
        count = sum(item["success"] for item in self.history)
        duration = sum(item["elapsed"] for item in self.history)
        self.summary.setText(f"最近 {total} 次任务　完成 {count} 次　完成率 {count/max(1,total):.1%}　累计 {duration/60:.1f} 分钟")
        self.history_view.setPlainText("\n".join(
            f'{e["at"]}   {e["room"]} · {e["task"]}   {e["result"]}   {e["elapsed"]} 秒'
            for e in reversed(self.history)) or "暂无任务记录")

    def diagnostics(self):
        h, m = self.host, self.live
        lines = [f"{h.current_map_name()}   {datetime.now():%Y-%m-%d %H:%M:%S}",
                 f"{h.lbl_lidar.text()}    {h.lbl_can.text()}    {h.lbl_battery.text()}    {h.lbl_estop.text()}",
                 f"地图与定位    {m.blocked() or '已就绪'}",
                 "定位保护    " + ("自动暂停" if h.auto_pause else "仅提醒"),
                 f"雷达匹配    {m.localization_text()}    有效点 {m.guard.get('points', 0)}    扇区 {m.guard.get('sectors', 0)}/12",
                 "导航服务    " + ("可用" if m.ready else "未就绪，请检查 Nav2 日志"),
                 "TF  map → base_link    " + ("已更新" if m.canvas.pose else "无近期位姿，请检查定位和里程计")]
        for k, name, tip in (("scan","激光 /scan","检查点云转换、雷达模式和 TF"),
                             ("imu","惯导 /livox/imu","检查雷达供电和网络"),
                             ("odom","里程计 /odom","检查底盘驱动和 CAN")):
            rate = m.rates.get(k) if m.watch.isActive() else None
            lines.append(name + "    " + ("等待 Nav2 采样" if rate is None else
                         f"{rate:.1f} Hz" if rate else "无数据，请" + tip))
        lines += ["运行中    " + ("、".join(h.service_buttons[k][1] for k in h.processes if h._running(k)) or "无"),
                  "异常记录（最近 6 条）"]
        lines += [s for s in h.log_view.toPlainText().splitlines()
                  if re.search(r"ERROR|FATAL|失败|异常|未确认|中断|中止", s, re.I)][-6:]
        self.diag.setPlainText("\n".join(lines))

    def export(self):
        path, _ = QFileDialog.getSaveFileName(self, "导出诊断", "diagnostics.txt", "文本 (*.txt)")
        if path:
            self.diagnostics()
            try:
                Path(path).write_text(self.diag.toPlainText()+"\n"+self.summary.text()+"\n"+
                                      self.history_view.toPlainText(), encoding="utf8")
                self.host.append_log("诊断", "已保存报告")
            except OSError as exc:
                self.host.append_log("诊断", str(exc))

    def load_room(self, folder):
        self.dock_path = Path(folder)/"return_point.json"
        self.saved_dock = load(self.dock_path, [])
        self.auto.setChecked(False)
        self.enable_driver.setChecked(False)
        self.low_count = 0
        self.pending_return = False
        self.dock_status.setText("请确认回充等待点")

    def update_points(self, items):
        self.dock.clear()
        self.dock.addItem("未设置", None)
        for wp in items:
            pt = point(wp)
            self.dock.addItem(pt[0], pt)
            if pt == self.saved_dock:
                self.dock.setCurrentIndex(self.dock.count()-1)
        if self.dock.currentData() is None:
            self.auto.setChecked(False)

    def save_dock(self):
        try:
            self.auto.setChecked(False)
            pt = self.dock.currentData() or []
            save(self.dock_path, pt)
            self.saved_dock = pt
            self.dock_status.setText("已保存 " + pt[0] if pt else "回充点已清除")
        except OSError as exc:
            self.dock_status.setText(str(exc))

    def arm_return(self, checked):
        self.low_count = 0
        if checked and not self.saved_dock:
            self.auto.setChecked(False)
            self.dock_status.setText("请先保存回充点")

    def battery(self, pct):
        if not self.auto.isChecked():
            return
        self.low_count = self.low_count+1 if pct is not None and 0 < pct <= self.host.cfg["threshold"] else 0
        if self.low_count >= 2:
            self.auto.setChecked(False)
            self.request_return()

    def request_return(self):
        if self.docking or self.patrol.recharge or self.pending_return or self.charging:
            return
        if not self.saved_dock or self.dock.currentData() != self.saved_dock:
            self.dock_status.setText("请先保存有效回充点")
            return
        if self.live.blocked():
            self.dock_status.setText("无法返航 · " + self.live.blocked())
            self.host.append_log("回充", self.dock_status.text())
            return
        self.auto.setChecked(False)
        self.patrol.daily.setChecked(False)
        self.pending_return = True
        self.return_deadline = time.monotonic()+10
        self.dock_status.setText("等待结束当前任务")
        if self.patrol.active:
            self.patrol.stop("低电量或手动返航")
        elif self.live.canvas.busy:
            self.live.cancel_goal()

    def arrived(self, ok, message):
        if not ok:
            self.dock_status.setText("返航中断 · " + message)
        elif not self.enable_driver.isChecked():
            self.dock_status.setText("已到回充点，等待人工对接")
        elif not self.live.blocked() and self.live.write(cmd="dock", action="start"):
            self.docking = True
            self.last_dock = time.monotonic()
            self.dock_status.setText("已请求对接，等待反馈")
        else:
            self.dock_status.setText("已到回充点，对接请求未发送")
        self.host.append_log("回充", self.dock_status.text())

    def dock_event(self, event):
        if event["kind"] == "charging":
            was = self.charging
            self.last_charging = time.monotonic()
            self.charging = event["active"]
            if self.charging:
                self.docking = False
                self.dock_status.setText("充电桩已确认充电中")
            elif was:
                self.dock_status.setText("充电已停止")
        elif self.docking:
            if not event["success"]:
                self.dock_status.setText("服务失败，请核实：" + event["message"])
                if event["action"] == "start":
                    self.docking = False
            elif event["action"] == "cancel":
                self.docking = False
                self.dock_status.setText("对接服务已确认取消")
            else:
                self.dock_status.setText("对接服务已应答，等待实际充电反馈")

    def abort_return(self):
        if self.pending_return:
            self.dock_status.setText("已取消等待返航")
        self.pending_return = False
        if self.patrol.recharge:
            self.patrol.stop()
        if self.docking:
            sent = self.live.write(cmd="dock", action="cancel")
            self.dock_status.setText("已请求取消对接，请核实" if sent else "取消对接请求未发送，请核实桩状态")

    def disconnected(self):
        self.pending_return = False
        self.auto.setChecked(False)
        if self.docking or self.charging:
            self.dock_status.setText("连接中断，请核实充电状态")
        self.goal_result("failed", "连接中断，结果未知")

    def toggle_web(self):
        if self.remote.server:
            self.remote.close()
            self.web_btn.setText("开启手机控制")
            self.web_info.setPlainText("远控已关闭，旧配对码已失效。")
            return
        try:
            url, key, sha = self.remote.start(self.address.currentText().strip(), self.port.value())
            self.web_btn.setText("关闭手机控制")
            self.web_info.setPlainText(f"手机浏览器打开  {url}\n\n配对码  {key}\n\n证书 SHA-256\n{sha}")
            self.publish()
        except (OSError, ValueError, subprocess.SubprocessError) as exc:
            self.web_info.setPlainText(str(exc))

    def state(self):
        h, m, p = self.host, self.live, self.patrol
        points = [p.points.itemData(i) for i in range(p.points.count())]
        version = hashlib.sha256(json.dumps([h.current_map_name(), points, p.plans,
                                             self.saved_dock, m.revision]).encode()).hexdigest()
        allowed = ["estop"]
        if p.active or m.canvas.busy or self.pending_return or self.docking:
            allowed.append("cancel")
        if p.mode in ("moving", "waiting"):
            allowed.append("pause")
        if not m.blocked():
            if p.mode.startswith("paused"):
                allowed.append("resume")
            if not p.active and not m.canvas.busy and not self.pending_return:
                if points:
                    allowed.append("go")
                if p.plans:
                    allowed.append("patrol")
                if self.saved_dock:
                    allowed.append("return")
        return dict(room=h.current_map_name(), battery=h.lbl_battery.text(), estop=h.lbl_estop.text(),
                    ready=m.blocked() or "导航就绪", task=p.notice.text() if p.active else m.task.text(),
                    stats=m.stats.text(), dock=self.dock_status.text(), version=version, allowed=allowed,
                    points=[v[0] for v in points], plans=list(p.plans), response=self.response)

    def publish(self):
        self.remote.server.state = json.dumps(self.state(), ensure_ascii=False).encode()

    def command(self, server, cmd, stamp):
        if self.remote.server is not server or time.monotonic()-stamp > 2:
            return
        state = self.state()
        a, i = cmd["action"], cmd.get("index")
        h, p = self.host, self.patrol
        if a != "estop" and (a not in state["allowed"] or cmd.get("version") != state["version"]):
            self.response = "状态变化，未执行，请重新选择"
            return
        self.response = datetime.now().strftime("%H:%M:%S") + " 已处理请求，请查看任务状态"
        if a == "estop":
            h.request_estop(True)
        elif a == "cancel":
            self.abort_return()
            if p.active:
                p.stop()
            else:
                self.live.cancel_goal()
        elif a in ("pause", "resume"):
            p.pause()
        elif a == "return":
            self.request_return()
        elif a == "go" and type(i) is int and 0 <= i < h.quick_wp_combo.count():
            h._goto_wp(h.quick_wp_combo.itemData(i))
        elif a == "patrol" and type(i) is int and 0 <= i < len(p.plans):
            name = state["plans"][i]
            if not p.begin(plan=p.plans[name], name=name):
                self.response = p.notice.text()
        else:
            self.response = "请求无效"
        h.append_log("手机控制", a)
        self.publish()

    def tick(self):
        if self.isVisible() and self.currentIndex() == 0:
            self.diagnostics()
        if self.remote.server:
            self.publish()
        if self.pending_return:
            if self.live.blocked() or time.monotonic() > self.return_deadline:
                self.pending_return = False
                self.dock_status.setText("当前任务未确认结束或导航不可用，未返航")
            elif not self.live.canvas.busy and not self.patrol.active:
                self.pending_return = False
                if self.patrol.begin(dock=self.saved_dock):
                    self.dock_status.setText("正在返回 " + self.saved_dock[0])
                else:
                    self.dock_status.setText(self.patrol.notice.text())
        if self.docking and time.monotonic()-self.last_dock > 120:
            self.dock_status.setText("对接超时，未确认充电，请核实桩状态")
        if self.charging and time.monotonic()-self.last_charging > 10:
            self.dock_status.setText("充电反馈过期，请核实桩状态")
