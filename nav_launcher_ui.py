#!/usr/bin/env python3
"""
Ranger 移动机器人作业控制台 (ROS 2 Humble / PyQt5)
面向 AgileX Ranger Mini 3.0 + Livox Mid-360s
"""
import json
import math
import os
import re
import shlex
import shutil
import signal
import secrets
import subprocess
import sys
import tarfile
import tempfile
import time
from datetime import datetime

from PyQt5.QtCore import QEasingCurve, QPointF, QProcess, QPropertyAnimation, QTimer, Qt, pyqtProperty
from PyQt5.QtGui import QColor, QFont, QFontDatabase, QPainter, QPainterPath, QIcon, QTextCursor
from PyQt5.QtWidgets import (
    QApplication,
    QComboBox,
    QFileDialog,
    QFrame,
    QGraphicsDropShadowEffect,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QInputDialog,
    QLabel,
    QListWidget,
    QListWidgetItem,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QSizePolicy,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from pathlib import Path
from live_map import LiveMapPage
from shadow_panel import ShadowPanel
from trajectory import TrajectoryPanel
from patrol import Patrol
from map_rules import RulesPage
from console_center import Center, preferences
from console_common import save
from console_header import ConsoleHeader, ICON

WS_ROOT = os.path.dirname(os.path.abspath(__file__))
GPU_ENV = (
    "if command -v nvidia-smi >/dev/null 2>&1; then "
    "export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia; "
    "fi && "
)
ROS_SETUP = (
    f"{GPU_ENV}"
    "source /opt/ros/humble/setup.bash && "
    f"source {shlex.quote(WS_ROOT)}/ros2_ws/install/setup.bash"
)
PCD_PATH = f"{WS_ROOT}/ros2_ws/src/FAST_LIO_ROS2/PCD/scans.pcd"
PCD2PGM_SCRIPT = f"{WS_ROOT}/ros2_ws/scripts/pcd2pgm.py"
TOPOLOGY_SCRIPT = f"{WS_ROOT}/ros2_ws/scripts/build_topology.py"
MAP_EDITOR_SCRIPT = f"{WS_ROOT}/map_editor_ui.py"
MAPS_DIR = os.path.expanduser("~/maps")
BASE_LAUNCH = f"{WS_ROOT}/ros2_ws/src/ranger_ros2/ranger_bringup/launch/ranger_mini_v3.launch.py"
ARBITER_OUTPUT = "/cmd_vel/arbitrated"
ROOM_SERVICES = {"nav2", "fast_lio", "pose_saver", "tcp_bridge"}


LIGHT_STYLE = """
QWidget {
    background: #F5F7FA;
    color: #182230;
    font-family: "LXGW WenKai", "AR PL UKai CN", "Noto Sans CJK SC", sans-serif;
    font-size: 15px;
}
QLabel#pageTitle {
    color: #101828;
    font-size: 19px;
    font-weight: 700;
}
QLabel#subTitle {
    color: #667085;
    font-size: 12px;
}
QLabel#chip {
    background: #EEF2F7;
    color: #475467;
    border-radius: 12px;
    padding: 5px 9px;
    font-size: 13px;
}
QLabel#statusBar {
    background: #EEF4FF;
    color: #175CD3;
    border-radius: 7px;
    padding: 8px 12px;
    font-size: 13px;
}
QGroupBox {
    background: #FFFFFF;
    border: 1px solid #E1E7EF;
    border-radius: 10px;
    margin-top: 14px;
    padding: 16px 14px 14px;
    font-weight: 600;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 12px;
    padding: 0 6px;
    color: #344054;
}
QGroupBox QLabel {
    background: transparent;
}
QPushButton {
    min-height: 36px;
    background: #FFFFFF;
    color: #182230;
    border: 1px solid #CDD5DF;
    border-radius: 7px;
    padding: 4px 14px;
}
QPushButton:hover {
    background: #F8FAFC;
    border-color: #84A3CC;
}
QPushButton:pressed {
    background: #EAF0F8;
}
QPushButton[primary="true"] {
    background: #1769E0;
    color: #FFFFFF;
    border-color: #1769E0;
    font-weight: 600;
}
QPushButton[primary="true"]:hover {
    background: #145BC2;
}
QPushButton[running="true"] {
    background: #ECFDF3;
    color: #067647;
    border: 1px solid #75E0A7;
    font-weight: 600;
}
QPushButton[running="true"]:hover {
    background: #DCFAE6;
}
QPushButton[danger="true"] {
    background: #FFFFFF;
    color: #B42318;
    border: 1px solid #FDA29B;
    font-weight: 600;
}
QPushButton[danger="true"]:hover {
    background: #FEF3F2;
    border-color: #F04438;
}
QPushButton[estopActive="true"] {
    background: #D92D20;
    color: #FFFFFF;
    border: 1px solid #D92D20;
    font-weight: 700;
}
QComboBox {
    min-height: 34px;
    background: #FFFFFF;
    color: #182230;
    border: 1px solid #CDD5DF;
    border-radius: 7px;
    padding: 2px 10px;
}
QComboBox QAbstractItemView {
    background: #FFFFFF;
    color: #182230;
    selection-background-color: #EEF4FF;
    selection-color: #175CD3;
}
QPushButton:disabled, QComboBox:disabled {
    color: #7B8799;
    background: #EFF2F6;
    border-color: #DDE3EB;
}
QLineEdit, QSpinBox, QDoubleSpinBox, QTimeEdit {
    background: #FFFFFF;
    border: 1px solid #CDD5DF;
    border-radius: 6px;
    padding: 2px 8px;
}
QProgressBar {
    border: 1px solid #dce5f1;
    border-radius: 5px;
    text-align: center;
    background: #f0f5fb;
    min-height: 21px;
}
QProgressBar::chunk {
    background: #91c3ff;
    border-radius: 5px;
}
QListWidget {
    background: #FFFFFF;
    color: #182230;
    border: 1px solid #E1E7EF;
    border-radius: 8px;
    padding: 4px;
}
QListWidget::item {
    padding: 7px 10px;
    border-radius: 6px;
}
QListWidget::item:selected {
    background: #EEF4FF;
    color: #175CD3;
    font-weight: 600;
}
QPlainTextEdit {
    background: #F8FAFC;
    color: #344054;
    border: 1px solid #E1E7EF;
    border-radius: 8px;
    font-family: "JetBrains Mono", "Ubuntu Mono", "DejaVu Sans Mono", monospace;
    font-size: 12px;
    padding: 6px;
}
QTabWidget::pane {
    border: 0;
}
QTabBar::tab {
    background: transparent;
    color: #667085;
    padding: 10px 13px;
    font-size: 14px;
}
QTabBar::tab:selected {
    color: #175CD3;
    font-weight: 600;
    border-bottom: 2px solid #175CD3;
}
QTabBar::tab:hover {
    color: #101828;
}
"""


class AnimatedButton(QPushButton):
    """带悬浮柔和投影、点击水波纹扩散、运行中呼吸微光动效的按钮。"""

    def __init__(self, text: str = "", parent=None):
        super().__init__(text, parent)
        self.setCursor(Qt.PointingHandCursor)

        # 悬浮柔和阴影
        self._shadow = QGraphicsDropShadowEffect(self)
        self._shadow.setBlurRadius(0)
        self._shadow.setOffset(0, 0)
        self._shadow.setColor(QColor(23, 105, 224, 55))
        self.setGraphicsEffect(self._shadow)

        self._shadow_anim = QPropertyAnimation(self._shadow, b"blurRadius", self)
        self._shadow_anim.setDuration(160)
        self._shadow_anim.setEasingCurve(QEasingCurve.OutCubic)

        # 点击水波纹动画
        self._ripple_progress = 0.0
        self._ripple_center = QPointF(0, 0)
        self._ripple_anim = QPropertyAnimation(self, b"rippleProgress", self)
        self._ripple_anim.setDuration(340)
        self._ripple_anim.setStartValue(0.0)
        self._ripple_anim.setEndValue(1.0)
        self._ripple_anim.setEasingCurve(QEasingCurve.OutCubic)

        # 运行中呼吸微光
        self._pulse_phase = 0
        self._pulse_timer = QTimer(self)
        self._pulse_timer.timeout.connect(self._on_pulse)

    @pyqtProperty(float)
    def rippleProgress(self) -> float:
        return self._ripple_progress

    @rippleProgress.setter
    def rippleProgress(self, val: float):
        self._ripple_progress = val
        self.update()

    def set_pulse(self, active: bool):
        if active and not self._pulse_timer.isActive():
            self._pulse_phase = 0
            self._pulse_timer.start(80)
        elif not active and self._pulse_timer.isActive():
            self._pulse_timer.stop()
            self._pulse_phase = 0
            self.update()

    def _on_pulse(self):
        self._pulse_phase = (self._pulse_phase + 1) % 24
        self.update()

    def enterEvent(self, event):
        if self.property("danger") or self.property("estopActive") == "true":
            self._shadow.setColor(QColor(217, 45, 32, 65))
        elif self.property("running") == "true":
            self._shadow.setColor(QColor(6, 118, 71, 65))
        else:
            self._shadow.setColor(QColor(23, 105, 224, 65))
        self._shadow.setOffset(0, 3)
        self._shadow_anim.stop()
        self._shadow_anim.setStartValue(self._shadow.blurRadius())
        self._shadow_anim.setEndValue(14)
        self._shadow_anim.start()
        super().enterEvent(event)

    def leaveEvent(self, event):
        self._shadow_anim.stop()
        self._shadow_anim.setStartValue(self._shadow.blurRadius())
        self._shadow_anim.setEndValue(0)
        self._shadow_anim.start()
        self._shadow.setOffset(0, 0)
        super().leaveEvent(event)

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self._ripple_center = QPointF(event.pos())
            self._ripple_anim.stop()
            self._ripple_anim.start()
        super().mousePressEvent(event)

    def paintEvent(self, event):
        super().paintEvent(event)
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        clip = QPainterPath()
        clip.addRoundedRect(1, 1, self.width() - 2, self.height() - 2, 7, 7)
        p.setClipPath(clip)

        # 运行中柔和呼吸微光
        if self._pulse_timer.isActive():
            wave = 0.5 - 0.5 * math.cos(2.0 * math.pi * self._pulse_phase / 24.0)
            alpha = int(16 + wave * 34)
            col = QColor(217, 45, 32, alpha) if self.property("estopActive") == "true" else QColor(16, 185, 129, alpha)
            p.fillRect(self.rect(), col)

        # 点击水波纹
        if 0.0 < self._ripple_progress < 1.0:
            max_r = math.hypot(self.width(), self.height()) * 0.85
            r = max_r * self._ripple_progress
            alpha = int(95 * (1.0 - self._ripple_progress))
            if self.property("primary") or self.property("estopActive") == "true":
                col = QColor(255, 255, 255, alpha)
            elif self.property("danger"):
                col = QColor(217, 45, 32, alpha)
            elif self.property("running") == "true":
                col = QColor(6, 118, 71, alpha)
            else:
                col = QColor(23, 105, 224, alpha)
            p.setPen(Qt.NoPen)
            p.setBrush(col)
            p.drawEllipse(self._ripple_center, r, r)
        p.end()


class PixelMascotStrip(QWidget):
    """底部像素风卡通小队条：像素小车机器人 + 像素小宠 + 仙人掌，支持眨眼、巡逻与点击互动。"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedHeight(44)
        self.tick = 0
        self.robot_x = 70.0
        self.robot_dir = 1.0
        self.patrolling = False
        self.estop = False
        self.low_battery = False
        self.jump_ticks = 0

        self.anim_timer = QTimer(self)
        self.anim_timer.timeout.connect(self._step)
        self.anim_timer.start(140)

    def set_state(self, *, patrolling: bool, estop: bool, low_battery: bool):
        self.patrolling = patrolling
        self.estop = estop
        self.low_battery = low_battery

    def mousePressEvent(self, event):
        self.jump_ticks = 6
        self.update()

    def _step(self):
        self.tick += 1
        if self.jump_ticks > 0:
            self.jump_ticks -= 1
        if self.patrolling and not self.estop:
            max_x = max(160.0, self.width() - 250.0)
            self.robot_x += self.robot_dir * 4.5
            if self.robot_x >= max_x:
                self.robot_x = max_x
                self.robot_dir = -1.0
            elif self.robot_x <= 24.0:
                self.robot_x = 24.0
                self.robot_dir = 1.0
        self.update()

    def _px(self, p: QPainter, x: int, y: int, w: int, h: int, color: str, s: int = 3):
        p.fillRect(x, y, w * s, h * s, QColor(color))

    def _draw_ranger_bot(self, p: QPainter, x: int, y: int):
        s = 3
        bob = -2 if (self.tick % 4 == 0 and self.patrolling and not self.estop) else 0
        jump = -6 if self.jump_ticks > 0 else 0
        by = y + bob + jump
        # 顶上迷你 Mid-360s 雷达
        self._px(p, x + 3 * s, by - 2 * s, 4, 2, "#3B82F6", s)
        scan_col = "#38BDF8" if (self.tick % 2 == 0) else "#93C5FD"
        self._px(p, x + 4 * s, by - 2 * s, 2, 1, scan_col, s)
        # 车身
        self._px(p, x + 1 * s, by, 8, 5, "#4F7DF3", s)
        self._px(p, x + 2 * s, by + 1 * s, 6, 3, "#DBEAFE", s)
        # 眼睛（会眨眼）
        if self.tick % 16 != 0:
            self._px(p, x + 3 * s, by + 2 * s, 1, 1, "#1E293B", s)
            self._px(p, x + 6 * s, by + 2 * s, 1, 1, "#1E293B", s)
        else:
            self._px(p, x + 3 * s, by + 2 * s, 1, 1, "#60A5FA", s)
            self._px(p, x + 6 * s, by + 2 * s, 1, 1, "#60A5FA", s)
        # 四个像素小轮子
        wc = "#334155" if (self.tick % 2 == 0 or not self.patrolling) else "#475569"
        self._px(p, x + 1 * s, by + 5 * s, 2, 2, wc, s)
        self._px(p, x + 7 * s, by + 5 * s, 2, 2, wc, s)
        # 状态气泡（急停 ! / 低电量 闪电 / 点击 爱心）
        if self.estop:
            self._px(p, x + 9 * s, by - 3 * s, 1, 3, "#EF4444", s)
            self._px(p, x + 9 * s, by + 1 * s, 1, 1, "#EF4444", s)
        elif self.low_battery:
            self._px(p, x + 9 * s, by - 3 * s, 2, 1, "#F59E0B", s)
            self._px(p, x + 8 * s, by - 2 * s, 2, 1, "#F59E0B", s)
            self._px(p, x + 9 * s, by - 1 * s, 1, 2, "#F59E0B", s)
        elif self.jump_ticks > 0:
            self._px(p, x + 9 * s, by - 2 * s, 1, 1, "#F43F5E", s)
            self._px(p, x + 11 * s, by - 2 * s, 1, 1, "#F43F5E", s)
            self._px(p, x + 9 * s, by - 1 * s, 3, 1, "#F43F5E", s)
            self._px(p, x + 10 * s, by, 1, 1, "#F43F5E", s)

    def _draw_pet(self, p: QPainter, x: int, y: int, body: str, ear: str, sleep: bool = False):
        s = 3
        hop = -4 if (self.jump_ticks > 0) else (-2 if (not sleep and self.tick % 12 == 0) else 0)
        by = y + hop
        # 小耳朵
        self._px(p, x + 1 * s, by - 1 * s, 1, 1, ear, s)
        self._px(p, x + 6 * s, by - 1 * s, 1, 1, ear, s)
        # 身体
        self._px(p, x + 1 * s, by, 6, 5, body, s)
        # 眼睛
        if sleep:
            self._px(p, x + 2 * s, by + 2 * s, 1, 1, "#64748B", s)
            self._px(p, x + 5 * s, by + 2 * s, 1, 1, "#64748B", s)
            # 漂浮 Zzz
            dz = (self.tick % 4) * 2
            self._px(p, x + 6 * s, by - 3 * s - dz, 2, 1, "#94A3B8", 2)
            self._px(p, x + 7 * s, by - 2 * s - dz, 1, 1, "#94A3B8", 2)
            self._px(p, x + 6 * s, by - 1 * s - dz, 2, 1, "#94A3B8", 2)
        else:
            if self.tick % 18 != 0:
                self._px(p, x + 2 * s, by + 2 * s, 1, 1, "#1E293B", s)
                self._px(p, x + 5 * s, by + 2 * s, 1, 1, "#1E293B", s)
        # 小脚
        self._px(p, x + 2 * s, by + 5 * s, 1, 1, ear, s)
        self._px(p, x + 5 * s, by + 5 * s, 1, 1, ear, s)

    def _draw_cactus(self, p: QPainter, x: int, y: int):
        s = 3
        self._px(p, x + 2 * s, y, 2, 6, "#2E7D32", s)
        self._px(p, x, y + 2 * s, 2, 1, "#2E7D32", s)
        self._px(p, x, y + 1 * s, 1, 2, "#2E7D32", s)
        self._px(p, x + 4 * s, y + 3 * s, 2, 1, "#2E7D32", s)
        self._px(p, x + 5 * s, y + 2 * s, 1, 2, "#2E7D32", s)
        self._px(p, x + 2 * s, y - 1 * s, 1, 1, "#F43F5E", s)  # 顶部小红花

    def paintEvent(self, event):
        p = QPainter(self)
        w = self.width()
        # 淡蓝微坡地平线
        p.fillRect(0, 38, w, 6, QColor("#E0ECFF"))
        p.fillRect(0, 36, w, 2, QColor("#C7DDFF"))

        base_y = 18
        # 巡逻小车机器人
        self._draw_ranger_bot(p, int(self.robot_x), base_y)
        # 右侧三只像素小宠（白紫打盹宠 + 橙色方宠 + 紫色小猫）
        rx = max(260, w - 210)
        self._draw_pet(p, rx, base_y + 2, "#CBD5E1", "#94A3B8", sleep=True)
        self._draw_pet(p, rx + 42, base_y + 2, "#D97757", "#B45339", sleep=False)
        self._draw_pet(p, rx + 84, base_y + 2, "#8B74D6", "#6D56B8", sleep=False)
        # 最右小仙人掌
        self._draw_cactus(p, w - 42, base_y)
        p.end()


class NavLauncherWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("移动机器人作业控制台")
        self.setWindowIcon(QIcon(str(ICON)))
        self.resize(960, 680)

        self.processes: dict[str, QProcess] = {}
        self.service_buttons: dict[str, tuple[QPushButton, str, str]] = {}
        self.oneshot_procs: list[QProcess] = []
        self._probes: dict[str, QProcess] = {}
        self._room_jobs: dict[QProcess, str] = {}
        self._active_room = None
        self.estop_active: bool | None = None
        self._estop_proc = QProcess(self)
        self._estop_id = 0
        self._estop_target: bool | None = None
        self._estop_ack = False
        self._estop_stamp = 0.0
        self._arbiter_routed = False
        self._arbiter_source = ""
        self._arbiter_free_stamp = 0.0
        self._base_lost_during_nav = False
        self._base_present = False
        self._pending_start = set()
        self._start_timeout = QTimer(self)
        self._start_timeout.setSingleShot(True)
        self._start_timeout.timeout.connect(lambda: self._cancel_starts(
            "等待安全仲裁超时，已取消启动。请检查仲裁进程、速度话题和急停服务。"))

        self.console_dir = Path(MAPS_DIR)/".console"
        self.cfg = preferences(self.console_dir)
        self.primary_session = None
        self.auto_pause = self.cfg["localization_auto_pause"]
        self._init_service_specs()
        self._build_ui()
        self._refresh_map_list()
        self._start_status_timer()
        self._init_estop()

    def _init_service_specs(self):
        # Keep the running arbiter, Nav2 guard and UI client on one policy.
        # Saving a preference never releases a running or paused task.
        # The safety policy is an explicit user preference in both AMCL and
        # GICP modes. GICP still reports quality when this is off, but it does
        # not silently take control of the velocity gate.
        requested = self.cfg["localization_auto_pause"]
        if (not self._pending_start and self.estop_active is None
                and not any(self._running(k) for k in ("arbiter", "nav2", "ranger_base"))):
            self.auto_pause = requested
        self.lidar_config = Path(WS_ROOT)/"ros2_ws/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360s_config.json"
        livox_cfg = shlex.quote(str(self.console_dir/"livox.json"))
        zone_file = shlex.quote(os.path.join(MAPS_DIR, "current", "zones.json"))
        can = shlex.quote(self.cfg["can"])
        self.service_cmds: dict[str, str] = {
            "livox_nav": (
                f"{ROS_SETUP} && exec ros2 run livox_ros_driver2 livox_ros_driver2_node "
                f"--ros-args -p xfer_format:=0 -p multi_topic:=0 -p data_src:=0 "
                f"-p publish_freq:=10.0 -p output_data_type:=0 -p frame_id:=livox_frame "
                f"-p user_config_path:={livox_cfg}"
            ),
            "ranger_base": f"{ROS_SETUP} && exec ros2 launch {shlex.quote(BASE_LAUNCH)} port_name:={can} publish_odom_tf:=true cmd_vel_topic:={ARBITER_OUTPUT}",
            "arbiter": (
                f"{ROS_SETUP} && exec flock -n -F "
                '"${XDG_RUNTIME_DIR:-$HOME}/.ranger-arbiter-${ROS_DOMAIN_ID:-0}.lock" '
                "ros2 run ranger_nav2 cmd_vel_arbiter.py "
                f"--ros-args -p zones_file:={zone_file} -p output_topic:={ARBITER_OUTPUT} "
                f"-p require_localization:={str(requested).lower()} -r /cmd_vel_nav:=/cmd_vel"
            ),
            "fast_lio": f"{ROS_SETUP} && exec ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml",
            "nav2": "",
            "pose_saver": "",
            "bag_record": "",
            "tcp_bridge": "",
        }

        if self.primary_session:
            self.service_cmds["arbiter"] += f" -p primary_session:={self.primary_session}"
        self.service_cmds["livox_msg"] = self.service_cmds["livox_nav"].replace("xfer_format:=0", "xfer_format:=1")

    def _make_chip(self, text: str) -> QLabel:
        lbl = QLabel(text)
        lbl.setObjectName("chip")
        lbl.setAlignment(Qt.AlignCenter)
        return lbl

    def _make_service_btn(self, key: str, idle_text: str, run_text: str, primary: bool = False) -> AnimatedButton:
        btn = AnimatedButton(idle_text)
        if primary:
            btn.setProperty("primary", True)
        btn.clicked.connect(lambda: self.toggle_service(key))
        self.service_buttons[key] = (btn, idle_text, run_text)
        return btn

    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(24, 10, 24, 14)
        root.setSpacing(10)

        header = QHBoxLayout()
        header.setSpacing(10)
        title = QLabel(self.windowTitle())
        title.setObjectName("pageTitle")
        header.addWidget(title)
        subtitle = QLabel("Ranger Mini 3.0   /   Mid-360s   /   ROS 2 Humble")
        subtitle.setObjectName("subTitle")
        header.addWidget(subtitle)
        header.addStretch(1)

        self.lbl_lidar = self._make_chip("雷达 检测中")
        self.lbl_can = self._make_chip("CAN 检测中")
        self.lbl_battery = self._make_chip("电量 --")
        self.lbl_map = self._make_chip("地图 --")

        header.addWidget(self.lbl_lidar)
        header.addWidget(self.lbl_can)
        header.addWidget(self.lbl_battery)
        header.addWidget(self.lbl_map)
        root.addLayout(header)

        divider = QFrame()
        divider.setFrameShape(QFrame.HLine)
        divider.setStyleSheet("color: #E1E7EF;")
        root.addWidget(divider)

        # 房间切换条（全局可见，随时知道当前在哪个房间）
        room_bar = QHBoxLayout()
        room_bar.setSpacing(10)
        self.lbl_room = QLabel("当前房间 / 地图：")
        self.lbl_room.setStyleSheet("font-weight: 600; color: #344054;")
        self.map_combo = QComboBox()
        self.map_combo.setMinimumWidth(180)
        self.location_mode = QComboBox()
        self.location_mode.addItems(["二维 AMCL", "三维 GICP"])
        self.location_mode.setMinimumWidth(135)
        self.location_mode.currentIndexChanged.connect(self._select_localization)
        self.map_combo.currentIndexChanged.connect(self._on_map_changed)

        btn_refresh = AnimatedButton("刷新状态")
        btn_refresh.clicked.connect(self.refresh_hardware_status)
        btn_refresh.clicked.connect(self._start_estop_client)

        self.btn_estop = AnimatedButton("软件急停")
        self.btn_estop.setProperty("danger", True)
        self.btn_estop.clicked.connect(lambda: self.request_estop(True))
        self.lbl_estop = self._make_chip("")
        self.btn_release = AnimatedButton("解除急停")
        self.btn_release.clicked.connect(self.confirm_release)

        room_bar.addWidget(self.lbl_room)
        room_bar.addWidget(self.map_combo, 1)
        room_bar.addWidget(self.location_mode)
        room_bar.addWidget(btn_refresh)
        room_bar.addWidget(self.lbl_estop)
        room_bar.addWidget(self.btn_release)
        room_bar.addWidget(self.btn_estop)
        root.addLayout(room_bar)
        self.localization_banner = QLabel()
        self.localization_banner.setWordWrap(True)
        self.localization_banner.hide()
        self._localization_state = "off"
        root.addWidget(self.localization_banner)

        # 主功能标签页（按作业流程分页）
        self.tabs = QTabWidget()
        self.live_map = LiveMapPage(self._navigation_blocked)
        self.tabs.addTab(self._build_nav_page(), "导航作业")
        self.live_map.log.connect(lambda message: self.append_log("实时地图", message))
        self.live_map.localization_changed.connect(self._localization_changed)
        self.tabs.addTab(self.live_map, "实时地图")
        self.shadow = ShadowPanel(self)
        self.shadow.live_scan.connect(self.live_map.set_scan)
        self.live_map.correction_result.connect(self._show_confirmed_map)
        self.shadow.log.connect(lambda message: self.append_log("三维定位", message))
        self.tabs.addTab(self.shadow, "三维定位")
        self.patrol = Patrol(self)
        self.tabs.addTab(self.patrol, "多点巡航")
        self.live_map.cancel.clicked.disconnect()
        self.live_map.cancel.clicked.connect(self._cancel_navigation)
        self.tabs.addTab(self._build_points_page(), "点位管理")
        self.tabs.addTab(self._build_mapping_page(), "地图构建")
        self.rules = RulesPage(self)
        self.tabs.addTab(self.rules, "地图区域")
        self.tabs.addTab(self._build_tools_page(), "设备与调试")
        self.center = Center(self)
        self.tabs.addTab(self.center, "系统中心")
        from sybd_panel import HandEyePanel
        self.tabs.addTab(HandEyePanel(AnimatedButton), "手眼标定")
        self.tabs.tabBar().setStyleSheet("QTabBar::tab:last { padding: 10px 1px; }")
        root.addWidget(self.tabs, 1)
        self.header = ConsoleHeader(self, {**self.map_buttons, "刷新": btn_refresh})
        self.setMenuWidget(self.header)

        # 像素卡通小队互动装饰条
        self.mascot_strip = PixelMascotStrip(self)
        root.addWidget(self.mascot_strip)

        # 底部状态条 + 全部停止
        footer = QHBoxLayout()
        footer.setSpacing(10)
        self.status_bar = QLabel("系统就绪。请先确认雷达与底盘连接，再启动导航或建图。")
        self.status_bar.setObjectName("statusBar")
        self.status_bar.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

        btn_stop_all = AnimatedButton("全部停止")
        btn_stop_all.setProperty("danger", True)
        btn_stop_all.clicked.connect(self.stop_all_services)

        footer.addWidget(self.status_bar, 1)
        footer.addWidget(btn_stop_all)
        root.addLayout(footer)

    def _build_nav_page(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 10, 0, 0)
        layout.setSpacing(12)

        # 1. 作业准备
        grp_prep = QGroupBox("1  作业准备")
        g1 = QGridLayout(grp_prep)
        g1.setSpacing(10)
        g1.addWidget(self._make_service_btn("livox_nav", "启动导航雷达", "导航雷达 运行中"), 0, 0)
        g1.addWidget(self._make_service_btn("ranger_base", "启动底盘驱动", "底盘驱动 运行中"), 0, 1)
        arbiter = self._make_service_btn("arbiter", "安全仲裁（自动启动）", "安全仲裁 运行中")
        arbiter.setToolTip("启动底盘或 Nav2 时自动启动，也可单独启动。")
        g1.addWidget(arbiter, 0, 2)
        g1.addWidget(self._make_service_btn("nav2", "启动 Nav2 + RViz2", "Nav2 运行中 (点击停止)", primary=True), 0, 3)
        layout.addWidget(grp_prep)

        # 2. 定位与快捷目标
        grp_quick = QGroupBox("2  快速定位与目标下发")
        g2 = QGridLayout(grp_quick)
        g2.setSpacing(10)

        lbl_wp = QLabel("选择点位：")
        self.quick_wp_combo = QComboBox()
        btn_go = AnimatedButton("前往该点位")
        btn_go.setProperty("primary", True)
        btn_go.clicked.connect(self.goto_quick_waypoint)

        btn_loc = self.localize_button = AnimatedButton("定位到此点")
        btn_loc.clicked.connect(self.localize_quick_waypoint)

        btn_last = self.restore_button = AnimatedButton("恢复上次位置")
        btn_last.clicked.connect(self.restore_last_pose)

        g2.addWidget(lbl_wp, 0, 0)
        g2.addWidget(self.quick_wp_combo, 0, 1, 1, 2)
        g2.addWidget(btn_go, 0, 3)
        g2.addWidget(btn_loc, 1, 0)
        g2.addWidget(btn_last, 1, 1)
        g2.addWidget(self._make_service_btn("pose_saver", "开启自动记录位姿", "自动记录位姿 运行中"), 1, 2, 1, 2)
        layout.addWidget(grp_quick)

        self.trajectories = TrajectoryPanel(self)
        layout.addWidget(self.trajectories)

        layout.addStretch(1)
        return page

    def _localization_changed(self, state, text):
        previous = self._localization_state
        self._localization_state = state
        alert = state in ("lost", "offline", "stopping")
        label = self.localization_banner
        if state in ("off", "valid"):
            label.hide()
            if state == "valid" and previous == "rechecking":
                self.append_log("定位", "三维自动复核通过，定位已恢复。")
            elif state == "valid" and previous not in ("valid", "warning"):
                self.append_log("定位", text + "，请核实车头后下发新目标。")
            return
        if self.primary_session and state in ("lost", "waiting"):
            status = self.live_map.guard
            if self.live_map.correcting:
                text = "正在核对三维车位和地图，请保持静止。"
            elif status.get("auto_locate") and not self.shadow.auto_skipped():
                note = status.get("auto_note") or "请保持静止"
                text = ("三维导航暂停 · " + text + "。" if state == "lost" else "自动三维定位 · ") + note
            else:
                text = ("三维导航暂停 · " if state == "lost" else "") + text + "。停稳后到「三维定位」确认车位。"
        elif state == "lost":
            text = f"导航暂停 · {text}。停稳后在「三维定位」校正，或用 RViz 的 2D Pose Estimate 重新定位。"
        elif state == "offline":
            text = "等待定位监测连接，暂不允许自主导航。"
        elif state == "waiting":
            text += "。请在「三维定位」校正，或用 RViz 的 2D Pose Estimate 设置位置与朝向。"
        if previous != state:
            colors = "background:#fff0ed;color:#aa2417" if alert else "background:#fff6df;color:#854700"
            label.setStyleSheet(colors + ";padding:6px 10px;border-radius:6px;font-weight:bold")
            if alert or state == "rechecking":
                self.append_log("定位", text)
            if state == "lost" or (state == "offline" and previous in ("valid", "warning", "rechecking")):
                self.patrol.daily.setChecked(False)
                self.center.auto.setChecked(False)
                self.center.abort_return()
                if not self.patrol.active:
                    self.live_map.cancel_goal()
                elif not self.patrol.recharge:
                    self.patrol.pause_for_localization()
        label.setText(text)
        label.show()

    def _cancel_navigation(self):
        if self.patrol.active:
            self.patrol.stop()
        else:
            self.live_map.cancel_goal()

    def _navigation_blocked(self):
        if not self._running("nav2"):
            return "等待 Nav2 启动"
        if self.center.docking or self.center.charging:
            return "正在对接或充电，请先核实桩状态"
        if self._estop_target is not None or self.estop_active is not False:
            return "仲裁锁定或状态未知"
        if not self._arbiter_ready():
            return "等待安全仲裁反馈和速度话题就绪"
        return ""

    def _build_points_page(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 10, 0, 0)
        layout.setSpacing(12)

        grp = QGroupBox("当前房间点位列表")
        v = QVBoxLayout(grp)
        v.setSpacing(10)

        self.wp_list = QListWidget()
        v.addWidget(self.wp_list, 1)

        row = QHBoxLayout()
        row.setSpacing(10)
        btn_add = AnimatedButton("记录当前点位")
        btn_add.setProperty("primary", True)
        btn_add.clicked.connect(self.record_waypoint)

        btn_go = AnimatedButton("前往选中点")
        btn_go.clicked.connect(self.goto_selected_waypoint)

        btn_loc = self.point_pose_button = AnimatedButton("定位到选中点")
        btn_loc.clicked.connect(self.localize_to_selected_waypoint)

        btn_topo = AnimatedButton("生成防穿墙拓扑图")
        btn_topo.clicked.connect(self.build_topology)

        btn_del = AnimatedButton("删除点位")
        btn_del.setProperty("danger", True)
        btn_del.clicked.connect(self.delete_selected_waypoint)

        row.addWidget(btn_add)
        row.addWidget(btn_go)
        row.addWidget(btn_loc)
        row.addWidget(btn_topo)
        row.addStretch(1)
        row.addWidget(btn_del)
        v.addLayout(row)

        layout.addWidget(grp, 1)
        return page

    def _build_mapping_page(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 10, 0, 0)
        layout.setSpacing(12)

        # 1. 多房间管理
        grp_room = QGroupBox("1  房间与数据包管理")
        r1 = QHBoxLayout(grp_room)
        r1.setSpacing(10)
        btn_new = AnimatedButton("新建房间 / 地图")
        btn_new.setProperty("primary", True)
        btn_new.clicked.connect(self.create_new_map)

        btn_export = AnimatedButton("导出当前房间 (.tar.gz)")
        btn_export.clicked.connect(self.export_current_map)

        btn_import = AnimatedButton("导入房间包 (.tar.gz)")
        btn_import.clicked.connect(self.import_map_archive)

        btn_del = AnimatedButton("删除当前房间")
        btn_del.setProperty("danger", True)
        btn_del.clicked.connect(self.delete_current_map)

        self.map_buttons = {"新建房间 / 地图": btn_new, "导出当前房间": btn_export, "导入房间包": btn_import}
        self.room_controls = (self.map_combo, btn_new, btn_del, btn_import)
        r1.addWidget(btn_new)
        r1.addWidget(btn_export)
        r1.addWidget(btn_import)
        r1.addStretch(1)
        r1.addWidget(btn_del)
        layout.addWidget(grp_room)

        # 2. 三维建图
        grp_3d = QGroupBox("2  构建三维点云地图 (FAST-LIO2)")
        r2 = QHBoxLayout(grp_3d)
        r2.setSpacing(10)
        r2.addWidget(self._make_service_btn("livox_msg", "启动建图雷达", "建图雷达 运行中"))
        r2.addWidget(self._make_service_btn("fast_lio", "启动 FAST-LIO2 建图", "FAST-LIO2 运行中", primary=True))
        btn_save_pcd = AnimatedButton("保存 3D 点云 (/map_save)")
        btn_save_pcd.clicked.connect(self.save_3d_map)
        r2.addWidget(btn_save_pcd)
        layout.addWidget(grp_3d)

        # 3. 生成与编辑二维地图
        grp_2d = QGroupBox("3  生成与修整二维导航地图")
        r3 = QHBoxLayout(grp_2d)
        r3.setSpacing(10)
        btn_pcd2pgm = AnimatedButton("3D 点云转 2D 地图 (pcd2pgm)")
        btn_pcd2pgm.setProperty("primary", True)
        btn_pcd2pgm.clicked.connect(self.convert_pcd_to_pgm)

        btn_edit = AnimatedButton("打开 2D 地图修图工具 (去噪 / 画禁行区)")
        btn_edit.clicked.connect(self.open_map_editor)

        self.map_buttons["修图"] = btn_edit
        self.map_edit_controls = (btn_pcd2pgm, btn_edit)
        r3.addWidget(btn_pcd2pgm)
        r3.addWidget(btn_edit)
        r3.addStretch(1)
        layout.addWidget(grp_2d)

        layout.addStretch(1)
        return page

    def _build_tools_page(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 10, 0, 0)
        layout.setSpacing(12)

        grp_hw = QGroupBox("硬件准备与外设")
        g1 = QHBoxLayout(grp_hw)
        g1.setSpacing(10)
        btn_can = AnimatedButton("激活底盘 CAN")
        btn_can.setProperty("primary", True)
        btn_can.clicked.connect(self.bringup_can0)

        btn_net = AnimatedButton("激活雷达网口")
        btn_net.clicked.connect(self.bringup_lidar_net)

        btn_state = AnimatedButton("查看底盘状态")
        btn_state.clicked.connect(self.check_chassis_state)

        btn_teleop = AnimatedButton("打开键盘遥控")
        btn_teleop.clicked.connect(self.open_teleop_terminal)

        g1.addWidget(btn_can)
        g1.addWidget(btn_net)
        g1.addWidget(btn_state)
        g1.addWidget(btn_teleop)
        layout.addWidget(grp_hw)

        grp_dbg = QGroupBox("调试录包与外部接口")
        g2 = QHBoxLayout(grp_dbg)
        g2.setSpacing(10)
        g2.addWidget(self._make_service_btn("bag_record", "录制调试包 (ros2 bag)", "正在录包 (点击停止)"))
        g2.addWidget(self._make_service_btn("tcp_bridge", "启动 TCP 桥接 (端口 12345)", "TCP 桥接 运行中"))
        g2.addStretch(1)
        btn_clear = AnimatedButton("清空日志")
        btn_clear.clicked.connect(lambda: self.log_view.clear())
        g2.addWidget(btn_clear)
        layout.addWidget(grp_dbg)

        grp_log = QGroupBox("运行日志")
        lv = QVBoxLayout(grp_log)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(1500)
        lv.addWidget(self.log_view)
        layout.addWidget(grp_log, 1)

        return page

    # ---------- 地图 / 房间管理 ----------
    def current_map_name(self) -> str:
        name = self.map_combo.currentData()
        return name if name else "default"

    def current_map_dir(self) -> str:
        name = self.current_map_name()
        return MAPS_DIR if name == "default" else os.path.join(MAPS_DIR, name)

    def current_map_yaml(self) -> str:
        return os.path.join(self.current_map_dir(), "map.yaml")

    def _select_localization(self, index):
        if not self.location_mode.isEnabled():
            self.location_mode.blockSignals(True)
            self.location_mode.setCurrentIndex(int(bool(self.primary_session)))
            self.location_mode.blockSignals(False)
            return
        self.primary_session = "g" + secrets.token_hex(10) if index else None
        self._init_service_specs()
        self.shadow.stop()
        self.live_map.set_cloud_mode(bool(self.primary_session))
        self.auto_pause = self.cfg["localization_auto_pause"]
        for b in (self.localize_button, self.point_pose_button, self.restore_button):
            b.setEnabled(not index)
        self.center.auto_pause.setEnabled(True)
        self.center.config_info.setText("三维 GICP 仍会显示定位质量。是否自动暂停由配置中心的开关决定。" if index else "")
        mode = "请停稳等待自动定位" if self.cfg["primary_auto_locate"] else "请确认三维车位"
        protection = "失位自动暂停" if self.cfg["localization_auto_pause"] else "失位仅提醒"
        self.append_log("定位方式", f"三维 GICP · {protection}。启动 Nav2 后{mode}。"
                        if index else "二维 AMCL · 可在三维定位页辅助校正。")

    def _sync_room_controls(self):
        locked = bool(self._pending_start or any(self._running(k) for k in
                      ("arbiter", "nav2", "ranger_base", "pose_saver", "fast_lio")))
        self.location_mode.setEnabled(not locked)
        self.location_mode.setToolTip("停稳后点「全部停止」再切换定位方式" if locked
                                      else ("三维 GICP 需要当前房间的 scans.pcd，失位自动暂停"
                                            if self.cfg["localization_auto_pause"]
                                            else "三维 GICP 需要当前房间的 scans.pcd，失位仅提醒"))
        busy = [self.service_buttons[k][2] for k in sorted(ROOM_SERVICES) if self._running(k)]
        if "nav2" in self._pending_start:
            busy.append("Nav2 等待安全仲裁")
        busy.extend(self._room_jobs.values())
        hint = "切换前请先结束：" + "、".join(busy) if busy else ""
        self.lbl_room.setText("房间已锁定：" if busy else "当前房间 / 地图：")
        self.lbl_room.setToolTip(hint)
        for widget in self.room_controls:
            widget.setEnabled(not busy)
            widget.setToolTip(hint)
        editing = any(p.property("map_edit") for p in self._room_jobs)
        can_edit = not editing and not self._running("nav2") and "nav2" not in self._pending_start
        for widget in self.map_edit_controls:
            widget.setEnabled(can_edit)
        self.rules.setEnabled(can_edit)
        self.service_buttons["nav2"][0].setEnabled(not editing)
        return not busy

    def _update_active_symlink(self) -> bool:
        link = os.path.join(MAPS_DIR, "current")
        target = self.current_map_dir()
        try:
            if os.path.islink(link) and os.path.realpath(link) == target:
                return True
            if os.path.lexists(link) and not os.path.islink(link):
                raise OSError(f"{link} 不是软链接，已保留原文件")
            with tempfile.TemporaryDirectory(dir=MAPS_DIR, prefix=".switch-") as tmp:
                new_link = os.path.join(tmp, "current")
                os.symlink(target, new_link)
                os.replace(new_link, link)
            return True
        except OSError as exc:
            self.append_log("地图", f"更新 current 失败：{exc}")
            return False

    def _refresh_map_list(self, select_name: str | None = None) -> bool:
        if not self._sync_room_controls():
            return False
        os.makedirs(MAPS_DIR, exist_ok=True)
        prev = select_name or self._active_room
        link = os.path.join(MAPS_DIR, "current")
        if prev is None and os.path.islink(link):
            target = os.path.realpath(link)
            prev = "default" if target == MAPS_DIR else os.path.basename(target)
        self.map_combo.blockSignals(True)
        self.map_combo.clear()

        entries: list[tuple[str, str]] = []
        if os.path.exists(os.path.join(MAPS_DIR, "map.yaml")):
            entries.append(("default (默认地图) · 已就绪", "default"))

        for item in sorted(os.listdir(MAPS_DIR)):
            if item in ("current", "bags", ".console") or item.startswith(".switch-"):
                continue
            full = os.path.join(MAPS_DIR, item)
            if os.path.isdir(full) and not os.path.islink(full):
                tag = "已就绪" if os.path.exists(os.path.join(full, "map.yaml")) else "未转2D"
                entries.append((f"{item} · {tag}", item))

        if not entries:
            os.makedirs(os.path.join(MAPS_DIR, "room_1"), exist_ok=True)
            entries.append(("room_1 · 未转2D", "room_1"))

        for label, key in entries:
            self.map_combo.addItem(label, key)

        idx = self.map_combo.findData(prev)
        self.map_combo.setCurrentIndex(idx if idx >= 0 else 0)
        self.map_combo.blockSignals(False)
        return self._on_map_changed()

    def _on_map_changed(self):
        if not self._sync_room_controls() or not self._update_active_symlink():
            old = self.map_combo.findData(self._active_room)
            if old >= 0:
                self.map_combo.blockSignals(True)
                self.map_combo.setCurrentIndex(old)
                self.map_combo.blockSignals(False)
            else:
                self._active_room = None
                self._load_room_data()
                self._refresh_map_status()
            return False
        self._active_room = self.current_map_name()
        self._load_room_data()
        self._refresh_map_status()
        self.append_log("地图", f"当前房间 [{self._active_room}]，启动 Nav2 后请重新确认定位。")
        return True

    def _load_room_data(self):
        self.shadow.load_room(self.current_map_dir())
        self.live_map.load_room(self.current_map_yaml())
        self.rules.load(self.current_map_dir(), self.live_map.preview)
        self.patrol.load_room(self.current_map_dir())
        self.center.load_room(self.current_map_dir())
        self.trajectories.load_room(self.current_map_dir())
        self._refresh_waypoint_list()

    def create_new_map(self):
        if not self._sync_room_controls():
            return
        raw, ok = QInputDialog.getText(self, "新建房间 / 地图", "请输入房间或地图名称（如 实验室1、room_A）：")
        if not ok or not raw.strip():
            return
        name = re.sub(r"[^0-9A-Za-z_\-\u4e00-\u9fff]+", "_", raw.strip())
        if not name or name in ("default", "current", "bags"):
            QMessageBox.warning(self, "名称无效", "请使用其它房间名称。")
            return
        os.makedirs(os.path.join(MAPS_DIR, name), exist_ok=True)
        self._refresh_map_list(select_name=name)

    def delete_current_map(self):
        if not self._sync_room_controls():
            return
        name = self.current_map_name()
        if name == "default":
            QMessageBox.information(self, "提示", "默认根目录地图不可直接删除。")
            return
        reply = QMessageBox.question(
            self, "确认删除", f"确定要删除房间「{name}」及其全部地图与点位文件吗？",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
        )
        if reply != QMessageBox.Yes:
            return
        try:
            shutil.rmtree(self.current_map_dir())
        except OSError as exc:
            QMessageBox.warning(self, "删除失败", str(exc))
        self._refresh_map_list()

    def export_current_map(self):
        name = self.current_map_name()
        src_dir = self.current_map_dir()
        default_out = os.path.expanduser(f"~/{name}_map_backup.tar.gz")
        out_path, _ = QFileDialog.getSaveFileName(self, "导出当前房间数据包", default_out, "Tar.gz (*.tar.gz)")
        if not out_path:
            return
        if not out_path.endswith(".tar.gz"):
            out_path += ".tar.gz"
        try:
            with tarfile.open(out_path, "w:gz") as tar:
                for fn in os.listdir(src_dir):
                    full = os.path.join(src_dir, fn)
                    if os.path.isfile(full) and not fn.startswith(".deleted-"):
                        tar.add(full, arcname=os.path.join(name, fn))
            self.append_log("导出", f"已导出房间 [{name}] -> {out_path}")
            QMessageBox.information(self, "导出成功", f"已导出到：\n{out_path}")
        except Exception as exc:
            QMessageBox.warning(self, "导出失败", str(exc))

    def import_map_archive(self):
        if not self._sync_room_controls():
            return
        in_path, _ = QFileDialog.getOpenFileName(self, "导入房间数据包", os.path.expanduser("~"), "Tar.gz (*.tar.gz)")
        if not in_path:
            return
        try:
            with tarfile.open(in_path, "r:gz") as tar:
                members = [m for m in tar.getmembers() if m.isfile() and ".." not in m.name and not m.name.startswith("/")]
                if not members:
                    raise ValueError("压缩包为空")
                top_dirs = {m.name.split("/")[0] for m in members if "/" in m.name}
                suggested = next(iter(top_dirs)) if len(top_dirs) == 1 else os.path.basename(in_path).replace(".tar.gz", "")
                room_name, ok = QInputDialog.getText(self, "导入房间名", "导入后保存为房间名称：", text=suggested)
                if not ok or not room_name.strip():
                    return
                room_name = re.sub(r"[^0-9A-Za-z_\-\u4e00-\u9fff]+", "_", room_name.strip())
                dest_dir = os.path.join(MAPS_DIR, room_name)
                if room_name in ("default", "current", "bags") or os.path.islink(dest_dir):
                    raise ValueError("请使用其它房间名称。")
                os.makedirs(dest_dir, exist_ok=True)
                for m in members:
                    fname = os.path.basename(m.name)
                    if fname:
                        src_f = tar.extractfile(m)
                        if src_f is not None:
                            with open(os.path.join(dest_dir, fname), "wb") as out_f:
                                shutil.copyfileobj(src_f, out_f)
            if not self._refresh_map_list(select_name=room_name):
                return
            self.append_log("导入", f"已导入房间 [{room_name}]")
            QMessageBox.information(self, "导入成功", f"已导入到房间 [{room_name}]！")
        except Exception as exc:
            QMessageBox.warning(self, "导入失败", str(exc))

    # ---------- 日志与状态 ----------
    def append_log(self, tag: str, text: str):
        ts = datetime.now().strftime("%H:%M:%S")
        last_line = ""
        for line in text.rstrip().splitlines():
            if line.strip():
                last_line = line.strip()
                self.log_view.appendPlainText(f"[{ts}] [{tag}] {last_line}")
        self.log_view.moveCursor(QTextCursor.End)
        if last_line:
            self.status_bar.setText(f"[{tag}] {last_line[:90]}")

    def _set_chip_style(self, chip: QLabel, text: str, state: str):
        chip.setText(text)
        styles = {
            "ok": "background:#ECFDF3; color:#067647; border-radius:12px; padding:5px 11px; font-weight:600;",
            "warn": "background:#FFFAEB; color:#B54708; border-radius:12px; padding:5px 11px; font-weight:600;",
            "err": "background:#FEF3F2; color:#B42318; border-radius:12px; padding:5px 11px; font-weight:600;",
            "idle": "background:#EEF2F7; color:#475467; border-radius:12px; padding:5px 11px;",
        }
        chip.setStyleSheet(styles.get(state, styles["idle"]))

    def _start_status_timer(self):
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh_hardware_status)
        self.timer.start(4000)
        QTimer.singleShot(200, self.refresh_hardware_status)

    def _probe(self, key, program, args, callback, timeout_ms=2000):
        if key in self._probes:
            return
        proc = QProcess(self)
        self._probes[key] = proc
        timer = QTimer(proc)
        timer.setSingleShot(True)
        timer.timeout.connect(proc.kill)

        def finish(code, status):
            if self._probes.get(key) is not proc:
                return
            del self._probes[key]
            timer.stop()
            out = bytes(proc.readAllStandardOutput()).decode("utf-8", errors="replace")
            proc.deleteLater()
            callback(code if status == QProcess.NormalExit else None, out)

        proc.finished.connect(finish)
        proc.errorOccurred.connect(
            lambda error: finish(None, None) if error == QProcess.FailedToStart else None
        )
        timer.start(timeout_ms)
        proc.start(program, args)

    def _lidar_result(self, code, out):
        if code == 0:
            self._set_chip_style(self.lbl_lidar, "雷达网络 可达", "ok")
        elif code == 1:
            self._set_chip_style(self.lbl_lidar, "雷达网络 不通", "warn")
        else:
            self._set_chip_style(self.lbl_lidar, "雷达 检测失败", "warn")

    def _can_result(self, code, out):
        if code is None:
            self._set_chip_style(self.lbl_can, "CAN 检测失败", "warn")
        elif code != 0:
            self._set_chip_style(self.lbl_can, "CAN 未接入", "idle")
        elif out.split()[1:2] == ["UP"] or (
            out.split()[1:2] == ["UNKNOWN"] and re.search(r"\bUP\b", out)
        ):
            self._set_chip_style(self.lbl_can, "CAN 已启动", "ok")
        else:
            self._set_chip_style(self.lbl_can, "CAN 未激活", "warn")

    def refresh_hardware_status(self):
        self._probe("lidar", "ping", ["-c", "1", "-W", "1", self.cfg["ip"]], self._lidar_result)
        self._probe("can", "ip", ["-br", "link", "show", self.cfg["can"]], self._can_result)
        self._refresh_map_status()
        if self._running("ranger_base"):
            self._probe("battery", "bash", ["-lc", f"{ROS_SETUP} && exec ros2 topic echo --once /battery_state"],
                        self._on_battery_polled, 3000)
        else:
            self._set_chip_style(self.lbl_battery, "电量 --", "idle")
        self._update_mascot()

    def _refresh_map_status(self):
        name = self.current_map_name()
        if os.path.exists(self.current_map_yaml()):
            self._set_chip_style(self.lbl_map, f"地图 {name}", "ok")
        else:
            self._set_chip_style(self.lbl_map, f"{name} 未转2D", "warn")

    def _update_mascot(self):
        patrolling = any(self._running(k) for k in ("nav2", "fast_lio"))
        low_bat = "低电量" in self.lbl_battery.text()
        self.mascot_strip.set_state(patrolling=patrolling, estop=bool(self.estop_active), low_battery=low_bat)

    def _on_battery_polled(self, code, out):
        m_pct = re.search(r"percentage:\s*([0-9]+(?:\.[0-9]+)?)", out)
        m_vol = re.search(r"voltage:\s*([0-9]+(?:\.[0-9]+)?)", out)
        if code != 0 or not self._running("ranger_base") or not (m_pct or m_vol):
            self._set_chip_style(self.lbl_battery, "电量 --", "idle")
            self.center.battery(None)
            self._update_mascot()
            return
        pct = float(m_pct.group(1)) if m_pct else None
        vol = float(m_vol.group(1)) if m_vol else None
        if vol is not None and vol > 100.0:
            vol /= 10.0
        parts = []
        if pct is not None:
            parts.append(f"{pct:.0f}%")
        if vol is not None:
            parts.append(f"{vol:.1f}V")
        text = " ".join(parts)
        self.center.battery(pct)
        if pct is not None and pct <= self.cfg["threshold"]:
            self._set_chip_style(self.lbl_battery, f"低电量 {text}", "err")
        else:
            self._set_chip_style(self.lbl_battery, f"电量 {text}", "ok")

        self._update_mascot()

    # ---------- 服务启停 ----------
    def _running(self, key: str) -> bool:
        return key in self.processes and self.processes[key].state() != QProcess.NotRunning

    def _set_btn_running(self, key: str, is_running: bool):
        btn, idle_text, run_text = self.service_buttons[key]
        btn.setText(run_text if is_running else idle_text)
        btn.setProperty("running", "true" if is_running else "false")
        if hasattr(btn, "set_pulse"):
            btn.set_pulse(is_running)
        btn.style().unpolish(btn)
        btn.style().polish(btn)

    def _arbiter_ready(self):
        return (self.estop_active is False and self._estop_target is None
                and self._arbiter_routed and time.monotonic() - self._estop_stamp <= 1)

    def _cancel_starts(self, reason="", key=None):
        waiting = self._pending_start.copy() if key is None else self._pending_start & {key}
        if not waiting:
            return
        self._pending_start.difference_update(waiting)
        if not self._pending_start:
            self._start_timeout.stop()
        for name in waiting:
            self._set_btn_running(name, False)
        self._sync_room_controls()
        if reason:
            self.append_log("安全仲裁", reason)

    def _wait_for_arbiter(self, key):
        if key == "ranger_base" and self._base_lost_during_nav:
            self.append_log("底盘", "底盘曾在导航期间停止。请先取消旧目标并停止 Nav2，再启动底盘。")
            return True
        if self.estop_active is True or self._estop_target is not None:
            self.append_log("安全仲裁", "急停锁定或正在确认，未启动。请先核实车辆状态。")
            return True
        if self._arbiter_ready():
            if key == "ranger_base" and self._base_present:
                self.append_log("底盘", "检测到底盘节点已连接，请检查是否已在其他窗口运行。")
                return True
            if key == "ranger_base" and (self._arbiter_source != "idle" or self.live_map.canvas.busy):
                self.append_log("安全仲裁", "仍有速度输入，请取消旧目标并停止遥控后再启动底盘。")
                return True
            return False
        self._start_estop_client()
        if not self._running("arbiter") and self.estop_active is None:
            if self._running("nav2") or self._running("ranger_base"):
                self.append_log("安全仲裁", "仲裁中断，请先取消 RViz 目标并停止 Nav2 和底盘，再重新启动。")
                return True
        self._queue_start(key)
        self._resume_starts()
        return True

    def _queue_start(self, key):
        self._pending_start.add(key)
        if not self._start_timeout.isActive():
            self._start_timeout.start(10000)
        self.service_buttons[key][0].setText("等待仲裁（点击取消）")
        self._sync_room_controls()
        self.append_log("安全仲裁", "正在检查仲裁节点和速度话题，请稍候。")

    def _resume_starts(self):
        if not self._pending_start:
            return
        if self.estop_active is True or self._estop_target is not None:
            self._cancel_starts("急停锁定或正在确认，已取消启动。")
        elif self.estop_active is None:
            if not self._running("arbiter") and time.monotonic() - self._arbiter_free_stamp <= 1:
                self._cancel_starts(key="arbiter")
                self.start_service("arbiter")
        elif self._arbiter_ready():
            self._cancel_starts(key="arbiter")
            # Only resume explicit service starts. Never queue a movement goal.
            for key in ("ranger_base", "nav2"):
                if key in self._pending_start:
                    self._cancel_starts(key=key)
                    self.start_service(key)

    def toggle_service(self, key: str):
        if key in self._pending_start:
            self._cancel_starts("已取消等待启动。", key)
        elif key == "arbiter" and self._running(key) and (
                self._pending_start or self._running("nav2") or self._running("ranger_base")):
            self.append_log("安全仲裁", "底盘或 Nav2 正在使用仲裁。如需关闭所有服务，请点「全部停止」。")
        elif self._running(key):
            self.stop_service(key)
        else:
            self.start_service(key)

    def start_service(self, key: str):
        if self._running(key) or key in self._pending_start:
            return
        mutex_pair = {"livox_msg": "livox_nav", "livox_nav": "livox_msg"}
        if key in mutex_pair:
            other = mutex_pair[key]
            if self._running(other):
                self.stop_service(other)

        if key == "nav2" and not self.service_buttons[key][0].isEnabled():
            return
        if key == "nav2" and not os.path.exists(self.current_map_yaml()):
            QMessageBox.warning(self, "未找到 2D 地图", f"房间 [{self.current_map_name()}] 尚未生成 2D 地图，请先在「地图构建」页建图并转换。")
            return

        if key == "nav2" and self.primary_session:
            if not (Path(self.current_map_dir())/"scans.pcd").is_file():
                self.append_log("三维定位", "当前房间没有 scans.pcd，请选择已保存三维地图的房间。")
                return
            pkg = Path(WS_ROOT)/"ros2_ws/install/ranger_nav2/lib/ranger_nav2"
            if not (pkg/"primary_tracking.py").is_file():
                self.append_log("三维定位", "请先重新编译 ranger_nav2，再启动三维模式。")
                return
        if key in ("ranger_base", "nav2") and self._wait_for_arbiter(key):
            return
        if (self.primary_session and key in ("ranger_base", "nav2")
                and not self._running("arbiter")):
            self.append_log("三维定位", "请先停止其他窗口的仲裁，再由本窗口启动三维导航。")
            return
        if key == "arbiter":
            if self._running("nav2") or self._running("ranger_base"):
                self.append_log("安全仲裁", "请先取消 RViz 目标并停止 Nav2 和底盘，避免旧指令恢复执行。")
                return
            self._start_estop_client()
            if self.estop_active is not None or self._estop_target is not None:
                self.append_log("安全仲裁", "已有仲裁反馈或急停请求，未重复启动。请核实仲裁输出话题。")
                return
            if time.monotonic() - self._arbiter_free_stamp > 1:
                self._queue_start(key)
                return
            self._arbiter_free_stamp = 0.0
            self.auto_pause = self.cfg["localization_auto_pause"]
            mode = "自动暂停" if self.auto_pause else "仅提醒，车辆可能继续行驶"
            self.center.config_info.setText(f"本次启动的定位保护模式为「{mode}」。")
        if key in ROOM_SERVICES and not self._update_active_symlink():
            return
        active_dir = self.current_map_dir()
        cmd = self.service_cmds[key]
        active_yaml = None
        if key in ("livox_nav", "livox_msg"):
            try:
                lidar = json.loads(self.lidar_config.read_text())
                lidar["lidar_configs"][0]["ip"] = self.cfg["ip"]
                save(self.console_dir/"livox.json", lidar)
            except (OSError, ValueError, KeyError, TypeError, IndexError) as exc:
                self.append_log("雷达", f"读取配置失败：{exc}")
                return
        if key == "nav2":
            try:
                params = Path(WS_ROOT)/"ros2_ws/install/ranger_nav2/share/ranger_nav2/config/nav2_params.yaml"
                # Humble 的 launch 参数重写会损坏中文路径。保留已锁定房间的
                # ASCII 软链接，不要 resolve；有区域时仍使用生成的临时地图。
                source_yaml = os.path.join(MAPS_DIR, "current", "map.yaml")
                active_yaml, custom = self.rules.prepare(source_yaml, params)
            except Exception as exc:
                QMessageBox.warning(self, "区域加载失败", str(exc))
                return
            rviz = "true" if self.cfg["rviz"] else "false"
            cmd = f"{ROS_SETUP} && exec ros2 launch ranger_nav2 nav2_bringup.launch.py map:={shlex.quote(active_yaml)} cloud_topic:=/livox/lidar use_rviz:={rviz}"
            cmd += f" localization_auto_pause:={str(self.auto_pause).lower()}"
            if self.primary_session:
                cmd += f" primary_session:={self.primary_session}"
                cmd += f" primary_recheck:={str(self.cfg['primary_recheck']).lower()}"
                cmd += f" primary_auto_locate:={str(self.cfg['primary_auto_locate']).lower()}"
            if custom:
                cmd += f" params_file:={shlex.quote(custom)}"
        elif key == "pose_saver":
            cmd = f"{ROS_SETUP} && exec ros2 run ranger_nav2 pose_saver.py --require-match --output {shlex.quote(os.path.join(active_dir, 'last_pose.json'))}"
            if self.primary_session:
                cmd += " --ros-args -r /amcl_pose:=/ranger/pose_3d"
        elif key == "tcp_bridge":
            cmd = f"{ROS_SETUP} && exec ros2 run ranger_nav2 mobile_base_nav2_bridge.py --ros-args -p maps_dir:={shlex.quote(active_dir)}"
        elif key == "bag_record":
            bags_dir = os.path.join(MAPS_DIR, "bags")
            os.makedirs(bags_dir, exist_ok=True)
            bag_out = os.path.join(bags_dir, f"bag_{datetime.now().strftime('%Y%m%d_%H%M%S')}")
            cmd = (
                f"{ROS_SETUP} && exec ros2 bag record -o {shlex.quote(bag_out)} "
                f"/scan /odom /tf /tf_static /cmd_vel /cmd_vel_nav {ARBITER_OUTPUT} /amcl_pose /system_state"
            )

        self._launch_service(key, cmd, active_yaml)

    def _launch_service(self, key, cmd, active_yaml):
        stale_patterns = {
            "livox_msg": "livox_ros_driver2_node",
            "livox_nav": "livox_ros_driver2_node",
            "tcp_bridge": "mobile_base_nav2_bridge.py",
            "pose_saver": "pose_saver.py",
        }
        pat = stale_patterns.get(key)
        if pat:
            subprocess.run(["pkill", "-9", "-f", pat], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

        proc = QProcess(self)
        proc.setProcessChannelMode(QProcess.MergedChannels)
        label = self.service_buttons[key][1]
        proc.readyReadStandardOutput.connect(
            lambda l=label, p=proc: self.append_log(l, bytes(p.readAllStandardOutput()).decode("utf-8", errors="replace"))
        )
        proc.finished.connect(lambda code, status: self._on_service_finished(key, proc, code))
        proc.errorOccurred.connect(
            lambda err: self._on_service_finished(key, proc, -1) if err == QProcess.FailedToStart else None
        )
        self.processes[key] = proc
        self._set_btn_running(key, True)
        self.append_log(label, "正在启动")
        if key == "nav2":
            self.live_map.session = self.primary_session or "amcl"
            self.live_map.auto_pause = self.auto_pause
            self.live_map.distance_limit = .01 if self.cfg.get("fine_position") is True else .03
            self.live_map.load_room(active_yaml, self.current_map_dir())
            proc.started.connect(self.live_map.start_client)
            if self.primary_session:
                proc.started.connect(self._start_primary)
        proc.start("setsid", ["bash", "-lc", cmd])
        self._sync_room_controls()

    def _start_primary(self):
        if self.primary_session and self._running("nav2"):
            self.shadow.set_primary(self.primary_session)
            self.tabs.setCurrentWidget(self.shadow)

    def _show_confirmed_map(self, message, success):
        if (success and self.primary_session and self.live_map.session == self.primary_session
                and self.tabs.currentWidget() is self.shadow):
            self.tabs.setCurrentWidget(self.live_map)

    def stop_service(self, key: str):
        if key in self._pending_start:
            self._cancel_starts(key=key)
            return
        if key == "arbiter":
            self._cancel_starts("已停止安全仲裁，取消等待启动。")
        proc = self.processes.get(key)
        if not proc or proc.state() == QProcess.NotRunning:
            self._set_btn_running(key, False)
            return
        if key == "nav2":
            self.center.abort_return()
            self.live_map.cancel_goal()
            self.live_map.stop_client()
        pid = proc.processId()
        if pid > 0:
            try:
                os.killpg(pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            QTimer.singleShot(1500, lambda p=proc, g=pid: self._force_kill_pg(p, g))

    def _force_kill_pg(self, proc: QProcess, pgid: int):
        if proc.state() != QProcess.NotRunning and pgid > 0:
            try:
                os.killpg(pgid, signal.SIGTERM)
            except ProcessLookupError:
                pass

    def _on_service_finished(self, key: str, proc: QProcess, code: int):
        if self.processes.get(key) is not proc:
            return
        del self.processes[key]
        if key == "nav2" and self.shadow.primary:
            self.shadow.set_primary(None)
            self.live_map.session = "amcl"
        elif key in ("nav2", "livox_nav", "ranger_base") and self.shadow.proc:
            self.shadow.stop()
        self._set_btn_running(key, False)
        self._sync_room_controls()
        if key == "nav2":
            self._base_lost_during_nav = False
            self.live_map.stop_client()
        if key == "ranger_base" and self._running("nav2"):
            self._base_lost_during_nav = True
            self.append_log("底盘", "请在 RViz 取消旧目标并停止 Nav2，再重新启动底盘。")
        if key == "arbiter":
            self._estop_lost()
        self.append_log(self.service_buttons[key][1], f"已停止 (code={code})")

    def stop_all_services(self):
        self.shadow.stop()
        self._cancel_starts()
        self.patrol.daily.setChecked(False)
        self.center.abort_return()
        self._cancel_navigation()
        for key in list(self.processes.keys()):
            self.stop_service(key)
        self.append_log("系统", "已发送全部停止指令")

    def _run_oneshot(self, tag: str, program: str, args: list[str], *, room=False, map_edit=False):
        proc = QProcess(self)
        proc.setProcessChannelMode(QProcess.MergedChannels)
        proc.readyReadStandardOutput.connect(
            lambda: self.append_log(tag, bytes(proc.readAllStandardOutput()).decode("utf-8", errors="replace"))
        )

        def finish(code, status):
            if proc not in self.oneshot_procs:
                return
            self.oneshot_procs.remove(proc)
            self._room_jobs.pop(proc, None)
            proc.deleteLater()
            unlocked = self._sync_room_controls()
            if map_edit and unlocked:
                self._refresh_map_list()
            elif room:
                self._refresh_waypoint_list()
            self.append_log(tag, "完成" if status == QProcess.NormalExit and code == 0 else f"失败 (code={code})")
            self.refresh_hardware_status()

        proc.finished.connect(finish)
        proc.errorOccurred.connect(
            lambda err: finish(-1, None) if err == QProcess.FailedToStart else None
        )
        self.oneshot_procs.append(proc)
        if room or map_edit:
            proc.setProperty("map_edit", map_edit)
            self._room_jobs[proc] = tag
            self._sync_room_controls()
        self.append_log(tag, "执行中...")
        proc.start(program, args)

    # ---------- 点位管理 ----------
    def _load_room_waypoints(self) -> list[dict]:
        cur_dir = self.current_map_dir()
        pos_file = os.path.join(cur_dir, "robot_positions.txt")
        wp_file = os.path.join(cur_dir, "waypoints.json")
        items: list[dict] = []
        if os.path.exists(pos_file):
            with open(pos_file, "r", encoding="utf-8") as f:
                for line in f:
                    s = line.strip()
                    if not s:
                        continue
                    parts = s.split()
                    if len(parts) >= 6:
                        items.append({
                            "id": len(items), "x": float(parts[0]), "y": float(parts[1]),
                            "z": float(parts[2]), "roll": float(parts[3]),
                            "pitch": float(parts[4]), "yaw": float(parts[5]),
                            "label": " ".join(parts[6:]) if len(parts) > 6 else "",
                        })
            return items
        if os.path.exists(wp_file):
            try:
                with open(wp_file, "r", encoding="utf-8") as f:
                    data = json.load(f)
                for k, v in data.items():
                    items.append({
                        "id": int(k) if str(k).isdigit() else len(items),
                        "x": float(v.get("x", 0.0)), "y": float(v.get("y", 0.0)),
                        "z": 0.0, "roll": 0.0, "pitch": 0.0,
                        "yaw": float(v.get("yaw", 0.0)), "label": str(v.get("label", "")),
                    })
            except Exception:
                pass
        return items

    def _save_room_waypoints(self, items: list[dict]):
        cur_dir = self.current_map_dir()
        os.makedirs(cur_dir, exist_ok=True)
        pos_file = os.path.join(cur_dir, "robot_positions.txt")
        wp_file = os.path.join(cur_dir, "waypoints.json")
        wp_json = {}
        with open(pos_file, "w", encoding="utf-8") as f:
            for idx, it in enumerate(items):
                lbl = it.get("label", "").strip()
                suffix = f" {lbl}" if lbl else ""
                f.write(f"{it['x']:.4f} {it['y']:.4f} {it.get('z', 0.0):.4f} "
                        f"{it.get('roll', 0.0):.4f} {it.get('pitch', 0.0):.4f} {it['yaw']:.4f}{suffix}\n")
                wp_json[str(idx)] = {"x": round(it["x"], 4), "y": round(it["y"], 4),
                                     "yaw": round(it["yaw"], 4), "label": lbl}
        with open(wp_file, "w", encoding="utf-8") as f:
            json.dump(wp_json, f, indent=2, ensure_ascii=False)

    def _refresh_waypoint_list(self):
        self.wp_list.clear()
        self.quick_wp_combo.clear()
        items = self._load_room_waypoints()
        self.patrol.update_points(items)
        self.center.update_points(items)
        for idx, it in enumerate(items):
            name = it["label"] or f"点位 {idx}"
            deg = math.degrees(it["yaw"])
            txt = f"[{idx}] {name}  ({it['x']:.2f}, {it['y']:.2f}, {deg:.0f}°)"
            row_item = QListWidgetItem(txt)
            row_item.setData(Qt.UserRole, it)
            self.wp_list.addItem(row_item)
            self.quick_wp_combo.addItem(txt, it)

    def _goto_wp(self, wp: dict):
        if self.patrol.active or self.center.pending_return or self.center.docking or self.center.charging:
            self.append_log("点位", "请先结束巡航或回充")
            return
        if not self._running("nav2"):
            self.append_log("点位", "请先在控制台启动 Nav2，确认地图与定位后再下发目标。")
            return
        page = self.live_map
        self.tabs.setCurrentWidget(page)
        if page.canvas.busy:
            self.append_log("点位", "请先结束当前导航任务。")
            return
        reason = page.blocked()
        if reason:
            self.append_log("点位", reason)
            return
        page.canvas.goal = (wp["x"], wp["y"], wp["yaw"])
        page.canvas.update()
        page.start_goal()

    def _localize_wp(self, wp: dict):
        if self.primary_session:
            self.append_log("定位", "三维模式请在「三维定位」确认车位。")
            return
        if self.live_map.correcting:
            self.append_log("定位", "正在核对三维校正结果，请稍候")
            return
        name = wp.get("label") or f"点位 {wp['id']}"
        cmd = f"{ROS_SETUP} && ros2 run ranger_nav2 set_initial_pose.py --x {wp['x']:.4f} --y {wp['y']:.4f} --yaw {wp['yaw']:.4f}"
        self._run_oneshot(f"定位至 {name}", "bash", ["-lc", cmd], room=True)

    def goto_quick_waypoint(self):
        wp = self.quick_wp_combo.currentData()
        if not wp:
            QMessageBox.information(self, "提示", "当前房间暂无点位，请先在「点位管理」页录点。")
            return
        self._goto_wp(wp)

    def localize_quick_waypoint(self):
        wp = self.quick_wp_combo.currentData()
        if not wp:
            QMessageBox.information(self, "提示", "当前房间暂无点位。")
            return
        self._localize_wp(wp)

    def goto_selected_waypoint(self):
        item = self.wp_list.currentItem()
        if not item:
            QMessageBox.information(self, "提示", "请先选中一个点位。")
            return
        self._goto_wp(item.data(Qt.UserRole))

    def localize_to_selected_waypoint(self):
        item = self.wp_list.currentItem()
        if not item:
            QMessageBox.information(self, "提示", "请先选中一个点位。")
            return
        self._localize_wp(item.data(Qt.UserRole))

    def record_waypoint(self):
        label, ok = QInputDialog.getText(self, "记录当前点位", f"为房间 [{self.current_map_name()}] 的当前点位命名（如 门口、实验台1）：")
        if not ok:
            return
        cur_dir = self.current_map_dir()
        label_clean = label.strip().replace(" ", "_")
        label_arg = f" --label {shlex.quote(label_clean)}" if label_clean else ""
        cmd = f"{ROS_SETUP} && ros2 run ranger_nav2 record_waypoint.py --maps-dir {shlex.quote(cur_dir)}{label_arg}"
        self._run_oneshot("记录点位", "bash", ["-lc", cmd], room=True)

    def delete_selected_waypoint(self):
        row = self.wp_list.currentRow()
        if row < 0:
            QMessageBox.information(self, "提示", "请先选中要删除的点位。")
            return
        items = self._load_room_waypoints()
        if row >= len(items):
            return
        name = items[row].get("label") or f"点位 {row}"
        if QMessageBox.question(self, "确认删除", f"确定删除 [{row}] {name}？",
                                QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
            return
        items.pop(row)
        self._save_room_waypoints(items)
        self._refresh_waypoint_list()
        self.append_log("点位", f"已删除 [{row}] {name}")

    def restore_last_pose(self):
        if self.primary_session:
            self.append_log("定位", "三维模式请在「三维定位」确认车位。")
            return
        if self.live_map.correcting:
            self.append_log("定位", "正在核对三维校正结果，请稍候")
            return
        last_file = os.path.join(self.current_map_dir(), "last_pose.json")
        if not os.path.exists(last_file):
            QMessageBox.information(self, "未找到上次位置", f"房间 [{self.current_map_name()}] 尚无 last_pose.json，请先开启自动记录位姿或手动定位。")
            return
        with open(last_file, "r", encoding="utf-8") as f:
            p = json.load(f)
        cmd = f"{ROS_SETUP} && ros2 run ranger_nav2 set_initial_pose.py --x {float(p['x']):.4f} --y {float(p['y']):.4f} --yaw {float(p['yaw']):.4f}"
        self._run_oneshot("恢复上次位置", "bash", ["-lc", cmd], room=True)

    # ---------- 硬件与建图工具 ----------
    def _init_estop(self):
        self._estop_watch = QTimer(self)
        self._estop_watch.setSingleShot(True)
        self._estop_watch.timeout.connect(self._estop_lost)
        self._estop_timeout = QTimer(self)
        self._estop_timeout.setSingleShot(True)
        self._estop_timeout.timeout.connect(lambda: self._estop_failed("未收到服务应答和对应状态"))
        self._estop_proc.readyReadStandardOutput.connect(self._read_estop)
        self._estop_proc.finished.connect(self._estop_lost)
        self._estop_proc.errorOccurred.connect(self._estop_lost)
        self._estop_proc.setProcessChannelMode(QProcess.ForwardedErrorChannel)
        self._render_estop()
        self._start_estop_client()

    def _start_estop_client(self):
        if self._estop_proc.state() == QProcess.NotRunning:
            script = shlex.quote(os.path.join(WS_ROOT, "estop_client.py"))
            self._estop_proc.start("bash", ["-lc", f"source /opt/ros/humble/setup.bash && exec /usr/bin/python3 -u {script}"])

    def _render_estop(self):
        active = self.estop_active
        target = self._estop_target
        if target is not None:
            text, state = ("急停确认中" if target else "解除确认中"), "warn"
        elif active is None:
            text, state = "急停状态未知", "warn"
        elif active:
            text, state = "仲裁已锁定", "err"
        elif not self._arbiter_routed:
            text, state = "仲裁话题未就绪", "warn"
        else:
            text, state = "仲裁未锁定", "idle"
        self._set_chip_style(self.lbl_estop, text, state)
        self.btn_release.setEnabled(active is True and target is None)
        self.btn_estop.setEnabled(target is not True)
        self.btn_estop.setProperty("estopActive", "true" if active else "false")
        self.btn_estop.set_pulse(bool(active))
        self.btn_estop.style().unpolish(self.btn_estop)
        self.btn_estop.style().polish(self.btn_estop)
        self._update_mascot()

    def _estop_lost(self):
        self._estop_watch.stop()
        self._arbiter_routed = False
        self._arbiter_free_stamp = 0.0
        self._cancel_starts("仲裁反馈中断，已取消等待启动。")
        self.estop_active = None
        if self._estop_target is not None:
            self._estop_failed("仲裁反馈中断")
        else:
            self._render_estop()

    def _estop_failed(self, reason: str):
        self._estop_timeout.stop()
        self._estop_target = None
        self._render_estop()
        self.append_log("软件急停", f"请求未确认：{reason}。请核实车辆状态。")

    def confirm_release(self):
        reply = QMessageBox.question(
            self, "解除软件急停",
            "解除后，仍在发送的导航或遥控指令可能让底盘立即移动。确认解除？",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
        )
        if reply == QMessageBox.Yes:
            self.request_estop(False)

    def request_estop(self, active: bool):
        if active:
            self._cancel_starts("已请求急停，取消等待启动。")
            self.patrol.daily.setChecked(False)
            self.center.auto.setChecked(False)
            self.center.abort_return()
            self._cancel_navigation()
        if self._estop_target is True:
            return
        if not active and (self._estop_target is not None or self.estop_active is not True
                           or time.monotonic() - self._estop_stamp > 1):
            self.append_log("软件急停", "锁定反馈已变化，未发送解除请求。")
            return
        if self._estop_proc.state() != QProcess.Running:
            self._start_estop_client()
            self._estop_failed("状态客户端未就绪，请重试")
            return
        self._estop_id += 1
        self._estop_target = active
        self._estop_ack = False
        self._estop_timeout.start(2500)
        self._render_estop()
        req = dict(id=self._estop_id, active=active, stamp=time.monotonic())
        if self._estop_proc.write((json.dumps(req) + "\n").encode()) < 0:
            self._estop_failed("请求发送失败")

    def _read_estop(self):
        while self._estop_proc.canReadLine():
            line = bytes(self._estop_proc.readLine())
            try:
                event = json.loads(line)
            except ValueError:
                continue
            if not isinstance(event, dict) or time.monotonic() - event.get("stamp", 0) > 1:
                continue
            if "can_start_arbiter" in event:
                self._arbiter_free_stamp = event["stamp"] if event["can_start_arbiter"] is True else 0.0
                continue
            if "id" in event:
                if event["id"] == self._estop_id and self._estop_target is not None:
                    if event.get("success") is True:
                        self._estop_ack = True
                    else:
                        self._estop_failed(event.get("message") or "服务拒绝请求")
                continue
            if not isinstance(event.get("active"), bool):
                continue
            self._arbiter_free_stamp = 0.0
            self._estop_stamp = event["stamp"]
            self._estop_watch.start(max(1, int(1200 - (time.monotonic() - self._estop_stamp) * 1000)))
            routed = event.get("routed") is True
            changed = self.estop_active is not event["active"] or self._arbiter_routed != routed
            self._arbiter_routed = routed
            self._base_present = event.get("base_present") is True
            self._arbiter_source = event.get("source", "")
            self.estop_active = event["active"]
            if self._estop_ack and self._estop_target is self.estop_active:
                self._estop_timeout.stop()
                self._estop_target = None
                self.append_log("软件急停", "仲裁已锁定" if self.estop_active else "仲裁已解除锁定")
                changed = True
            if changed:
                self._render_estop()
        self._resume_starts()

    def bringup_can0(self):
        can = shlex.quote(self.cfg["can"])
        cmd = f"modprobe gs_usb && (ip link set {can} down 2>/dev/null || true) && ip link set {can} up type can bitrate 500000 && ip -br link show {can}"
        self._run_oneshot("激活 CAN", "pkexec", ["bash", "-c", cmd])

    def bringup_lidar_net(self):
        net = shlex.quote(self.cfg["network"])
        ip = shlex.quote(self.cfg["ip"])
        cmd = f"nmcli connection up {net} && ip route get {ip} && ping -c 2 -W 1 {ip}"
        self._run_oneshot("雷达网口", "bash", ["-lc", cmd])

    def check_chassis_state(self):
        self._run_oneshot("底盘状态", "bash", ["-lc", f"{ROS_SETUP} && timeout 3 ros2 topic echo --once /system_state"])

    def build_topology(self):
        cmd = f"python3 {TOPOLOGY_SCRIPT} --maps-dir {shlex.quote(self.current_map_dir())}"
        self._run_oneshot("生成拓扑图", "bash", ["-lc", cmd], room=True)

    def save_3d_map(self):
        cur_dir = self.current_map_dir()
        dest_pcd = os.path.join(cur_dir, "scans.pcd")
        cmd = (
            f"{ROS_SETUP} && ros2 service call /map_save std_srvs/srv/Trigger '{{}}' && "
            f"mkdir -p {shlex.quote(cur_dir)} && "
            f"for f in {shlex.quote(os.path.join(WS_ROOT, 'test.pcd'))} {shlex.quote(os.path.expanduser('~/test.pcd'))} {shlex.quote(PCD_PATH)}; do "
            f"[ -f \"$f\" ] && cp -f \"$f\" {shlex.quote(dest_pcd)} && echo \"已保存 3D 点云: {dest_pcd}\" && break; done"
        )
        self._run_oneshot("保存 3D 地图", "bash", ["-lc", cmd], room=True)

    def _find_latest_pcd(self) -> str | None:
        candidates = [
            os.path.join(self.current_map_dir(), "scans.pcd"),
            os.path.join(WS_ROOT, "test.pcd"),
            os.path.expanduser("~/test.pcd"),
            PCD_PATH,
            os.path.join(WS_ROOT, "ros2_ws/src/FAST_LIO_ROS2/PCD/test.pcd"),
        ]
        existing = [p for p in candidates if os.path.exists(p)]
        return max(existing, key=os.path.getmtime) if existing else None

    def convert_pcd_to_pgm(self):
        pcd_file = self._find_latest_pcd()
        if not pcd_file:
            QMessageBox.warning(self, "未找到点云文件", "请先运行 FAST-LIO2 建图并点击「保存 3D 点云」。")
            return
        cur_dir = self.current_map_dir()
        cmd = f"mkdir -p {shlex.quote(cur_dir)} && python3 {PCD2PGM_SCRIPT} {shlex.quote(pcd_file)} -o {shlex.quote(cur_dir)} -n map --z-min 0.15 --z-max 1.5"
        self._run_oneshot("转 2D 地图", "bash", ["-lc", cmd], map_edit=True)

    def open_map_editor(self):
        pgm_path = os.path.join(self.current_map_dir(), "map.pgm")
        if not os.path.exists(pgm_path):
            QMessageBox.warning(self, "未找到 2D 地图", f"房间 [{self.current_map_name()}] 尚未生成 map.pgm。")
            return
        self._run_oneshot("地图修图", sys.executable, [MAP_EDITOR_SCRIPT, pgm_path], map_edit=True)

    def open_teleop_terminal(self):
        subprocess.Popen(["gnome-terminal", "--", "bash", "-lc", f"{ROS_SETUP} && ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel/teleop; exec bash"])
        self.append_log("键盘遥控", "已打开遥控终端")

    def closeEvent(self, event):
        self.shadow.stop()
        self._cancel_starts()
        self.timer.stop()
        self.center.timer.stop()
        self.patrol.timer.stop()
        self.center.remote.close()
        self.center.abort_return()
        self.live_map.cancel_goal()
        self.live_map.stop_client()
        if self._estop_proc.state() != QProcess.NotRunning:
            self._estop_proc.closeWriteChannel()
            if not self._estop_proc.waitForFinished(400):
                self._estop_proc.kill()
                self._estop_proc.waitForFinished(200)
        for probe in list(self._probes.values()):
            probe.kill()
            probe.waitForFinished(200)
        for proc in list(self.processes.values()):
            try:
                proc.readyReadStandardOutput.disconnect()
                proc.finished.disconnect()
            except Exception:
                pass
            if proc.state() != QProcess.NotRunning:
                pid = proc.processId()
                if pid > 0:
                    try:
                        os.killpg(pid, signal.SIGINT)
                    except ProcessLookupError:
                        pass
                proc.waitForFinished(1200)
                if proc.state() != QProcess.NotRunning and pid > 0:
                    try:
                        os.killpg(pid, signal.SIGTERM)
                    except ProcessLookupError:
                        pass
        self.rules.work.cleanup()
        event.accept()


def main():
    QApplication.setApplicationName("ROS2_Nav_Launcher")
    app = QApplication(sys.argv)
    app.setDesktopFileName("ROS2_Nav_Launcher")
    app.setWindowIcon(QIcon(str(ICON)))
    # 加载随工程自带的「霞鹜文楷 (LXGW WenKai)」中文字体（免系统安装，跨电脑生效）
    font_path = os.path.join(WS_ROOT, "assets", "fonts", "LXGWWenKai-Regular.ttf")
    style = LIGHT_STYLE
    if os.path.exists(font_path):
        fid = QFontDatabase.addApplicationFont(font_path)
        families = QFontDatabase.applicationFontFamilies(fid)
        if families:
            fam = families[0]
            app.setFont(QFont(fam, 11))
            style = style.replace('"LXGW WenKai"', f'"{fam}"')
    app.setStyleSheet(style)
    win = NavLauncherWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
