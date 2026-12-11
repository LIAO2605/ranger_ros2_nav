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
import subprocess
import sys
import tarfile
from datetime import datetime

from PyQt5.QtCore import QEasingCurve, QPointF, QProcess, QPropertyAnimation, QTimer, Qt, pyqtProperty
from PyQt5.QtGui import QColor, QFont, QFontDatabase, QPainter, QPainterPath, QTextCursor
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

WS_ROOT = os.path.dirname(os.path.abspath(__file__))
GPU_ENV = (
    "if command -v nvidia-smi >/dev/null 2>&1; then "
    "export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia; "
    "fi && "
)
ROS_SETUP = (
    f"{GPU_ENV}"
    "source /opt/ros/humble/setup.bash && "
    f"source {WS_ROOT}/ros2_ws/install/setup.bash"
)
PCD_PATH = f"{WS_ROOT}/ros2_ws/src/FAST_LIO_ROS2/PCD/scans.pcd"
PCD2PGM_SCRIPT = f"{WS_ROOT}/ros2_ws/scripts/pcd2pgm.py"
TOPOLOGY_SCRIPT = f"{WS_ROOT}/ros2_ws/scripts/build_topology.py"
MAP_EDITOR_SCRIPT = f"{WS_ROOT}/map_editor_ui.py"
MAPS_DIR = os.path.expanduser("~/maps")


LIGHT_STYLE = """
QWidget {
    background: #F5F7FA;
    color: #182230;
    font-family: "LXGW WenKai", "AR PL UKai CN", "Noto Sans CJK SC", sans-serif;
    font-size: 15px;
}
QLabel#pageTitle {
    color: #101828;
    font-size: 24px;
    font-weight: 700;
}
QLabel#subTitle {
    color: #667085;
    font-size: 13px;
}
QLabel#chip {
    background: #EEF2F7;
    color: #475467;
    border-radius: 12px;
    padding: 5px 11px;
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
    padding: 10px 22px;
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


class PixelSkyBanner(QWidget):
    """顶部极简像素天空装饰条：缓慢飘动的像素白云、微闪小星星与迷你小太阳。"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedHeight(24)
        self.tick = 0
        self.cloud1_x = 40.0
        self.cloud2_x = 340.0
        self.cloud3_x = 640.0

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._step)
        self.timer.start(180)

    def _step(self):
        self.tick += 1
        w = max(400, self.width())
        self.cloud1_x = (self.cloud1_x + 0.9) % (w + 60) - 30
        self.cloud2_x = (self.cloud2_x + 0.6) % (w + 60) - 30
        self.cloud3_x = (self.cloud3_x + 1.1) % (w + 60) - 30
        self.update()

    def _draw_cloud(self, p: QPainter, x: int, y: int, s: int = 3):
        p.fillRect(x + s, y, 4 * s, s, QColor("#FFFFFF"))
        p.fillRect(x, y + s, 6 * s, s, QColor("#FFFFFF"))
        p.fillRect(x + s, y + 2 * s, 4 * s, s, QColor("#E2EEFF"))

    def paintEvent(self, event):
        p = QPainter(self)
        w = self.width()
        # 清爽淡蓝顶条
        p.fillRect(0, 0, w, 24, QColor("#EBF3FF"))
        p.fillRect(0, 22, w, 2, QColor("#D5E6FF"))

        # 飘动像素白云
        self._draw_cloud(p, int(self.cloud1_x), 6, 3)
        self._draw_cloud(p, int(self.cloud2_x), 9, 2)
        self._draw_cloud(p, int(self.cloud3_x), 5, 3)

        # 微闪像素小星星
        star_xs = [180, 470, 760]
        for idx, sx in enumerate(star_xs):
            if sx < w - 60:
                col = "#60A5FA" if ((self.tick + idx) % 6 < 3) else "#BFDBFE"
                p.fillRect(sx, 8, 3, 3, QColor(col))
                p.fillRect(sx - 3, 11, 9, 3, QColor(col))
                p.fillRect(sx, 14, 3, 3, QColor(col))

        # 右侧像素小太阳
        sun_x = w - 34
        sun_col = "#FBBF24" if (self.tick % 4 < 2) else "#F59E0B"
        p.fillRect(sun_x + 3, 6, 9, 9, QColor(sun_col))
        p.fillRect(sun_x + 6, 3, 3, 2, QColor("#FDE68A"))
        p.fillRect(sun_x + 6, 16, 3, 2, QColor("#FDE68A"))
        p.fillRect(sun_x, 9, 2, 3, QColor("#FDE68A"))
        p.fillRect(sun_x + 13, 9, 2, 3, QColor("#FDE68A"))
        p.end()


class PixelAvatarBadge(QWidget):
    """标题左侧 42x42 像素机器人小头像，会眨眼、天线闪灯，点击会开心跳一下。"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedSize(44, 44)
        self.tick = 0
        self.happy = 0
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._step)
        self.timer.start(220)

    def mousePressEvent(self, event):
        self.happy = 8
        self.update()

    def _step(self):
        self.tick += 1
        if self.happy > 0:
            self.happy -= 1
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        s = 3
        # 柔和圆角浅蓝底
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#E8F1FF"))
        p.drawRoundedRect(1, 1, 42, 42, 10, 10)

        ox, oy = 10, 12 + (-2 if self.happy > 0 else 0)
        # 顶天线灯
        lamp = "#38BDF8" if (self.tick % 3 != 0) else "#F43F5E"
        p.fillRect(ox + 3 * s, oy - 2 * s, 2 * s, s, QColor(lamp))
        p.fillRect(ox + 3 * s + 1, oy - s, s, s, QColor("#64748B"))
        # 头部外壳
        p.fillRect(ox, oy, 8 * s, 6 * s, QColor("#3B82F6"))
        p.fillRect(ox + s, oy + s, 6 * s, 4 * s, QColor("#EFF6FF"))
        # 表情眼睛
        if self.happy > 0:
            # 开心 ^_^ 眼
            p.fillRect(ox + 2 * s, oy + 2 * s, s, s, QColor("#2563EB"))
            p.fillRect(ox + 5 * s, oy + 2 * s, s, s, QColor("#2563EB"))
            p.fillRect(ox + 3 * s, oy + 4 * s, 2 * s, s, QColor("#F43F5E"))
        elif self.tick % 14 != 0:
            p.fillRect(ox + 2 * s, oy + 2 * s, s, 2 * s, QColor("#1E293B"))
            p.fillRect(ox + 5 * s, oy + 2 * s, s, 2 * s, QColor("#1E293B"))
            # 腮红
            p.fillRect(ox + s, oy + 4 * s, s, s, QColor("#FDA4AF"))
            p.fillRect(ox + 6 * s, oy + 4 * s, s, s, QColor("#FDA4AF"))
        else:
            p.fillRect(ox + 2 * s, oy + 3 * s, s, s, QColor("#64748B"))
            p.fillRect(ox + 5 * s, oy + 3 * s, s, s, QColor("#64748B"))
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
        self.resize(960, 680)

        self.processes: dict[str, QProcess] = {}
        self.service_buttons: dict[str, tuple[QPushButton, str, str]] = {}
        self.oneshot_procs: list[QProcess] = []
        self._battery_proc: QProcess | None = None
        self.estop_active = False

        self._init_service_specs()
        self._build_ui()
        self._refresh_map_list()
        self._refresh_waypoint_list()
        self._start_status_timer()

    def _init_service_specs(self):
        livox_cfg = f"{WS_ROOT}/ros2_ws/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360s_config.json"
        self.service_cmds: dict[str, str] = {
            "livox_nav": (
                f"{ROS_SETUP} && exec ros2 run livox_ros_driver2 livox_ros_driver2_node "
                f"--ros-args -p xfer_format:=0 -p multi_topic:=0 -p data_src:=0 "
                f"-p publish_freq:=10.0 -p output_data_type:=0 -p frame_id:=livox_frame "
                f"-p user_config_path:={livox_cfg}"
            ),
            "livox_msg": f"{ROS_SETUP} && exec ros2 launch livox_ros_driver2 msg_MID360s_launch.py",
            "ranger_base": f"{ROS_SETUP} && exec ros2 launch ranger_bringup ranger_mini_v3.launch.py publish_odom_tf:=true",
            "arbiter": f"{ROS_SETUP} && exec ros2 run ranger_nav2 cmd_vel_arbiter.py",
            "fast_lio": f"{ROS_SETUP} && exec ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml",
            "nav2": "",
            "pose_saver": "",
            "path_record": "",
            "path_play": "",
            "path_play_rev": "",
            "bag_record": "",
            "tcp_bridge": "",
        }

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

        # 顶部像素天空微装饰条
        self.sky_banner = PixelSkyBanner(self)
        root.addWidget(self.sky_banner)

        # 顶部标题栏 + 状态胶囊
        header = QHBoxLayout()
        header.setSpacing(12)
        self.avatar_badge = PixelAvatarBadge(self)
        header.addWidget(self.avatar_badge)

        heading = QVBoxLayout()
        heading.setSpacing(2)
        title = QLabel("移动机器人作业控制台")
        title.setObjectName("pageTitle")
        subtitle = QLabel("Ranger Mini 3.0 · Mid-360s · ROS 2 Humble")
        subtitle.setObjectName("subTitle")
        heading.addWidget(title)
        heading.addWidget(subtitle)
        header.addLayout(heading)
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
        lbl_room = QLabel("当前房间 / 地图：")
        lbl_room.setStyleSheet("font-weight: 600; color: #344054;")
        self.map_combo = QComboBox()
        self.map_combo.setMinimumWidth(260)
        self.map_combo.currentIndexChanged.connect(self._on_map_changed)

        btn_refresh = AnimatedButton("刷新状态")
        btn_refresh.clicked.connect(self.refresh_hardware_status)

        self.btn_estop = AnimatedButton("软件急停")
        self.btn_estop.setProperty("danger", True)
        self.btn_estop.clicked.connect(self.toggle_estop)

        room_bar.addWidget(lbl_room)
        room_bar.addWidget(self.map_combo)
        room_bar.addStretch(1)
        room_bar.addWidget(btn_refresh)
        room_bar.addWidget(self.btn_estop)
        root.addLayout(room_bar)

        # 主功能标签页（按作业流程分页）
        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_nav_page(), "导航作业")
        self.tabs.addTab(self._build_points_page(), "点位管理")
        self.tabs.addTab(self._build_mapping_page(), "地图构建")
        self.tabs.addTab(self._build_tools_page(), "设备与调试")
        root.addWidget(self.tabs, 1)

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
        g1.addWidget(self._make_service_btn("arbiter", "启动安全仲裁", "安全仲裁 运行中"), 0, 2)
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

        btn_loc = AnimatedButton("定位到此点")
        btn_loc.clicked.connect(self.localize_quick_waypoint)

        btn_last = AnimatedButton("恢复上次位置")
        btn_last.clicked.connect(self.restore_last_pose)

        g2.addWidget(lbl_wp, 0, 0)
        g2.addWidget(self.quick_wp_combo, 0, 1, 1, 2)
        g2.addWidget(btn_go, 0, 3)
        g2.addWidget(btn_loc, 1, 0)
        g2.addWidget(btn_last, 1, 1)
        g2.addWidget(self._make_service_btn("pose_saver", "开启自动记录位姿", "自动记录位姿 运行中"), 1, 2, 1, 2)
        layout.addWidget(grp_quick)

        # 3. 自定义轨迹
        grp_path = QGroupBox("3  自定义轨迹录制与回放")
        g3 = QHBoxLayout(grp_path)
        g3.setSpacing(10)
        g3.addWidget(self._make_service_btn("path_record", "开始录制轨迹", "正在录制轨迹 (点击保存)"))
        g3.addWidget(self._make_service_btn("path_play", "沿录制轨迹回放", "正在回放轨迹 (点击停止)", primary=True))
        g3.addWidget(self._make_service_btn("path_play_rev", "反向回放 (原路返回)", "正在反向回放 (点击停止)"))
        layout.addWidget(grp_path)

        layout.addStretch(1)
        return page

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

        btn_loc = AnimatedButton("定位到选中点")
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
        btn_can = AnimatedButton("激活底盘 CAN (can0)")
        btn_can.setProperty("primary", True)
        btn_can.clicked.connect(self.bringup_can0)

        btn_net = AnimatedButton("激活雷达网口 (enp2s0)")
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

    def _update_active_symlink(self):
        os.makedirs(MAPS_DIR, exist_ok=True)
        link_path = os.path.join(MAPS_DIR, "current")
        target = self.current_map_dir()
        if os.path.abspath(target) == os.path.abspath(link_path):
            return
        try:
            if os.path.islink(link_path) or os.path.exists(link_path):
                os.unlink(link_path)
            os.symlink(target, link_path)
        except OSError:
            pass

    def _refresh_map_list(self, select_name: str | None = None):
        os.makedirs(MAPS_DIR, exist_ok=True)
        prev = select_name or self.map_combo.currentData()
        self.map_combo.blockSignals(True)
        self.map_combo.clear()

        entries: list[tuple[str, str]] = []
        if os.path.exists(os.path.join(MAPS_DIR, "map.yaml")):
            entries.append(("default (默认地图) · 已就绪", "default"))

        for item in sorted(os.listdir(MAPS_DIR)):
            if item in ("current", "bags"):
                continue
            full = os.path.join(MAPS_DIR, item)
            if os.path.isdir(full):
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
        self._update_active_symlink()

    def _on_map_changed(self):
        self._update_active_symlink()
        self.refresh_hardware_status()
        self._refresh_waypoint_list()
        self.append_log("地图", f"已切换至房间 [{self.current_map_name()}]")

    def create_new_map(self):
        raw, ok = QInputDialog.getText(self, "新建房间 / 地图", "请输入房间或地图名称（如 实验室1、room_A）：")
        if not ok or not raw.strip():
            return
        name = re.sub(r"[^0-9A-Za-z_\-\u4e00-\u9fff]+", "_", raw.strip())
        if not name or name in ("default", "current", "bags"):
            QMessageBox.warning(self, "名称无效", "请使用其它房间名称。")
            return
        os.makedirs(os.path.join(MAPS_DIR, name), exist_ok=True)
        self._refresh_map_list(select_name=name)
        self._refresh_waypoint_list()
        self.refresh_hardware_status()
        self.append_log("地图", f"已新建并切换到房间 [{name}]")

    def delete_current_map(self):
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
        shutil.rmtree(self.current_map_dir(), ignore_errors=True)
        self._refresh_map_list()
        self._refresh_waypoint_list()
        self.refresh_hardware_status()
        self.append_log("地图", f"已删除房间 [{name}]")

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
                    if os.path.isfile(full):
                        tar.add(full, arcname=os.path.join(name, fn))
            self.append_log("导出", f"已导出房间 [{name}] -> {out_path}")
            QMessageBox.information(self, "导出成功", f"已导出到：\n{out_path}")
        except Exception as exc:
            QMessageBox.warning(self, "导出失败", str(exc))

    def import_map_archive(self):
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
                os.makedirs(dest_dir, exist_ok=True)
                for m in members:
                    fname = os.path.basename(m.name)
                    if fname:
                        src_f = tar.extractfile(m)
                        if src_f is not None:
                            with open(os.path.join(dest_dir, fname), "wb") as out_f:
                                shutil.copyfileobj(src_f, out_f)
            self._refresh_map_list(select_name=room_name)
            self._refresh_waypoint_list()
            self.refresh_hardware_status()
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

    def refresh_hardware_status(self):
        try:
            r = subprocess.run(["ping", "-c", "1", "-W", "1", "192.168.1.162"],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2)
            self._set_chip_style(self.lbl_lidar, "雷达 在线" if r.returncode == 0 else "雷达 离线",
                                 "ok" if r.returncode == 0 else "idle")
        except Exception:
            pass

        try:
            r = subprocess.run(["ip", "-br", "link", "show", "can0"], capture_output=True, text=True, timeout=2)
            if r.returncode == 0 and "UP" in r.stdout:
                self._set_chip_style(self.lbl_can, "CAN 已启动", "ok")
            elif r.returncode == 0:
                self._set_chip_style(self.lbl_can, "CAN 未激活", "warn")
            else:
                self._set_chip_style(self.lbl_can, "CAN 未接入", "idle")
        except Exception:
            pass

        name = self.current_map_name()
        if os.path.exists(self.current_map_yaml()):
            self._set_chip_style(self.lbl_map, f"地图 {name}", "ok")
        else:
            self._set_chip_style(self.lbl_map, f"{name} 未转2D", "warn")

        self._poll_battery_async()
        patrolling = any(
            k in self.processes and self.processes[k].state() != QProcess.NotRunning
            for k in ("nav2", "fast_lio", "path_play", "path_play_rev")
        )
        low_bat = "低电量" in self.lbl_battery.text()
        self.mascot_strip.set_state(patrolling=patrolling, estop=self.estop_active, low_battery=low_bat)

    def _poll_battery_async(self):
        if self._battery_proc is not None and self._battery_proc.state() != QProcess.NotRunning:
            return
        ranger_proc = self.processes.get("ranger_base")
        if not ranger_proc or ranger_proc.state() == QProcess.NotRunning:
            self._set_chip_style(self.lbl_battery, "电量 --", "idle")
            return
        proc = QProcess(self)
        proc.setProcessChannelMode(QProcess.MergedChannels)
        proc.finished.connect(lambda code, status, p=proc: self._on_battery_polled(p))
        self._battery_proc = proc
        proc.start("bash", ["-lc", f"{ROS_SETUP} && timeout 2 ros2 topic echo --once /battery_state"])

    def _on_battery_polled(self, proc: QProcess):
        out = bytes(proc.readAllStandardOutput()).decode("utf-8", errors="replace")
        m_pct = re.search(r"percentage:\s*([0-9.]+)", out)
        m_vol = re.search(r"voltage:\s*([0-9.]+)", out)
        if not m_pct and not m_vol:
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
        if pct is not None and pct < 20.0:
            self._set_chip_style(self.lbl_battery, f"低电量 {text}", "err")
        else:
            self._set_chip_style(self.lbl_battery, f"电量 {text}", "ok")

    # ---------- 服务启停 ----------
    def _set_btn_running(self, key: str, is_running: bool):
        btn, idle_text, run_text = self.service_buttons[key]
        btn.setText(run_text if is_running else idle_text)
        btn.setProperty("running", "true" if is_running else "false")
        if hasattr(btn, "set_pulse"):
            btn.set_pulse(is_running)
        btn.style().unpolish(btn)
        btn.style().polish(btn)

    def toggle_service(self, key: str):
        if key in self.processes and self.processes[key].state() != QProcess.NotRunning:
            self.stop_service(key)
        else:
            self.start_service(key)

    def start_service(self, key: str):
        mutex_pair = {"livox_msg": "livox_nav", "livox_nav": "livox_msg"}
        if key in mutex_pair:
            other = mutex_pair[key]
            if other in self.processes and self.processes[other].state() != QProcess.NotRunning:
                self.stop_service(other)

        if key == "nav2" and not os.path.exists(self.current_map_yaml()):
            QMessageBox.warning(self, "未找到 2D 地图", f"房间 [{self.current_map_name()}] 尚未生成 2D 地图，请先在「地图构建」页建图并转换。")
            return

        self._update_active_symlink()
        active_dir = os.path.join(MAPS_DIR, "current")
        active_yaml = os.path.join(active_dir, "map.yaml")
        cmd = self.service_cmds[key]
        if key == "nav2":
            cmd = f"{ROS_SETUP} && exec ros2 launch ranger_nav2 nav2_bringup.launch.py map:={shlex.quote(active_yaml)} cloud_topic:=/livox/lidar use_rviz:=true"
        elif key == "path_record":
            cmd = f"{ROS_SETUP} && exec ros2 run ranger_nav2 path_recorder.py --output {shlex.quote(os.path.join(active_dir, 'recorded_path.json'))}"
        elif key == "path_play":
            cmd = f"{ROS_SETUP} && exec ros2 run ranger_nav2 path_player.py --input {shlex.quote(os.path.join(active_dir, 'recorded_path.json'))}"
        elif key == "path_play_rev":
            cmd = f"{ROS_SETUP} && exec ros2 run ranger_nav2 path_player.py --input {shlex.quote(os.path.join(active_dir, 'recorded_path.json'))} --reverse"
        elif key == "pose_saver":
            cmd = f"{ROS_SETUP} && exec ros2 run ranger_nav2 pose_saver.py --output {shlex.quote(os.path.join(active_dir, 'last_pose.json'))}"
        elif key == "tcp_bridge":
            cmd = f"{ROS_SETUP} && exec ros2 run ranger_nav2 mobile_base_nav2_bridge.py --ros-args -p maps_dir:={shlex.quote(active_dir)}"
        elif key == "bag_record":
            bags_dir = os.path.join(MAPS_DIR, "bags")
            os.makedirs(bags_dir, exist_ok=True)
            bag_out = os.path.join(bags_dir, f"bag_{datetime.now().strftime('%Y%m%d_%H%M%S')}")
            cmd = (
                f"{ROS_SETUP} && exec ros2 bag record -o {shlex.quote(bag_out)} "
                "/scan /odom /tf /tf_static /cmd_vel /cmd_vel_nav /amcl_pose /system_state"
            )

        stale_patterns = {
            "livox_msg": "livox_ros_driver2_node",
            "livox_nav": "livox_ros_driver2_node",
            "ranger_base": "ranger_base_node",
            "arbiter": "cmd_vel_arbiter.py",
            "tcp_bridge": "mobile_base_nav2_bridge.py",
            "path_record": "path_recorder.py",
            "path_play": "path_player.py",
            "path_play_rev": "path_player.py",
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
        proc.finished.connect(lambda code, status, k=key: self._on_service_finished(k, code))
        proc.start("setsid", ["bash", "-lc", cmd])
        self.processes[key] = proc
        self._set_btn_running(key, True)
        self.append_log(label, "已启动")

    def stop_service(self, key: str):
        proc = self.processes.get(key)
        if not proc or proc.state() == QProcess.NotRunning:
            self._set_btn_running(key, False)
            return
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

    def _on_service_finished(self, key: str, code: int):
        self._set_btn_running(key, False)
        self.append_log(self.service_buttons[key][1], f"已停止 (code={code})")

    def stop_all_services(self):
        for key in list(self.processes.keys()):
            self.stop_service(key)
        self.append_log("系统", "已发送全部停止指令")

    def _run_oneshot(self, tag: str, program: str, args: list[str]):
        proc = QProcess(self)
        proc.setProcessChannelMode(QProcess.MergedChannels)
        proc.readyReadStandardOutput.connect(
            lambda p=proc, t=tag: self.append_log(t, bytes(p.readAllStandardOutput()).decode("utf-8", errors="replace"))
        )
        proc.finished.connect(
            lambda code, status, t=tag, p=proc: (
                self.append_log(t, f"完成 (code={code})"),
                self.refresh_hardware_status(),
                self.oneshot_procs.remove(p) if p in self.oneshot_procs else None,
            )
        )
        self.oneshot_procs.append(proc)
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
        for idx, it in enumerate(self._load_room_waypoints()):
            name = it["label"] or f"点位 {idx}"
            deg = math.degrees(it["yaw"])
            txt = f"[{idx}] {name}  ({it['x']:.2f}, {it['y']:.2f}, {deg:.0f}°)"
            row_item = QListWidgetItem(txt)
            row_item.setData(Qt.UserRole, it)
            self.wp_list.addItem(row_item)
            self.quick_wp_combo.addItem(txt, it)

    def _goto_wp(self, wp: dict):
        self._update_active_symlink()
        active_dir = os.path.join(MAPS_DIR, "current")
        wp_id = int(wp["id"])
        name = wp.get("label") or f"点位 {wp_id}"
        cmd = f"{ROS_SETUP} && ros2 run ranger_nav2 ros2_nav_cli.py goto --id {wp_id} --cid {wp_id} --maps-dir {shlex.quote(active_dir)}"
        self._run_oneshot(f"前往 {name}", "bash", ["-lc", cmd])

    def _localize_wp(self, wp: dict):
        name = wp.get("label") or f"点位 {wp['id']}"
        cmd = f"{ROS_SETUP} && ros2 run ranger_nav2 set_initial_pose.py --x {wp['x']:.4f} --y {wp['y']:.4f} --yaw {wp['yaw']:.4f}"
        self._run_oneshot(f"定位至 {name}", "bash", ["-lc", cmd])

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
        self._run_oneshot("记录点位", "bash", ["-lc", cmd])
        QTimer.singleShot(2800, self._refresh_waypoint_list)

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
        last_file = os.path.join(self.current_map_dir(), "last_pose.json")
        if not os.path.exists(last_file):
            QMessageBox.information(self, "未找到上次位置", f"房间 [{self.current_map_name()}] 尚无 last_pose.json，请先开启自动记录位姿或手动定位。")
            return
        with open(last_file, "r", encoding="utf-8") as f:
            p = json.load(f)
        cmd = f"{ROS_SETUP} && ros2 run ranger_nav2 set_initial_pose.py --x {float(p['x']):.4f} --y {float(p['y']):.4f} --yaw {float(p['yaw']):.4f}"
        self._run_oneshot("恢复上次位置", "bash", ["-lc", cmd])

    # ---------- 硬件与建图工具 ----------
    def toggle_estop(self):
        self.estop_active = not self.estop_active
        val = "true" if self.estop_active else "false"
        self.btn_estop.setText("解除急停" if self.estop_active else "软件急停")
        self.btn_estop.setProperty("estopActive", "true" if self.estop_active else "false")
        if hasattr(self.btn_estop, "set_pulse"):
            self.btn_estop.set_pulse(self.estop_active)
        self.btn_estop.style().unpolish(self.btn_estop)
        self.btn_estop.style().polish(self.btn_estop)
        cmd = f"{ROS_SETUP} && ros2 service call /cmd_vel_arbiter/set_estop std_srvs/srv/SetBool '{{data: {val}}}'"
        self._run_oneshot("软件急停", "bash", ["-lc", cmd])

    def bringup_can0(self):
        cmd = "modprobe gs_usb && (ip link set can0 down 2>/dev/null || true) && ip link set can0 up type can bitrate 500000 && ip -br link show can0"
        self._run_oneshot("激活 CAN", "pkexec", ["bash", "-c", cmd])

    def bringup_lidar_net(self):
        cmd = 'nmcli connection up "有线连接 2" && ip route get 192.168.1.162 && ping -c 2 -W 1 192.168.1.162'
        self._run_oneshot("雷达网口", "bash", ["-lc", cmd])

    def check_chassis_state(self):
        self._run_oneshot("底盘状态", "bash", ["-lc", f"{ROS_SETUP} && timeout 3 ros2 topic echo --once /system_state"])

    def build_topology(self):
        cmd = f"python3 {TOPOLOGY_SCRIPT} --maps-dir {shlex.quote(self.current_map_dir())}"
        self._run_oneshot("生成拓扑图", "bash", ["-lc", cmd])

    def save_3d_map(self):
        cur_dir = self.current_map_dir()
        dest_pcd = os.path.join(cur_dir, "scans.pcd")
        cmd = (
            f"{ROS_SETUP} && ros2 service call /map_save std_srvs/srv/Trigger '{{}}' && "
            f"mkdir -p {shlex.quote(cur_dir)} && "
            f"for f in {shlex.quote(os.path.join(WS_ROOT, 'test.pcd'))} {shlex.quote(os.path.expanduser('~/test.pcd'))} {shlex.quote(PCD_PATH)}; do "
            f"[ -f \"$f\" ] && cp -f \"$f\" {shlex.quote(dest_pcd)} && echo \"已保存 3D 点云: {dest_pcd}\" && break; done"
        )
        self._run_oneshot("保存 3D 地图", "bash", ["-lc", cmd])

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
        map_name = self.current_map_name()
        cmd = f"mkdir -p {shlex.quote(cur_dir)} && python3 {PCD2PGM_SCRIPT} {shlex.quote(pcd_file)} -o {shlex.quote(cur_dir)} -n map --z-min 0.15 --z-max 1.5"
        self._run_oneshot("转 2D 地图", "bash", ["-lc", cmd])
        QTimer.singleShot(2500, lambda: self._refresh_map_list(select_name=map_name))

    def open_map_editor(self):
        pgm_path = os.path.join(self.current_map_dir(), "map.pgm")
        if not os.path.exists(pgm_path):
            QMessageBox.warning(self, "未找到 2D 地图", f"房间 [{self.current_map_name()}] 尚未生成 map.pgm。")
            return
        subprocess.Popen(["python3", MAP_EDITOR_SCRIPT, pgm_path])
        self.append_log("地图修图", f"已打开 {pgm_path}")

    def open_teleop_terminal(self):
        subprocess.Popen(["gnome-terminal", "--", "bash", "-lc", f"{ROS_SETUP} && ros2 run teleop_twist_keyboard teleop_twist_keyboard; exec bash"])
        self.append_log("键盘遥控", "已打开遥控终端")

    def closeEvent(self, event):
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
        event.accept()


def main():
    app = QApplication(sys.argv)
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
