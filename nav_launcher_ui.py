#!/usr/bin/env python3
"""
ROS 2 Humble 导航与建图一键控制台 (PyQt5)
面向 AgileX Ranger Mini 3.0 + Livox Mid-360s 移动机器人平台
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

from PyQt5.QtCore import QProcess, QTimer, Qt
from PyQt5.QtGui import QFont, QTextCursor
from PyQt5.QtWidgets import (
    QApplication,
    QComboBox,
    QFileDialog,
    QFrame,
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
MAP_YAML = os.path.join(MAPS_DIR, "map.yaml")


DARK_STYLE = """
QMainWindow, QWidget {
    background-color: #181c24;
    color: #e6edf3;
    font-family: "Noto Sans CJK SC", "Microsoft YaHei", "Ubuntu", sans-serif;
    font-size: 13px;
}
QGroupBox {
    border: 1px solid #2d3545;
    border-radius: 8px;
    margin-top: 12px;
    padding: 12px 10px 10px 10px;
    font-weight: bold;
    color: #8ab4f8;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 12px;
    padding: 0 6px;
}
QPushButton {
    background-color: #263042;
    color: #e6edf3;
    border: 1px solid #3a475e;
    border-radius: 6px;
    padding: 8px 14px;
    font-weight: 500;
}
QPushButton:hover {
    background-color: #324058;
    border-color: #58a6ff;
}
QPushButton:pressed {
    background-color: #1f2735;
}
QPushButton[running="true"] {
    background-color: #7c2d2d;
    border-color: #f85149;
    color: #ffffff;
}
QPushButton[running="true"]:hover {
    background-color: #9b3535;
}
QPushButton#dangerBtn {
    background-color: #8b2635;
    border-color: #f85149;
    color: #ffffff;
    font-weight: bold;
}
QPushButton#dangerBtn:hover {
    background-color: #a82e40;
}
QPushButton#accentBtn {
    background-color: #1f5c3a;
    border-color: #3fb950;
    color: #ffffff;
}
QPushButton#accentBtn:hover {
    background-color: #277349;
}
QPlainTextEdit {
    background-color: #0d1117;
    color: #c9d1d9;
    border: 1px solid #2d3545;
    border-radius: 6px;
    font-family: "JetBrains Mono", "Ubuntu Mono", "DejaVu Sans Mono", monospace;
    font-size: 12px;
}
QLabel#statusPill {
    background-color: #222936;
    border: 1px solid #2d3545;
    border-radius: 10px;
    padding: 4px 10px;
    font-size: 12px;
}
QComboBox {
    background-color: #0d1117;
    color: #e6edf3;
    border: 1px solid #3a475e;
    border-radius: 6px;
    padding: 6px 10px;
    font-size: 13px;
}
QComboBox QAbstractItemView {
    background-color: #181c24;
    color: #e6edf3;
    selection-background-color: #263042;
}
QListWidget {
    background-color: #0d1117;
    color: #e6edf3;
    border: 1px solid #2d3545;
    border-radius: 6px;
    padding: 4px;
    font-size: 12px;
}
QListWidget::item {
    padding: 4px 6px;
    border-radius: 4px;
}
QListWidget::item:selected {
    background-color: #263042;
    color: #ffffff;
}
QTabWidget::pane {
    border: 1px solid #2d3545;
    border-radius: 6px;
    background-color: #181c24;
    padding: 6px;
}
QTabBar::tab {
    background-color: #222936;
    color: #8b949e;
    border: 1px solid #2d3545;
    border-bottom: none;
    border-top-left-radius: 6px;
    border-top-right-radius: 6px;
    padding: 7px 14px;
    margin-right: 3px;
    font-weight: bold;
}
QTabBar::tab:selected {
    background-color: #263042;
    color: #8ab4f8;
    border-color: #58a6ff;
}
QTabBar::tab:hover {
    color: #e6edf3;
}
"""


class ServiceRow(QWidget):
    """单个可启停 ROS 2 服务的行控件"""

    def __init__(self, key: str, title: str, desc: str, command: str, on_toggle):
        super().__init__()
        self.key = key
        self.title = title
        self.command = command
        self.running = False

        layout = QHBoxLayout(self)
        layout.setContentsMargins(4, 2, 4, 2)
        layout.setSpacing(10)

        self.dot = QLabel("●")
        self.dot.setFixedWidth(18)
        self.dot.setAlignment(Qt.AlignCenter)
        self.dot.setStyleSheet("color: #6e7681; font-size: 15px;")

        text_box = QVBoxLayout()
        text_box.setSpacing(1)
        lbl_title = QLabel(title)
        lbl_title.setStyleSheet("font-weight: bold; font-size: 13px; color: #f0f6fc;")
        lbl_desc = QLabel(desc)
        lbl_desc.setStyleSheet("font-size: 11px; color: #8b949e;")
        text_box.addWidget(lbl_title)
        text_box.addWidget(lbl_desc)

        self.btn = QPushButton("启动")
        self.btn.setFixedWidth(92)
        self.btn.clicked.connect(lambda: on_toggle(self.key))

        layout.addWidget(self.dot)
        layout.addLayout(text_box, 1)
        layout.addWidget(self.btn)

    def set_running(self, is_running: bool):
        self.running = is_running
        if is_running:
            self.dot.setStyleSheet("color: #3fb950; font-size: 15px;")
            self.btn.setText("停止")
            self.btn.setProperty("running", "true")
        else:
            self.dot.setStyleSheet("color: #6e7681; font-size: 15px;")
            self.btn.setText("启动")
            self.btn.setProperty("running", "false")
        self.btn.style().unpolish(self.btn)
        self.btn.style().polish(self.btn)


class NavLauncherWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("ROS 2 导航与建图一键控制台 (Mid-360s + Ranger Mini 3.0)")
        self.resize(980, 740)

        self.processes: dict[str, QProcess] = {}
        self.service_rows: dict[str, ServiceRow] = {}
        self.oneshot_procs: list[QProcess] = []

        self._build_ui()
        self._start_status_timer()

    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(14, 12, 14, 12)
        root.setSpacing(10)

        # 顶部状态栏
        top_bar = QHBoxLayout()
        self.lbl_lidar = QLabel("雷达 192.168.1.162: 检测中...")
        self.lbl_lidar.setObjectName("statusPill")
        self.lbl_can = QLabel("底盘 can0: 检测中...")
        self.lbl_can.setObjectName("statusPill")
        self.lbl_map = QLabel("2D 地图: 检测中...")
        self.lbl_map.setObjectName("statusPill")
        self.lbl_battery = QLabel("● 电量: --")
        self.lbl_battery.setObjectName("statusPill")
        self._battery_proc: QProcess | None = None

        self.estop_active = False

        btn_refresh = QPushButton("刷新状态")
        btn_refresh.clicked.connect(self.refresh_hardware_status)

        self.btn_estop = QPushButton("软件急停 (E-Stop)")
        self.btn_estop.setObjectName("dangerBtn")
        self.btn_estop.clicked.connect(self.toggle_estop)

        btn_stop_all = QPushButton("全部停止")
        btn_stop_all.setObjectName("dangerBtn")
        btn_stop_all.clicked.connect(self.stop_all_services)

        top_bar.addWidget(self.lbl_lidar)
        top_bar.addWidget(self.lbl_can)
        top_bar.addWidget(self.lbl_map)
        top_bar.addWidget(self.lbl_battery)
        top_bar.addStretch(1)
        top_bar.addWidget(btn_refresh)
        top_bar.addWidget(self.btn_estop)
        top_bar.addWidget(btn_stop_all)
        root.addLayout(top_bar)

        # 中间主区域（左：服务启停；右：硬件准备 + 工具）
        mid = QHBoxLayout()
        mid.setSpacing(12)

        # 左侧：按功能分类的常驻 ROS 2 服务标签页
        grp_services = QGroupBox("核心模块（按功能分类，点击启动 / 停止）")
        svc_outer = QVBoxLayout(grp_services)
        svc_outer.setSpacing(6)

        livox_cfg = f"{WS_ROOT}/ros2_ws/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360s_config.json"
        categorized_services = [
            (
                "基础硬件",
                [
                    (
                        "livox_nav",
                        "Livox 雷达驱动 (Nav2 导航用)",
                        "发布 PointCloud2 (/livox/lidar)，供 Nav2 避障与定位使用",
                        (
                            f"{ROS_SETUP} && exec ros2 run livox_ros_driver2 livox_ros_driver2_node "
                            f"--ros-args -p xfer_format:=0 -p multi_topic:=0 -p data_src:=0 "
                            f"-p publish_freq:=10.0 -p output_data_type:=0 -p frame_id:=livox_frame "
                            f"-p user_config_path:={livox_cfg}"
                        ),
                    ),
                    (
                        "livox_msg",
                        "Livox 雷达驱动 (建图用)",
                        "发布 CustomMsg，供 FAST-LIO2 3D 建图使用",
                        f"{ROS_SETUP} && exec ros2 launch livox_ros_driver2 msg_MID360s_launch.py",
                    ),
                    (
                        "ranger_base",
                        "Ranger Mini 3.0 底盘驱动",
                        "连接 can0，发布 /odom 与 odom->base_link TF，订阅 /cmd_vel",
                        f"{ROS_SETUP} && exec ros2 launch ranger_bringup ranger_mini_v3.launch.py publish_odom_tf:=true",
                    ),
                    (
                        "arbiter",
                        "速度安全仲裁 (cmd_vel_arbiter)",
                        "优先级 safety > teleop > nav，超时自动归零并支持软件急停",
                        f"{ROS_SETUP} && exec ros2 run ranger_nav2 cmd_vel_arbiter.py",
                    ),
                ],
            ),
            (
                "建图与导航",
                [
                    (
                        "fast_lio",
                        "FAST-LIO2 3D 建图 + RViz2",
                        "实时 3D SLAM 建图（需先启动「Livox 雷达驱动 (建图用)」）",
                        f"{ROS_SETUP} && exec ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml",
                    ),
                    (
                        "nav2",
                        "Nav2 自主导航 + RViz2",
                        f"加载当前房间 2D 地图并打开 RViz2 导航界面（需先启底盘 + Nav2 雷达）",
                        f"{ROS_SETUP} && exec ros2 launch ranger_nav2 nav2_bringup.launch.py map:={MAP_YAML} cloud_topic:=/livox/lidar use_rviz:=true",
                    ),
                    (
                        "pose_saver",
                        "自动记录位姿 (pose_saver)",
                        "每 3 秒自动保存 /amcl_pose 到当前房间，便于下次一键恢复位置",
                        f"{ROS_SETUP} && exec ros2 run ranger_nav2 pose_saver.py",
                    ),
                ],
            ),
            (
                "自定义轨迹",
                [
                    (
                        "path_record",
                        "轨迹录制 (自动每 0.3m 记点)",
                        "启动后遥控车走一遍，点击停止自动保存到当前房间目录",
                        f"{ROS_SETUP} && exec ros2 run ranger_nav2 path_recorder.py --output {MAPS_DIR}/recorded_path.json",
                    ),
                    (
                        "path_play",
                        "轨迹回放 (沿录制轨迹巡航)",
                        "让 Nav2 平滑重走刚录制的轨迹（自带实时激光避障，随时可点停止）",
                        f"{ROS_SETUP} && exec ros2 run ranger_nav2 path_player.py --input {MAPS_DIR}/recorded_path.json",
                    ),
                    (
                        "path_play_rev",
                        "轨迹反向回放 (原路返回)",
                        "沿录制轨迹倒序返回起点（自带实时激光避障）",
                        f"{ROS_SETUP} && exec ros2 run ranger_nav2 path_player.py --input {MAPS_DIR}/recorded_path.json --reverse",
                    ),
                ],
            ),
            (
                "调试与接口",
                [
                    (
                        "bag_record",
                        "录制调试包 (ros2 bag)",
                        "一键录下 /scan /odom /tf /cmd_vel /amcl_pose 到 ~/maps/bags/ 便于排错",
                        f"{ROS_SETUP} && exec ros2 bag record /scan /odom /tf /tf_static /cmd_vel /cmd_vel_nav /amcl_pose /system_state",
                    ),
                    (
                        "tcp_bridge",
                        "TCP 桥接与拓扑导航 (端口 12345)",
                        "提供 TCP JSON 接口 (0.5s 心跳 + 拓扑最短路 + 相对微调)",
                        f"{ROS_SETUP} && exec ros2 run ranger_nav2 mobile_base_nav2_bridge.py",
                    ),
                ],
            ),
        ]

        self.service_tabs = QTabWidget()
        for tab_name, items in categorized_services:
            tab_page = QWidget()
            tab_layout = QVBoxLayout(tab_page)
            tab_layout.setContentsMargins(6, 8, 6, 8)
            tab_layout.setSpacing(8)
            for key, title, desc, cmd in items:
                row = ServiceRow(key, title, desc, cmd, self.toggle_service)
                self.service_rows[key] = row
                tab_layout.addWidget(row)
            tab_layout.addStretch(1)
            self.service_tabs.addTab(tab_page, tab_name)

        svc_outer.addWidget(self.service_tabs)
        mid.addWidget(grp_services, 3)

        # 右侧：多房间地图管理 + 硬件初始化 + 快捷工具
        right_col = QVBoxLayout()
        right_col.setSpacing(10)

        grp_maps = QGroupBox("多房间 / 地图切换（不同房间独立保存）")
        maps_grid = QGridLayout(grp_maps)
        maps_grid.setSpacing(8)

        self.map_combo = QComboBox()
        self.map_combo.currentIndexChanged.connect(self._on_map_changed)

        btn_new_map = QPushButton("新建地图/房间")
        btn_new_map.setObjectName("accentBtn")
        btn_new_map.clicked.connect(self.create_new_map)

        btn_del_map = QPushButton("删除当前")
        btn_del_map.clicked.connect(self.delete_current_map)

        btn_export_map = QPushButton("导出房间包 (.tar.gz)")
        btn_export_map.clicked.connect(self.export_current_map)

        btn_import_map = QPushButton("导入房间包 (.tar.gz)")
        btn_import_map.clicked.connect(self.import_map_archive)

        maps_grid.addWidget(self.map_combo, 0, 0, 1, 2)
        maps_grid.addWidget(btn_new_map, 1, 0)
        maps_grid.addWidget(btn_del_map, 1, 1)
        maps_grid.addWidget(btn_export_map, 2, 0)
        maps_grid.addWidget(btn_import_map, 2, 1)
        right_col.addWidget(grp_maps)

        grp_hw = QGroupBox("硬件准备（开机后按需点一次）")
        hw_grid = QGridLayout(grp_hw)
        hw_grid.setSpacing(8)

        btn_can = QPushButton("激活底盘 CAN (can0 500k)")
        btn_can.setObjectName("accentBtn")
        btn_can.clicked.connect(self.bringup_can0)

        btn_net = QPushButton("激活雷达网口 (enp2s0)")
        btn_net.clicked.connect(self.bringup_lidar_net)

        btn_sys_state = QPushButton("查看底盘状态 (/system_state)")
        btn_sys_state.clicked.connect(self.check_chassis_state)

        hw_grid.addWidget(btn_can, 0, 0)
        hw_grid.addWidget(btn_net, 1, 0)
        hw_grid.addWidget(btn_sys_state, 2, 0)
        right_col.addWidget(grp_hw)

        grp_tools = QGroupBox("建图与调试工具")
        tools_grid = QGridLayout(grp_tools)
        tools_grid.setSpacing(8)

        btn_save_pcd = QPushButton("1. 保存 3D 点云地图 (/map_save)")
        btn_save_pcd.clicked.connect(self.save_3d_map)

        btn_pcd2pgm = QPushButton("2. 转换为 Nav2 2D 地图 (pcd2pgm)")
        btn_pcd2pgm.clicked.connect(self.convert_pcd_to_pgm)

        btn_edit_map = QPushButton("2.5 2D 地图一键修图 (去噪/画禁行区)")
        btn_edit_map.clicked.connect(self.open_map_editor)

        btn_build_topo = QPushButton("生成防穿墙拓扑图 (topology.yaml)")
        btn_build_topo.clicked.connect(self.build_topology)

        btn_teleop = QPushButton("打开键盘遥控终端 (teleop)")
        btn_teleop.clicked.connect(self.open_teleop_terminal)

        tools_grid.addWidget(btn_save_pcd, 0, 0)
        tools_grid.addWidget(btn_pcd2pgm, 1, 0)
        tools_grid.addWidget(btn_edit_map, 2, 0)
        tools_grid.addWidget(btn_build_topo, 3, 0)
        tools_grid.addWidget(btn_teleop, 4, 0)
        right_col.addWidget(grp_tools)

        # 点位可视化列表（一键前往 / 定位到此点 / 录点 / 删除）
        grp_wp = QGroupBox("当前房间点位列表")
        wp_layout = QVBoxLayout(grp_wp)
        wp_layout.setSpacing(6)

        self.wp_list = QListWidget()
        self.wp_list.setMinimumHeight(110)
        self.wp_list.setMaximumHeight(160)
        wp_layout.addWidget(self.wp_list)

        wp_btns = QGridLayout()
        wp_btns.setSpacing(6)

        btn_wp_add = QPushButton("录当前点(起名)")
        btn_wp_add.setObjectName("accentBtn")
        btn_wp_add.clicked.connect(self.record_waypoint)

        btn_wp_go = QPushButton("一键前往")
        btn_wp_go.clicked.connect(self.goto_selected_waypoint)

        btn_wp_init = QPushButton("定位到此点")
        btn_wp_init.clicked.connect(self.localize_to_selected_waypoint)

        btn_wp_del = QPushButton("删除点位")
        btn_wp_del.clicked.connect(self.delete_selected_waypoint)

        btn_wp_last = QPushButton("恢复上次位置 (last_pose)")
        btn_wp_last.clicked.connect(self.restore_last_pose)

        wp_btns.addWidget(btn_wp_add, 0, 0)
        wp_btns.addWidget(btn_wp_go, 0, 1)
        wp_btns.addWidget(btn_wp_init, 1, 0)
        wp_btns.addWidget(btn_wp_del, 1, 1)
        wp_btns.addWidget(btn_wp_last, 2, 0, 1, 2)
        wp_layout.addLayout(wp_btns)
        right_col.addWidget(grp_wp)

        right_col.addStretch(1)
        mid.addLayout(right_col, 2)
        root.addLayout(mid)

        # 底部日志区
        grp_log = QGroupBox("运行日志")
        log_layout = QVBoxLayout(grp_log)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(1500)
        log_layout.addWidget(self.log_view)

        log_bar = QHBoxLayout()
        log_bar.addStretch(1)
        btn_clear = QPushButton("清空日志")
        btn_clear.clicked.connect(self.log_view.clear)
        log_bar.addWidget(btn_clear)
        log_layout.addLayout(log_bar)

        root.addWidget(grp_log, 1)

        self._refresh_map_list()
        self._refresh_waypoint_list()
        self.append_log("系统", "控制台已就绪。点击按钮即可启动或停止对应模块。")

    def current_map_name(self) -> str:
        name = self.map_combo.currentData()
        return name if name else "default"

    def current_map_dir(self) -> str:
        name = self.current_map_name()
        if name == "default":
            return MAPS_DIR
        return os.path.join(MAPS_DIR, name)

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
            entries.append(("default (默认根目录)  [✓ 2D就绪]", "default"))

        for item in sorted(os.listdir(MAPS_DIR)):
            if item == "current":
                continue
            full = os.path.join(MAPS_DIR, item)
            if os.path.isdir(full):
                has_2d = os.path.exists(os.path.join(full, "map.yaml"))
                tag = "✓ 2D就绪" if has_2d else "待建图/待转2D"
                entries.append((f"{item}  [{tag}]", item))

        if not entries:
            default_room = os.path.join(MAPS_DIR, "room_1")
            os.makedirs(default_room, exist_ok=True)
            entries.append(("room_1  [待建图/待转2D]", "room_1"))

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
        self.append_log("地图切换", f"当前房间/地图已切换为: [{self.current_map_name()}] ({self.current_map_dir()})")

    def create_new_map(self):
        raw, ok = QInputDialog.getText(
            self,
            "新建地图 / 房间",
            "请输入新房间/地图名称（建议英文、数字或下划线，如 room_A、lab_101）：",
        )
        if not ok or not raw.strip():
            return
        name = re.sub(r"[^0-9A-Za-z_\-\u4e00-\u9fff]+", "_", raw.strip())
        if not name or name in ("default", "current"):
            QMessageBox.warning(self, "名称无效", "请使用其它地图名称（不能为 default 或 current）。")
            return
        new_dir = os.path.join(MAPS_DIR, name)
        os.makedirs(new_dir, exist_ok=True)
        self._refresh_map_list(select_name=name)
        self.refresh_hardware_status()
        self.append_log("地图管理", f"已创建并切换到新地图目录: {new_dir}")

    def delete_current_map(self):
        name = self.current_map_name()
        if name == "default":
            QMessageBox.information(self, "提示", "默认根目录地图不可直接删除。")
            return
        reply = QMessageBox.question(
            self,
            "确认删除地图",
            f"确定要删除房间/地图「{name}」及其点位、轨迹文件吗？\n目录：{self.current_map_dir()}",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if reply != QMessageBox.Yes:
            return
        shutil.rmtree(self.current_map_dir(), ignore_errors=True)
        self._refresh_map_list()
        self.refresh_hardware_status()
        self.append_log("地图管理", f"已删除地图: {name}")

    def append_log(self, tag: str, text: str):
        ts = datetime.now().strftime("%H:%M:%S")
        for line in text.rstrip().splitlines():
            if line.strip():
                self.log_view.appendPlainText(f"[{ts}] [{tag}] {line}")
        self.log_view.moveCursor(QTextCursor.End)

    def _start_status_timer(self):
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh_hardware_status)
        self.timer.start(4000)
        QTimer.singleShot(200, self.refresh_hardware_status)

    def refresh_hardware_status(self):
        # 1. 检查雷达连通
        try:
            r = subprocess.run(
                ["ping", "-c", "1", "-W", "1", "192.168.1.162"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=2,
            )
            if r.returncode == 0:
                self.lbl_lidar.setText("● 雷达 192.168.1.162: 在线")
                self.lbl_lidar.setStyleSheet(
                    "background-color:#1b2e22; border:1px solid #3fb950; border-radius:10px; padding:4px 10px; color:#3fb950;"
                )
            else:
                self.lbl_lidar.setText("● 雷达 192.168.1.162: 离线")
                self.lbl_lidar.setStyleSheet(
                    "background-color:#222936; border:1px solid #484f58; border-radius:10px; padding:4px 10px; color:#8b949e;"
                )
        except Exception:
            pass

        # 2. 检查 can0 状态
        try:
            r = subprocess.run(
                ["ip", "-br", "link", "show", "can0"],
                capture_output=True,
                text=True,
                timeout=2,
            )
            if r.returncode == 0 and "UP" in r.stdout:
                self.lbl_can.setText("● 底盘 can0: UP")
                self.lbl_can.setStyleSheet(
                    "background-color:#1b2e22; border:1px solid #3fb950; border-radius:10px; padding:4px 10px; color:#3fb950;"
                )
            elif r.returncode == 0:
                self.lbl_can.setText("● 底盘 can0: DOWN")
                self.lbl_can.setStyleSheet(
                    "background-color:#332a18; border:1px solid #d29922; border-radius:10px; padding:4px 10px; color:#d29922;"
                )
            else:
                self.lbl_can.setText("● 底盘 can0: 未接入")
                self.lbl_can.setStyleSheet(
                    "background-color:#222936; border:1px solid #484f58; border-radius:10px; padding:4px 10px; color:#8b949e;"
                )
        except Exception:
            pass

        # 3. 检查当前选中的 2D 地图
        map_name = self.current_map_name()
        if os.path.exists(self.current_map_yaml()):
            self.lbl_map.setText(f"● 地图 [{map_name}]: 2D就绪")
            self.lbl_map.setStyleSheet(
                "background-color:#1b2e22; border:1px solid #3fb950; border-radius:10px; padding:4px 10px; color:#3fb950;"
            )
        else:
            self.lbl_map.setText(f"● 地图 [{map_name}]: 未转2D")
            self.lbl_map.setStyleSheet(
                "background-color:#332a18; border:1px solid #d29922; border-radius:10px; padding:4px 10px; color:#d29922;"
            )

        # 4. 异步刷新底盘电量与电压（不阻塞界面）
        self._poll_battery_async()

    def _poll_battery_async(self):
        if self._battery_proc is not None and self._battery_proc.state() != QProcess.NotRunning:
            return
        ranger_proc = self.processes.get("ranger_base")
        if not ranger_proc or ranger_proc.state() == QProcess.NotRunning:
            self.lbl_battery.setText("● 电量: 未连底盘")
            self.lbl_battery.setStyleSheet(
                "background-color:#222936; border:1px solid #484f58; border-radius:10px; padding:4px 10px; color:#8b949e;"
            )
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
            vol = vol / 10.0  # Ranger Mini 3.0 原始字段为 0.1V 单位
        parts = []
        if pct is not None:
            parts.append(f"{pct:.0f}%")
        if vol is not None:
            parts.append(f"{vol:.1f}V")
        text = " ".join(parts)
        if pct is not None and pct < 20.0:
            self.lbl_battery.setText(f"● 低电量警告: {text}")
            self.lbl_battery.setStyleSheet(
                "background-color:#5c1f26; border:1px solid #f85149; border-radius:10px; padding:4px 10px; color:#ff7b72; font-weight:bold;"
            )
        else:
            self.lbl_battery.setText(f"● 电量: {text}")
            self.lbl_battery.setStyleSheet(
                "background-color:#1b2e22; border:1px solid #3fb950; border-radius:10px; padding:4px 10px; color:#3fb950;"
            )

    def toggle_service(self, key: str):
        if key in self.processes and self.processes[key].state() != QProcess.NotRunning:
            self.stop_service(key)
        else:
            self.start_service(key)

    def start_service(self, key: str):
        row = self.service_rows[key]

        # 两个雷达驱动互斥，防止端口冲突
        mutex_pair = {"livox_msg": "livox_nav", "livox_nav": "livox_msg"}
        if key in mutex_pair:
            other = mutex_pair[key]
            if other in self.processes and self.processes[other].state() != QProcess.NotRunning:
                self.append_log("系统", f"自动停止冲突模块: {self.service_rows[other].title}")
                self.stop_service(other)

        cur_dir = self.current_map_dir()
        cur_yaml = self.current_map_yaml()

        if key == "nav2" and not os.path.exists(cur_yaml):
            QMessageBox.warning(
                self,
                "未找到 2D 地图",
                f"当前选中的地图 [{self.current_map_name()}] 尚未生成 2D 地图：\n{cur_yaml}\n\n请先建图并点击「保存 3D 点云地图」和「转换为 Nav2 2D 地图」。",
            )
            return

        # 按当前选中的房间/地图动态生成命令（通过纯 ASCII 软链接 ~/maps/current 避免中文路径导致 Nav2 map_server 加载失败）
        self._update_active_symlink()
        active_dir = os.path.join(MAPS_DIR, "current")
        active_yaml = os.path.join(active_dir, "map.yaml")
        cmd = row.command
        if key == "nav2":
            cmd = f"{ROS_SETUP} && exec ros2 launch ranger_nav2 nav2_bringup.launch.py map:={shlex.quote(active_yaml)} cloud_topic:=/livox/lidar use_rviz:=true"
        elif key == "path_record":
            cmd = f"{ROS_SETUP} && exec ros2 run ranger_nav2 path_recorder.py --output {shlex.quote(os.path.join(active_dir, 'recorded_path.json'))}"
        elif key == "path_play":
            cmd = f"{ROS_SETUP} && exec ros2 run ranger_nav2 path_player.py --input {shlex.quote(os.path.join(active_dir, 'recorded_path.json'))}"
        elif key == "path_play_rev":
            cmd = f"{ROS_SETUP} && exec ros2 run ranger_nav2 path_player.py --input {shlex.quote(os.path.join(active_dir, 'recorded_path.json'))} --reverse"
        elif key == "tcp_bridge":
            cmd = f"{ROS_SETUP} && exec ros2 run ranger_nav2 mobile_base_nav2_bridge.py --ros-args -p maps_dir:={shlex.quote(active_dir)}"
        elif key == "pose_saver":
            cmd = f"{ROS_SETUP} && exec ros2 run ranger_nav2 pose_saver.py --output {shlex.quote(os.path.join(active_dir, 'last_pose.json'))}"
        elif key == "bag_record":
            bags_dir = os.path.join(MAPS_DIR, "bags")
            os.makedirs(bags_dir, exist_ok=True)
            bag_out = os.path.join(bags_dir, f"bag_{datetime.now().strftime('%Y%m%d_%H%M%S')}")
            cmd = (
                f"{ROS_SETUP} && exec ros2 bag record -o {shlex.quote(bag_out)} "
                "/scan /odom /tf /tf_static /cmd_vel /cmd_vel_nav /amcl_pose /system_state"
            )

        # 清理同模块可能残留的后台孤儿进程，防止出现双 ranger_base / 多 livox 导致 TF 来回跳变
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
        proc.readyReadStandardOutput.connect(
            lambda k=key, p=proc: self.append_log(
                self.service_rows[k].title,
                bytes(p.readAllStandardOutput()).decode("utf-8", errors="replace"),
            )
        )
        proc.finished.connect(lambda code, status, k=key: self._on_service_finished(k, code))

        # 使用 setsid 让每个服务拥有独立进程组，停止时可彻底清理所有子进程
        proc.start("setsid", ["bash", "-lc", cmd])
        self.processes[key] = proc
        row.set_running(True)
        self.append_log(row.title, f"正在启动... (PID {proc.processId()})")

    def stop_service(self, key: str):
        proc = self.processes.get(key)
        row = self.service_rows[key]
        if not proc or proc.state() == QProcess.NotRunning:
            row.set_running(False)
            return

        pid = proc.processId()
        self.append_log(row.title, f"正在停止 (PGID {pid})...")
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
        row = self.service_rows[key]
        row.set_running(False)
        self.append_log(row.title, f"已停止 (exit code={code})")

    def stop_all_services(self):
        for key in list(self.processes.keys()):
            self.stop_service(key)

    def _run_oneshot(self, tag: str, program: str, args: list[str]):
        proc = QProcess(self)
        proc.setProcessChannelMode(QProcess.MergedChannels)
        proc.readyReadStandardOutput.connect(
            lambda p=proc, t=tag: self.append_log(
                t, bytes(p.readAllStandardOutput()).decode("utf-8", errors="replace")
            )
        )
        proc.finished.connect(
            lambda code, status, t=tag, p=proc: (
                self.append_log(t, f"执行完成 (exit code={code})"),
                self.refresh_hardware_status(),
                self.oneshot_procs.remove(p) if p in self.oneshot_procs else None,
            )
        )
        self.oneshot_procs.append(proc)
        self.append_log(tag, "开始执行...")
        proc.start(program, args)

    def bringup_can0(self):
        cmd = (
            "modprobe gs_usb && "
            "(ip link set can0 down 2>/dev/null || true) && "
            "ip link set can0 up type can bitrate 500000 && "
            "ip -br link show can0"
        )
        self._run_oneshot("激活 CAN", "pkexec", ["bash", "-c", cmd])

    def bringup_lidar_net(self):
        cmd = (
            'nmcli connection up "有线连接 2" && '
            "ip route get 192.168.1.162 && "
            "ping -c 2 -W 1 192.168.1.162"
        )
        self._run_oneshot("雷达网口", "bash", ["-lc", cmd])

    def toggle_estop(self):
        self.estop_active = not self.estop_active
        val = "true" if self.estop_active else "false"
        if self.estop_active:
            self.btn_estop.setText("解除急停 (已锁定)")
        else:
            self.btn_estop.setText("软件急停 (E-Stop)")
        cmd = f"{ROS_SETUP} && ros2 service call /cmd_vel_arbiter/set_estop std_srvs/srv/SetBool '{{data: {val}}}'"
        self._run_oneshot("软件急停", "bash", ["-lc", cmd])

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
                            "id": len(items),
                            "x": float(parts[0]),
                            "y": float(parts[1]),
                            "z": float(parts[2]),
                            "roll": float(parts[3]),
                            "pitch": float(parts[4]),
                            "yaw": float(parts[5]),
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
                        "x": float(v.get("x", 0.0)),
                        "y": float(v.get("y", 0.0)),
                        "z": 0.0,
                        "roll": 0.0,
                        "pitch": 0.0,
                        "yaw": float(v.get("yaw", 0.0)),
                        "label": str(v.get("label", "")),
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
                f.write(
                    f"{it['x']:.4f} {it['y']:.4f} {it.get('z', 0.0):.4f} "
                    f"{it.get('roll', 0.0):.4f} {it.get('pitch', 0.0):.4f} {it['yaw']:.4f}{suffix}\n"
                )
                wp_json[str(idx)] = {
                    "x": round(it["x"], 4),
                    "y": round(it["y"], 4),
                    "yaw": round(it["yaw"], 4),
                    "label": lbl,
                }
        with open(wp_file, "w", encoding="utf-8") as f:
            json.dump(wp_json, f, indent=2, ensure_ascii=False)

    def _refresh_waypoint_list(self):
        self.wp_list.clear()
        items = self._load_room_waypoints()
        for idx, it in enumerate(items):
            name = it["label"] or f"点位 {idx}"
            deg = math.degrees(it["yaw"])
            row_item = QListWidgetItem(f"[{idx}] {name}  ({it['x']:.2f}, {it['y']:.2f}, {deg:.0f}°)")
            row_item.setData(Qt.UserRole, it)
            self.wp_list.addItem(row_item)

    def _get_selected_waypoint(self) -> dict | None:
        item = self.wp_list.currentItem()
        if not item:
            QMessageBox.information(self, "提示", "请先在点位列表中选中一个点位。")
            return None
        return item.data(Qt.UserRole)

    def record_waypoint(self):
        label, ok = QInputDialog.getText(
            self,
            "记录当前点位",
            f"为房间 [{self.current_map_name()}] 的当前点位起个名字（可留空，如：门口、实验台1、充电桩）：",
        )
        if not ok:
            return
        cur_dir = self.current_map_dir()
        label_clean = label.strip().replace(" ", "_")
        label_arg = f" --label {shlex.quote(label_clean)}" if label_clean else ""
        cmd = f"{ROS_SETUP} && ros2 run ranger_nav2 record_waypoint.py --maps-dir {shlex.quote(cur_dir)}{label_arg}"
        self._run_oneshot(f"记录点位[{self.current_map_name()}]", "bash", ["-lc", cmd])
        QTimer.singleShot(2800, self._refresh_waypoint_list)

    def goto_selected_waypoint(self):
        wp = self._get_selected_waypoint()
        if not wp:
            return
        self._update_active_symlink()
        active_dir = os.path.join(MAPS_DIR, "current")
        wp_id = int(wp["id"])
        name = wp.get("label") or f"点位 {wp_id}"
        cmd = (
            f"{ROS_SETUP} && ros2 run ranger_nav2 ros2_nav_cli.py goto "
            f"--id {wp_id} --cid {wp_id} --maps-dir {shlex.quote(active_dir)}"
        )
        self._run_oneshot(f"前往[{name}]", "bash", ["-lc", cmd])

    def localize_to_selected_waypoint(self):
        wp = self._get_selected_waypoint()
        if not wp:
            return
        name = wp.get("label") or f"点位 {wp['id']}"
        cmd = (
            f"{ROS_SETUP} && ros2 run ranger_nav2 set_initial_pose.py "
            f"--x {wp['x']:.4f} --y {wp['y']:.4f} --yaw {wp['yaw']:.4f}"
        )
        self._run_oneshot(f"定位到[{name}]", "bash", ["-lc", cmd])

    def delete_selected_waypoint(self):
        row = self.wp_list.currentRow()
        if row < 0:
            QMessageBox.information(self, "提示", "请先选中要删除的点位。")
            return
        items = self._load_room_waypoints()
        if row >= len(items):
            return
        target = items[row]
        name = target.get("label") or f"点位 {row}"
        reply = QMessageBox.question(
            self,
            "确认删除点位",
            f"确定要删除 [{row}] {name} 吗？",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if reply != QMessageBox.Yes:
            return
        items.pop(row)
        self._save_room_waypoints(items)
        self._refresh_waypoint_list()
        self.append_log("点位管理", f"已删除点位: [{row}] {name}")

    def open_map_editor(self):
        pgm_path = os.path.join(self.current_map_dir(), "map.pgm")
        if not os.path.exists(pgm_path):
            QMessageBox.warning(
                self,
                "未找到 2D 地图",
                f"当前房间 [{self.current_map_name()}] 尚未生成 map.pgm：\n{pgm_path}\n\n请先建图并点击「2. 转换为 Nav2 2D 地图」。",
            )
            return
        subprocess.Popen(["python3", MAP_EDITOR_SCRIPT, pgm_path])
        self.append_log("2D 地图修图", f"已打开修图工具: {pgm_path}")

    def restore_last_pose(self):
        last_file = os.path.join(self.current_map_dir(), "last_pose.json")
        if not os.path.exists(last_file):
            QMessageBox.information(
                self,
                "未找到上次位置",
                f"当前房间 [{self.current_map_name()}] 还没有记录过 last_pose.json。\n\n请先开启「自动记录位姿 (pose_saver)」并完成一次定位，或直接用「定位到此点」/ RViz2 手动定位。",
            )
            return
        try:
            with open(last_file, "r", encoding="utf-8") as f:
                p = json.load(f)
            x, y, yaw = float(p["x"]), float(p["y"]), float(p["yaw"])
        except Exception as exc:
            QMessageBox.warning(self, "读取失败", f"last_pose.json 格式异常：{exc}")
            return
        cmd = f"{ROS_SETUP} && ros2 run ranger_nav2 set_initial_pose.py --x {x:.4f} --y {y:.4f} --yaw {yaw:.4f}"
        self._run_oneshot(f"恢复上次位置[{self.current_map_name()}]", "bash", ["-lc", cmd])

    def export_current_map(self):
        name = self.current_map_name()
        src_dir = self.current_map_dir()
        default_out = os.path.expanduser(f"~/{name}_map_backup.tar.gz")
        out_path, _ = QFileDialog.getSaveFileName(
            self, "导出当前房间数据包", default_out, "Tar.gz 压缩包 (*.tar.gz)"
        )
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
            self.append_log("导出房间包", f"已导出房间 [{name}] 到: {out_path}")
            QMessageBox.information(self, "导出成功", f"房间 [{name}] 数据包已导出：\n{out_path}")
        except Exception as exc:
            QMessageBox.warning(self, "导出失败", str(exc))

    def import_map_archive(self):
        in_path, _ = QFileDialog.getOpenFileName(
            self, "选择要导入的房间数据包", os.path.expanduser("~"), "Tar.gz 压缩包 (*.tar.gz)"
        )
        if not in_path:
            return
        try:
            with tarfile.open(in_path, "r:gz") as tar:
                members = [m for m in tar.getmembers() if m.isfile() and ".." not in m.name and not m.name.startswith("/")]
                if not members:
                    raise ValueError("压缩包为空或不包含有效文件")
                top_dirs = {m.name.split("/")[0] for m in members if "/" in m.name}
                suggested = next(iter(top_dirs)) if len(top_dirs) == 1 else os.path.basename(in_path).replace(".tar.gz", "")
                room_name, ok = QInputDialog.getText(self, "确认导入房间名", "导入后保存为房间名称：", text=suggested)
                if not ok or not room_name.strip():
                    return
                room_name = re.sub(r"[^0-9A-Za-z_\-\u4e00-\u9fff]+", "_", room_name.strip())
                dest_dir = os.path.join(MAPS_DIR, room_name)
                os.makedirs(dest_dir, exist_ok=True)
                for m in members:
                    fname = os.path.basename(m.name)
                    if not fname:
                        continue
                    src_f = tar.extractfile(m)
                    if src_f is not None:
                        with open(os.path.join(dest_dir, fname), "wb") as out_f:
                            shutil.copyfileobj(src_f, out_f)
            self._refresh_map_list(select_name=room_name)
            self._refresh_waypoint_list()
            self.refresh_hardware_status()
            self.append_log("导入房间包", f"已导入到房间 [{room_name}] ({dest_dir})")
            QMessageBox.information(self, "导入成功", f"已导入到房间 [{room_name}]！")
        except Exception as exc:
            QMessageBox.warning(self, "导入失败", str(exc))

    def build_topology(self):
        cur_dir = self.current_map_dir()
        cmd = f"python3 {TOPOLOGY_SCRIPT} --maps-dir {shlex.quote(cur_dir)}"
        self._run_oneshot(f"生成拓扑[{self.current_map_name()}]", "bash", ["-lc", cmd])

    def check_chassis_state(self):
        cmd = f"{ROS_SETUP} && timeout 3 ros2 topic echo --once /system_state"
        self._run_oneshot("底盘状态", "bash", ["-lc", cmd])

    def save_3d_map(self):
        cur_dir = self.current_map_dir()
        dest_pcd = os.path.join(cur_dir, "scans.pcd")
        cmd = (
            f"{ROS_SETUP} && ros2 service call /map_save std_srvs/srv/Trigger '{{}}' && "
            f"mkdir -p {shlex.quote(cur_dir)} && "
            f"for f in {shlex.quote(os.path.join(WS_ROOT, 'test.pcd'))} {shlex.quote(os.path.expanduser('~/test.pcd'))} {shlex.quote(PCD_PATH)}; do "
            f"[ -f \"$f\" ] && cp -f \"$f\" {shlex.quote(dest_pcd)} && echo \"已备份 3D 点云到: {dest_pcd}\" && break; "
            f"done"
        )
        self._run_oneshot(f"保存 3D 地图[{self.current_map_name()}]", "bash", ["-lc", cmd])

    def _find_latest_pcd(self) -> str | None:
        cur_pcd = os.path.join(self.current_map_dir(), "scans.pcd")
        candidates = [
            cur_pcd,
            os.path.join(WS_ROOT, "test.pcd"),
            os.path.expanduser("~/test.pcd"),
            PCD_PATH,
            os.path.join(WS_ROOT, "ros2_ws/src/FAST_LIO_ROS2/PCD/test.pcd"),
        ]
        existing = [p for p in candidates if os.path.exists(p)]
        if not existing:
            return None
        return max(existing, key=os.path.getmtime)

    def convert_pcd_to_pgm(self):
        pcd_file = self._find_latest_pcd()
        if not pcd_file:
            QMessageBox.warning(
                self,
                "未找到点云文件",
                "未检测到已保存的 .pcd 地图文件。\n\n请先运行 FAST-LIO2 建图并点击「保存 3D 点云地图」。",
            )
            return
        cur_dir = self.current_map_dir()
        map_name = self.current_map_name()
        self.append_log("PCD 转 2D 地图", f"目标房间: [{map_name}] | 使用点云文件: {pcd_file}")
        cmd = (
            f"mkdir -p {shlex.quote(cur_dir)} && "
            f"python3 {PCD2PGM_SCRIPT} {shlex.quote(pcd_file)} -o {shlex.quote(cur_dir)} -n map --z-min 0.15 --z-max 1.5"
        )
        self._run_oneshot(f"PCD 转 2D[{map_name}]", "bash", ["-lc", cmd])
        QTimer.singleShot(2500, lambda: self._refresh_map_list(select_name=map_name))

    def open_teleop_terminal(self):
        cmd = f"{ROS_SETUP} && ros2 run teleop_twist_keyboard teleop_twist_keyboard; exec bash"
        subprocess.Popen(["gnome-terminal", "--", "bash", "-lc", cmd])
        self.append_log("键盘遥控", "已在新终端打开 teleop_twist_keyboard。")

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
    app.setStyleSheet(DARK_STYLE)
    win = NavLauncherWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
