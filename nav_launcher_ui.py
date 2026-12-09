#!/usr/bin/env python3
"""
ROS 2 Humble 导航与建图一键控制台 (PyQt5)
面向 AgileX Ranger Mini 3.0 + Livox Mid-360s 移动机器人平台
"""
import os
import signal
import subprocess
import sys
from datetime import datetime

from PyQt5.QtCore import QProcess, QTimer, Qt
from PyQt5.QtGui import QFont, QTextCursor
from PyQt5.QtWidgets import (
    QApplication,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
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
        top_bar.addStretch(1)
        top_bar.addWidget(btn_refresh)
        top_bar.addWidget(self.btn_estop)
        top_bar.addWidget(btn_stop_all)
        root.addLayout(top_bar)

        # 中间主区域（左：服务启停；右：硬件准备 + 工具）
        mid = QHBoxLayout()
        mid.setSpacing(12)

        # 左侧：常驻 ROS 2 服务
        grp_services = QGroupBox("核心模块（点击启动 / 停止）")
        svc_layout = QVBoxLayout(grp_services)
        svc_layout.setSpacing(6)

        livox_cfg = f"{WS_ROOT}/ros2_ws/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360s_config.json"
        services = [
            (
                "livox_msg",
                "Livox 雷达驱动 (建图用)",
                "发布 CustomMsg，供 FAST-LIO2 3D 建图使用",
                f"{ROS_SETUP} && exec ros2 launch livox_ros_driver2 msg_MID360s_launch.py",
            ),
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
                "ranger_base",
                "Ranger Mini 3.0 底盘驱动",
                "连接 can0，发布 /odom 与 odom->base_link TF，订阅 /cmd_vel",
                f"{ROS_SETUP} && exec ros2 launch ranger_bringup ranger_mini_v3.launch.py publish_odom_tf:=true",
            ),
            (
                "fast_lio",
                "FAST-LIO2 3D 建图 + RViz2",
                "实时 3D SLAM 建图（需先启动「Livox 雷达驱动 (建图用)」）",
                f"{ROS_SETUP} && exec ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml",
            ),
            (
                "nav2",
                "Nav2 自主导航 + RViz2",
                f"加载 {MAP_YAML} 并自动打开 RViz2 导航界面（需先启底盘 + Nav2 雷达）",
                f"{ROS_SETUP} && exec ros2 launch ranger_nav2 nav2_bringup.launch.py map:={MAP_YAML} cloud_topic:=/livox/lidar use_rviz:=true",
            ),
            (
                "arbiter",
                "速度安全仲裁 (cmd_vel_arbiter)",
                "优先级 safety > teleop > nav，超时自动归零并支持软件急停",
                f"{ROS_SETUP} && exec ros2 run ranger_nav2 cmd_vel_arbiter.py",
            ),
            (
                "path_record",
                "轨迹录制 (自动每 0.3m 记点)",
                "启动后遥控车走一遍，点击停止自动保存到 ~/maps/recorded_path.json",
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
            (
                "tcp_bridge",
                "TCP 桥接与拓扑导航 (端口 12345)",
                "提供 TCP JSON 接口 (0.5s 心跳 + 拓扑最短路 + 相对微调)",
                f"{ROS_SETUP} && exec ros2 run ranger_nav2 mobile_base_nav2_bridge.py",
            ),
        ]

        for key, title, desc, cmd in services:
            row = ServiceRow(key, title, desc, cmd, self.toggle_service)
            self.service_rows[key] = row
            svc_layout.addWidget(row)

        svc_layout.addStretch(1)
        mid.addWidget(grp_services, 3)

        # 右侧：硬件初始化 + 快捷工具
        right_col = QVBoxLayout()
        right_col.setSpacing(10)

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

        btn_record_wp = QPushButton("3. 记录当前点位 (robot_positions)")
        btn_record_wp.clicked.connect(self.record_waypoint)

        btn_build_topo = QPushButton("4. 生成防穿墙拓扑图 (topology.yaml)")
        btn_build_topo.clicked.connect(self.build_topology)

        btn_teleop = QPushButton("打开键盘遥控终端 (teleop)")
        btn_teleop.clicked.connect(self.open_teleop_terminal)

        tools_grid.addWidget(btn_save_pcd, 0, 0)
        tools_grid.addWidget(btn_pcd2pgm, 1, 0)
        tools_grid.addWidget(btn_record_wp, 2, 0)
        tools_grid.addWidget(btn_build_topo, 3, 0)
        tools_grid.addWidget(btn_teleop, 4, 0)
        right_col.addWidget(grp_tools)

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

        self.append_log("系统", "控制台已就绪。点击按钮即可启动或停止对应模块。")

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

        # 3. 检查 2D 地图
        if os.path.exists(MAP_YAML):
            self.lbl_map.setText("● 2D 地图: 已就绪")
            self.lbl_map.setStyleSheet(
                "background-color:#1b2e22; border:1px solid #3fb950; border-radius:10px; padding:4px 10px; color:#3fb950;"
            )
        else:
            self.lbl_map.setText("● 2D 地图: 未生成")
            self.lbl_map.setStyleSheet(
                "background-color:#222936; border:1px solid #484f58; border-radius:10px; padding:4px 10px; color:#8b949e;"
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

        if key == "nav2" and not os.path.exists(MAP_YAML):
            QMessageBox.warning(
                self,
                "未找到 2D 地图",
                f"未检测到 {MAP_YAML}。\n请先建图并点击「保存 3D 点云地图」和「转换为 Nav2 2D 地图」。",
            )
            return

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
        proc.start("setsid", ["bash", "-lc", row.command])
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

    def record_waypoint(self):
        cmd = f"{ROS_SETUP} && ros2 run ranger_nav2 record_waypoint.py --maps-dir {MAPS_DIR}"
        self._run_oneshot("记录点位", "bash", ["-lc", cmd])

    def build_topology(self):
        cmd = f"python3 {TOPOLOGY_SCRIPT} --maps-dir {MAPS_DIR}"
        self._run_oneshot("生成拓扑图", "bash", ["-lc", cmd])

    def check_chassis_state(self):
        cmd = f"{ROS_SETUP} && timeout 3 ros2 topic echo --once /system_state"
        self._run_oneshot("底盘状态", "bash", ["-lc", cmd])

    def save_3d_map(self):
        cmd = f"{ROS_SETUP} && ros2 service call /map_save std_srvs/srv/Trigger '{{}}'"
        self._run_oneshot("保存 3D 地图", "bash", ["-lc", cmd])

    def _find_latest_pcd(self) -> str | None:
        candidates = [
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
        self.append_log("PCD 转 2D 地图", f"使用点云文件: {pcd_file}")
        cmd = (
            f"mkdir -p {MAPS_DIR} && "
            f"python3 {PCD2PGM_SCRIPT} {pcd_file} -o {MAPS_DIR} -n map --z-min 0.15 --z-max 1.5"
        )
        self._run_oneshot("PCD 转 2D 地图", "bash", ["-lc", cmd])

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
