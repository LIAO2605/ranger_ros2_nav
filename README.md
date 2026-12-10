# Ranger Mini 3.0 + Livox Mid-360s ROS 2 Navigation Stack

面向 **AgileX Ranger Mini 3.0** 移动底盘与 **Livox Mid-360s** 3D 激光雷达的 **Ubuntu 22.04 + ROS 2 Humble** 完整建图、定位、自主导航与图形化控制工程。

## 功能特性

- **硬件驱动集成**：
  - Livox Mid-360s（`Livox-SDK2` + `livox_ros_driver2`），支持建图模式（`CustomMsg`）与导航模式（`PointCloud2`）。
  - AgileX Ranger Mini 3.0（`ugv_sdk` + `ranger_ros2`），支持 CAN 500k 通信、`/odom` 里程计发布与 `/cmd_vel` 控制。
- **3D 建图与 2D 地图转换**：
  - 集成 **FAST-LIO2 (ROS 2)** 实时 3D SLAM 建图与点云保存（`/map_save`）。
  - 内置轻量 Python 切片工具 `ros2_ws/scripts/pcd2pgm.py`，一键将 3D `.pcd` 转换为 Nav2 标准 `map.pgm` + `map.yaml`。
- **Nav2 自主导航与安全速度链路**：
  - 针对 Ranger Mini 3.0（`720mm × 500mm`）定制的 `ranger_nav2` 配置，使用 `pointcloud_to_laserscan` 实现实时 3D→2D 避障。
  - 多源速度安全仲裁节点 `cmd_vel_arbiter.py`（优先级 `safety > teleop > nav`，0.25s 超时自动归零，支持软件急停 `/cmd_vel_arbiter/set_estop`）。
- **点位、拓扑路网与自定义轨迹**：
  - 一键记录当前位姿 `record_waypoint.py` + 防穿墙拓扑图生成 `build_topology.py`。
  - 遥控自动录轨迹 `path_recorder.py` + 一键正向/反向回放 `path_player.py`（全程保留实时避障）。
- **上层系统对接接口**：
  - 提供单机直连 CLI `ros2_nav_cli.py`（无网络开销）及跨机 TCP JSON 桥接 `mobile_base_nav2_bridge.py`（支持 0.5s 心跳与拓扑最短路径规划）。
- **PyQt5 一键控制台与多房间地图管理**：
  - `nav_launcher_ui.py` 提供硬件状态检测、模块一键启停、软件急停、建图/转图/录点/录轨迹全流程图形化操作。
  - 支持多房间/多场景独立建图、保存与下拉一键切换（兼容中英文房间名，各房间的 3D 点云、2D 地图、点位、拓扑与轨迹完全隔离）。

## 目录结构

```text
ranger_ros2_nav/
├── install_on_new_pc.sh            # 一键安装依赖、编译工作区与生成桌面入口
├── setup_system.sh                 # 系统依赖、ROS 2 Humble 与 Livox-SDK2 安装脚本
├── nav_launcher_ui.py              # PyQt5 桌面一键控制台
├── maps/
│   └── waypoints.example.json      # 点位配置示例
├── third_party/
│   └── Livox-SDK2/                 # Livox SDK2 源码
└── ros2_ws/
    ├── scripts/
    │   ├── pcd2pgm.py              # 3D .pcd 转 2D 占据栅格地图
    │   └── build_topology.py       # 基于 2D 地图的防穿墙拓扑路网生成
    └── src/
        ├── livox_ros_driver2/      # Livox Mid-360s ROS 2 驱动
        ├── ugv_sdk/                # AgileX 底盘通信 SDK
        ├── ranger_ros2/            # Ranger Mini 3.0 ROS 2 驱动
        ├── FAST_LIO_ROS2/          # 3D 激光-惯性里程计与建图
        └── ranger_nav2/            # Nav2 配置、launch、安全仲裁、轨迹与接口节点
```

## 快速安装（Ubuntu 22.04）

```bash
git clone https://github.com/LIAO2605/ranger_ros2_nav.git
cd ranger_ros2_nav
bash install_on_new_pc.sh
```

> 如主机安装了 Conda，编译和运行 ROS 2 前请先执行 `conda deactivate`。

## 硬件配置

1. **Livox Mid-360s 网络**：
   - 将连接雷达的有线网口设为静态 IP `192.168.1.50/24` 并关闭 IPv6。
   - 按实际雷达 IP 修改 `ros2_ws/src/livox_ros_driver2/config/MID360s_config.json` 中的 `lidar_configs[0].ip`（默认示例为 `192.168.1.162`）。
2. **Ranger Mini 3.0 CAN**：
   ```bash
   sudo modprobe gs_usb
   sudo ip link set can0 up type can bitrate 500000
   ```
   遥控器 `SWB` 拨杆拨至最上方（TOP）切换为 CAN 指令控制模式。

## 启动与使用

直接运行图形化控制台：
```bash
python3 nav_launcher_ui.py
```

基本工作流：
1. **建图**：启动 `Livox 雷达驱动 (建图用)` + `FAST-LIO2 3D 建图` → 走一圈 → `保存 3D 点云地图` → `转换为 Nav2 2D 地图`。
2. **定位与导航**：启动 `Livox 雷达驱动 (Nav2 导航用)` + `Ranger Mini 3.0 底盘驱动` + `速度安全仲裁` + `Nav2 自主导航` → 在 RViz2 中使用 `2D Pose Estimate` 初始化位姿 → 使用 `Nav2 Goal` 或录制/回放自定义轨迹。
