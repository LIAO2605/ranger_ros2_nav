# <img src="assets/ranger-nav.png" width="40" alt=""> ROS2 导航控制台 · Ranger Mini 3.0

面向 **AgileX Ranger Mini 3.0** 移动底盘与 **Livox Mid-360s** 3D 激光雷达的 **Ubuntu 22.04 + ROS 2 Humble** 完整建图、定位、自主导航与图形化控制工程。

## 安装桌面版 · Ubuntu 22.04

从 GitHub 下载 ZIP 并解压到要长期保留的目录，或用 Git 克隆仓库。在项目根目录打开终端，使用当前桌面用户运行一次安装脚本。如果已激活 Conda，先执行 `conda deactivate`。

```bash
bash install_on_new_pc.sh
```

安装程序会安装依赖、编译 ROS 2 工作区，并创建桌面快捷方式。完成后双击 **ROS2 导航控制台**。如系统提示不信任，请右键图标选择「允许启动」。打开窗口后按 **F1** 查看[操作说明](CONSOLE_GUIDE.md)。

<details>
<summary>已安装好依赖和工作区，只需恢复图标</summary>

在原安装目录运行 `bash install_on_new_pc.sh --desktop-only`。这会更新桌面和应用菜单中的同名入口，保留地图和现有构建。图标指向安装目录，请保留该目录。

</details>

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
  - 桌面控制台可按房间录制多条轨迹，实时地图与 RViz 同步预览，支持命名、选择、重命名、删除和正反向回放。兼容旧的 `recorded_path.json`。详见[轨迹操作说明](CONSOLE_GUIDE.md#轨迹录制与回放)。
- **上层系统对接接口**：
  - 提供单机直连 CLI `ros2_nav_cli.py`（无网络开销）及跨机 TCP JSON 桥接 `mobile_base_nav2_bridge.py`（支持 0.5s 心跳与拓扑最短路径规划）。
- **PyQt5 一键控制台与多房间地图管理**：
  - `nav_launcher_ui.py` 提供硬件状态检测、模块一键启停、软件急停、建图/转图/录点/录轨迹全流程图形化操作。
  - 支持多房间/多场景独立建图、保存与下拉一键切换（兼容中英文房间名，各房间的 3D 点云、2D 地图、点位、拓扑与轨迹完全隔离）。

## 目录结构

```text
ranger_ros2_nav/
├── install_on_new_pc.sh            # 一键安装依赖、编译工作区与生成桌面入口
├── scripts/                        # 安装程序使用的内部脚本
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

## 硬件配置

1. **Livox Mid-360s 网络**：
   - 将连接雷达的有线网口设为静态 IP `192.168.1.50/24` 并关闭 IPv6。
   - 使用桌面控制台时，在「系统中心 → 配置中心」设置雷达 IP（默认 `192.168.1.162`）。独立启动雷达驱动时按实际情况设置 `MID360s_config.json` 中的 `lidar_configs[0].ip`。
2. **Ranger Mini 3.0 CAN**：
   ```bash
   sudo modprobe gs_usb
   sudo ip link set can0 up type can bitrate 500000
   ```
   遥控器 `SWB` 拨杆拨至最上方（TOP）切换为 CAN 指令控制模式。

## 启动与使用

双击桌面「ROS2 导航控制台」进入作业页面。

基本工作流：
1. **建图**：启动 `Livox 雷达驱动 (建图用)` + `FAST-LIO2 3D 建图` → 走一圈 → `保存 3D 点云地图` → `转换为 Nav2 2D 地图`。
2. **定位与导航**：依次启动「导航雷达」「底盘驱动」「Nav2」，安全仲裁会自动启动。确认「仲裁未锁定」 → 在 RViz2 中使用 `2D Pose Estimate` 初始化位姿 → 使用 `Nav2 Goal` 或录制/回放自定义轨迹。

### 控制台的速度仲裁和地图切换

- 控制台启动的底盘只订阅 `/cmd_vel/arbitrated`。点击启动底盘或 Nav2 时，控制台自动启动安全仲裁，确认速度话题和急停反馈就绪后再启动所选服务。Nav2 的 `/cmd_vel` 和键盘的 `/cmd_vel/teleop` 才会经仲裁发送到底盘。单独使用底盘 launch 文件时默认输入仍是 `/cmd_vel`。请勿混用这两种配置。
- 按钮显示「等待仲裁」时可再次点击取消。超过 10 秒未就绪、收到急停锁定反馈或点击「全部停止」会取消等待。仲裁中断后请先在 RViz 取消目标，停止 Nav2 和底盘，确认车辆安全后再重新启动。
- 「软件急停」请求需要服务成功应答和后续状态反馈。超过约 1.2 秒没有反馈时，控制台显示「急停状态未知」并禁用解除。点击「刷新状态」可重新启动已退出的状态客户端。
- 「仲裁已锁定」只代表仲裁节点的状态，无法确认车辆已停稳。解除会清空缓存指令，持续发送的新指令仍可使车辆移动。软件急停不能替代硬件急停。
- Nav2、建图、位姿记录、轨迹、TCP 桥接和房间相关操作运行时，控制台锁定房间。将鼠标移到「房间已锁定」可查看占用任务。结束相关任务后切换房间，再启动 Nav2 并重新定位。控制台无法管理从其他终端独立启动的导航进程。
- 「雷达网络 可达」只反映 Ping 结果。CAN 状态来自系统接口，电量来自底盘消息。

已完成首次安装的工作区可在项目根目录执行增量编译和离线验证。

```bash
sudo apt install python3-yaml python3-pyqt5 python3-numpy openssl iproute2 iputils-ping
source /opt/ros/humble/setup.bash
(cd ros2_ws && colcon build --packages-select ranger_base ranger_bringup ranger_nav2)
/usr/bin/python3 -m unittest discover -s tests -v
/usr/bin/python3 tests/ros_estop_check.py
```

第二个测试在本机独立 ROS 域中使用专用测试话题运行仲裁节点和控制台客户端，不启动底盘。

### 实时地图

在「导航作业」中启动 Nav2 后打开「实时地图」。控制台保留 RViz2，可用它的 2D Pose Estimate 或控制台已有的定位功能设置初始位姿。启动前只显示当前房间的本地预览。

- **查看位置**　蓝色箭头表示机器人，橙色箭头表示目标。蓝色实线是 Nav2 的全局规划路径，绿色虚线是控制台根据近期位姿绘制的轨迹。初次显示会放大有障碍物的区域，点击「全图」可查看完整范围。
- **选择目标**　左键点击空闲栅格，默认沿用选点时的朝向。按住左键拖动或在「车头朝向」输入角度可指定到达方向。右键拖动平移，滚轮缩放。开启跟随后地图以机器人为中心。
- **定位偏移保护**　监测节点按扫描时刻比较 `/scan`、TF 和 `/map`，在 `/ranger/localization_guard` 发布匹配分。默认在严重错位或监测通信中断时拦截自主速度并请求取消活动目标。在「系统中心」→「配置中心」取消勾选「定位异常时自动暂停」并保存，可改为仅提醒。停稳后点「全部停止」再启动相关服务，使仲裁与 Nav2 同步生效。详见[定位恢复步骤](CONSOLE_GUIDE.md#转弯后雷达与地图对不上)。
- **到达精度**　位置容差默认 3 厘米，配置中心可选 1 厘米精调，保存并重启 Nav2 生效。Nav2 检查约 2° 的车头误差及低速条件。控制台在 2.5 秒内再用至少 3 次新位姿复核所选位置容差及 3° 的朝向误差，未通过时不进入下一站。以上是定位估计值，实车绝对精度需另行测量。
- **下发与取消**　在地图上选点后按「开始导航」。快捷点位和轨迹回放共用任务面板，可查看剩余距离、预计剩余时间和已用时间。轨迹回放通过 `NavigateThroughPoses` 下发，支持查看剩余导航点数。「取消导航」只取消此面板发出的目标，收到 Nav2 最终结果后才确认取消。RViz 和外部客户端单独发送的任务不由面板管理。
- **数据来源**　实时栅格来自 `/map`，路径来自 `/plan`，位姿来自 `map → base_link`，任务数据来自 `NavigateToPose`。本地地图与实时栅格的尺寸、原点、分辨率或障碍位置不匹配时禁止下发。连接中断、位姿过期、仲裁状态未知或锁定时也禁止从地图下发新目标。

在项目根目录运行本机集成测试。测试使用模拟导航服务和隔离话题，不启动底盘。

```bash
source /opt/ros/humble/setup.bash
/usr/bin/python3 tests/ros_map_check.py
/usr/bin/python3 tests/ros_localization_check.py
for check in ros_localization_check ros_map_check ros_estop_check; do
    /usr/bin/python3 "tests/$check.py" --advisory
done
```

### 巡航、区域与系统中心

详见 [桌面控制台操作说明](CONSOLE_GUIDE.md)。下列两项测试分别验证本机 ROS 节点和本机 HTTPS 配对，均不连接底盘。HTTPS 测试只监听回环地址。

```bash
source /opt/ros/humble/setup.bash
/usr/bin/python3 tests/ros_estop_check.py
/usr/bin/python3 tests/web_check.py
```
