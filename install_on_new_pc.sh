#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "=== [1/5] 安装系统依赖、ROS 2 Humble 与 Livox-SDK2 ==="
bash "${SCRIPT_DIR}/setup_system.sh"

echo "=== [2/5] 编译 ROS 2 工作区 (livox_ros_driver2 + 全部包) ==="
bash -lc "source /opt/ros/humble/setup.bash && cd '${SCRIPT_DIR}/ros2_ws/src/livox_ros_driver2' && bash ./build.sh humble"

echo "=== [3/5] Release 模式确认编译 fast_lio 与 ranger_nav2 ==="
bash -lc "source /opt/ros/humble/setup.bash && source '${SCRIPT_DIR}/ros2_ws/install/setup.bash' && cd '${SCRIPT_DIR}/ros2_ws' && colcon build --packages-select fast_lio ranger_nav2 --cmake-args -DCMAKE_BUILD_TYPE=Release"

echo "=== [4/5] 恢复地图文件与配置 ~/.bashrc ==="
if [ -d "${SCRIPT_DIR}/maps" ]; then
  mkdir -p "${HOME}/maps"
  cp -rn "${SCRIPT_DIR}/maps/"* "${HOME}/maps/" 2>/dev/null || true
fi

if ! grep -q "${SCRIPT_DIR}/ros2_ws/install/setup.bash" "${HOME}/.bashrc" 2>/dev/null; then
  cat >> "${HOME}/.bashrc" <<EOF

# ROS 2 Humble & ros2_nav_migration workspace
if [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
fi
if [ -f "${SCRIPT_DIR}/ros2_ws/install/setup.bash" ]; then
  source "${SCRIPT_DIR}/ros2_ws/install/setup.bash"
fi
EOF
fi

echo "=== [5/5] 生成桌面一键控制台快捷方式 ==="
DESKTOP_DIR="${HOME}/桌面"
[ -d "${DESKTOP_DIR}" ] || DESKTOP_DIR="${HOME}/Desktop"
mkdir -p "${DESKTOP_DIR}"

chmod +x "${SCRIPT_DIR}/nav_launcher_ui.py"
cat > "${DESKTOP_DIR}/ROS2_Nav_Launcher.desktop" <<EOF
[Desktop Entry]
Version=1.0
Type=Application
Name=ROS2 导航控制台
Comment=一键启动 Livox Mid-360s、Ranger Mini 3.0、FAST-LIO2 与 Nav2
Exec=python3 ${SCRIPT_DIR}/nav_launcher_ui.py
Icon=utilities-terminal
Terminal=false
Categories=Development;Robotics;
EOF
chmod +x "${DESKTOP_DIR}/ROS2_Nav_Launcher.desktop"
gio set "${DESKTOP_DIR}/ROS2_Nav_Launcher.desktop" metadata::trusted true 2>/dev/null || true

echo ""
echo "=========================================="
echo " 全部安装与编译完成！"
echo " 1. 如有需要请按 ROS2_MIGRATION_GUIDE.md 配置雷达网口静态 IP (192.168.1.50/24)"
echo " 2. 双击桌面「ROS2 导航控制台」即可一键启动所有功能！"
echo "=========================================="
