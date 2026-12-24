#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

install_desktop() {
  local desktop data
  desktop="$(xdg-user-dir DESKTOP 2>/dev/null || true)"
  if [[ -z "$desktop" || "$desktop" == "$HOME" ]]; then
    desktop="$HOME/Desktop"
    if [[ -d "$HOME/桌面" ]]; then desktop="$HOME/桌面"; fi
  fi
  data="${XDG_DATA_HOME:-$HOME/.local/share}/applications"
  /usr/bin/python3 - "$SCRIPT_DIR" "$desktop" "$data" <<'PY'
import os
import sys
import tempfile
from pathlib import Path

base, desktop, apps = map(Path, sys.argv[1:])
script = base / "nav_launcher_ui.py"
icon = base / "assets/ranger-nav.png"
for file in (script, icon, base / "console_header.py"):
    if not file.is_file():
        raise SystemExit(f"项目文件不完整，缺少 {file}")

# Desktop Entry keys are decoded once before Exec argument quoting is parsed.
def key(value):
    return str(value).replace("\\", "\\\\").replace("\n", "\\n").replace("\r", "\\r")

arg = "".join("\\" + ch if ch in '"$`\\' else ch for ch in str(script))
entry = f"""[Desktop Entry]
Type=Application
Name=ROS2 导航控制台
Comment=移动机器人作业控制台
Exec=/usr/bin/python3 "{key(arg).replace('%', '%%')}"
Icon={key(icon)}
Terminal=false
Categories=Development;
StartupWMClass=ROS2_Nav_Launcher
"""
for folder, mode in [(apps, 0o644), (desktop, 0o755)]:
    folder.mkdir(parents=True, exist_ok=True)
    target = folder / "ROS2_Nav_Launcher.desktop"
    with tempfile.NamedTemporaryFile("w", dir=folder, encoding="utf-8", delete=False) as f:
        f.write(entry)
    os.chmod(f.name, mode)
    os.replace(f.name, target)
    print("已更新", target)
PY
  if ! gio set "$desktop/ROS2_Nav_Launcher.desktop" metadata::trusted true 2>/dev/null; then
    echo "首次使用时如有提示，请右键桌面图标选择「允许启动」。"
  fi
}

case "${1:-}" in
  --desktop-only) install_desktop; exit 0 ;;
  "") ;;
  *) echo "用法：bash install_on_new_pc.sh [--desktop-only]" >&2; exit 2 ;;
esac

echo "=== [1/5] 安装系统依赖、ROS 2 Humble 与 Livox-SDK2 ==="
bash "${SCRIPT_DIR}/scripts/setup_system.sh"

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

if ! bash "${SCRIPT_DIR}/install_3d.sh"; then
  echo "可选三维对照依赖未就绪，可稍后运行 bash install_3d.sh 重试。"
fi

echo "=== [5/5] 生成桌面一键控制台快捷方式 ==="
install_desktop

echo ""
echo "=========================================="
echo " 全部安装与编译完成！"
echo " 1. 如有需要请按 README.md 配置雷达网口静态 IP (192.168.1.50/24)"
echo " 2. 双击桌面「ROS2 导航控制台」即可打开控制台。"
echo "=========================================="
