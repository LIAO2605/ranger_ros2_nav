#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "=== [1/4] 安装基础编译工具与系统依赖 ==="
sudo apt update
sudo apt install -y \
  curl gnupg lsb-release software-properties-common \
  cmake build-essential git pkg-config can-utils \
  libasio-dev libboost-all-dev libeigen3-dev libpcl-dev \
  libapr1-dev python3-dev python3-numpy python3-yaml python3-pyqt5 openssl iproute2 iputils-ping

sudo add-apt-repository -y universe || true

echo "=== [2/4] 配置 ROS 2 Humble 清华软件源 ==="
sudo curl -sSL https://mirrors.tuna.tsinghua.edu.cn/rosdistro/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu $(lsb_release -cs) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

echo "=== [3/4] 安装 ROS 2 Humble Desktop 及导航/点云依赖 ==="
sudo apt update
sudo apt install -y \
  ros-humble-desktop \
  python3-colcon-common-extensions \
  ros-humble-pcl-conversions \
  ros-humble-pcl-ros \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-pointcloud-to-laserscan \
  ros-humble-teleop-twist-keyboard

echo "=== [4/4] 编译并安装 Livox-SDK2 ==="
cd "${SCRIPT_DIR}/third_party/Livox-SDK2"
rm -rf build
mkdir build && cd build
cmake ..
make -j"$(nproc)"
sudo make install
sudo ldconfig

echo "=== 系统依赖、ROS 2 Humble 与 Livox-SDK2 安装完成 ==="
