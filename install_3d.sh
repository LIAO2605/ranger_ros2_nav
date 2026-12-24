#!/usr/bin/env bash
# Keep the optional GICP extension separate from ROS and system site-packages.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
if ! /usr/bin/python3 -c 'import numpy, scipy; import pip' 2>/dev/null; then
  sudo apt-get install -y python3-numpy python3-scipy python3-pip
fi
/usr/bin/python3 -m pip install --only-binary=:all: --no-deps --upgrade \
  --target "$PWD/.localization3d" 'small_gicp==1.0.1'
/usr/bin/python3 -B -c 'import localization3d; print("三维定位依赖已就绪")'
