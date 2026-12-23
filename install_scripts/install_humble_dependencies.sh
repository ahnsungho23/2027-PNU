#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE="$(cd "$SCRIPT_DIR/.." && pwd)"

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "ROS 2 Humble이 없습니다. 먼저 ros-humble-desktop을 설치하세요." >&2
  exit 1
fi

sudo apt-get update
sudo apt-get install -y \
  libeigen3-dev libopencv-dev libyaml-cpp-dev nlohmann-json3-dev \
  python3-numpy python3-scipy python3-tk python3-yaml

source /opt/ros/humble/setup.bash
cd "$WORKSPACE"
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
