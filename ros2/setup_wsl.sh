#!/usr/bin/env bash
# One-time setup inside WSL Ubuntu 24.04: ROS 2 Jazzy, rosbridge, and a build of this workspace.
# Not run yet on the team laptop. On a machine that already has ROS 2 Jazzy, only the last
# "build" block is needed.
#   bash ros2/setup_wsl.sh
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"

if ! command -v ros2 >/dev/null 2>&1 && [ ! -f /opt/ros/jazzy/setup.bash ]; then
  sudo apt-get update
  sudo apt-get install -y software-properties-common curl
  sudo add-apt-repository -y universe
  version=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '"tag_name"' | cut -d'"' -f4)
  curl -L -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${version}/ros2-apt-source_${version}.$(. /etc/os-release && echo "$VERSION_CODENAME")_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
  sudo apt-get update
  sudo apt-get install -y ros-jazzy-ros-base ros-dev-tools
fi
sudo apt-get install -y ros-jazzy-rosbridge-server

# build
set +u   # ROS setup scripts read unset variables
source /opt/ros/jazzy/setup.bash
set -u
cd "$here"
colcon build --symlink-install
echo
echo "Done. In each new terminal:  source /opt/ros/jazzy/setup.bash && source $here/install/setup.bash"
echo "Then:                        ros2 launch cleaner_bridge bridge.launch.py"
