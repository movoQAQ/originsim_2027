#!/usr/bin/env bash
set -eo pipefail

ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROS_SETUP="/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"

cd "$ROOT_DIR/nav"
source "$ROS_SETUP"
source install/setup.bash
exec ros2 launch nav_executor navigation_launch.py "$@"
