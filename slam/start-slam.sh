#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /home/yahboom/microros_ws/install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-40}" CAR_TYPE="${CAR_TYPE:-ptz}"
if pgrep -f '(async|sync|localization)_slam_toolbox_node' >/dev/null; then
  echo 'A SLAM mapper is already running. Stop it before starting another map->odom publisher.' >&2
  exit 1
fi
script_dir="$(cd -- "$(dirname -- "$0")" && pwd)"
exec ros2 launch "$script_dir/online.launch.py" "$@"
