#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /home/yahboom/microros_ws/install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-40}" ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}" CAR_TYPE="${CAR_TYPE:-ptz}"
script_dir="$(cd -- "$(dirname -- "$0")" && pwd)"
exec /usr/bin/python3 "$script_dir/session.py" "$@"
