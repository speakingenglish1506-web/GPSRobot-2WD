#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=77
exec python3 "$HOME/GPSRobot_Project/launch/gpsrobot_one_launch_v6.py" --start "$@"
