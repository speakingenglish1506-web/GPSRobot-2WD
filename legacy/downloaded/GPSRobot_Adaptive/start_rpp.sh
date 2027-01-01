#!/usr/bin/env bash
set -e
case "${1:-}" in ''|--rviz|--prepare-only) ;; *) echo 'Usage: bash start_rpp.sh [--rviz|--prepare-only]'; exit 2;; esac
DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
python3 "$DIR/install.py"
if [[ "${1:-}" == --prepare-only ]]; then exit 0; fi
source /opt/ros/jazzy/setup.bash
source "$HOME/ackermann_ws/install/setup.bash"
export GZ_IP=127.0.0.1
rviz=false
if [[ "${1:-}" == --rviz ]]; then rviz=true; fi
exec ros2 launch "$HOME/gpsrobot_system_adaptive/gpsrobot_all.launch.py" rviz:="$rviz"
