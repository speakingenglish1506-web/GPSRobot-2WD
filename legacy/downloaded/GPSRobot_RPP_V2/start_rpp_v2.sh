#!/usr/bin/env bash
set -e
DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
RVIZ=false
SPEED=''
PREPARE=false
while (($#)); do
    case "$1" in
        --rviz) RVIZ=true; shift;;
        --speed) [[ $# -ge 2 ]] || { echo '--speed requires a value'; exit 2; }; SPEED=$2; shift 2;;
        --prepare-only) PREPARE=true; shift;;
        *) echo "Unknown argument: $1"; exit 2;;
    esac
done
[[ -n "$SPEED" ]] || { echo 'Use --speed 0.30 for the first test; full speed only after validation.'; exit 2; }
python3 "$DIR/install_v2.py" --speed "$SPEED"
if [[ "$PREPARE" == true ]]; then exit 0; fi
source /opt/ros/jazzy/setup.bash
source "$HOME/ackermann_ws/install/setup.bash"
export GZ_IP=127.0.0.1
exec ros2 launch "$HOME/gpsrobot_system_rpp_v2/gpsrobot_all.launch.py" rviz:="$RVIZ"
