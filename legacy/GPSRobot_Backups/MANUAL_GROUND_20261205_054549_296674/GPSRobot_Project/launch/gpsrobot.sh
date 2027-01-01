#!/usr/bin/env bash
# Use: bash ~/GPSRobot_Project/launch/gpsrobot.sh [start|status]
source /opt/ros/jazzy/setup.bash
set -Eeuo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

case "${1:-start}" in
  start)
    echo '=== GPSRobot REAL ==='
    echo 'Start: 1 Terminal + 1 RViz. Stop: Ctrl+C in THIS Terminal.'
    echo 'No cmd_vel or navigation START; ESP32 enable_motors=false.'
    exec ros2 launch "$HERE/gpsrobot_real_all.launch.py"
    ;;
  stop-old)
    python3 "$HERE/stop_old_gpsrobot.py"
    ;;
  status)
    echo '=== GPSRobot nodes ==='
    ros2 node list | grep -E 'gpsrobot|^/rviz$' || true
    echo '=== Active publishers ==='
    for topic in /gps/fix /gpsrobot/sensors/imu/data \
        /gpsrobot/real/esp32_status /gpsrobot/real/wheel_odom \
        /gpsrobot/localization/odometry /gpsrobot/real/gps_enu_pose \
        /gpsrobot/localization/global_preview; do
      printf '%s: ' "$topic"
      ros2 topic info "$topic" 2>/dev/null | grep 'Publisher count:' || echo 'not available'
    done
    ;;
  *)
    echo "Use: bash $HERE/gpsrobot.sh [start|status|stop-old]" >&2
    exit 2
    ;;
esac
