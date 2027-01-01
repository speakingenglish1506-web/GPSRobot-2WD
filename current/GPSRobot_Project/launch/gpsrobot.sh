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
  manual-ground|manual-ground-live)
    export GPSROBOT_MANUAL_GROUND=1
    export GPSROBOT_MANUAL_GROUND_LIVE=0
    export GPSROBOT_MANUAL_INTEGRATION=1
    export GPSROBOT_MANUAL_STAND_TEST=0 GPSROBOT_BENCH_MOTORS=0 GPSROBOT_HEADING_STAND_TEST=0 GPSROBOT_RVIZ=0
    if [[ "$1" == manual-ground-live ]]; then
      echo 'Motor power OFF. Closed flat area only. Local operator at physical power cutoff.'
      echo 'No GPS/IMU/AUTO/Firebase map controls in this profile.'
      read -r -p 'Type GROUND to authorize supervised low-speed test: ' answer
      [[ "$answer" == GROUND ]] || { echo 'Cancelled'; exit 1; }
      export GPSROBOT_MANUAL_GROUND_LIVE=1
    fi
    exec ros2 launch "$HERE/gpsrobot_manual_ground.launch.py"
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
    echo "Use: bash $HERE/gpsrobot.sh [start|status|stop-old|manual-ground|manual-ground-live]" >&2
    exit 2
    ;;
esac
