#!/usr/bin/env bash
set -Eeuo pipefail
source /opt/ros/jazzy/setup.bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if ! ros2 pkg prefix robot_localization >/dev/null 2>&1; then
  echo "THIEU GOI robot_localization TRONG ROS 2 JAZZY." >&2
  echo "Kiem tra ban cai Jazzy; neu apt repo ho tro: sudo apt install ros-jazzy-robot-localization" >&2
  exit 2
fi

# Do not start ESP32 or write any motor commands.
python3 "$SCRIPT_DIR/gpsrobot_imu_gyro_for_ekf.py" &
RELAY_PID=$!
cleanup() {
  kill "$RELAY_PID" 2>/dev/null || true
  wait "$RELAY_PID" 2>/dev/null || true
}
trap cleanup EXIT

printf '\nGPSRobot REAL: local EKF from wheel velocity + IMU gyro Z\n'
printf 'Output: /gpsrobot/localization/odometry  |  No motor control, no TF broadcast\n'
ros2 run robot_localization ekf_node --ros-args \
  --params-file "$SCRIPT_DIR/ekf_local.yaml" \
  -r __node:=gpsrobot_ekf_local \
  -r /odometry/filtered:=/gpsrobot/localization/odometry
