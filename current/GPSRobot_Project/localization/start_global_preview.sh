#!/usr/bin/env bash
# Read-only experiment; never publishes cmd_vel, TF or motor commands.
source /opt/ros/jazzy/setup.bash
set -Eeuo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if ! ros2 pkg prefix robot_localization >/dev/null 2>&1; then
  echo 'ERROR: robot_localization unavailable' >&2
  exit 2
fi

for topic in /gpsrobot/localization/odometry /gpsrobot/real/gps_enu_pose; do
  info="$(ros2 topic info "$topic" 2>/dev/null || true)"
  if ! grep -Eq '^Publisher count: [1-9][0-9]*$' <<< "$info"; then
    echo "ERROR: No active publisher for $topic" >&2
    exit 3
  fi
done

if ros2 node list 2>/dev/null | grep -Fxq '/gpsrobot_ekf_global_preview'; then
  echo 'ERROR: Global preview EKF already running' >&2
  exit 4
fi

python3 "$HERE/gpsrobot_gps_pose_preview.py" &
RELAY_PID=$!
cleanup() {
  kill -INT "$RELAY_PID" 2>/dev/null || true
  wait "$RELAY_PID" 2>/dev/null || true
}
trap cleanup EXIT

echo 'PREVIEW ONLY: global EKF map XY + local speed/yaw rate'
echo 'Output: /gpsrobot/localization/global_preview'
echo 'NO TF, NO motor control, GPS covariance assumed (10 m 1-sigma)'
exec_flag=1
ros2 run robot_localization ekf_node --ros-args   --params-file "$HERE/ekf_global_preview.yaml"   -r __node:=gpsrobot_ekf_global_preview   -r /odometry/filtered:=/gpsrobot/localization/global_preview
