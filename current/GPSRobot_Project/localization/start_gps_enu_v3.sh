#!/usr/bin/env bash
# GPSRobot REAL: start GPS ENU publisher and path planner, never motors.
source /opt/ros/jazzy/setup.bash
set -Eeuo pipefail

ROOT="$HOME/GPSRobot_Project"
GPS_NODE="$ROOT/firebase/gpsrobot_um980_nmea_ros.py"
PLANNER="$ROOT/firebase/gpsrobot_path_planner_real_v3.py"
GPS_PORT="${GPS_PORT:-/dev/ttyUSB2}"
GPS_PID=""

if [[ ! -f "$PLANNER" || ! -f "$GPS_NODE" ]]; then
  echo "Missing files. Expected: $PLANNER and $GPS_NODE" >&2
  exit 2
fi
# Avoid two path planners choosing different coordinate origins and publishing the same topics.
if pgrep -f '[p]ython3 .*gpsrobot_path_planner_real_v2.py' >/dev/null; then
  echo "ERROR: V2 path planner is still running. Stop only V2, then re-run this script." >&2
  exit 3
fi
if pgrep -f '[p]ython3 .*gpsrobot_path_planner_real_v3.py' >/dev/null; then
  echo "ERROR: V3 path planner is already running. Do not launch twice." >&2
  exit 3
fi
cleanup() {
  if [[ -n "$GPS_PID" ]]; then
    kill -INT "$GPS_PID" 2>/dev/null || true
    wait "$GPS_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT

info="$(ros2 topic info /gps/fix 2>/dev/null || true)"
if ! grep -Eq '^Publisher count: [1-9][0-9]*$' <<< "$info"; then
  if pgrep -f '[p]ython3 .*gpsrobot_um980_nmea_ros.py' >/dev/null; then
    echo "A GPS node is already running but /gps/fix has no publisher; not starting a duplicate."
  else
    echo "Starting GPS UM980 on $GPS_PORT (read only; no motor commands)"
    python3 "$GPS_NODE" --ros-args -p "port:=$GPS_PORT" &
    GPS_PID=$!
  fi
else
  echo "Using already active /gps/fix publisher. No second GPS serial process."
fi

echo "Starting V3: GPS /gps/fix -> shared ENU origin, map GPS pose, route and marker"
echo "V3 NEVER publishes cmd_vel and DOES NOT feed GPS into EKF."
python3 "$PLANNER"
