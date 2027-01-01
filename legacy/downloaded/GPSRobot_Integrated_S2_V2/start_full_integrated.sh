#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BASE="$(xdg-user-dir DOWNLOAD)/GPSRobot_FULL_INTEGRATION_V1"
export GPSROBOT_CALIBRATION="$BASE/calibration.json"
PROJECT="$HOME/GPSRobot_Project"; AI="$HOME/GPSRobot_AI"; PY="$AI/.venv-road/bin/python"
OLD="$(xdg-user-dir DOWNLOAD)/GPSRobot_Android_Navigation_V3"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=77
MODE=${1:-normal-route}
[[ "$MODE" == normal-route || "$MODE" == preview-route ]] || { echo 'Use normal-route or preview-route'; exit 1; }
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/gpsrobot-full-preview-$(id -u).lock"
flock -n 9 || { echo 'Full preview already running'; exit 1; }
NODES=$(ros2 node list)
if grep -E '^/gpsrobot|^/rviz' <<<"$NODES"; then echo 'Stop older ROS launchers with Ctrl+C. Keep run_preview_v3.py running.'; exit 1; fi
if pgrep -f '[p]erception_preview_v1.py' >/dev/null; then echo 'Old AI process still running. Stop its Terminal.'; exit 1; fi
for file in "$PY" "$AI/perception_preview_v1.py" "$OLD/run_preview_v3.py" "$PROJECT/localization/ekf_global_preview.yaml" "$PROJECT/localization/gpsrobot_gps_pose_preview.py" "$PROJECT/firebase/gpsrobot_path_planner_real_v3.py" "$PROJECT/navigation/real/rpp_align_preview.py"; do [[ -f "$file" ]] || { echo "Missing $file"; exit 1; }; done
if [[ "$MODE" == normal-route ]]; then
 for file in gpsrobot_firebase_waypoints_real.py gpsrobot_um980_to_firebase_v2.py; do [[ -f "$PROJECT/firebase/$file" ]] || { echo "Missing $file"; exit 1; }; done
fi
"$PY" -c 'import rclpy,cv2,numpy; from sensor_msgs.msg import NavSatFix,Image; from nav_msgs.msg import Path; from geometry_msgs.msg import TwistStamped'
/usr/bin/python3 -c 'import rclpy; from sensor_msgs.msg import NavSatFix'
ros2 pkg prefix robot_localization >/dev/null
"$PY" "$BASE/test_core.py"
mkdir -p "$AI/logs/full_v1"
PIDS=(); LABELS=()
start(){ local label=$1; shift; setsid "$@" >"$AI/logs/full_v1/$label.log" 2>&1 9>&- & PIDS+=("$!"); LABELS+=("$label"); echo "START $label (PID $!)"; }
cleanup(){ trap - EXIT INT TERM; for p in "${PIDS[@]}"; do kill -INT -- "-$p" 2>/dev/null || true; done; sleep 2; for p in "${PIDS[@]}"; do kill -TERM -- "-$p" 2>/dev/null || true; done; for p in "${PIDS[@]}"; do wait "$p" 2>/dev/null || true; done; }
trap cleanup EXIT; trap 'exit 130' INT; trap 'exit 143' TERM
COUNT=$(/usr/bin/python3 - <<'PY'
import socket
n=0
for p in (8768,8771):
 with socket.socket() as s:
  s.settimeout(.3);n+=s.connect_ex(('127.0.0.1',p))==0
print(n)
PY
)
if [[ "$COUNT" == 2 ]]; then echo 'Reusing existing GPS V4 + IMU V2 HTTP servers. App publisher untouched.'
elif [[ "$COUNT" == 0 ]]; then
 if pgrep -f '[r]un_preview_v3.py|[g]psrobot_gnss_v4_live_map.py|[g]psrobot_imu_heading_v2.py|[g]psrobot_hwt905_ros.py|[g]psrobot_um980_nmea_ros.py' >/dev/null; then echo 'Existing sensor process detected; stop conflicting sensor processes only.'; exit 1; fi
 start sensors /usr/bin/python3 -u "$OLD/run_preview_v3.py"
else echo 'Only one HTTP endpoint is running. Do not open a second device reader.'; exit 1; fi
cd "$AI"
start http_bridge /usr/bin/python3 -u "$BASE/sensor_bridge.py"
start planner /usr/bin/python3 -u "$PROJECT/firebase/gpsrobot_path_planner_real_v3.py"
start gps_pose /usr/bin/python3 -u "$PROJECT/localization/gpsrobot_gps_pose_preview.py"
start ekf ros2 run robot_localization ekf_node --ros-args -r __node:=gpsrobot_ekf_global_preview --params-file "$PROJECT/localization/ekf_global_preview.yaml" -p publish_tf:=false -r /odometry/filtered:=/gpsrobot/localization/global_preview
if [[ "$MODE" == normal-route ]]; then
 start route /usr/bin/python3 -u "$PROJECT/firebase/gpsrobot_firebase_waypoints_real.py"
 start telemetry /usr/bin/python3 -u "$PROJECT/firebase/gpsrobot_um980_to_firebase_v2.py"
else
 start route /usr/bin/python3 -u "$BASE/preview_route.py"
fi
start rpp "$PY" -u "$PROJECT/navigation/real/rpp_align_preview.py"
start perception "$PY" -u "$AI/perception_preview_v1.py"
start road "$PY" -u "$HERE/road_center_v1.py"
start fusion env GPSROBOT_ROUTE_MODE="$MODE" "$PY" -u "$HERE/fusion_preview.py"
echo 'FULL SOFTWARE PREVIEW | NO SERIAL ESP32 | NO MOTOR TOPIC | calibration disabled by default'
echo "Logs: $AI/logs/full_v1"
while true; do
 for i in "${!PIDS[@]}"; do
  if ! kill -0 "${PIDS[i]}" 2>/dev/null; then echo "STOP: ${LABELS[i]} exited"; tail -n 25 "$AI/logs/full_v1/${LABELS[i]}.log"; exit 1; fi
 done
 tail -n 1 "$AI/logs/full_v1/fusion.log" 2>/dev/null || true
 sleep 3
done
