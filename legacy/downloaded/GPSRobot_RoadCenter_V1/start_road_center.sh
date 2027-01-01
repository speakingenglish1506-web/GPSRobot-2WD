#!/usr/bin/env bash
# Keep existing GPS/IMU preview running. Only camera AI and diagnostic centerline.
set -eo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
AI="$HOME/GPSRobot_AI"
PY="$AI/.venv-road/bin/python"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=77
[[ -x "$PY" ]] || { echo "Missing Python: $PY" >&2; exit 1; }
"$PY" -c 'import cv2,numpy,rclpy; from sensor_msgs.msg import Image; from std_msgs.msg import String'
"$PY" "$HERE/road_center_v1.py" --self-test
# Refuse concurrent launches from this add-on. No files in the original project are changed.
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/gpsrobot-road-center-$(id -u).lock"
flock -n 9 || { echo 'Road Center launcher already running'; exit 1; }
NODES="$(ros2 node list)"
if grep -qx '/gpsrobot_road_center_preview' <<<"$NODES"; then
    echo 'Road Center node already running'; exit 1
fi
if grep -qx '/gpsrobot_perception_preview' <<<"$NODES"; then
    echo 'Reusing existing camera AI node (no camera reopened).'
    "$PY" -u "$HERE/road_center_v1.py" "$@"
    exit $?
fi
if pgrep -f '[p]erception_preview_v1.py' >/dev/null; then
    echo 'Camera AI process exists, but not visible in ROS domain 77. Stop that process or correct its ROS domain before retrying.' >&2
    exit 1
fi
[[ -f "$AI/perception_preview_v1.py" ]] || { echo "Missing existing AI script: $AI/perception_preview_v1.py" >&2; exit 1; }
mkdir -p "$AI/logs"
PIDS=()
cleanup() {
    trap - EXIT INT TERM
    for p in "${PIDS[@]}"; do kill -TERM "$p" 2>/dev/null || true; done
    for p in "${PIDS[@]}"; do wait "$p" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
cd "$AI"
echo 'Starting only the existing perception node and the new Road Center preview. GPS/IMU/App untouched.'
"$PY" -u "$AI/perception_preview_v1.py" >"$AI/logs/road_center_perception.log" 2>&1 &
PIDS+=("$!")
"$PY" -u "$HERE/road_center_v1.py" "$@" &
PIDS+=("$!")
echo "AI log: $AI/logs/road_center_perception.log"
set +e
wait -n "${PIDS[@]}"
rc=$?
if [[ $rc -ne 0 ]]; then tail -n 20 "$AI/logs/road_center_perception.log" || true; fi
exit "$rc"
