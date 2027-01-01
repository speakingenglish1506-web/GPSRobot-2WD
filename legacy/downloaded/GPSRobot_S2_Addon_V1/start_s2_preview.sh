#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=77 GPSROBOT_SPEED_STAGE=1
export GPSROBOT_MANUAL_GROUND=0 GPSROBOT_MANUAL_GROUND_LIVE=0 GPSROBOT_MANUAL_STAND_TEST=0 GPSROBOT_BENCH_MOTORS=0 GPSROBOT_HEADING_STAND_TEST=0
P="$HOME/GPSRobot_Project"; AI="$HOME/GPSRobot_AI/.venv-road/bin/python"; WEB="$P/.venv_webrtc/bin/python"
for f in "$AI" "$WEB" "$P/vision/gpsrobot_webrtc_server_speed_s2.py" "$P/vision/gpsrobot_manual_mode_manager_speed_s2.py"; do [[ -f "$f" ]] || { echo "Missing: $f"; exit 1; }; done
nodes=$(ros2 node list)
for n in gpsrobot_perception_preview gpsrobot_full_local_preview gpsrobot_serial_bridge gpsrobot_ekf_local; do grep -Fxq "/$n" <<<"$nodes" || { echo "Missing running node: $n"; exit 1; }; done
if grep -Eq '^/(gpsrobot_s2_preview_addon|gpsrobot_manual_mode_manager|gpsrobot_webrtc_server|gpsrobot_camera_node)$' <<<"$nodes"; then echo 'Existing camera/manual/video addon: do not duplicate.'; exit 1; fi
ros2 param get /gpsrobot_serial_bridge enable_motors | grep -Eiq 'Boolean value is: false' || { echo 'Motor bridge must be disabled'; exit 1; }
"$AI" -c 'import cv2,numpy,rclpy; from sensor_msgs.msg import CompressedImage'
"$WEB" -c 'import cv2,numpy,rclpy,aiohttp,aiortc,av'
"$AI" "$HERE/preview_core.py"
PIDS=()
cleanup(){ trap - EXIT INT TERM; for p in "${PIDS[@]}"; do kill -TERM "$p" 2>/dev/null || true; done; for p in "${PIDS[@]}"; do wait "$p" 2>/dev/null || true; done; }
trap cleanup EXIT; trap 'exit 130' INT; trap 'exit 143' TERM
"$AI" -u "$HERE/preview_addon.py" & PIDS+=("$!")
/usr/bin/python3 -u "$P/vision/gpsrobot_manual_mode_manager_speed_s2.py" --ros-args -r /gpsrobot/real/cmd_vel:=/gpsrobot/diagnostics/manual_candidate & PIDS+=("$!")
"$WEB" -u "$P/vision/gpsrobot_webrtc_server_speed_s2.py" & PIDS+=("$!")
echo 'S2 preview only. Keep motor power OFF. Private WebRTC URL appears below.'
wait -n "${PIDS[@]}"
