#!/bin/bash
set -e

source /opt/ros/jazzy/setup.bash

export ROS_DOMAIN_ID=77

AI="$HOME/GPSRobot_AI"
PROJECT="$HOME/GPSRobot_Project"
PY="$AI/.venv-road/bin/python"

mkdir -p "$AI/logs"

for port in /dev/gpsrobot_gps /dev/gpsrobot_imu
do
    if [ ! -c "$port" ]; then
        echo "CHUA TIM THAY: $port"
        exit 1
    fi
done

PIDS=()

cleanup() {
    for pid in "${PIDS[@]}"; do
        kill -INT "$pid" 2>/dev/null || true
    done
    wait || true
}

trap cleanup EXIT
trap 'exit 130' INT TERM

echo "===== GPSROBOT FULL PREVIEW ====="
echo "MOTOR CONTROL DISABLED"

"$PY" -u "$AI/perception_preview_v1.py" \
    > "$AI/logs/ai.log" 2>&1 &
PIDS+=($!)

/usr/bin/python3 -u \
    "$PROJECT/firebase/gpsrobot_um980_nmea_ros.py" \
    --ros-args -p port:=/dev/gpsrobot_gps \
    > "$AI/logs/gps.log" 2>&1 &
PIDS+=($!)

/usr/bin/python3 -u \
    "$PROJECT/sensors/gpsrobot_hwt905_ros.py" \
    > "$AI/logs/imu.log" 2>&1 &
PIDS+=($!)

"$PY" -u \
    "$PROJECT/navigation/real/rpp_align_preview.py" \
    > "$AI/logs/rpp.log" 2>&1 &
PIDS+=($!)

echo "AI + GPS + IMU + RPP PREVIEW STARTED"
echo "Ctrl+C de dung"

wait -n "${PIDS[@]}"
