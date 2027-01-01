#!/usr/bin/env bash

# Khong bat nounset vi ROS 2 setup.bash su dung bien tuy chon.

source /opt/ros/jazzy/setup.bash
source "$HOME/ackermann_ws/install/setup.bash"

BASE="$HOME/GPSRobot_Project"
LOG="$BASE/logs"

mkdir -p "$LOG"

echo "===== GPSROBOT INTERNET ====="

# Không khởi động trùng hệ thống đang chạy.
if ros2 node list 2>/dev/null | grep -Eq \
'^/(gpsrobot_pure_pursuit_ekf|gpsrobot_firebase_commands_sim)$'; then
    echo "[DUNG] GPSRobot dang chay."
    echo "Khong khoi dong he thong thu hai."
    exit 1
fi

cleanup() {
    trap - INT TERM EXIT
    echo "[GPSROBOT] Dang dung cac chuong trinh..."
    for pid in "$CMD_PID" "$FB_PID" "$ROS_PID"; do
        if kill -0 "$pid" 2>/dev/null; then
            kill -INT "$pid" 2>/dev/null || true
        fi
    done
    wait 2>/dev/null || true
}

trap cleanup INT TERM EXIT

echo "[1] Khoi dong ROS 2 va Gazebo..."

ros2 launch \
"$BASE/navigation/gpsrobot_rpp_v2_debug/gpsrobot_all.launch.py" \
rviz:=true > "$LOG/ros2.log" 2>&1 &

ROS_PID=$!

echo "[2] Cho ROS 2 san sang..."

READY=0

for i in $(seq 1 60); do
    if ! kill -0 "$ROS_PID" 2>/dev/null; then
        echo "[LOI] ROS 2 da thoat."
        exit 1
    fi

    if ros2 node list 2>/dev/null | grep -qx \
'/gpsrobot_pure_pursuit_ekf'; then
        READY=1
        break
    fi
    sleep 1
done

if [ "$READY" -ne 1 ]; then
    echo "[LOI] ROS 2 chua san sang."
    exit 1
fi

echo "[3] Ket noi Firebase gui GPS..."

python3 -u "$BASE/firebase/firebase_bridge.py" \
> "$LOG/firebase_telemetry.log" 2>&1 &

FB_PID=$!

echo "[4] Ket noi Firebase nhan lenh..."

# START tạm khóa cho đến khi sửa lỗi /clock.
python3 -u "$BASE/firebase/firebase_ros_commands.py" --enable-start \
> "$LOG/firebase_commands.log" 2>&1 &

CMD_PID=$!

sleep 3

if ! kill -0 "$FB_PID" 2>/dev/null ||
   ! kill -0 "$CMD_PID" 2>/dev/null; then
    echo "[LOI] Cau noi Firebase khong khoi dong duoc."
    exit 1
fi

echo ""
echo "===== GPSROBOT DA KHOI DONG ====="
echo "ROS 2: DA KHOI DONG"
echo "Firebase: CAC CHUONG TRINH DANG CHAY"
echo "START: TAM KHOA"
echo "Nhat ky: $LOG"
echo ""
echo "Giu Terminal nay mo."
echo "Nhan Ctrl+C de dung he thong."

wait
