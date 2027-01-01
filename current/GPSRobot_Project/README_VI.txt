GPSROBOT REAL - 1 LENH KHOI DONG, 1 TERMINAL, 1 RVIZ
ROS 2 Jazzy | CHI GIAM SAT, CHUA CHO XE TU HANH

I. LAN DAU CHUYEN TU HE THONG TERMINAL CU:
- Luu RViz qua File > Save Config, sau do DONG RViz cu.
- Sau khi da ngat cap lenh chay dong co (Serial Bridge enable_motors=false),
  co the dung cac tien trinh GPSRobot cu bang:
    bash ~/GPSRobot_Project/launch/gpsrobot.sh stop-old
  Lenh nay chi dung danh sach tien trinh GPSRobot cu thuoc user hien tai,
  khong tu dong kill cua so RViz, khong cham du an khac.
- DONG cua so RViz cu neu con mo.
- Khong chay 2 node doc cung mot cong USB. Neu launch bao trung node,
  can xu ly node cu duoc liet ke truoc khi chay lai.
- KHONG xoa enu_origin.json; KHONG ghi de file chuong trinh cu.

II. CAI DAT (1 LAN):
  mkdir -p ~/GPSRobot_Project
  tar -xzf "$(xdg-user-dir DOWNLOAD)/GPSRobot_ONE_LAUNCH.tar.gz" -C ~/GPSRobot_Project
  bash ~/GPSRobot_Project/launch/gpsrobot.sh stop-old
  # Dong RViz cu neu dang mo

III. TU NAY CHI CAN 1 TERMINAL:
  bash ~/GPSRobot_Project/launch/gpsrobot.sh start

- Dong tat ca node do lenh quan ly nay khoi dong: Ctrl+C ngay Terminal nay.
- Xem trang thai o Terminal ranh (neu can):
  bash ~/GPSRobot_Project/launch/gpsrobot.sh status
- Mo RViz tu dong neu file ~/.rviz2/GPSRobot_REAL.rviz da duoc luu.
- Log chi tiet nam tai ~/.ros/log/latest/ (ROS 2 launch directory).
- Tat RViz tu dong neu can khoi dong khong GUI:
  GPSROBOT_RVIZ=0 bash ~/GPSRobot_Project/launch/gpsrobot.sh start

IV. PORT TU NHAN DIEN THEO VI TRI USB DA XAC NHAN:
  ESP32    : 8-1  (hom nay ttyUSB1)
  HWT905   : 3-1  (hom nay ttyUSB0)
  UM980    : 3-2  (hom nay ttyUSB2)
Ten ttyUSB co the thay doi. ESP32 va UM980 duoc nhan dien tu USB location.
HWT905 node hien tai dang khoa /dev/ttyUSB0: neu IMU khong phai ttyUSB0,
launch se TU CHOI chay thay vi doc nham thiet bi; can sua node IMU.
Neu doi vi tri cam vat ly, can thay doi GPSROBOT_ESP_LOCATION /
GPSROBOT_IMU_LOCATION / GPSROBOT_GPS_LOCATION cho dung, KHONG tu doan.

V. CAC NODE DUOC KHOI DONG:
- ESP32 USB Serial Bridge (enable_motors=false)
- IMU HWT905 ROS
- GPS UM980 NMEA ROS
- Wheel Odometry
- IMU Gyro relay cho EKF
- EKF local (odom->base_link TF)
- GPS Path Planner V3 (origin ENU da luu)
- GPS telemetry Firebase cho dien thoai
- Firebase REAL waypoint receiver (chi nhan; khong START)
- GPS ENU pose preview (covariance gia dinh 10m)
- EKF global preview (khong phat map->odom)
- TF map -> map_visualization_only (chi cho RViz)
- RViz GUI

CANH BAO: GPS hien SINGLE, chua RTK FIX, covariance GPS x/y la gia dinh,
Yaw tuyet doi va anten offset chua hieu chuan, map->odom chua hoan chinh.
KHONG dung he thong nay de ra lenh xe tu hanh.

DA KIEM TRA: cu phap Python/Bash va doi chieu danh sach file/node/topic
voi nhung file da tao va ket qua terminal duoc cung cap.
CHUA CHAY THUC TE tren may Ubuntu ROS 2 cua ban.
