GPSROBOT REAL - EKF NOI BO (ROS 2 JAZZY)

DA CO: node ESP32 -> /gpsrobot/real/esp32_status; node wheel odom -> /gpsrobot/real/wheel_odom;
node HWT905 -> /gpsrobot/sensors/imu/data.

1. Cai goi neu chua co:
   source /opt/ros/jazzy/setup.bash
   ros2 pkg prefix robot_localization
   Neu khong co: cai robot_localization phu hop voi ban Jazzy dang dung.
   (Lenh apt ros-jazzy-robot-localization chi dung khi may da co apt repository Jazzy phu hop.)

2. Tu Terminal dang ranh, giu cac node IMU, Wheel Odometry, Serial Bridge chay:
   bash ~/GPSRobot_Project/localization/start_ekf_local.sh

3. Xem ket qua tai Terminal ranh (hoac dung lai lenh echo cu):
   ros2 topic echo /gpsrobot/localization/odometry --once

Thiết kế:
- Input /gpsrobot/real/wheel_odom: chi lay linear.x (velocity), khong lay pose/yaw tu encoder,
  khong fuse angular.z encoder vi chua xac minh banh phai va tranh trung lap yaw rate.
- Input /gpsrobot/sensors/imu/data: relay sang /gpsrobot/real/imu_gyro_for_ekf voi
  angular_velocity.z, frame_id=base_link do truoc do da gan +X truoc +Y trai +Z len.
  Neu IMU khong thuc su can thang truc base_link, phai sua mapping/TF truoc khi su dung.
- Nguon gyro: orientation va acceleration khong duoc dung.
- IMU gyro z covariance tam 0.04 (rad/s)^2; Wheel twist covariance tam tu node cu.
- publish_tf=false: KHONG phat odom->base_link TF, tranh xung dot voi ROS mo phong/TF.
- Output local EKF: /gpsrobot/localization/odometry (frame odom, robot base_link).
- CHUA GPS: chua co fused position map ENU, chua co RTK FIX, no global EKF;
  KHONG DUOC DUNG de cho xe tu hanh thuc dia.
- Khi test thuc, can kiem tra encoder2 phai/nguoc, cps, diameter, track va timestamp,
  data age; 1 Hz STATE hien tai gioi han chat luong toc do encoder.
