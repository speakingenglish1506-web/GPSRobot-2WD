# GPSRobot - Robot tự hành GPS vi sai 2 bánh

## 1. Mục tiêu

Xây dựng robot tự hành ngoài trời sử dụng GPS,
IMU, encoder và ROS 2.

Người dùng chọn tuyến đường trên ứng dụng Android,
nhấn START một lần để robot tự di chuyển,
giảm tốc khi vào cua và dừng tại đích.

Camera AI hỗ trợ nhận diện đường và vật cản.
Định vị chính dựa trên GPS, IMU và encoder.

## 2. Phần cứng

- Robot dẫn động vi sai 2 bánh.
- ESP32-D0WD-V3.
- GNSS Unicore UM980, một anten.
- IMU HWT905-RS485.
- Hai động cơ có encoder.
- Camera Logitech C920.
- Laptop ASUS TUF A15.
- Đường kính bánh xe: 0.20 m.
- Khoảng cách hai bánh đo được: 0.395 m.
- Thông số wheel track từng thử nghiệm: 0.389 m.
- Encoder hiệu chỉnh thử nghiệm:
  - Left: 1052.01466 counts/rev.
  - Right: 1054.527934 counts/rev.

Các thông số động học cần được xác nhận lại
trước khi sử dụng cho điều khiển thực tế.

## 3. Nền tảng phần mềm

- Ubuntu 24.04.5 LTS.
- ROS 2 Jazzy.
- ROS_DOMAIN_ID=77.
- Python 3.
- Android Kotlin/Jetpack Compose.
- Firebase Realtime Database.
- Arduino ESP32.
- OpenCV, YOLO, WebRTC.
- robot_localization EKF.
- Regulated Pure Pursuit.

## 4. Cấu trúc repository

current/
    GPSRobot_Project/
    GPSRobot_ESP32/
    GPSRobot_AI/
    GPSRobot_Android_Navigation_V3/
    AndroidStudioProjects/

launchers/
    Các chương trình khởi chạy và bản vá V8.

legacy/
    Phiên bản cũ, mô phỏng 2WD và bản sao lưu.

diagnostics/
    Dữ liệu kiểm thử và hiệu chỉnh.

hardware/
    Cấu hình thiết bị và udev.

docs/
    Tài liệu kỹ thuật.

## 5. Kiến trúc hệ thống

Android App
    -> Firebase
    -> ROS 2 Navigation
    -> Regulated Pure Pursuit
    -> Velocity Controller
    -> Serial Bridge
    -> ESP32
    -> Motors

GNSS + IMU + Encoder
    -> EKF Localization
    -> Navigation

Camera
    -> AI Road/Obstacle Detection
    -> Navigation Assistance

## 6. Trạng thái phát triển

Đã có kết quả thử nghiệm:

- Giao tiếp ESP32 qua USB.
- Điều khiển MANUAL.
- Điều khiển tốc độ bánh xe S2.
- Đọc dữ liệu GPS, IMU và encoder.
- Wheel odometry.
- EKF Local.
- Truyền dữ liệu giữa Android và Firebase.
- Nhận tuyến đường từ ứng dụng.
- Camera và các mô hình AI.
- Kiểm thử nội bộ thuật toán RPP.
- Kiểm thử logic START một lần.

Chưa xác nhận hoàn thành:

- Định vị GPS chính xác và ổn định ngoài trời.
- Hội tụ PPP trên UM980.
- Đồng bộ hướng tuyệt đối với hệ ENU.
- EKF Global trong thực nghiệm.
- Đồng bộ vị trí bản đồ Android với GNSS.
- AUTO bám tuyến ngoài trời hoàn chỉnh.
- Dừng đích chính xác và an toàn.

## 7. Các vấn đề cần hỗ trợ

1. Giảm nhiễu và độ trôi vị trí GPS.
2. Kiểm tra chất lượng GNSS và cấu hình UM980.
3. Xác minh chuyển đổi WGS84 sang ENU.
4. Đồng bộ hướng IMU với hướng Bắc thật.
5. Hiệu chỉnh encoder và thông số động học.
6. Hoàn thiện EKF Local và EKF Global.
7. Sửa sai lệch vị trí trên bản đồ Android.
8. Hoàn thiện điều khiển AUTO bám waypoint.
9. Giảm tốc trước cua và dừng tại đích.
10. Tích hợp camera AI làm chức năng hỗ trợ.
11. Thống nhất các phiên bản thành ONE_LAUNCH.
12. Kiểm tra watchdog và cơ chế dừng an toàn.

## 8. Các chương trình cần xem xét

- gpsrobot_manual_speed_s2.sh
- gpsrobot_imu_heading_v2.py
- gpsrobot_imu_ros_bridge.py
- gpsrobot_wheel_odom_real.py
- GPSRobot_USB_V2.ino
- GPSRobot_V8.py
- GPSRobot_V8_AI.py
- GPSRobot_V8_ODOM_FIX.py
- GPSRobot_V8_PPP_PATCH.py
- GPSRobot_V8_AI_APP_ROUTE.py
- GPSRobot_MAP_FIX_V2.py

Repository chứa nhiều phiên bản lịch sử.
Cần xác định chính xác phiên bản đang sử dụng
trước khi chỉnh sửa hoặc chạy trên robot.

## 9. Thiết bị USB

- /dev/gpsrobot_esp32
- /dev/gpsrobot_gps
- /dev/gpsrobot_imu
- /dev/gpsrobot_camera

Ưu tiên sử dụng tên thiết bị udev ổn định,
không phụ thuộc số thứ tự ttyUSB.

## 10. Lưu ý

Thông tin xác thực Firebase và các khóa riêng
không được đưa lên repository.

Cần cấu hình lại thông tin xác thực tại máy
của người phát triển được cấp quyền.

Không chạy AUTO trên phần cứng khi chưa
kiểm tra cơ chế STOP, watchdog, giới hạn tốc độ
và chất lượng định vị.

Đây là dự án đang phát triển, chưa phải
hệ thống tự hành đã được nghiệm thu.
