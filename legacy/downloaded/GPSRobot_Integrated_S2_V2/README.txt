GPSRobot Integrated S2 V2 — gói tích hợp mã nguồn, chưa xác nhận AUTO trên xe.

Giữ nguyên ManualGate từ S2 (đã so AST), bốn mức tốc độ, WebRTC,
GPS V4, IMU V2, camera AI và toàn bộ PI/LOAD ASSIST trong firmware.
Không sửa/ghi đè chương trình cũ. Firmware ESP32 S2 hiện tại vẫn chạy MANUAL.
Bản firmware GPSRobot_S2_DUAL_V2.ino bổ sung ARM_AUTO/A= với giới hạn riêng
0.15 m/s, 0.35 rad/s; ARM/V= giữ nguyên. CHƯA biên dịch Arduino hoặc nạp.
Bridge nhận cả firmware cũ và mới; firmware cũ không nhận AUTO.

Dừng launcher cũ và giữ nguồn động cơ OFF.
Giải nén vào Downloads, cd GPSRobot_Integrated_S2_V2,
bash start_integrated.sh 4, nhập MANUAL khi được hỏi.
Stage 4 giữ giới hạn tay đã có: 1.0 m/s, 1.2 rad/s; không tự chạy ở tốc độ tối đa.
Trong hệ thống chung, MANUAL cần video và trạng thái ESP32 còn mới,
nhả nút rồi nhấn lại sau khi chuyển chế độ. Chỉ vận hành có người đứng cạnh
ngắt nguồn và khu vực thử nghiệm khép kín, không thử trên đường công cộng.

AUTO: đã có đường truyền mã nguồn từ Local Planner/RPP qua arbiter,
bridge riêng và lệnh A= trên firmware. Mặc định KHÓA, không tự chạy.
Không chỉnh tay auto_authorization.json để bỏ qua kiểm tra. Cần hiệu chuẩn
camera đã lắp, xác minh hướng IMU, hành lang phù hợp và khả năng dừng
độc lập, kiểm tra firmware mới và các điều kiện an toàn trước khi cấp quyền.
Cầu GPS dùng tọa độ raw; V4 relative vẫn trên App. Không bảo đảm sai số
định vị động hoặc nhận diện làn. RPP cũ chưa hỗ trợ tuyến góc gấp.
Không có kết nối nút AUTO LIVE trên APK hiện tại; lựa chọn mode nội bộ ROS
2 mới là giao diện phát triển. Chế độ nhận tuyến normal-route giữ như cũ;
preview-route tùy chọn cần bản vá App trước đó để gửi tuyến.
Bản này không tự nạp firmware, không thay APK, không bật AUTO thực tế.

Kiểm tra tại nơi tạo gói: Python compileall, Bash -n, 4 stage và bài thử
logic giới hạn AUTO, lệnh quá cũ, fallback, nhả nút/rearm; so AST ManualGate.
Chưa chạy ROS2 trực tiếp, chưa kiểm thử giao thức USB, chưa biên dịch firmware,
chưa kiểm tra trên robot.
