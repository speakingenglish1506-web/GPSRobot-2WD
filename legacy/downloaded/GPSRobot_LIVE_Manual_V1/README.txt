GPSRobot LIVE Manual V1 — MANUAL thực tế, AUTO vẫn khóa.
Không phải bản tự hành hoàn chỉnh. Chỉ thử ở sân kín, tốc độ thấp,
có người đứng cạnh ngắt nguồn động cơ, không có người/xe qua lại.
Khi khởi động, tắt nguồn động cơ và kê bánh. Sau khi xem video trực
tiếp và xác nhận trạng thái STOP, thử MANUAL khi kê bánh trước.
Không flash ESP32. Giữ firmware S2, PI và LOAD ASSIST, GPS V4, IMU V2,
AI, EKF, Firebase, camera patch. Không chỉnh sửa các file cũ.

Cài: giải nén vào Downloads; dừng launcher cũ bằng Ctrl+C;
cd GPSRobot_LIVE_Manual_V1; bash start_live.sh; gõ MANUAL.
Chế độ mặc định MANUAL. Camera WebRTC dùng ảnh gốc. Hướng dẫn App:
mở tab Camera, START VIDEO, dùng nút giữ-để-chạy. Cần người đứng cạnh.
Ctrl+C hoặc nút STOP/nhả nút dừng yêu cầu chạy; ngắt nguồn vật lý
là phương án dừng khẩn cấp độc lập. AUTO không được cấp lệnh động cơ.
Không dùng các script giả lập GPS loss trong phiên LIVE.

Tuỳ chọn cập nhật hiển thị App: python3 patch_android_status.py
rồi build APK như trước. App cũ vẫn dùng được chức năng Camera/
WebRTC, nhưng không nhận được trạng thái live mới. Bản vá Android
giữ phần mũi tên, fallback; chỉ sửa hiển thị trạng thái. Không có
APK đã biên dịch kèm theo. AUTO trên phiên LIVE chỉ là trạng thái
chẩn đoán; khi mất GPS có thể chuyển MANUAL, không tự tiếp tục AUTO.
Không có nút điều khiển AUTO LIVE từ App trong bản này.

Phạm vi xác minh: đã đối chiếu S2 firmware và bridge, kiểm tra cú
pháp Python/Bash, test logic độc lập và marker Android trên bản sao.
Chưa chạy ROS 2, chưa build APK, chưa thử phần cứng. Không đảm bảo
dừng vật lý theo thời gian cố định. Giới hạn stage 1: 0.25 m/s,
0.6 rad/s. Firmware watchdog 400 ms. Bridge watchdog 250 ms.

AUTO còn thiếu:
- Firmware S2 và bridge đều cấm v,w khác 0 đồng thời.
- Camera chưa đo homography và chiều rộng hành lang thực.
- GPS V4 lọc tĩnh không chứng minh độ chính xác động/tuyệt đối;
  cầu HTTP hiện dùng raw GPS để tránh giữ vị trí khi di chuyển.
- Hướng tuyệt đối IMU chưa được xác minh sau khi lắp.
- RPP preview hiện từ chối tuyến có góc gấp, chưa xử lý chọn làn
  giao thông, tránh vật cản chủ động và quay vào nhánh ở ngã tư.
- Cần kiểm chứng dừng vật lý, nguồn lệnh duy nhất và điều khiển
  đường cong trước khi cấp quyền AUTO.

ROS 2 discovery chỉ LOCALHOST; WebRTC/Tailscale/Firebase vẫn dùng
mạng riêng. Nếu launcher dừng do camera/USB, không tự khởi động
lại chuyển động. Dừng và cắt nguồn động cơ trước khi xử lý lỗi.
