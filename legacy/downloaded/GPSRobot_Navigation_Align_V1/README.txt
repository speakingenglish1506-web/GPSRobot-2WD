NAVIGATION ALIGN V1 — bổ sung vào Android Navigation V4
Chỉ hiển thị trong XEM THỬ GPS V4 + IMU V2. Không gửi START, WAYPOINTS hoặc lệnh động cơ mới.
Thuật toán: chiếu vị trí lên tuyến OSRM, chọn điểm nhìn trước 5 m, tính phương vị đến điểm đó và góc quay ngắn nhất. Góc dương: phải; âm: trái. Ngưỡng hướng xem thử 5°. Xa tuyến >15 m hoặc có nhiều đoạn gần nhau: không đề xuất góc quay. Nếu nguồn vị trí đổi giữa GPS và điện thoại: xác nhận lại tuyến. Không sử dụng vị trí điện thoại hoặc hướng IMU chưa kiểm chứng cho AUTO.
Vị trí điện thoại kế thừa cơ chế lấy last-known của V4, có thể là vị trí lưu gần nhất, không bảo đảm cập nhật liên tục. Dùng để thử tại chỗ. Hướng IMU là ước lượng; không phải Bắc địa lý đã kiểm chứng. Thuật toán chiếu phẳng cục bộ, chưa dùng cho hành trình dài/đường giao phức tạp thực tế.
Cài: python3 install_align_v1.py; cd ~/AndroidStudioProjects/GPSRobot && ./gradlew assembleDebug. Gửi APK qua Zalo. Giữ run_preview_v3.py đang chạy.
Kiểm thử lõi: kotlinc patch/NavigationAlign.kt tests/AlignTest.kt -include-runtime -d /tmp/align.jar && java -jar /tmp/align.jar
Android APK chưa được build trong môi trường tạo gói.
