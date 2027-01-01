ROS2 ALIGN V1 — CHI KIEM THU, KHONG DIEU KHIEN DONG CO.
python3 install_align.py
cd ~/GPSRobot_Project/navigation/real
python3 test_align.py
python3 rpp_align_preview.py --self-test
Test thu hai can path_geometry.py va speed_plan.py trong navigation/gpsrobot_system_rpp_v2 (khong co trong ZIP nguon da gui). Khong can ROS hay cam bien de chay 2 test.
Node ROS2 tuy chon doc processed_path va global_preview, chi publish /gpsrobot/diagnostics/align_candidate. Chua xac minh GPS/IMU freshness doc lap, heading tuyet doi, cua gap, ROS runtime. Khong remap sang cmd_vel hay ket noi dong co.
