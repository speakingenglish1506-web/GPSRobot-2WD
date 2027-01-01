#!/usr/bin/env python3
"""Start GPS V4 + IMU V2 diagnostic HTTP endpoints and publish preview telemetry."""
import subprocess, sys, time, signal, socket
from pathlib import Path
from gpsrobot_sensor_preview_v3 import main
here=Path(__file__).resolve().parent

def main_run():
    # Fail before opening devices if another diagnostic server is running.
    for port in (8768,8771):
        with socket.socket() as s:
            if s.connect_ex(('127.0.0.1',port))==0:
                raise SystemExit(f'Port {port} đang dùng. Dừng chương trình GPS/IMU cũ bằng Ctrl+C trước.')
    # Verify the stable aliases are distinct. Same USB cannot be used by both.
    gps=Path('/dev/gpsrobot_gps')
    imu=Path('/dev/gpsrobot_imu')
    if not imu.exists():imu=Path('/dev/ttyUSB0')
    if not gps.exists() or not imu.exists() or gps.resolve()==imu.resolve():
        raise SystemExit('Không tìm thấy hai cổng GPS và IMU riêng biệt. Kiểm tra /dev/gpsrobot_gps và /dev/gpsrobot_imu.')
    jobs=[]
    try:
        jobs.append(subprocess.Popen([sys.executable,str(here/'gpsrobot_gnss_v4_live_map.py')]))
        jobs.append(subprocess.Popen([sys.executable,str(here/'gpsrobot_imu_heading_v2.py'),'--imu-port',str(imu)]))
        time.sleep(2)
        if any(p.poll() is not None for p in jobs):raise RuntimeError('GPS hoặc IMU không khởi động được. Xem lỗi ở trên.')
        main()
    except KeyboardInterrupt:pass
    finally:
        for p in jobs:
            if p.poll() is None:p.send_signal(signal.SIGINT)
        for p in jobs:
            try:p.wait(timeout=8)
            except subprocess.TimeoutExpired:p.terminate();p.wait(timeout=5)
if __name__=='__main__':main_run()
