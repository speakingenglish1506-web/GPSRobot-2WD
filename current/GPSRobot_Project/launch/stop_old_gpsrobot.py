#!/usr/bin/env python3
"""Explicit one-time shutdown of only known GPSRobot legacy processes.

No sudo, no broad pkill, no modifications to source, ROS config or ENU origin.
Leaves unrelated processes and RViz window alone.
"""

import os
import signal
import time
from pathlib import Path

SCRIPT_NAMES = {
    'gpsrobot_serial_bridge.py',
    'gpsrobot_hwt905_ros.py',
    'gpsrobot_um980_nmea_ros.py',
    'gpsrobot_wheel_odom_real.py',
    'gpsrobot_path_planner_real_v2.py',
    'gpsrobot_path_planner_real_v3.py',
    'gpsrobot_um980_to_firebase_v2.py',
    'gpsrobot_firebase_waypoints_real.py',
    'gpsrobot_imu_gyro_for_ekf.py',
    'gpsrobot_gps_pose_preview.py',
}
WRAPPER_NAMES = {'start_gps_enu_v3.sh', 'start_ekf_local.sh', 'start_global_preview.sh'}
EKF_NODES = ('gpsrobot_ekf_local', 'gpsrobot_ekf_global_preview')


def matches(argv):
    for arg in argv:
        if Path(arg).name in SCRIPT_NAMES | WRAPPER_NAMES:
            return True
    if 'ekf_node' in ' '.join(argv) and any(
        '__node:=' + node in arg for node in EKF_NODES for arg in argv
    ):
        return True
    if any('static_transform_publisher' in arg for arg in argv) and \
            any(arg == 'map_visualization_only' for arg in argv):
        return True
    return False


def find_old():
    found = []
    for directory in Path('/proc').iterdir():
        if not directory.name.isdecimal():
            continue
        pid = int(directory.name)
        if pid in (os.getpid(), os.getppid()):
            continue
        try:
            if directory.stat().st_uid != os.getuid():
                continue
            argv = (directory / 'cmdline').read_bytes().decode(errors='replace').strip('\0').split('\0')
            if argv and matches(argv):
                found.append((pid, argv))
        except (PermissionError, ProcessLookupError, FileNotFoundError, OSError):
            continue
    return sorted(found)


def alive(pid):
    try:
        os.kill(pid, 0)
        state = (Path('/proc') / str(pid) / 'stat').read_text().split(') ', 1)[1].split()[0]
        return state != 'Z'
    except (OSError, ValueError, IndexError):
        return False


def main():
    found = find_old()
    if not found:
        print('Khong thay cac tien trinh GPSRobot cu can dung.')
        return
    print('Chi dung cac tien trinh GPSRobot cu (cung user):')
    for pid, argv in found:
        print(f'  PID {pid}: {" ".join(argv)[:170]}')

    for pid, _ in found:
        try:
            os.kill(pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    cutoff = time.monotonic() + 3.0
    while time.monotonic() < cutoff and any(alive(pid) for pid, _ in found):
        time.sleep(0.15)

    # Escalation applies ONLY to processes selected explicitly above.
    survivors = [(pid, argv) for pid, argv in found if alive(pid)]
    for pid, _ in survivors:
        try:
            os.kill(pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
    time.sleep(0.5)
    survivors = [(pid, argv) for pid, argv in found if alive(pid)]
    if survivors:
        print('Con tien trinh can dung thu cong:', [pid for pid, _ in survivors])
    else:
        print('Da dung cac tien trinh GPSRobot cu. Dong RViz cu neu con mo.')


if __name__ == '__main__':
    main()
