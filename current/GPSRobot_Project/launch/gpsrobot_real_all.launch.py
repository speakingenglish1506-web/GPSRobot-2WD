#!/usr/bin/env python3
"""GPSRobot REAL Jazzy - one launch, observation-only, no motor commands.

Uses exactly the previously working sensor/bridge/estimator scripts.
All processes are children of a single ROS 2 launch session.
"""

import os
import re
import subprocess
import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import ExecuteProcess, LogInfo, OpaqueFunction
from launch_ros.actions import Node


HOME = Path.home()
PROJECT = HOME / 'GPSRobot_Project'
LOC = PROJECT / 'localization'
FIREBASE = PROJECT / 'firebase'
SENSORS = PROJECT / 'sensors'
ESP32 = HOME / 'GPSRobot_ESP32' / 'ros2_bridge' / 'gpsrobot_serial_bridge.py'

# These values refer to the *physical USB socket paths* confirmed in this session.
# Linux ttyUSB numbers are detected at launch and may change after unplug/reboot.
USB_PORTS = {
    'ESP32': '/dev/gpsrobot_esp32',
    'IMU': '/dev/gpsrobot_imu',
    'GPS': '/dev/gpsrobot_gps',
}

NEEDED_FILES = [
    PROJECT / 'vision/gpsrobot_camera_node.py',
    ESP32,
    SENSORS / 'gpsrobot_hwt905_ros.py',
    SENSORS / 'gpsrobot_wheel_odom_real.py',
    FIREBASE / 'gpsrobot_um980_nmea_ros.py',
    FIREBASE / 'gpsrobot_path_planner_real_v3.py',
    FIREBASE / 'gpsrobot_um980_to_firebase_v2.py',
    FIREBASE / 'gpsrobot_firebase_waypoints_real.py',
    FIREBASE / 'firebase_ros_commands.py',
    FIREBASE / 'firebase_command_monitor.py',
    LOC / 'gpsrobot_imu_gyro_for_ekf.py',
    LOC / 'gpsrobot_gps_pose_preview.py',
    LOC / 'ekf_local.yaml',
    LOC / 'ekf_global_preview.yaml',
]

EXPECTED_NODES = {
    '/gpsrobot_camera_node',
    '/gpsrobot_webrtc_server',
    '/gpsrobot_manual_mode_manager',
    '/gpsrobot_serial_bridge',
    '/gpsrobot_hwt905_real',
    '/gpsrobot_wheel_odom_real',
    '/gpsrobot_um980_nmea_real',
    '/gpsrobot_path_planner_real',
    '/gpsrobot_real_gps_firebase',
    '/gpsrobot_firebase_waypoints_real',
    '/gpsrobot_gyro_for_ekf',
    '/gpsrobot_ekf_local',
    '/gpsrobot_gps_pose_preview',
    '/gpsrobot_ekf_global_preview',
}


def _get_ports():
    import stat

    result = dict(USB_PORTS)
    resolved = []

    for name, port in result.items():
        if not os.path.exists(port):
            raise RuntimeError(f'Thieu cong {name}: {port}')

        if not stat.S_ISCHR(os.stat(port).st_mode):
            raise RuntimeError(f'Cong khong hop le: {port}')

        if not os.access(port, os.R_OK | os.W_OK):
            raise RuntimeError(f'Khong co quyen truy cap: {port}')

        resolved.append(os.path.realpath(port))

    if len(set(resolved)) != len(result):
        raise RuntimeError(f'Phat hien trung cong USB: {result}')

    return result


def _check_old_nodes():
    try:
        check = subprocess.run(
            ['ros2', 'node', 'list'], capture_output=True, text=True,
            timeout=12, check=False
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise RuntimeError('Khong kiem tra duoc ROS node dang chay; dung de tranh chay trung.') from exc
    if check.returncode != 0:
        raise RuntimeError('ros2 node list that bai: ' + check.stderr[-600:])
    current = set(check.stdout.splitlines())
    occupied = sorted(EXPECTED_NODES & current)
    if occupied:
        raise RuntimeError(
            'CAC NODE CU VAN DANG CHAY: ' + ', '.join(occupied)
            + '. Nhấn Ctrl+C tai cac Terminal cu de dung, roi chay lai.'
        )
    if os.environ.get('GPSROBOT_RVIZ', '1') != '0' and '/rviz' in current:
        raise RuntimeError('RViz cu dang chay: dong cua so RViz cu truoc khi dung launch moi.')


def _check_settings():
    missing = [str(path) for path in NEEDED_FILES if not path.is_file()]
    if missing:
        raise RuntimeError('Thieu file, khong khoi dong he thong: ' + ', '.join(missing))

    local_conf = (LOC / 'ekf_local.yaml').read_text(encoding='utf-8')
    global_conf = (LOC / 'ekf_global_preview.yaml').read_text(encoding='utf-8')
    if not re.search(r'^\s*publish_tf:\s*true\b', local_conf, re.M | re.I):
        raise RuntimeError('EKF local phai co publish_tf: true (odom -> base_link).')
    if not re.search(r'^\s*publish_tf:\s*false\b', global_conf, re.M | re.I):
        raise RuntimeError('Global PREVIEW phai co publish_tf: false (chua phat map -> odom).')
    try:
        pkg = subprocess.run(['ros2', 'pkg', 'prefix', 'robot_localization'],
                             capture_output=True, text=True, timeout=10)
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise RuntimeError('Khong the kiem tra goi robot_localization.') from exc
    if pkg.returncode != 0:
        raise RuntimeError('Khong tim thay goi robot_localization tren ROS 2 Jazzy.')


def _python(label, file_path, ros_args=None):
    cmd = [sys.executable, '-u', str(file_path)]
    if ros_args:
        cmd += ['--ros-args'] + list(ros_args)
    return ExecuteProcess(cmd=cmd, name=label, output='log')


def _build(context, *args, **kwargs):
    manual_integration = os.environ.get('GPSROBOT_MANUAL_INTEGRATION') == '1'
    manual_stand = os.environ.get('GPSROBOT_MANUAL_STAND_TEST') == '1'
    if manual_stand and not manual_integration:
        raise RuntimeError('MANUAL STAND requires manual integration')
    if manual_integration and (os.environ.get('GPSROBOT_BENCH_MOTORS') == '1' or os.environ.get('GPSROBOT_HEADING_STAND_TEST') == '1'):
        raise RuntimeError('MANUAL INTEGRATION is DRY ONLY; conflicting motor flags')
    if manual_integration:
        for path in (PROJECT / 'vision/gpsrobot_manual_mode_manager.py',
                     PROJECT / 'vision/gpsrobot_webrtc_server.py',
                     PROJECT / '.venv_webrtc/bin/python'):
            if not path.is_file():
                raise RuntimeError(f'Missing manual integration file: {path}')
    _check_settings()
    _check_old_nodes()
    ports = _get_ports()

    rviz_file = HOME / '.rviz2' / 'GPSRobot_REAL.rviz'
    enable_rviz = os.environ.get('GPSROBOT_RVIZ', '1') != '0'

    # No nodes publishing motion commands, no SIM, no auto START.
    actions = [
        _python('camera-c920', PROJECT / 'vision/gpsrobot_camera_node.py'),
        LogInfo(msg='GPSRobot REAL | ONE LAUNCH | DISPLAY / MONITOR ONLY'),
        LogInfo(msg=f'ESP32={ports["ESP32"]} | IMU={ports["IMU"]} | GPS={ports["GPS"]}'),
        LogInfo(msg='BENCH MOTORS=' + os.environ.get('GPSROBOT_BENCH_MOTORS', '0') + '; Global EKF TF disabled.'),
        _python('esp32-serial', ESP32, [
            '-p', f'port:={ports["ESP32"]}', '-p', 'enable_motors:=' + ('true' if manual_stand or os.environ.get('GPSROBOT_BENCH_MOTORS') == '1' else 'false'),
            '-p', 'manual_stand:=' + ('true' if manual_stand else 'false')
        ]),
        _python('hwt905-imu', SENSORS / 'gpsrobot_hwt905_ros.py'),
        _python('gps-um980', FIREBASE / 'gpsrobot_um980_nmea_ros.py', [
            '-p', f'port:={ports["GPS"]}',
        ]),
        _python('wheel-odom', SENSORS / 'gpsrobot_wheel_odom_real.py'),
        _python('gyro-relay', LOC / 'gpsrobot_imu_gyro_for_ekf.py'),
        Node(package='robot_localization', executable='ekf_node',
             name='gpsrobot_ekf_local', output='log',
             parameters=[str(LOC / 'ekf_local.yaml')],
             remappings=[('/odometry/filtered', '/gpsrobot/localization/odometry')]),
        _python('path-planner-v3', FIREBASE / 'gpsrobot_path_planner_real_v3.py'),
        _python('gps-firebase-telemetry', FIREBASE / 'gpsrobot_um980_to_firebase_v2.py'),
        _python('firebase-real-waypoints', FIREBASE / 'gpsrobot_firebase_bench_dry.py'),
        _python('gps-pose-preview', LOC / 'gpsrobot_gps_pose_preview.py'),
        Node(package='robot_localization', executable='ekf_node',
             name='gpsrobot_ekf_global_preview', output='log',
             parameters=[str(LOC / 'ekf_global_preview.yaml')],
             remappings=[('/odometry/filtered', '/gpsrobot/localization/global_preview')]),
        # Temporary 'map' root only for RViz; NOT map->odom or localization TF.
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='gpsrobot_map_visualization_anchor', output='log',
             arguments=['--x', '0', '--y', '0', '--z', '0',
                        '--roll', '0', '--pitch', '0', '--yaw', '0',
                        '--frame-id', 'map',
                        '--child-frame-id', 'map_visualization_only']),
    ]
    if manual_integration:
        actions.extend([
            LogInfo(msg=('MANUAL STAND LIVE | AUTO isolated | KEEP WHEELS OFF GROUND' if manual_stand else 'MANUAL INTEGRATION DRY | AUTO bench isolated | motors disabled')),
            _python('manual-mode-manager', PROJECT / 'vision/gpsrobot_manual_mode_manager.py'),
            ExecuteProcess(cmd=[str(PROJECT / '.venv_webrtc/bin/python'), '-u',
                                str(PROJECT / 'vision/gpsrobot_webrtc_server.py')],
                           name='webrtc-manual', output='log'),
        ])
    if enable_rviz:
        if not rviz_file.is_file():
            raise RuntimeError(f'Khong tim thay config RViz: {rviz_file}')
        actions.append(Node(package='rviz2', executable='rviz2',
                            name='rviz', output='log',
                            arguments=['-d', str(rviz_file)]))
    return actions


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_build)])
