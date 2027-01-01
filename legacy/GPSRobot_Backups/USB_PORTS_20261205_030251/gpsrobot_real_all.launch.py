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
USB_LOCATIONS = {
    'ESP32': os.environ.get('GPSROBOT_ESP_LOCATION', '8-1'),
    'IMU': os.environ.get('GPSROBOT_IMU_LOCATION', '3-1'),
    'GPS': os.environ.get('GPSROBOT_GPS_LOCATION', '3-2'),
}

NEEDED_FILES = [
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
    try:
        from serial.tools import list_ports
    except ImportError as exc:
        raise RuntimeError('Thieu pyserial trong Python dang chay ROS 2.') from exc

    by_location = {}
    for port in list_ports.comports():
        if port.location and port.device.startswith(('/dev/ttyUSB', '/dev/ttyACM')):
            by_location[port.location] = port.device
    result = {}
    for device_name, location in USB_LOCATIONS.items():
        if location not in by_location:
            raise RuntimeError(
                f'Khong tim thay {device_name} tai vi tri USB {location}. '
                f'Cong da nhan: {by_location}. Khong tu doan ttyUSB.'
            )
        result[device_name] = by_location[location]
    if len(set(result.values())) != 3:
        raise RuntimeError(f'USB khong doc lap: {result}')
    # Current HWT905 node has a fixed '/dev/ttyUSB0' instead of ROS 'port' parameter.
    # Refuse to run with a different port rather than silently read the wrong device.
    if result['IMU'] != '/dev/ttyUSB0':
        raise RuntimeError(
            f'IMU hien tai o {result["IMU"]}, nhung node HWT905 cu dang khoa /dev/ttyUSB0. '
            'Khong khoi dong de tranh doc nham cong. Can cap nhat node IMU truoc.'
        )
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
    _check_settings()
    _check_old_nodes()
    ports = _get_ports()

    rviz_file = HOME / '.rviz2' / 'GPSRobot_REAL.rviz'
    enable_rviz = os.environ.get('GPSROBOT_RVIZ', '1') != '0'

    # No nodes publishing motion commands, no SIM, no auto START.
    actions = [
        LogInfo(msg='GPSRobot REAL | ONE LAUNCH | DISPLAY / MONITOR ONLY'),
        LogInfo(msg=f'ESP32={ports["ESP32"]} | IMU={ports["IMU"]} | GPS={ports["GPS"]}'),
        LogInfo(msg='BENCH MOTORS=' + os.environ.get('GPSROBOT_BENCH_MOTORS', '0') + '; Global EKF TF disabled.'),
        _python('esp32-serial', ESP32, [
            '-p', f'port:={ports["ESP32"]}', '-p', 'enable_motors:=' + ('true' if os.environ.get('GPSROBOT_BENCH_MOTORS') == '1' else 'false')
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
    if enable_rviz:
        if not rviz_file.is_file():
            raise RuntimeError(f'Khong tim thay config RViz: {rviz_file}')
        actions.append(Node(package='rviz2', executable='rviz2',
                            name='rviz', output='log',
                            arguments=['-d', str(rviz_file)]))
    return actions


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_build)])
