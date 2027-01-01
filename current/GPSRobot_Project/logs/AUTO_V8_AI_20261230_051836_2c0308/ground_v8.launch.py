#!/usr/bin/env python3
"""Isolated, supervised manual-only test. IMU heading PD. No GPS, EKF, RPP or Firebase."""
import os
import stat
import subprocess
import sys
from pathlib import Path
from launch import LaunchDescription
from launch.actions import ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown


# Fixed, shared staged limits; fail closed if launch does not select a valid stage.
SPEED_STAGE = os.environ.get('GPSROBOT_SPEED_STAGE', '1')
STAGE_LIMITS = {'1': (25, 60), '2': (50, 80), '3': (75, 100), '4': (100, 120)}
if SPEED_STAGE not in STAGE_LIMITS:
    raise RuntimeError('Invalid speed stage')
V_LIMIT, W_LIMIT = STAGE_LIMITS[SPEED_STAGE]

HOME = Path.home()
ROOT = HOME / 'GPSRobot_Project'
VISION = ROOT / 'vision'
BRIDGE = HOME / 'GPSRobot_ESP32/ros2_bridge/gpsrobot_serial_bridge_speed_s2.py'
PYTHON = ROOT / '.venv_webrtc/bin/python'


def build(context, *args, **kwargs):
    if os.environ.get('GPSROBOT_MANUAL_GROUND') != '1':
        raise RuntimeError('Use gpsrobot.sh manual-ground or manual-ground-live')
    if any(os.environ.get(k) == '1' for k in ('GPSROBOT_MANUAL_STAND_TEST', 'GPSROBOT_BENCH_MOTORS', 'GPSROBOT_HEADING_STAND_TEST')):
        raise RuntimeError('Conflicting motor modes')
    live = os.environ.get('GPSROBOT_MANUAL_GROUND_LIVE') == '1'
    for path in (BRIDGE, PYTHON, VISION/'gpsrobot_camera_node.py', VISION/'gpsrobot_manual_mode_manager_speed_s2.py', VISION/'gpsrobot_webrtc_server_speed_s2.py'):
        if not path.is_file():
            raise RuntimeError(f'Missing {path}')
    for port in ('/dev/gpsrobot_esp32', '/dev/gpsrobot_camera'):
        if not os.path.exists(port) or not stat.S_ISCHR(os.stat(port).st_mode) or not os.access(port, os.R_OK | os.W_OK):
            raise RuntimeError(f'Missing or inaccessible device: {port}')
    result = subprocess.run(['ros2','node','list'], capture_output=True, text=True, timeout=12, check=True)
    nodes = [n.strip() for n in result.stdout.splitlines()]
    imu_node = '/gpsrobot_imu_ros_bridge'

    if nodes.count(imu_node) != 1:
        raise RuntimeError('Exactly one IMU Bridge required')

    old = [
        n for n in nodes
        if (n.startswith('/gpsrobot') or n == '/rviz')
        and n != imu_node
    ]
    if old:
        raise RuntimeError('Stop old GPSRobot nodes first: '+', '.join(old))
    ip = subprocess.check_output(['tailscale','ip','-4'], text=True, timeout=5).strip().splitlines()
    if not ip or ip[0] != '100.93.33.100':
        raise RuntimeError('Expected saved Tailscale IP 100.93.33.100; check connection before starting')
    def process(name, file, interpreter=sys.executable, extra=()):
        return ExecuteProcess(cmd=[str(interpreter), '-u', str(file), *extra], name=name, output='log')
    camera = process('camera-c920', VISION/'gpsrobot_camera_node.py')
    manager = process('manual-mode-manager', '/home/nguyendang/Bản tải về/GPSRobot_V8_AI_GNSS_FALLBACK.py', extra=['--child-v8','manager'])
    bridge = process('esp32-serial', '/home/nguyendang/Bản tải về/GPSRobot_V8_AI_GNSS_FALLBACK.py', extra=['--child-v8','bridge','--ros-args','-p','port:=/dev/gpsrobot_esp32','-p','enable_motors:='+str(live).lower(),'-p','manual_stand:='+str(live).lower()])
    video = process('webrtc-manual', '/home/nguyendang/Bản tải về/GPSRobot_V8_AI_GNSS_FALLBACK.py', PYTHON, ['--child-v8','video'])
    processes = [camera, manager, bridge, video]
    handlers = [RegisterEventHandler(OnProcessExit(target_action=p, on_exit=[EmitEvent(event=Shutdown(reason='Ground process exited: '+name))])) for p,name in zip(processes, ['camera','manager','bridge','WebRTC'])]
    return [LogInfo(msg='MANUAL GROUND '+('LIVE' if live else 'DRY')+f' | V8 supervised | no motion on boot | SPEED S2 stage {SPEED_STAGE} max {V_LIMIT/100:.2f} m/s | {W_LIMIT/100:.2f} rad/s | GPS not required | IMU PD enabled'), *handlers, *processes]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=build)])
