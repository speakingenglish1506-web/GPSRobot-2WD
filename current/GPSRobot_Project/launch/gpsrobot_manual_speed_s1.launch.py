#!/usr/bin/env python3
"""Isolated, supervised manual-only test. No GPS, IMU, EKF, RPP or Firebase."""
import os
import stat
import subprocess
import sys
from pathlib import Path
from launch import LaunchDescription
from launch.actions import ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown

HOME = Path.home()
ROOT = HOME / 'GPSRobot_Project'
VISION = ROOT / 'vision'
BRIDGE = HOME / 'GPSRobot_ESP32/ros2_bridge/gpsrobot_serial_bridge_speed_s1.py'
PYTHON = ROOT / '.venv_webrtc/bin/python'


def build(context, *args, **kwargs):
    if os.environ.get('GPSROBOT_MANUAL_GROUND') != '1':
        raise RuntimeError('Use gpsrobot.sh manual-ground or manual-ground-live')
    if any(os.environ.get(k) == '1' for k in ('GPSROBOT_MANUAL_STAND_TEST', 'GPSROBOT_BENCH_MOTORS', 'GPSROBOT_HEADING_STAND_TEST')):
        raise RuntimeError('Conflicting motor modes')
    live = os.environ.get('GPSROBOT_MANUAL_GROUND_LIVE') == '1'
    for path in (BRIDGE, PYTHON, VISION/'gpsrobot_camera_node.py', VISION/'gpsrobot_manual_mode_manager_speed_s1.py', VISION/'gpsrobot_webrtc_server_speed_s1.py'):
        if not path.is_file():
            raise RuntimeError(f'Missing {path}')
    for port in ('/dev/gpsrobot_esp32', '/dev/gpsrobot_camera'):
        if not os.path.exists(port) or not stat.S_ISCHR(os.stat(port).st_mode) or not os.access(port, os.R_OK | os.W_OK):
            raise RuntimeError(f'Missing or inaccessible device: {port}')
    result = subprocess.run(['ros2','node','list'], capture_output=True, text=True, timeout=12, check=True)
    old = [n for n in result.stdout.splitlines() if n.strip().startswith('/gpsrobot') or n.strip() == '/rviz']
    if old:
        raise RuntimeError('Stop old GPSRobot nodes first: '+', '.join(old))
    ip = subprocess.check_output(['tailscale','ip','-4'], text=True, timeout=5).strip().splitlines()
    if not ip or ip[0] != '100.93.33.100':
        raise RuntimeError('Expected saved Tailscale IP 100.93.33.100; check connection before starting')
    def process(name, file, interpreter=sys.executable, extra=()):
        return ExecuteProcess(cmd=[str(interpreter), '-u', str(file), *extra], name=name, output='log')
    camera = process('camera-c920', VISION/'gpsrobot_camera_node.py')
    manager = process('manual-mode-manager', VISION/'gpsrobot_manual_mode_manager_speed_s1.py')
    bridge = process('esp32-serial', BRIDGE, extra=['--ros-args','-p','port:=/dev/gpsrobot_esp32','-p','enable_motors:='+str(live).lower(),'-p','manual_stand:='+str(live).lower()])
    video = process('webrtc-manual', VISION/'gpsrobot_webrtc_server_speed_s1.py', PYTHON)
    processes = [camera, manager, bridge, video]
    handlers = [RegisterEventHandler(OnProcessExit(target_action=p, on_exit=[EmitEvent(event=Shutdown(reason='Ground process exited: '+name))])) for p,name in zip(processes, ['camera','manager','bridge','WebRTC'])]
    return [LogInfo(msg='MANUAL GROUND '+('LIVE' if live else 'DRY')+' | AUTO isolated | SPEED S1 max 0.25 m/s | 0.40 rad/s | GPS/IMU not required'), *handlers, *processes]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=build)])
