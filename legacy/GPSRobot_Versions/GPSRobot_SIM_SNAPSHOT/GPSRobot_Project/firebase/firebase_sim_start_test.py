#!/usr/bin/env python3
"""Gazebo-only: send fresh route, await ROS acknowledgement, then START on explicit confirmation.
Requires firebase_ros_commands.py running with --enable-start.
Does not control physical hardware; use only in GPSRobot Gazebo simulation.
"""
import getpass
import time
import uuid
from firebase_command_monitor import Firebase

PATH = 'robot/command'
RESULT = 'robot/ros_command_result'
TELEMETRY = 'robot/telemetry'
ROUTE = [18.758828, 105.693563, 18.758828, 105.693573]


def command(fb, action, waypoints=None):
    ident = str(uuid.uuid4())
    payload = {'id': ident, 'action': action, 'created_at': {'.sv': 'timestamp'}}
    if waypoints is not None:
        payload['waypoints'] = waypoints
    fb.put(PATH, payload)
    print('[GUI]', action, ident, flush=True)
    return ident


def result(fb, ident, timeout=9):
    until = time.monotonic() + timeout
    while time.monotonic() < until:
        doc = fb.get(RESULT)
        if isinstance(doc, dict) and doc.get('id') == ident:
            outcome = doc.get('outcome', 'UNKNOWN')
            print('[PHAN HOI ROS]', outcome, 'executed=', doc.get('executed'), flush=True)
            return outcome
        time.sleep(0.5)
    print('[LOI] Khong co phan hoi moi cho ma lenh', ident)
    return None


def stop(fb):
    try:
        ident = command(fb, 'STOP')
        return result(fb, ident, timeout=8)
    except Exception as exc:
        print('[CANH BAO] Khong gui duoc STOP:', type(exc).__name__, str(exc)[:120])
        return None


def main():
    print('CHI THU TRONG GAZEBO - TUYEN KHOANG 1 MET - KHONG DUNG CHO XE THAT')
    key = input('Nhap API Key: ').strip()
    email = input('Nhap email laptop: ').strip()
    password = getpass.getpass('Nhap mat khau: ')
    fb = Firebase(key, email, password)
    del password
    moving = False
    try:
        telemetry = fb.get(TELEMETRY)
        if not isinstance(telemetry, dict) or telemetry.get('mode') != 'SIMULATION' or telemetry.get('gps_valid') is not True or telemetry.get('navigation_status') != 'STOPPED' or telemetry.get('online') is not True or not isinstance(telemetry.get('updated_at'), (int, float)) or abs(time.time()*1000 - telemetry['updated_at']) > 10000:
            print('[TU CHOI] Can SIMULATION, GPS hop le, STOPPED va du lieu moi trong 10 giay')
            return
        print('[OK] Telemetry:', telemetry.get('mode'), telemetry.get('navigation_status'))
        route_id = command(fb, 'WAYPOINTS', ROUTE)
        route_result = result(fb, route_id)
        if route_result != 'ROUTE_PROCESSED_SIM':
            print('[DUNG] Tuyen chua duoc xac nhan. Khong gui START.')
            return
        if input('Gazebo KHONG noi xe that. Nhap CHAY de thu START: ').strip() != 'CHAY':
            print('[HUY] Chua gui START.')
            return
        moving = True  # Any uncertain START must be followed by STOP on exit.
        start_id = command(fb, 'START')
        start_result = result(fb, start_id)
        if start_result != 'RUNNING_CONFIRMED_SIM':
            print('[CANH BAO] START chua duoc xac nhan. Gui STOP de phong ngua.')
            stop(fb)
            moving = False
            return
        print('[OK] ROS 2 xac nhan RUNNING. Theo doi ARRIVED (toi da 30 giay).')
        end = time.monotonic() + 30
        while time.monotonic() < end:
            status = fb.get(TELEMETRY)
            if isinstance(status, dict):
                s = status.get('navigation_status')
                if s == 'ARRIVED':
                    print('[OK] Robot bao ARRIVED.')
                    moving = False
                    return
                if s == 'STOPPED' or (isinstance(s, str) and s.startswith('ERROR:')):
                    print('[KET THUC] Trang thai:', s)
                    moving = False
                    return
            time.sleep(1)
        print('[GIOI HAN] Chua thay ARRIVED sau 30 giay, gui STOP.')
    finally:
        if moving:
            stop(fb)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\n[NGAT] Chuong trinh bi ngat. Neu robot dang chay, phai STOP tu Firebase/ROS 2.')
    except Exception as exc:
        print('[LOI]', type(exc).__name__, str(exc)[:250])
