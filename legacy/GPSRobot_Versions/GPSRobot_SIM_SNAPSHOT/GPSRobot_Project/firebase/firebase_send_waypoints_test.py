#!/usr/bin/env python3
"""Send a two-point TEST route to Firebase. Does not send START.

The route is about 1 metre east of the previously confirmed simulation
origin; use only with the unchanged GPSRobot Gazebo simulation origin.
"""
import getpass
import uuid
from firebase_command_monitor import Firebase

# Verified previously from /gpsrobot/sim/fix, not measured from a real robot.
TEST_ROUTE = [18.758828, 105.693563, 18.758828, 105.693573]


def main():
    print('CHI GUI TUYEN THU NGHIEM - KHONG GUI START')
    print('Tuyen SIM:', TEST_ROUTE)
    key = input('Nhap API Key: ').strip()
    email = input('Nhap email laptop: ').strip()
    password = getpass.getpass('Nhap mat khau: ')
    try:
        fb = Firebase(key, email, password)
        command_id = str(uuid.uuid4())
        fb.put('robot/command', {
            'id': command_id,
            'action': 'WAYPOINTS',
            'created_at': {'.sv': 'timestamp'},
            'waypoints': TEST_ROUTE,
        })
        print('[OK] Da gui WAYPOINTS; khong gui START')
        print('Ma lenh:', command_id)
        print('Xem robot/ros_command_result trong Firebase')
    except Exception as exc:
        print('[LOI]', type(exc).__name__, str(exc)[:200])
        raise SystemExit(1)


if __name__ == '__main__':
    main()
