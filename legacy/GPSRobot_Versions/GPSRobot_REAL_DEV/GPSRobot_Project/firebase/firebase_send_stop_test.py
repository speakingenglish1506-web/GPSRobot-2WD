#!/usr/bin/env python3
"""Send a test-only STOP command to Firebase RTDB. Does not issue ROS commands."""
import getpass
import urllib.error
import sys
import uuid
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from firebase_command_monitor import Firebase


def main():
    print('THU GUI STOP LEN FIREBASE - KHONG DIEU KHIEN ROBOT')
    key = input('Nhap API Key: ').strip()
    email = input('Nhap email laptop: ').strip()
    password = getpass.getpass('Nhap mat khau: ')
    try:
        fb = Firebase(key, email, password)
        command_id = str(uuid.uuid4())
        command = {
            'id': command_id,
            'action': 'STOP',
            'created_at': {'.sv': 'timestamp'},
        }
        fb.put('robot/command', command)
        print('[OK] Da gui lenh STOP thu nghiem')
        print('Ma lenh:', command_id)
        print('Kiem tra Terminal theo doi va robot/monitor_result tren Firebase.')
    except urllib.error.HTTPError as exc:
        print('[LOI] HTTP:', exc.code)
        print('CHI TIET FIREBASE:', exc.read().decode('utf-8', errors='replace')[:1000])
    except Exception as exc:
        print('[LOI] Khong gui duoc:', type(exc).__name__, str(exc)[:160])
        raise SystemExit(1)


if __name__ == '__main__':
    main()
