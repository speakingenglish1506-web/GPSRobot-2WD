#!/usr/bin/env python3
"""GPSRobot SIM: monitor Firebase commands; DOES NOT publish ROS motion commands.

Designed as a safe first integration test alongside firebase_bridge.py.
Expected /robot/command JSON:
 {"id":"unique-string", "action":"STOP"|"START"|"WAYPOINTS", "created_at": <Firebase server timestamp in ms>, "waypoints":[lat,lon,...]}
"""
import getpass
import json
import math
import time
import urllib.error
import urllib.parse
import urllib.request

DATABASE = 'https://gpsrobot-bccf2-default-rtdb.asia-southeast1.firebasedatabase.app'
MAX_AGE_MS = 15000


def http(url, method='GET', data=None, form=False):
    content = None if data is None else (urllib.parse.urlencode(data).encode('utf-8') if form else json.dumps(data, allow_nan=False).encode('utf-8'))
    req = urllib.request.Request(url, data=content, method=method,
        headers={'Content-Type': 'application/x-www-form-urlencoded' if form else 'application/json'})
    with urllib.request.urlopen(req, timeout=8) as response:
        return json.load(response)


class Firebase:
    def __init__(self, key, email, password):
        self.key = urllib.parse.quote(key, safe='')
        result = http('https://identitytoolkit.googleapis.com/v1/accounts:signInWithPassword?key=' + self.key,
                      'POST', {'email': email, 'password': password, 'returnSecureToken': True})
        self.token = result['idToken']
        self.refresh = result['refreshToken']
        self.expires = time.monotonic() + max(30, int(result['expiresIn']) - 60)

    def url(self, path):
        if time.monotonic() >= self.expires:
            result = http('https://securetoken.googleapis.com/v1/token?key=' + self.key,
                          'POST', {'grant_type':'refresh_token', 'refresh_token':self.refresh}, form=True)
            self.token = result['id_token']
            self.refresh = result['refresh_token']
            self.expires = time.monotonic() + max(30, int(result['expires_in']) - 60)
        return DATABASE + '/' + path + '.json?' + urllib.parse.urlencode({'auth':self.token})

    def get(self, path):
        return http(self.url(path))

    def put(self, path, value):
        return http(self.url(path), 'PUT', value)


def validate(cmd):
    if not isinstance(cmd, dict):
        return 'NO_COMMAND'
    ident = cmd.get('id')
    if not isinstance(ident, str) or not (1 <= len(ident) <= 100):
        return 'INVALID_ID'
    if cmd.get('action') not in ('STOP', 'START', 'WAYPOINTS'):
        return 'INVALID_ACTION'
    when = cmd.get('created_at')
    if type(when) not in (int, float) or not math.isfinite(when):
        return 'MISSING_TIMESTAMP'
    age = int(time.time() * 1000) - when
    if age < -3000 or age > MAX_AGE_MS:
        return 'STALE_OR_FUTURE_COMMAND'
    if cmd['action'] == 'WAYPOINTS':
        points = cmd.get('waypoints')
        if (not isinstance(points, list) or not 4 <= len(points) <= 2000
                or len(points) % 2 or any(type(v) not in (int, float) or not math.isfinite(v) for v in points)):
            return 'INVALID_WAYPOINTS'
        if any(not (-90 <= lat <= 90 and -180 <= lon <= 180)
               for lat,lon in zip(points[::2], points[1::2])):
            return 'INVALID_COORDINATES'
    return 'VALID'


def main():
    print('CHI KIEM TRA LENH - KHONG DIEU KHIEN ROBOT')
    key = input('Nhap API Key: ').strip()
    email = input('Nhap email laptop: ').strip()
    password = getpass.getpass('Nhap mat khau: ')
    try:
        fb = Firebase(key, email, password)
    except Exception as e:
        print('Dang nhap that bai:', type(e).__name__)
        return
    del password
    print('[OK] Da dang nhap Firebase')
    try:
        initial = fb.get('robot/command')
        seen = initial.get('id') if isinstance(initial, dict) else None
        print('[OK] Bo qua lenh cu, bat dau theo doi lenh moi')
        while True:
            try:
                cmd = fb.get('robot/command')
                if isinstance(cmd, dict) and cmd.get('id') != seen:
                    seen = cmd.get('id')
                    result = validate(cmd)
                    action = cmd.get('action')
                    print('LENH:', action, '|', result, '| CHUA GUI VAO ROS 2', flush=True)
                    # Only test acknowledgement; no ROS command published.
                    fb.put('robot/monitor_result', {
                        'id': seen, 'action': action, 'validation': result,
                        'executed': False, 'updated_at': {'.sv': 'timestamp'}
                    })
                time.sleep(1)
            except urllib.error.HTTPError as e:
                print('Loi Firebase HTTP:', e.code)
                time.sleep(3)
            except (TimeoutError, OSError) as e:
                print('Loi ket noi:', type(e).__name__)
                time.sleep(3)
    except KeyboardInterrupt:
        print('\nDa dung theo doi.')


if __name__ == '__main__':
    main()
