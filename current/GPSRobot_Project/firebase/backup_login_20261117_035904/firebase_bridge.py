#!/usr/bin/env python3
"""GPSRobot SIM: read-only ROS 2 -> Firebase telemetry, no motor commands."""
import getpass
import json
import math
import threading
import time
import urllib.parse
import urllib.request
import urllib.error

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String

DATABASE = 'https://gpsrobot-bccf2-default-rtdb.asia-southeast1.firebasedatabase.app'

def request(url, method='GET', data=None, form=False):
    body = None if data is None else (urllib.parse.urlencode(data).encode() if form else json.dumps(data, allow_nan=False).encode())
    req = urllib.request.Request(url, data=body, method=method, headers={'Content-Type': 'application/x-www-form-urlencoded' if form else 'application/json'})
    with urllib.request.urlopen(req, timeout=5) as response:
        return json.load(response)

class Firebase:
    def __init__(self, key, email, password):
        self.key = urllib.parse.quote(key, safe='')
        result = request('https://identitytoolkit.googleapis.com/v1/accounts:signInWithPassword?key=' + self.key, 'POST', {'email': email, 'password': password, 'returnSecureToken': True})
        self.token = result['idToken']
        self.refresh = result['refreshToken']
        self.expires = time.monotonic() + int(result['expiresIn']) - 60
    def put(self, path, data):
        if time.monotonic() >= self.expires:
            result = request('https://securetoken.googleapis.com/v1/token?key=' + self.key, 'POST', {'grant_type':'refresh_token', 'refresh_token':self.refresh}, form=True)
            self.token = result['id_token']
            self.refresh = result['refresh_token']
            self.expires = time.monotonic() + int(result['expires_in']) - 60
        return request(DATABASE + '/' + path + '.json?' + urllib.parse.urlencode({'auth':self.token}), 'PUT', data)

class Bridge(Node):
    def __init__(self, firebase):
        super().__init__('gpsrobot_firebase_telemetry')
        self.firebase = firebase
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.fix = None
        self.fix_time = 0.0
        self.nav = 'UNKNOWN'
        self.nav_time = 0.0
        self.create_subscription(NavSatFix, '/gpsrobot/sim/fix', self.on_fix, qos_profile_sensor_data)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/gpsrobot/nav/status', self.on_status, qos)
        self.worker = threading.Thread(target=self.upload, daemon=True)
        self.worker.start()
    def on_fix(self, msg):
        valid = msg.status.status >= 0 and math.isfinite(msg.latitude) and math.isfinite(msg.longitude) and -90 <= msg.latitude <= 90 and -180 <= msg.longitude <= 180
        with self.lock:
            self.fix = {'latitude':msg.latitude, 'longitude':msg.longitude} if valid else None
            self.fix_time = time.monotonic()
    def on_status(self, msg):
        with self.lock:
            self.nav = msg.data
            self.nav_time = time.monotonic()
    def upload(self):
        last_log = 0.0
        while not self.stop_event.is_set():
            now = time.monotonic()
            with self.lock:
                fix = self.fix if now - self.fix_time <= 3 else None
                nav = self.nav if now - self.nav_time <= 3 else 'UNKNOWN'
            data = {'mode':'SIMULATION', 'online':True, 'gps_valid':fix is not None, 'position':fix, 'navigation_status':nav, 'updated_at':{'.sv':'timestamp'}}
            try:
                self.firebase.put('robot/telemetry', data)
                if now - last_log >= 5:
                    self.get_logger().info('FIREBASE OK | GPS=' + ('OK' if fix else 'WAITING') + ' | NAV=' + nav)
                    last_log = now
            except Exception as exc:
                self.get_logger().warning('Firebase upload failed: ' + type(exc).__name__)
            self.stop_event.wait(1.0)
        try:
            self.firebase.put('robot/telemetry', {'mode':'SIMULATION','online':False,'gps_valid':False,'navigation_status':'UNKNOWN','updated_at':{'.sv':'timestamp'}})
        except Exception:
            pass
    def close(self):
        self.stop_event.set()
        self.worker.join(timeout=12)

def main():
    key = input('Nhap API Key: ').strip()
    email = input('Nhap email laptop: ').strip()
    password = getpass.getpass('Nhap mat khau: ')
    try:
        firebase = Firebase(key, email, password)
    except urllib.error.HTTPError as exc:
        print('Dang nhap that bai, HTTP', exc.code)
        return
    except Exception as exc:
        print('Dang nhap that bai:', type(exc).__name__)
        return
    del password
    print('[OK] FIREBASE LOGIN - SIM TELEMETRY ONLY')
    rclpy.init()
    node = Bridge(firebase)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
