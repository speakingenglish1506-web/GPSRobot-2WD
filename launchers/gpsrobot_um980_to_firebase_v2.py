#!/usr/bin/env python3
"""GPSRobot REAL: publish fresh /gps/fix positions to Firebase RTDB.

No motor commands. Does not start/stop GNSS receiver.
Requires ROS 2 Jazzy, credentials already configured by GPSRobot project.
"""
import math
import time
import urllib.error

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
from firebase_ros_commands import Firebase, load_firebase_credentials
from firebase_command_monitor import http


class RealGpsFirebase(Node):
    def __init__(self):
        super().__init__('gpsrobot_real_gps_firebase')
        self.declare_parameter('gps_topic', '/gps/fix')
        self.declare_parameter('timeout_sec', 3.0)
        gps_topic = str(self.get_parameter('gps_topic').value)
        if 'sim' in gps_topic.lower():
            raise ValueError('A SIM topic cannot be used for REAL telemetry')
        self.timeout_sec = float(self.get_parameter('timeout_sec').value)
        if not 0.5 <= self.timeout_sec <= 30.0:
            raise ValueError('timeout_sec must be between 0.5 and 30 seconds')

        key, email, password = load_firebase_credentials()
        try:
            self.fb = Firebase(key, email, password)
        finally:
            del password

        self.latest_fix = None
        self.last_receive_at = None
        self.last_state = None
        self.last_log_at = 0.0
        self.next_attempt_at = 0.0
        self.retry_interval = 2.0
        self.create_subscription(NavSatFix, gps_topic, self.on_fix, 10)
        self.create_timer(1.0, self.tick)
        self.get_logger().info(f'REAL GPS Firebase bridge: {gps_topic}; NO motor control')

    def on_fix(self, msg):
        self.latest_fix = msg
        self.last_receive_at = time.monotonic()

    def make_payload(self):
        msg = self.latest_fix
        valid = (
            msg is not None
            and self.last_receive_at is not None
            and time.monotonic() - self.last_receive_at <= self.timeout_sec
            and msg.status.status >= NavSatStatus.STATUS_FIX
            and math.isfinite(msg.latitude)
            and math.isfinite(msg.longitude)
            and -90.0 <= msg.latitude <= 90.0
            and -180.0 <= msg.longitude <= 180.0
            and not (msg.latitude == 0.0 and msg.longitude == 0.0)
        )
        return {
            'mode': 'REAL',
            'online': True,
            'gps_valid': bool(valid),
            'position': (
                {'latitude': float(msg.latitude), 'longitude': float(msg.longitude)}
                if valid else None
            ),
            'updated_at': {'.sv': 'timestamp'},
        }

    def tick(self):
        now = time.monotonic()
        if now < self.next_attempt_at:
            return
        data = self.make_payload()
        try:
            # PATCH prevents deleting other fields (e.g., navigation_status)
            # used by the existing Android app. All these fields update atomically.
            http(self.fb.url('robot/telemetry'), 'PATCH', data)
        except urllib.error.HTTPError as exc:
            details = exc.read(600).decode('utf-8', errors='replace')
            self.get_logger().error(
                f'Firebase WRITE FAILED: HTTP {exc.code} {exc.reason}; response={details}'
            )
            self.next_attempt_at = now + self.retry_interval
            self.retry_interval = min(self.retry_interval * 2.0, 30.0)
            return
        except (OSError, TimeoutError, ValueError) as exc:
            self.get_logger().error(f'Firebase connection/write failed: {type(exc).__name__}: {exc}')
            self.next_attempt_at = now + self.retry_interval
            self.retry_interval = min(self.retry_interval * 2.0, 30.0)
            return
        self.retry_interval = 2.0
        self.next_attempt_at = now
        state = bool(data['gps_valid'])
        if state != self.last_state or now - self.last_log_at > 5.0:
            if state:
                pos = data['position']
                self.get_logger().info(
                    f'FIREBASE OK | REAL GPS lat={pos["latitude"]:.8f}, lon={pos["longitude"]:.8f}'
                )
            else:
                self.get_logger().warning('FIREBASE OK | GPS no fresh fix; position cleared')
            self.last_state = state
            self.last_log_at = now

    def close(self):
        # Best-effort offline status. A sudden power/network outage still requires
        # the Android client to check updated_at freshness.
        try:
            http(self.fb.url('robot/telemetry'), 'PATCH', {
                'mode': 'REAL', 'online': False, 'gps_valid': False,
                'position': None, 'updated_at': {'.sv': 'timestamp'},
            })
        except Exception:
            pass


def main():
    rclpy.init()
    node = None
    try:
        node = RealGpsFirebase()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
