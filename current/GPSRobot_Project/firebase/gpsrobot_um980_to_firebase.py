#!/usr/bin/env python3
"""GPSRobot REAL: forward a verified real GNSS NavSatFix topic to Firebase.

Does not publish velocity commands or control motors. Do not subscribe to SIM topics.
"""
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus

from firebase_ros_commands import Firebase, load_firebase_credentials


class RealGpsFirebase(Node):
    def __init__(self):
        super().__init__('gpsrobot_real_gps_firebase')
        self.declare_parameter('gps_topic', '/gps/fix')
        topic = self.get_parameter('gps_topic').value
        if 'sim' in topic.lower():
            raise ValueError('Refusing to subscribe to a simulation GPS topic')

        key, email, password = load_firebase_credentials()
        self.firebase = Firebase(key, email, password)
        del password

        self.last_fix = None
        self.last_received = None
        self.last_written_valid = None
        self.create_subscription(NavSatFix, topic, self.on_fix, 10)
        self.create_timer(1.0, self.update_firebase)
        self.get_logger().info(f'Reading REAL GPS topic {topic}; motors are not controlled')

    def on_fix(self, msg):
        self.last_fix = msg
        self.last_received = time.monotonic()

    def update_firebase(self):
        fix = self.last_fix
        valid = (
            fix is not None
            and self.last_received is not None
            and time.monotonic() - self.last_received <= 3.0
            and fix.status.status >= NavSatStatus.STATUS_FIX
            and math.isfinite(fix.latitude)
            and math.isfinite(fix.longitude)
            and -90.0 <= fix.latitude <= 90.0
            and -180.0 <= fix.longitude <= 180.0
            and not (fix.latitude == 0.0 and fix.longitude == 0.0)
        )
        try:
            if valid:
                lat, lon = float(fix.latitude), float(fix.longitude)
                self.firebase.put('robot/telemetry/position', {
                    'latitude': lat,
                    'longitude': lon,
                })
                self.firebase.put('robot/telemetry/gps_valid', True)
                self.firebase.put('robot/telemetry/updated_at', {'.sv': 'timestamp'})
                self.last_written_valid = True
                self.get_logger().info(f'Real GPS -> Firebase: lat={lat:.7f}, lon={lon:.7f}')
            elif self.last_written_valid is not False:
                self.firebase.put('robot/telemetry/gps_valid', False)
                self.firebase.put('robot/telemetry/position', None)
                self.firebase.put('robot/telemetry/updated_at', {'.sv': 'timestamp'})
                self.last_written_valid = False
                self.get_logger().warning('No fresh valid real GNSS fix; position hidden')
        except Exception as exc:
            self.get_logger().error(f'Firebase update failed: {type(exc).__name__}')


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
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
