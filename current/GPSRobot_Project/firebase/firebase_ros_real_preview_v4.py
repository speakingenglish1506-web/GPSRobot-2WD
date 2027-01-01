from firebase_credentials import load_firebase_credentials
#!/usr/bin/env python3
"""GPSRobot Jazzy/Gazebo-only Firebase command bridge.

Default: STOP and WAYPOINTS only. START is always rejected unless --enable-start.
This is NOT a physical safety controller or emergency-stop mechanism.
Do not run alongside firebase_ros_stop.py or firebase_command_monitor.py.
"""
import argparse
import getpass
import time
import urllib.error

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Bool, Float64MultiArray, String
from nav_msgs.msg import Path as RosPath

from firebase_command_monitor import Firebase, validate

COMMAND_PATH = 'robot/command'
RESULT_PATH = 'robot/real_preview_result_v4'


class CommandNode(Node):
    def __init__(self):
        super().__init__('gpsrobot_firebase_real_preview_v4')
        self.route_pub = self.create_publisher(
            Float64MultiArray,
            '/gpsrobot/nav/waypoints', 10)
        self.started_here = False

    def pump(self, seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def stop(self):
        msg = Float64MultiArray()
        msg.data = []
        self.route_pub.publish(msg)
        return 'PREVIEW_ROUTE_CLEARED'

    def waypoints(self, points):
        if self.route_pub.get_subscription_count() != 1:
            return 'REJECTED_SUBSCRIBER_COUNT'
        msg = Float64MultiArray()
        msg.data = [float(p) for p in points]
        self.route_pub.publish(msg)
        return 'ROUTE_SENT_REAL_PREVIEW'

    def start(self):
        return 'REJECTED_REAL_MOTOR_DISABLED'


def main():
    parser = argparse.ArgumentParser(description='Gazebo-only Firebase ROS2 commands')
    parser.add_argument('--enable-start', action='store_true',
                        help='Allow START only after a route was processed in this session')
    args = parser.parse_args()
    print('GPSROBOT REAL PREVIEW | MOTOR DISABLED | START=' + ('ENABLED' if args.enable_start else 'DISABLED'))
    key, email, password = load_firebase_credentials()
    try:
        fb = Firebase(key, email, password)
        initial = fb.get(COMMAND_PATH)
    except Exception as exc:
        print('[LOI] Dang nhap / doc lenh:', type(exc).__name__)
        return
    finally:
        del password
    seen = initial.get('id') if isinstance(initial, dict) else None
    print('[OK] Bo qua lenh cu; theo doi lenh moi')
    rclpy.init()
    node = CommandNode()
    last_ok = time.monotonic()
    try:
        while rclpy.ok():
            node.pump(0.1)
            try:
                cmd = fb.get(COMMAND_PATH)
                last_ok = time.monotonic()
            except (urllib.error.HTTPError, OSError, TimeoutError) as exc:
                print('[CANH BAO] Firebase khong truy cap duoc:', type(exc).__name__, flush=True)
                if True:
                    print('[AN TOAN] Mat ket noi -> gui STOP vao ROS 2', flush=True)
                    node.stop()
                node.pump(1.0)
                continue
            if not isinstance(cmd, dict) or cmd.get('id') == seen:
                node.pump(0.4)
                continue
            seen = cmd.get('id')
            check = validate(cmd)
            action = cmd.get('action')
            if check != 'VALID':
                outcome = 'REJECTED_' + check
            elif action == 'STOP':
                outcome = node.stop()
            elif action == 'WAYPOINTS':
                outcome = node.waypoints(cmd['waypoints'])
            elif action == 'START':
                outcome = 'REJECTED_REAL_MOTOR_DISABLED'
            else:
                outcome = 'REJECTED_ACTION'
            print('LENH:', action, '|', check, '|', outcome, flush=True)
            try:
                fb.put(RESULT_PATH, {
                    'id': seen, 'action': action, 'validation': check,
                    'outcome': outcome,
                    'executed': False,
                    'updated_at': {'.sv': 'timestamp'},
                })
            except Exception as exc:
                print('[CANH BAO] Khong ghi duoc phan hoi:', type(exc).__name__, flush=True)
            node.pump(0.2)
    except KeyboardInterrupt:
        print('\nDa dung cau noi.')
    finally:
        if True:
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
