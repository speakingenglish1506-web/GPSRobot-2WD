#!/usr/bin/env python3
"""GPSRobot Gazebo-only: deliver fresh Firebase STOP commands to ROS 2.

No START or WAYPOINTS command is published. This is a test bridge, not a
physical emergency-stop mechanism. Uses firebase_command_monitor.py for
Firebase authentication and command validation.
"""
import getpass
import time
import urllib.error

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

from firebase_command_monitor import Firebase, validate


class StopNode(Node):
    def __init__(self):
        super().__init__('gpsrobot_firebase_stop_only')
        self.publisher = self.create_publisher(Bool, '/gpsrobot/nav/start', 10)
        self.last_status = None
        self.status_received_at = 0.0
        self.create_subscription(String, '/gpsrobot/nav/status', self.on_status, 10)

    def on_status(self, msg):
        self.last_status = msg.data
        self.status_received_at = time.monotonic()

    def send_stop(self):
        # Avoid declaring a command delivered when the ROS controller is absent.
        if self.publisher.get_subscription_count() < 1:
            return 'NO_ROS_SUBSCRIBER'
        sent_at = time.monotonic()
        stop = Bool()
        stop.data = False
        # Repeated STOP is idempotent; it is *not* a hardware safety guarantee.
        for _ in range(3):
            self.publisher.publish(stop)
            rclpy.spin_once(self, timeout_sec=0.2)
        # Only a fresh status after dispatch is evidence of a STOPPED response.
        until = time.monotonic() + 2.0
        while time.monotonic() < until:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.status_received_at >= sent_at and self.last_status == 'STOPPED':
                return 'STOPPED_CONFIRMED'
        return 'STOP_SENT_STATUS_UNCONFIRMED'


def main():
    print('GPSROBOT SIM - CHI GUI STOP SANG ROS 2 (KHONG GUI START)', flush=True)
    key = input('Nhap API Key: ').strip()
    email = input('Nhap email laptop: ').strip()
    password = getpass.getpass('Nhap mat khau: ')
    try:
        fb = Firebase(key, email, password)
    except Exception as error:
        print('[LOI] Dang nhap Firebase:', type(error).__name__)
        return
    del password
    print('[OK] Dang nhap Firebase', flush=True)

    # Load a baseline BEFORE starting ROS command processing: never replay an
    # existing command when the bridge is launched/restarted.
    try:
        initial = fb.get('robot/command')
    except Exception as error:
        print('[LOI] Khong doc duoc lenh ban dau:', type(error).__name__)
        return
    seen = initial.get('id') if isinstance(initial, dict) else None

    rclpy.init()
    node = StopNode()
    print('[OK] Bo qua lenh cu. Dang cho lenh STOP moi...', flush=True)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            try:
                cmd = fb.get('robot/command')
                if not isinstance(cmd, dict) or cmd.get('id') == seen:
                    time.sleep(0.5)
                    continue
                seen = cmd.get('id')
                validation = validate(cmd)
                action = cmd.get('action')
                if validation != 'VALID':
                    outcome = 'REJECTED_' + validation
                elif action != 'STOP':
                    outcome = 'REJECTED_ONLY_STOP_ALLOWED'
                else:
                    outcome = node.send_stop()
                print('LENH:', action, '|', validation, '|', outcome, flush=True)
                fb.put('robot/ros_stop_result', {
                    'id': seen,
                    'action': action,
                    'validation': validation,
                    'outcome': outcome,
                    'executed': outcome == 'STOPPED_CONFIRMED',
                    'updated_at': {'.sv': 'timestamp'},
                })
            except urllib.error.HTTPError as error:
                print('[LOI] Firebase HTTP:', error.code, flush=True)
                time.sleep(2)
            except (TimeoutError, OSError) as error:
                print('[LOI] Mat ket noi:', type(error).__name__, flush=True)
                time.sleep(2)
    except KeyboardInterrupt:
        print('\nDa dung cau noi STOP.', flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
