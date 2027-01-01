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
RESULT_PATH = 'robot/ros_command_result'


class CommandNode(Node):
    def __init__(self):
        super().__init__('gpsrobot_firebase_commands_sim')
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.start_pub = self.create_publisher(Bool, '/gpsrobot/nav/start', qos)
        self.route_pub = self.create_publisher(Float64MultiArray, '/gpsrobot/nav/waypoints', qos)
        self.create_subscription(String, '/gpsrobot/nav/status', self.on_status, status_qos)
        self.create_subscription(RosPath, '/gpsrobot/nav/processed_path', self.on_plan, qos)
        self.status = 'UNKNOWN'
        self.status_at = 0.0
        self.plan_at = 0.0
        self.route_ready = False
        self.started_here = False

    def on_status(self, msg):
        self.status = msg.data
        self.status_at = time.monotonic()

    def on_plan(self, msg):
        if len(msg.poses) >= 2:
            self.plan_at = time.monotonic()

    def pump(self, seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=min(0.1, max(0.0, end-time.monotonic())))

    def stop(self):
        if self.start_pub.get_subscription_count() < 1:
            self.route_ready = False
            self.started_here = False
            return 'NO_ROS_SUBSCRIBER'
        sent_at = time.monotonic()
        m = Bool(); m.data = False
        for _ in range(3):
            self.start_pub.publish(m)
            self.pump(0.15)
        self.route_ready = False
        self.started_here = False
        until = time.monotonic() + 2.0
        while time.monotonic() < until:
            self.pump(0.1)
            if self.status_at > sent_at and self.status == 'STOPPED':
                return 'STOPPED_CONFIRMED'
        return 'STOP_SENT_STATUS_UNCONFIRMED'

    def waypoints(self, points):
        if self.route_pub.get_subscription_count() < 1:
            return 'NO_ROS_SUBSCRIBER'
        # A newly delivered route forces the controller to STOP. Never preserve
        # authorization for an older route.
        self.route_ready = False
        self.started_here = False
        sent_at = time.monotonic()
        m = Float64MultiArray(); m.data = [float(p) for p in points]
        self.route_pub.publish(m)
        # The RPP V2 node emits /processed_path only for a valid path.
        # This is evidence of route processing, not a cryptographic ACK.
        until = time.monotonic() + 3.0
        while time.monotonic() < until:
            self.pump(0.1)
            if self.status_at > sent_at and self.status.startswith('ERROR:'):
                return 'ROUTE_REJECTED_' + self.status.replace(' ', '_')
            if (self.plan_at > sent_at and self.status_at > sent_at
                    and self.status == 'STOPPED'):
                self.route_ready = True
                return 'ROUTE_PROCESSED_SIM'
        return 'ROUTE_NOT_CONFIRMED'

    def start(self):
        if not self.route_ready:
            return 'REJECTED_NO_CONFIRMED_ROUTE_THIS_SESSION'
        if self.start_pub.get_subscription_count() < 1:
            return 'NO_ROS_SUBSCRIBER'
        if self.status != 'STOPPED' or time.monotonic() - self.status_at > 2.0:
            return 'REJECTED_STATUS_NOT_READY'
        sent_at = time.monotonic()
        m = Bool(); m.data = True
        self.start_pub.publish(m)
        until = time.monotonic() + 2.0
        while time.monotonic() < until:
            self.pump(0.1)
            if self.status_at > sent_at:
                if self.status == 'RUNNING':
                    self.started_here = True
                    self.route_ready = False  # Require a new route for a subsequent START
                    return 'RUNNING_CONFIRMED_SIM'
                if self.status.startswith('ERROR:'):
                    return 'START_REJECTED_' + self.status.replace(' ', '_')
        # A missed acknowledgement cannot be treated as a safe running state.
        # Try to stop even if Firebase is still accessible.
        stop_result = self.stop()
        return 'START_UNCONFIRMED_' + stop_result


def main():
    parser = argparse.ArgumentParser(description='Gazebo-only Firebase ROS2 commands')
    parser.add_argument('--enable-start', action='store_true',
                        help='Allow START only after a route was processed in this session')
    args = parser.parse_args()
    print('GPSROBOT SIM | STOP + WAYPOINTS | START=' + ('ENABLED' if args.enable_start else 'DISABLED'))
    key = input('Nhap API Key: ').strip()
    email = input('Nhap email laptop: ').strip()
    password = getpass.getpass('Nhap mat khau: ')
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
                if node.started_here:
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
                outcome = node.start() if args.enable_start else 'REJECTED_START_DISABLED'
            else:
                outcome = 'REJECTED_ACTION'
            print('LENH:', action, '|', check, '|', outcome, flush=True)
            try:
                fb.put(RESULT_PATH, {
                    'id': seen, 'action': action, 'validation': check,
                    'outcome': outcome,
                    'executed': outcome in ('STOPPED_CONFIRMED', 'ROUTE_PROCESSED_SIM', 'RUNNING_CONFIRMED_SIM'),
                    'updated_at': {'.sv': 'timestamp'},
                })
            except Exception as exc:
                print('[CANH BAO] Khong ghi duoc phan hoi:', type(exc).__name__, flush=True)
            node.pump(0.2)
    except KeyboardInterrupt:
        print('\nDa dung cau noi.')
    finally:
        if node.started_here:
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
