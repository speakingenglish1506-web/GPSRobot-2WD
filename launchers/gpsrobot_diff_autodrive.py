#!/usr/bin/env python3
"""Kiem tra/tai khoi phuc duong dan tu waypoint GPS -> Pure Pursuit -> Diff Drive.
Chi dieu khien Gazebo: tu tao mot tuyen 2 m theo huong robot hien tai,
GUI Android co the quan sat GPS neu da ket noi. Phat STOP khi thoat.
"""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Bool, Float64MultiArray, String
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistStamped


class AutoDrive(Node):
    def __init__(self):
        super().__init__('gpsrobot_diff_autodrive_test')
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        self.waypoint_pub = self.create_publisher(
            Float64MultiArray, '/gpsrobot/nav/waypoints', qos)
        self.start_pub = self.create_publisher(Bool, '/gpsrobot/nav/start', qos)
        self.create_subscription(NavSatFix, '/gpsrobot/sim/fix', self.on_fix, qos)
        self.create_subscription(Odometry, '/diff_drive_controller/odom', self.on_odom, qos)
        self.create_subscription(String, '/gpsrobot/nav/status', self.on_status, qos)
        self.create_subscription(TwistStamped, '/diff_drive_controller/cmd_vel', self.on_cmd, qos)
        self.fix = None
        self.pose = None
        self.latest_status = 'CHUA CO PHAN HOI'
        self.moved = 0.0
        self.initial_pose = None
        self.reported_status = None
        self.cmd_count = 0
        self.last_cmd = (0.0, 0.0)

    def on_fix(self, msg):
        if msg.status.status >= 0 and math.isfinite(msg.latitude) and math.isfinite(msg.longitude):
            self.fix = (msg.latitude, msg.longitude)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        yaw = math.atan2(2 * (o.w * o.z + o.x * o.y),
                         1 - 2 * (o.y * o.y + o.z * o.z))
        self.pose = (p.x, p.y, yaw)
        if self.initial_pose:
            self.moved = math.hypot(p.x - self.initial_pose[0],
                                    p.y - self.initial_pose[1])

    def on_cmd(self, msg):
        self.cmd_count += 1
        self.last_cmd = (msg.twist.linear.x, msg.twist.angular.z)

    def on_status(self, msg):
        self.latest_status = msg.data
        if msg.data != self.reported_status:
            self.reported_status = msg.data
            print('PURE PURSUIT:', msg.data, flush=True)

    def send_start(self, value):
        msg = Bool()
        msg.data = value
        self.start_pub.publish(msg)

    def send_waypoints(self, points):
        msg = Float64MultiArray()
        msg.data = points
        self.waypoint_pub.publish(msg)


def spin_for(node, seconds):
    until = time.monotonic() + seconds
    while rclpy.ok() and time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=0.1)


def main():
    parser = argparse.ArgumentParser(description='GPSRobot Diff: auto route ngan trong Gazebo')
    parser.add_argument('--meters', type=float, default=2.0,
                        help='Khoang cach tuyen, 0.5-3.0 m (mac dinh 2)')
    parser.add_argument('--timeout', type=float, default=25.0,
                        help='Gioi han chay, 5-45 giay (mac dinh 25)')
    args = parser.parse_args()
    if not 0.5 <= args.meters <= 3.0 or not 5 <= args.timeout <= 45:
        parser.error('Chi su dung --meters 0.5-3.0 va --timeout 5-45')

    rclpy.init()
    node = AutoDrive()
    result = 'CHUA CHAY'
    try:
        print('Dang doi GPS + odometry (toi da 12 giay)...', flush=True)
        deadline = time.monotonic() + 12
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.fix is not None and node.pose is not None:
                break
        if node.fix is None or node.pose is None:
            print('KHONG THE CHAY: thieu /gpsrobot/sim/fix hoac /diff_drive_controller/odom')
            return 2
        if node.waypoint_pub.get_subscription_count() < 1 or node.start_pub.get_subscription_count() < 1:
            print('KHONG THE CHAY: Pure Pursuit chua subscribe /gpsrobot/nav/waypoints hoac /gpsrobot/nav/start')
            return 3

        lat, lon = node.fix
        x, y, yaw = node.pose
        node.initial_pose = (x, y)
        # The GPS simulator maps Gazebo odom X=east, Y=north (spawnYaw=0).
        north_m = args.meters * math.sin(yaw)
        east_m = args.meters * math.cos(yaw)
        dlat = north_m / 111132.0
        dlon = east_m / (111320.0 * math.cos(math.radians(lat)))
        points = [lat, lon,
                  lat + dlat / 2, lon + dlon / 2,
                  lat + dlat, lon + dlon]
        print('GPS dau:', lat, lon)
        print('Yaw odom (rad):', round(yaw, 3))
        print('GPS dich:', round(lat + dlat, 8), round(lon + dlon, 8))
        print('Gui STOP -> WAYPOINTS -> START tu ROS 2 (bo qua Android)...', flush=True)
        node.send_start(False)
        spin_for(node, 0.5)
        node.send_waypoints(points)
        spin_for(node, 0.8)
        node.send_start(True)
        print('Da phat START; quan sat Gazebo va vet di chuyen tren dien thoai.', flush=True)

        start_time = time.monotonic()
        last_report = 0
        while rclpy.ok() and time.monotonic() - start_time < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.15)
            elapsed = time.monotonic() - start_time
            if elapsed - last_report > 2:
                print(f'{elapsed:.0f}s | odom: {node.moved:.2f} m | lenh cmd_vel: {node.cmd_count} | status: {node.latest_status}', flush=True)
                last_report = elapsed
            if node.latest_status == 'ARRIVED':
                result = 'DA TOI DICH'
                break
            if node.latest_status.startswith('ERROR:'):
                result = 'PURE PURSUIT BAO LOI: ' + node.latest_status
                break
            if elapsed > 8 and node.moved < 0.05:
                result = 'XE KHONG DI CHUYEN: xem log Pure Pursuit/Gazebo'
                break
        else:
            result = 'HET THOI GIAN'

        if node.moved < 0.05 and node.cmd_count == 0:
            print('PHAN VUNG LOI: Pure Pursuit chua phat /diff_drive_controller/cmd_vel', flush=True)
        elif node.moved < 0.05 and node.cmd_count > 0:
            print('PHAN VUNG LOI: co cmd_vel nhung odom khong dich chuyen; kiem tra controller/Gazebo', flush=True)
        if node.moved >= 0.05:
            print(f'XAC NHAN XE DA DI CHUYEN: {node.moved:.2f} m (odom)', flush=True)
        print('KET QUA:', result, '| status:', node.latest_status, flush=True)
        return 0 if node.moved >= 0.05 else 4
    except KeyboardInterrupt:
        print('Da nhan Ctrl+C; gui STOP...', flush=True)
        return 130
    finally:
        try:
            for _ in range(3):
                node.send_start(False)
                spin_for(node, 0.15)
            node.destroy_node()
        finally:
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
