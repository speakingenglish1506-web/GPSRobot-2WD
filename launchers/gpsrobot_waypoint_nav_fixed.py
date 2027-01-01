#!/usr/bin/env python3
"""GPS waypoint follower for a ROS 2 Ackermann simulation.

Inputs:
  /gpsrobot/sim/fix                sensor_msgs/NavSatFix
  /ackermann_steering_controller/odometry nav_msgs/Odometry
  /gpsrobot/nav/waypoints         std_msgs/Float64MultiArray (lat, lon, ...)
  /gpsrobot/nav/start             std_msgs/Bool
Output:
  /ackermann_steering_controller/reference geometry_msgs/TwistStamped

Assumes Gazebo odom +X points East, +Y points North, and yaw=0 points East.
This matches the existing sim GPS bridge's ENU mapping; verify before real use.
"""
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64MultiArray
from geometry_msgs.msg import TwistStamped

EARTH_RADIUS = 6378137.0


def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))


class WaypointNav(Node):
    def __init__(self):
        super().__init__('gpsrobot_waypoint_nav')
        self.declare_parameter('max_speed', 0.20)
        self.declare_parameter('max_yaw_rate', 0.25)
        self.declare_parameter('heading_gain', 1.0)
        self.declare_parameter('arrival_radius', 0.45)
        self.declare_parameter('sensor_timeout', 1.0)
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.max_yaw_rate = float(self.get_parameter('max_yaw_rate').value)
        self.heading_gain = float(self.get_parameter('heading_gain').value)
        self.arrival_radius = float(self.get_parameter('arrival_radius').value)
        self.sensor_timeout = float(self.get_parameter('sensor_timeout').value)
        if min(self.max_speed, self.max_yaw_rate, self.heading_gain,
               self.arrival_radius, self.sensor_timeout) <= 0:
            raise ValueError('Navigation parameters must be positive')
        self.gps = None
        self.yaw = None
        self.last_gps = None
        self.last_odom = None
        self.waypoints = []
        self.index = 0
        self.running = False
        self.log_counter = 0
        self.pub = self.create_publisher(TwistStamped, '/ackermann_steering_controller/reference', 10)
        self.create_subscription(NavSatFix, '/gpsrobot/sim/fix', self.on_gps, 10)
        self.create_subscription(Odometry, '/ackermann_steering_controller/odometry', self.on_odom, 10)
        self.create_subscription(Float64MultiArray, '/gpsrobot/nav/waypoints', self.on_waypoints, 10)
        self.create_subscription(Bool, '/gpsrobot/nav/start', self.on_start, 10)
        self.create_timer(0.1, self.control)
        self.get_logger().info('READY: waiting for GPS, odometry, waypoints and START')

    def on_gps(self, msg):
        if msg.status.status < NavSatStatus.STATUS_FIX:
            return
        if not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)):
            return
        if not (-90 <= msg.latitude <= 90 and -180 <= msg.longitude <= 180):
            return
        self.gps = (msg.latitude, msg.longitude)
        self.last_gps = time.monotonic()

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        if norm < 1e-8:
            return
        x, y, z, w = q.x/norm, q.y/norm, q.z/norm, q.w/norm
        self.yaw = math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
        self.last_odom = time.monotonic()

    def on_waypoints(self, msg):
        vals = list(msg.data)
        if len(vals) < 2 or len(vals) % 2:
            self.get_logger().error('Waypoint data must contain pairs of latitude, longitude')
            return
        points = list(zip(vals[::2], vals[1::2]))
        if any(not (math.isfinite(a) and math.isfinite(b) and -90 <= a <= 90 and -180 <= b <= 180)
               for a, b in points):
            self.get_logger().error('Invalid waypoint coordinates')
            return
        self.running = False
        self.send_command(0.0, 0.0)
        self.waypoints = points
        self.index = 0
        self.get_logger().info(f'Loaded {len(points)} waypoint(s); send START to move')

    def on_start(self, msg):
        if not msg.data:
            self.running = False
            self.send_command(0.0, 0.0)
            self.get_logger().info('STOP command received')
            return
        now = time.monotonic()
        fresh = (self.gps is not None and self.yaw is not None and
                 self.last_gps is not None and self.last_odom is not None and
                 now-self.last_gps < self.sensor_timeout and
                 now-self.last_odom < self.sensor_timeout)
        if not self.waypoints or not fresh:
            self.get_logger().warning('START rejected: missing waypoints or fresh GPS/odometry')
            return
        self.running = True
        self.get_logger().info('START accepted')

    def send_command(self, speed, yaw_rate):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.twist.linear.x = float(speed)
        cmd.twist.angular.z = float(yaw_rate)
        self.pub.publish(cmd)

    def control(self):
        if not self.running:
            return
        now = time.monotonic()
        if (self.last_gps is None or self.last_odom is None or
                now-self.last_gps > self.sensor_timeout or
                now-self.last_odom > self.sensor_timeout):
            self.running = False
            self.send_command(0, 0)
            self.get_logger().error('STOP: GPS/odometry timed out')
            return
        lat, lon = self.gps
        # Planar ENU approximation is sufficient for this short campus demo.
        while self.index < len(self.waypoints):
            lat_goal, lon_goal = self.waypoints[self.index]
            north = math.radians(lat_goal-lat) * EARTH_RADIUS
            east = math.radians(lon_goal-lon) * EARTH_RADIUS * math.cos(math.radians(lat))
            distance = math.hypot(east, north)
            if distance > self.arrival_radius:
                break
            self.index += 1
            self.get_logger().info(f'Waypoint {self.index}/{len(self.waypoints)} reached')
        if self.index == len(self.waypoints):
            self.running = False
            self.send_command(0, 0)
            self.get_logger().info('ARRIVED: all waypoints reached; robot stopped')
            return
        target_heading = math.atan2(north, east)
        error = wrap_pi(target_heading - self.yaw)
        # Forward-only Ackermann cannot turn on the spot. The original formula
        # commanded zero linear speed for heading errors >= 90 degrees and
        # could deadlock forever. Keep a small positive speed for SIM testing.
        # NOTE: this only removes the deadlock; arrival from arbitrary headings
        # still requires geometry-aware path planning for the actual vehicle.
        speed = max(0.08, self.max_speed * max(0.0, math.cos(error)))
        yaw_rate = max(-self.max_yaw_rate, min(self.max_yaw_rate, self.heading_gain*error))
        self.send_command(speed, yaw_rate)
        self.log_counter += 1
        if self.log_counter % 10 == 0:
            self.get_logger().info(
                f'TRACK: goal {self.index+1}/{len(self.waypoints)} '
                f'dist={distance:.2f}m heading_err={math.degrees(error):.1f}deg '
                f'cmd_v={speed:.3f}m/s cmd_w={yaw_rate:.3f}rad/s'
            )


def main():
    rclpy.init()
    node = WaypointNav()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_command(0, 0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
