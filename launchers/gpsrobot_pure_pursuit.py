#!/usr/bin/env python3
"""Conservative ROS 2 Pure Pursuit test driver for the GPSRobot SIM route."""
import json
import math
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool
from geometry_msgs.msg import TwistStamped

EARTH_RADIUS = 6378137.0
ORIGIN_LAT = 18.758828
ORIGIN_LON = 105.693563
SPAWN_YAW = 1.4363


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def gps_to_enu(lat, lon):
    x = math.radians(lon - ORIGIN_LON) * EARTH_RADIUS * math.cos(math.radians(ORIGIN_LAT))
    y = math.radians(lat - ORIGIN_LAT) * EARTH_RADIUS
    return x, y


def yaw_from_q(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def clamp(v, a, b):
    return max(a, min(b, v))


class PurePursuit(Node):
    def __init__(self):
        super().__init__('gpsrobot_pure_pursuit')
        self.declare_parameter('route_file', str(Path.home() / 'gpsrobot_route.json'))
        self.declare_parameter('speed', 0.20)
        self.declare_parameter('lookahead', 5.0)
        self.declare_parameter('arrival_distance', 1.0)
        self.declare_parameter('max_yaw_rate', 0.12)
        path = Path(self.get_parameter('route_file').value)
        data = json.loads(path.read_text(encoding='utf-8'))
        coords = data['coordinates']
        if data.get('type') != 'LineString' or len(coords) < 2:
            raise ValueError('Expected a GeoJSON LineString with at least two points')
        self.path = [gps_to_enu(lat, lon) for lon, lat in coords]
        self.speed = float(self.get_parameter('speed').value)
        self.lookahead = float(self.get_parameter('lookahead').value)
        self.arrival_distance = float(self.get_parameter('arrival_distance').value)
        self.max_yaw_rate = float(self.get_parameter('max_yaw_rate').value)
        if not 0.0 < self.speed <= 0.3 or self.lookahead <= 0 or self.max_yaw_rate <= 0:
            raise ValueError('Invalid safe speed, lookahead, or yaw rate')
        self.enabled = False
        self.fix = None
        self.odom_yaw = None
        self.initial_odom_yaw = None
        self.last_fix_time = None
        self.last_odom_time = None
        self.progress = 0.0
        self.cumulative = [0.0]
        for a, b in zip(self.path, self.path[1:]):
            self.cumulative.append(self.cumulative[-1] + math.dist(a, b))
        self.total_length = self.cumulative[-1]
        self.cmd_pub = self.create_publisher(
            TwistStamped, '/ackermann_steering_controller/reference',
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(NavSatFix, '/gpsrobot/sim/fix', self.on_fix, 10)
        self.create_subscription(Odometry, '/ackermann_steering_controller/odometry', self.on_odom, 10)
        self.create_subscription(Bool, '/gpsrobot/nav/start', self.on_start, 10)
        self.timer = self.create_timer(0.1, self.tick)
        self.get_logger().info(
            f'Loaded {len(self.path)} route vertices, length {self.total_length:.1f} m. '
            'DISARMED: send /gpsrobot/nav/start true to move.')
        self.get_logger().warning(
            'SIM ONLY. Assumes /gpsrobot/sim/fix positions are in true ENU and '
            'odometry yaw changes follow the Gazebo vehicle yaw. Verify trail before long travel.')

    def on_fix(self, m):
        if not (math.isfinite(m.latitude) and math.isfinite(m.longitude)):
            return
        self.fix = gps_to_enu(m.latitude, m.longitude)
        self.last_fix_time = self.get_clock().now()

    def on_odom(self, m):
        y = yaw_from_q(m.pose.pose.orientation)
        if self.initial_odom_yaw is None:
            self.initial_odom_yaw = y
        self.odom_yaw = y
        self.last_odom_time = self.get_clock().now()

    def on_start(self, m):
        if not m.data:
            self.enabled = False
            self.stop()
            self.get_logger().info('STOPPED')
            return
        if self.fix is None or self.odom_yaw is None:
            self.get_logger().warning('No fresh GPS/odometry yet; refusing START')
            return
        self.enabled = True
        self.get_logger().info('START accepted')

    def stop(self):
        self.publish_cmd(0.0, 0.0)

    def publish_cmd(self, v, omega):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_footprint'
        m.twist.linear.x = float(v)
        m.twist.angular.z = float(omega)
        self.cmd_pub.publish(m)

    def sample(self, distance):
        distance = clamp(distance, 0.0, self.total_length)
        for i in range(len(self.path) - 1):
            s0, s1 = self.cumulative[i:i + 2]
            if distance <= s1 or i == len(self.path) - 2:
                fraction = (distance - s0) / max(s1 - s0, 1e-9)
                ax, ay = self.path[i]
                bx, by = self.path[i + 1]
                return ax + fraction * (bx - ax), ay + fraction * (by - ay)
        return self.path[-1]

    def closest_progress(self, pos):
        px, py = pos
        best = (float('inf'), self.progress)
        for i, ((ax, ay), (bx, by)) in enumerate(zip(self.path, self.path[1:])):
            vx, vy = bx - ax, by - ay
            length2 = vx * vx + vy * vy
            t = clamp(((px - ax) * vx + (py - ay) * vy) / max(length2, 1e-12), 0.0, 1.0)
            x, y = ax + t * vx, ay + t * vy
            d2 = (px - x) ** 2 + (py - y) ** 2
            s = self.cumulative[i] + t * math.sqrt(length2)
            if d2 < best[0]:
                best = (d2, s)
        return best

    def tick(self):
        if not self.enabled:
            return
        if self.fix is None or self.odom_yaw is None:
            self.enabled = False
            self.stop()
            return
        now = self.get_clock().now()
        if any((now - t).nanoseconds > 1_000_000_000 for t in (self.last_fix_time, self.last_odom_time)):
            self.get_logger().warning('Stale GPS or odometry (>1s): STOP')
            self.enabled = False
            self.stop()
            return
        px, py = self.fix
        if math.dist((px, py), self.path[-1]) <= self.arrival_distance:
            self.enabled = False
            self.stop()
            self.get_logger().info('ARRIVED: stopped at destination')
            return
        nearest_d2, new_progress = self.closest_progress((px, py))
        if math.sqrt(nearest_d2) > 8.0:
            self.enabled = False
            self.stop()
            self.get_logger().warning('Position >8m from route: STOP')
            return
        self.progress = max(self.progress, new_progress)
        tx, ty = self.sample(self.progress + self.lookahead)
        # Calibrate the simulated vehicle heading to the confirmed initial Gazebo yaw.
        heading = wrap(SPAWN_YAW + wrap(self.odom_yaw - self.initial_odom_yaw))
        alpha = wrap(math.atan2(ty - py, tx - px) - heading)
        ld = math.hypot(tx - px, ty - py)
        curvature = 2 * math.sin(alpha) / max(ld, 0.5)
        omega = clamp(self.speed * curvature, -self.max_yaw_rate, self.max_yaw_rate)
        v = self.speed * max(0.35, math.cos(alpha))
        self.publish_cmd(v, omega)
        if int(now.nanoseconds / 1e9 * 10) % 20 == 0:
            self.get_logger().info(
                f'progress={self.progress:.1f}/{self.total_length:.1f}m '
                f'cross_track={math.sqrt(nearest_d2):.2f}m '
                f'alpha={math.degrees(alpha):.1f}deg v={v:.2f} omega={omega:.3f}')


def main():
    rclpy.init()
    node = None
    try:
        node = PurePursuit()
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception) as exc:
        if not isinstance(exc, KeyboardInterrupt):
            print(f'ERROR: {exc}')
    finally:
        if node is not None:
            node.stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
