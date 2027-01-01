#!/usr/bin/env python3
"""GPSRobot: Pure Pursuit for 4-wheel differential-drive Gazebo simulation.

ROS 2 Jazzy topics:
  /gpsrobot/sim/fix                  sensor_msgs/NavSatFix
  /diff_drive_controller/odom       nav_msgs/Odometry
  /gpsrobot/nav/waypoints           std_msgs/Float64MultiArray [lat,lon,...]
  /gpsrobot/nav/start               std_msgs/Bool (True=START, False=STOP)
  /diff_drive_controller/cmd_vel    geometry_msgs/TwistStamped
  /gpsrobot/nav/status              std_msgs/String

Simulation only. The Gazebo odom heading must correspond to east=0,
north=+pi/2 (spawnYaw=0), and sim GPS must map odom x to east, y to north.
This script does not implement obstacle avoidance or physical robot safety.
"""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Bool, Float64MultiArray, String
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistStamped

EARTH_RADIUS_M = 6378137.0
ANCHOR_LAT, ANCHOR_LON = 18.758828, 105.693563
MAX_LINEAR_MPS = 0.18
MAX_ANGULAR_RADPS = 0.55
LOOKAHEAD_M = 0.70
ARRIVAL_RADIUS_M = 0.25
MAX_OFF_ROUTE_M = 4.0
SENSOR_STALE_S = 2.0


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def gps_xy(lat, lon):
    return (
        math.radians(lon - ANCHOR_LON) * EARTH_RADIUS_M * math.cos(math.radians(ANCHOR_LAT)),
        math.radians(lat - ANCHOR_LAT) * EARTH_RADIUS_M,
    )


def quat_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class GPSRobotDiffPurePursuit(Node):
    def __init__(self):
        super().__init__('gpsrobot_pure_pursuit_diff')
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cmd_pub = self.create_publisher(
            TwistStamped, '/diff_drive_controller/cmd_vel', qos)
        self.status_pub = self.create_publisher(
            String, '/gpsrobot/nav/status', status_qos)
        self.create_subscription(
            NavSatFix, '/gpsrobot/sim/fix', self.on_fix, qos)
        self.create_subscription(
            Odometry, '/diff_drive_controller/odom', self.on_odom, qos)
        self.create_subscription(
            Float64MultiArray, '/gpsrobot/nav/waypoints', self.on_waypoints, qos)
        self.create_subscription(
            Bool, '/gpsrobot/nav/start', self.on_start, qos)

        self.xy = None
        self.yaw = None
        self.fix_at = None
        self.odom_at = None
        self.path = []
        self.arclen = []
        self.route_length = 0.0
        self.progress = 0.0
        self.running = False
        self.status = 'STOPPED'
        self.last_status_pub = 0.0
        self.last_log = 0.0

        self.create_timer(0.05, self.tick)  # 20Hz; controller cmd_vel_timeout=0.5s
        self.get_logger().info(
            'READY: Diff Pure Pursuit. Waiting for GPS, waypoint and START; '
            'v_max=0.18m/s; SIM ONLY.')
        self.publish_status('STOPPED')

    def publish_status(self, value, force=False):
        changed = value != self.status
        self.status = value
        now = time.monotonic()
        if changed or force or now - self.last_status_pub >= 0.5:
            msg = String()
            msg.data = value
            self.status_pub.publish(msg)
            self.last_status_pub = now
            if changed:
                self.get_logger().info('NAV STATUS: ' + value)

    def publish_cmd(self, linear, angular):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(linear)
        msg.twist.angular.z = float(angular)
        self.cmd_pub.publish(msg)

    def halt(self, status):
        self.running = False
        self.publish_cmd(0.0, 0.0)
        self.publish_status(status, force=True)

    def on_fix(self, msg):
        if (msg.status.status < 0 or
                not math.isfinite(msg.latitude) or
                not math.isfinite(msg.longitude) or
                not (-90 <= msg.latitude <= 90) or
                not (-180 <= msg.longitude <= 180)):
            return
        self.xy = gps_xy(msg.latitude, msg.longitude)
        self.fix_at = time.monotonic()

    def on_odom(self, msg):
        self.yaw = quat_yaw(msg.pose.pose.orientation)
        self.odom_at = time.monotonic()

    def sensors_ready(self):
        now = time.monotonic()
        return (self.xy is not None and self.yaw is not None and
                self.fix_at is not None and self.odom_at is not None and
                now - self.fix_at <= SENSOR_STALE_S and
                now - self.odom_at <= SENSOR_STALE_S)

    def on_waypoints(self, msg):
        numbers = list(msg.data)
        if len(numbers) < 4 or len(numbers) % 2 != 0 or not all(math.isfinite(v) for v in numbers):
            self.path = []
            self.halt('ERROR: SENSOR_OR_ROUTE_LOST')
            self.get_logger().error('Waypoint payload invalid: expected [lat1,lon1,lat2,lon2,...]')
            return
        coords = list(zip(numbers[::2], numbers[1::2]))
        if any(not (-90 <= lat <= 90 and -180 <= lon <= 180) for lat, lon in coords):
            self.path = []
            self.halt('ERROR: SENSOR_OR_ROUTE_LOST')
            self.get_logger().error('Waypoint lat/lon out of range')
            return
        pts = [gps_xy(lat, lon) for lat, lon in coords]
        # Remove duplicate or nearly-identical adjacent vertices.
        filtered = [pts[0]]
        for p in pts[1:]:
            if math.dist(filtered[-1], p) > 0.01:
                filtered.append(p)
        if len(filtered) < 2:
            self.path = []
            self.halt('ERROR: SENSOR_OR_ROUTE_LOST')
            self.get_logger().error('Route is zero length')
            return
        self.path = filtered
        self.arclen = [0.0]
        for a, b in zip(self.path, self.path[1:]):
            self.arclen.append(self.arclen[-1] + math.dist(a, b))
        self.route_length = self.arclen[-1]
        self.progress = 0.0
        self.running = False  # require an explicit START for every new route
        self.publish_cmd(0.0, 0.0)
        self.publish_status('STOPPED', force=True)
        self.get_logger().info(
            f'WAYPOINT RECEIVED: {len(self.path)} points, {self.route_length:.2f}m. '
            'Waiting for START.')

    def on_start(self, msg):
        self.get_logger().info(f'START TOPIC RECEIVED: {msg.data}')
        if not msg.data:
            self.halt('STOPPED')
            return
        if not self.path:
            self.halt('ERROR: SENSOR_OR_ROUTE_LOST')
            self.get_logger().error('START refused: missing route; send waypoints first')
            return
        if not self.sensors_ready():
            self.halt('ERROR: SENSOR_OR_ROUTE_LOST')
            self.get_logger().error('START refused: GPS or odom stale/missing')
            return
        if math.dist(self.xy, self.path[-1]) <= ARRIVAL_RADIUS_M:
            self.halt('ARRIVED')
            return
        deviation, _ = self.nearest_progress(self.xy)
        if deviation > MAX_OFF_ROUTE_M:
            self.halt('ERROR: OFF_ROUTE')
            self.get_logger().error(f'START refused: route is {deviation:.2f}m from robot')
            return
        self.progress = 0.0
        self.running = True
        self.publish_status('RUNNING', force=True)
        self.get_logger().info('START accepted: tracking route')

    def nearest_progress(self, xy):
        px, py = xy
        best_distance = float('inf')
        best_s = 0.0
        for i, (a, b) in enumerate(zip(self.path, self.path[1:])):
            dx, dy = b[0] - a[0], b[1] - a[1]
            length_sq = dx*dx + dy*dy
            t = clamp(((px-a[0])*dx + (py-a[1])*dy) / max(length_sq, 1e-12), 0.0, 1.0)
            nearest = (a[0] + t*dx, a[1] + t*dy)
            distance = math.dist(xy, nearest)
            if distance < best_distance:
                best_distance = distance
                best_s = self.arclen[i] + t * math.sqrt(length_sq)
        return best_distance, best_s

    def point_at_progress(self, s):
        s = clamp(s, 0.0, self.route_length)
        for i in range(len(self.path) - 1):
            a_s, b_s = self.arclen[i], self.arclen[i+1]
            if s <= b_s or i == len(self.path) - 2:
                t = (s-a_s) / max(b_s-a_s, 1e-12)
                a, b = self.path[i], self.path[i+1]
                return (a[0] + t*(b[0]-a[0]), a[1] + t*(b[1]-a[1]))
        return self.path[-1]

    def tick(self):
        if not self.running:
            self.publish_status(self.status)
            return
        if not self.sensors_ready():
            self.halt('ERROR: SENSOR_OR_ROUTE_LOST')
            self.get_logger().error('Motion stopped: GPS or odom timeout')
            return
        px, py = self.xy
        distance_to_goal = math.dist(self.xy, self.path[-1])
        if distance_to_goal <= ARRIVAL_RADIUS_M:
            self.halt('ARRIVED')
            self.get_logger().info('ARRIVED: stopped')
            return
        deviation, s = self.nearest_progress(self.xy)
        if deviation > MAX_OFF_ROUTE_M:
            self.halt('ERROR: OFF_ROUTE')
            self.get_logger().error(f'Motion stopped: {deviation:.2f}m off route')
            return
        self.progress = max(self.progress, s)
        target_x, target_y = self.point_at_progress(self.progress + LOOKAHEAD_M)
        heading_error = wrap(math.atan2(target_y-py, target_x-px) - self.yaw)
        target_distance = max(math.hypot(target_x-px, target_y-py), 0.1)
        # Turn in place if heading error too large. Otherwise track the route
        # with a conservative curvature command and continuous command updates.
        if abs(heading_error) > 1.1:
            linear = 0.0
            angular = math.copysign(0.28, heading_error)
        else:
            linear = min(MAX_LINEAR_MPS, max(0.08, 0.5 * distance_to_goal))
            curvature = 2.0 * math.sin(heading_error) / target_distance
            angular = clamp(linear * curvature, -MAX_ANGULAR_RADPS, MAX_ANGULAR_RADPS)
        self.publish_cmd(linear, angular)
        self.publish_status('RUNNING')
        now = time.monotonic()
        if now - self.last_log > 1.0:
            self.last_log = now
            self.get_logger().info(
                f'RUNNING: remain={distance_to_goal:.2f}m, deviation={deviation:.2f}m, '
                f'v={linear:.3f}m/s, omega={angular:.3f}rad/s')


def main():
    rclpy.init()
    node = GPSRobotDiffPurePursuit()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.halt('STOPPED')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
