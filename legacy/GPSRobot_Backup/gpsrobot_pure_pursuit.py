
#!/usr/bin/env python3
"""GPSRobot - Dynamic-route Pure Pursuit for ROS 2 simulation."""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool, Float64MultiArray, String
from geometry_msgs.msg import TwistStamped


EARTH_RADIUS = 6378137.0

ORIGIN_LAT = 18.758828
ORIGIN_LON = 105.693563

SPAWN_YAW = 1.4363

GPS_TIMEOUT = 1.0
ODOM_TIMEOUT = 1.0

MAX_START_DISTANCE = 5.0
MAX_CROSS_TRACK = 5.0
MAX_START_HEADING_ERROR = math.radians(25.0)

MIN_ROUTE_LENGTH = 2.0
MAX_ROUTE_LENGTH = 2000.0


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, minimum, maximum):
    return max(minimum, min(maximum, value))


def gps_to_enu(latitude, longitude):
    x = (
        math.radians(longitude - ORIGIN_LON)
        * EARTH_RADIUS
        * math.cos(math.radians(ORIGIN_LAT))
    )

    y = (
        math.radians(latitude - ORIGIN_LAT)
        * EARTH_RADIUS
    )

    return x, y


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


class PurePursuit(Node):

    def __init__(self):
        super().__init__("gpsrobot_pure_pursuit")

        self.declare_parameter("speed", 0.15)
        self.declare_parameter("lookahead", 5.0)
        self.declare_parameter("arrival_distance", 1.0)
        self.declare_parameter("max_yaw_rate", 0.10)

        self.speed = float(
            self.get_parameter("speed").value
        )

        self.lookahead = float(
            self.get_parameter("lookahead").value
        )

        self.arrival_distance = float(
            self.get_parameter("arrival_distance").value
        )

        self.max_yaw_rate = float(
            self.get_parameter("max_yaw_rate").value
        )

        if not (
            0.0 < self.speed <= 0.3
            and self.lookahead > 0.0
            and 0.0 < self.max_yaw_rate <= 0.3
            and self.arrival_distance > 0.0
        ):
            raise ValueError("Invalid control parameters")

        self.path = []
        self.cumulative = []
        self.total_length = 0.0

        self.route_ready = False
        self.enabled = False

        self.fix = None
        self.odom_yaw = None
        self.initial_odom_yaw = None
        self.heading_offset = None

        self.last_fix_time = None
        self.last_odom_time = None

        self.progress = 0.0
        self.last_log_time = 0.0

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE
        )

        self.cmd_pub = self.create_publisher(
            TwistStamped,
            "/ackermann_steering_controller/reference",
            qos
        )

        self.status_pub = self.create_publisher(
    String,
    "/gpsrobot/nav/status",
    10
)
        self.create_subscription(
            NavSatFix,
            "/gpsrobot/sim/fix",
            self.on_fix,
            10
        )

        self.create_subscription(
            Odometry,
            "/ackermann_steering_controller/odometry",
            self.on_odom,
            10
        )

        self.create_subscription(
            Float64MultiArray,
            "/gpsrobot/nav/waypoints",
            self.on_waypoints,
            10
        )

        self.create_subscription(
            Bool,
            "/gpsrobot/nav/start",
            self.on_start,
            10
        )

        self.timer = self.create_timer(
            0.1,
            self.tick
        )

        self.get_logger().info(
            "READY - Waiting for Android waypoints. "
            "Robot is DISARMED."
        )

    # ---------------------------------------------------------
    # GPS
    # ---------------------------------------------------------

    def on_fix(self, msg):

        lat = msg.latitude
        lon = msg.longitude

        if not (
            math.isfinite(lat)
            and math.isfinite(lon)
            and -90.0 <= lat <= 90.0
            and -180.0 <= lon <= 180.0
            and msg.status.status >= 0
        ):
            return

        self.fix = gps_to_enu(lat, lon)
        self.last_fix_time = time.monotonic()

    # ---------------------------------------------------------
    # ODOMETRY
    # ---------------------------------------------------------

    def on_odom(self, msg):

        yaw = yaw_from_quaternion(
            msg.pose.pose.orientation
        )

        if not math.isfinite(yaw):
            return

        if self.initial_odom_yaw is None:

            self.initial_odom_yaw = yaw

            # Some simulated controllers publish a relative yaw
            # starting at zero; others include spawn orientation.
            if abs(wrap(yaw)) < 0.20:

                self.heading_offset = SPAWN_YAW

                self.get_logger().info(
                    "Odometry yaw starts near zero. "
                    "Using Gazebo spawn yaw as offset."
                )

            elif abs(wrap(yaw - SPAWN_YAW)) < 0.20:

                self.heading_offset = 0.0

                self.get_logger().info(
                    "Odometry yaw includes spawn heading."
                )

            else:

                self.heading_offset = None

                self.get_logger().error(
                    "Unexpected initial odometry yaw. "
                    "START will be refused. "
                    "Check heading reference."
                )

        self.odom_yaw = yaw
        self.last_odom_time = time.monotonic()

    def get_heading(self):

        if (
            self.odom_yaw is None
            or self.heading_offset is None
        ):
            return None

        return wrap(
            self.odom_yaw + self.heading_offset
        )

    # ---------------------------------------------------------
    # ROUTE FROM ANDROID
    # ---------------------------------------------------------

    def on_waypoints(self, msg):

        # Receiving a new route must never start motion.
        self.enabled = False
        self.stop()

        self.route_ready = False
        self.path = []
        self.cumulative = []
        self.total_length = 0.0
        self.progress = 0.0

        values = list(msg.data)

        if len(values) < 4 or len(values) % 2 != 0:

            self.get_logger().error(
                "Invalid waypoint array length"
            )
            return

        if len(values) > 2000:

            self.get_logger().error(
                "Too many waypoint values"
            )
            return

        points = []

        for i in range(0, len(values), 2):

            latitude = values[i]
            longitude = values[i + 1]

            if not (
                math.isfinite(latitude)
                and math.isfinite(longitude)
                and -90.0 <= latitude <= 90.0
                and -180.0 <= longitude <= 180.0
            ):

                self.get_logger().error(
                    "Invalid GPS coordinate in route"
                )
                return

            point = gps_to_enu(
                latitude,
                longitude
            )

            if not points or math.dist(points[-1], point) > 0.01:
                points.append(point)

        if len(points) < 2:

            self.get_logger().error(
                "Route contains fewer than two distinct points"
            )
            return

        cumulative = [0.0]

        for a, b in zip(
            points,
            points[1:]
        ):

            distance = math.dist(a, b)

            cumulative.append(
                cumulative[-1] + distance
            )

        total_length = cumulative[-1]

        if not MIN_ROUTE_LENGTH <= total_length <= MAX_ROUTE_LENGTH:

            self.get_logger().error(
                f"Route length invalid: {total_length:.1f} m"
            )
            return

        self.path = points
        self.cumulative = cumulative
        self.total_length = total_length

        self.route_ready = True

        self.get_logger().info(
            f"ROUTE RECEIVED: {len(points)} points, "
            f"{total_length:.1f} m. "
            "Waiting for START."
        )

    # ---------------------------------------------------------
    # START / STOP
    # ---------------------------------------------------------

    def sensors_fresh(self):

        now = time.monotonic()

        return (
            self.fix is not None
            and self.odom_yaw is not None
            and self.last_fix_time is not None
            and self.last_odom_time is not None
            and now - self.last_fix_time <= GPS_TIMEOUT
            and now - self.last_odom_time <= ODOM_TIMEOUT
        )

    def on_start(self, msg):

        if not msg.data:

            self.enabled = False
            self.stop()

            self.get_logger().info("STOPPED")
            return

        if not self.route_ready:

            self.stop()

            self.get_logger().warning(
                "START REFUSED: no Android route"
            )
            return

        if not self.sensors_fresh():

            self.stop()

            self.get_logger().warning(
                "START REFUSED: stale GPS or odometry"
            )
            return

        heading = self.get_heading()

        if heading is None:

            self.stop()

            self.get_logger().warning(
                "START REFUSED: heading not calibrated"
            )
            return

        distance_to_route = math.dist(
            self.fix,
            self.path[0]
        )

        if distance_to_route > MAX_START_DISTANCE:

            self.stop()

            self.get_logger().warning(
                f"START REFUSED: robot is "
                f"{distance_to_route:.2f} m from route start"
            )
            return

        _, nearest_progress = self.closest_progress(
            self.fix
        )

        target = self.sample(
            nearest_progress + self.lookahead
        )

        target_heading = math.atan2(
            target[1] - self.fix[1],
            target[0] - self.fix[0]
        )

        error = wrap(
            target_heading - heading
        )

        if abs(error) > MAX_START_HEADING_ERROR:

            self.stop()

            self.get_logger().warning(
                "START REFUSED: heading differs from route "
                f"by {math.degrees(error):.1f} degrees"
            )
            return

        self.progress = nearest_progress
        self.enabled = True

        self.get_logger().info(
            "START ACCEPTED - Pure Pursuit active"
        )

    # ---------------------------------------------------------
    # COMMAND
    # ---------------------------------------------------------
    def publish_status(self, status):
        msg = String()
        msg.data = status
        self.status_pub.publish(msg)
    def publish_cmd(self, v, omega):

        msg = TwistStamped()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.header.frame_id = "base_footprint"

        msg.twist.linear.x = float(v)
        msg.twist.angular.z = float(omega)

        self.cmd_pub.publish(msg)

    def stop(self):
        self.publish_cmd(0.0, 0.0)

    # ---------------------------------------------------------
    # INTERPOLATE PATH
    # ---------------------------------------------------------

    def sample(self, distance):

        distance = clamp(
            distance,
            0.0,
            self.total_length
        )

        for i in range(len(self.path) - 1):

            s0 = self.cumulative[i]
            s1 = self.cumulative[i + 1]

            if (
                distance <= s1
                or i == len(self.path) - 2
            ):

                fraction = (
                    (distance - s0)
                    / max(s1 - s0, 1e-9)
                )

                ax, ay = self.path[i]
                bx, by = self.path[i + 1]

                return (
                    ax + fraction * (bx - ax),
                    ay + fraction * (by - ay)
                )

        return self.path[-1]

    # ---------------------------------------------------------
    # CLOSEST PROGRESS
    # ---------------------------------------------------------

    def closest_progress(self, position):

        px, py = position

        best_distance2 = float("inf")
        best_progress = 0.0

        for i in range(len(self.path) - 1):

            ax, ay = self.path[i]
            bx, by = self.path[i + 1]

            dx = bx - ax
            dy = by - ay

            length2 = dx * dx + dy * dy

            t = clamp(
                (
                    (px - ax) * dx
                    + (py - ay) * dy
                ) / max(length2, 1e-12),
                0.0,
                1.0
            )

            cx = ax + t * dx
            cy = ay + t * dy

            distance2 = (
                (px - cx) ** 2
                + (py - cy) ** 2
            )

            progress = (
                self.cumulative[i]
                + t * math.sqrt(length2)
            )

            if distance2 < best_distance2:

                best_distance2 = distance2
                best_progress = progress

        return best_distance2, best_progress

    # ---------------------------------------------------------
    # PURE PURSUIT CONTROL
    # ---------------------------------------------------------

    def tick(self):

        if not self.enabled:
            return

        if not self.route_ready or not self.sensors_fresh():

            self.enabled = False
            self.stop()

            self.get_logger().warning(
                "STOP: route or sensor data unavailable"
            )
            return

        heading = self.get_heading()

        if heading is None:

            self.enabled = False
            self.stop()
            return

        px, py = self.fix

        distance_to_goal = math.dist(
            (px, py),
            self.path[-1]
        )

        if distance_to_goal <= self.arrival_distance:

            self.enabled = False
            self.stop()

            self.get_logger().info(
                "ARRIVED - Robot stopped"
            )
            return

        distance2, route_progress = self.closest_progress(
            (px, py)
        )

        cross_track = math.sqrt(distance2)

        if cross_track > MAX_CROSS_TRACK:

            self.enabled = False
            self.stop()

            self.get_logger().warning(
                f"STOP: cross-track error {cross_track:.2f} m"
            )
            return

        self.progress = max(
            self.progress,
            route_progress
        )

        tx, ty = self.sample(
            self.progress + self.lookahead
        )

        dx = tx - px
        dy = ty - py

        target_heading = math.atan2(
            dy,
            dx
        )

        alpha = wrap(
            target_heading - heading
        )

        ld = math.hypot(dx, dy)

        curvature = (
            2.0 * math.sin(alpha)
            / max(ld, 0.5)
        )

        omega = clamp(
            self.speed * curvature,
            -self.max_yaw_rate,
            self.max_yaw_rate
        )

        v = (
            self.speed
            * max(0.35, math.cos(alpha))
        )

        self.publish_cmd(v, omega)

        now = time.monotonic()

        if now - self.last_log_time >= 1.0:

            self.last_log_time = now

            self.get_logger().info(
                f"progress={self.progress:.1f}/"
                f"{self.total_length:.1f}m "
                f"cross_track={cross_track:.2f}m "
                f"heading={math.degrees(heading):.1f}deg "
                f"alpha={math.degrees(alpha):.1f}deg "
                f"v={v:.2f} "
                f"omega={omega:.3f}"
            )


def main():

    rclpy.init()

    node = None

    try:

        node = PurePursuit()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except Exception as exc:
        print(f"ERROR: {exc}")

    finally:

        if node is not None:

            node.enabled = False
            node.stop()
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
