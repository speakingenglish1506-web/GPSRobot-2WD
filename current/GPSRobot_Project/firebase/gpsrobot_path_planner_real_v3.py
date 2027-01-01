#!/usr/bin/env python3
"""GPSRobot REAL V3: shared persisted ENU datum for GPS and WGS84 path (no motor control).

Inputs:
    /gps/fix                       sensor_msgs/NavSatFix (REAL UM980)
    /gpsrobot/real/waypoints       std_msgs/Float64MultiArray [lat, lon, ...]
Output:
    /gpsrobot/real/processed_path  nav_msgs/Path in local ENU frame 'map'
    /gpsrobot/real/gps_marker      visualization_msgs/Marker (position only)

Origin is loaded from a persistent JSON file or captured from the first valid
REAL GPS fix on first launch, then saved to keep paths and positions aligned.
The GPS ENU pose covariance is a NOT-CALIBRATED placeholder; no EKF fusion here.
This node does NOT publish cmd_vel or start commands.
"""

import math
import time
import json
import os
from pathlib import Path as FilePath
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Float64MultiArray
from visualization_msgs.msg import Marker

WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)


def wgs84_ecef(latitude: float, longitude: float) -> Tuple[float, float, float]:
    """WGS84 geodetic coordinate at ellipsoidal altitude 0 -> ECEF meters."""
    lat = math.radians(latitude)
    lon = math.radians(longitude)
    sin_lat = math.sin(lat)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    return (n * math.cos(lat) * math.cos(lon),
            n * math.cos(lat) * math.sin(lon),
            n * (1.0 - WGS84_E2) * sin_lat)


def wgs84_to_enu(latitude: float, longitude: float,
                 origin_latitude: float, origin_longitude: float
                 ) -> Tuple[float, float]:
    """Return (east, north) in meters relative to a fixed WGS84 origin."""
    x, y, z = wgs84_ecef(latitude, longitude)
    x0, y0, z0 = wgs84_ecef(origin_latitude, origin_longitude)
    dx, dy, dz = x - x0, y - y0, z - z0
    lat0 = math.radians(origin_latitude)
    lon0 = math.radians(origin_longitude)
    sin_lat, cos_lat = math.sin(lat0), math.cos(lat0)
    sin_lon, cos_lon = math.sin(lon0), math.cos(lon0)
    east = -sin_lon * dx + cos_lon * dy
    north = -sin_lat * cos_lon * dx - sin_lat * sin_lon * dy + cos_lat * dz
    return east, north


def parse_waypoints(values) -> List[Tuple[float, float]]:
    """Validate exact real-bridge convention: [lat1, lon1, lat2, lon2, ...]."""
    if len(values) < 4 or len(values) > 2000 or len(values) % 2:
        raise ValueError('Route must contain 2..1000 latitude/longitude pairs')
    points = []
    for index in range(0, len(values), 2):
        lat, lon = float(values[index]), float(values[index + 1])
        if not math.isfinite(lat) or not math.isfinite(lon):
            raise ValueError('Non-finite latitude/longitude')
        if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
            raise ValueError('Latitude/longitude out of range')
        points.append((lat, lon))
    return points


class RealPathPlanner(Node):
    def __init__(self):
        super().__init__('gpsrobot_path_planner_real')
        self.declare_parameter('gps_topic', '/gps/fix')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('origin_file', str(FilePath.home() / 'GPSRobot_Project/localization/enu_origin.json'))
        self.origin_file = FilePath(str(self.get_parameter('origin_file').value)).expanduser()
        gps_topic = str(self.get_parameter('gps_topic').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        if 'sim' in gps_topic.lower() or not self.frame_id:
            raise ValueError('GPS topic must be REAL; frame_id must not be empty')

        latched_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # The Firebase waypoint node publishes TRANSIENT_LOCAL. Matching that
        # setting allows receiving the most recently confirmed route on startup.
        self.create_subscription(Float64MultiArray, '/gpsrobot/real/waypoints',
                                 self.on_waypoints, latched_qos)
        self.create_subscription(NavSatFix, gps_topic, self.on_gps, 10)
        self.path_pub = self.create_publisher(
            Path, '/gpsrobot/real/processed_path', latched_qos)
        self.marker_pub = self.create_publisher(
            Marker, '/gpsrobot/real/gps_marker', latched_qos)
        self.origin_pub = self.create_publisher(
            Float64MultiArray, '/gpsrobot/real/enu_origin', latched_qos)
        self.gps_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/gpsrobot/real/gps_enu_pose', 10)
        self.last_valid_fix_at: Optional[float] = None
        self.last_marker_log_at = 0.0
        self.marker_visible = False
        self.create_timer(0.5, self.check_gps_timeout)
        self.origin: Optional[Tuple[float, float]] = self.load_origin()
        if self.origin is not None:
            self.publish_origin()
        self.route: Optional[List[Tuple[float, float]]] = None
        self.get_logger().info('REAL path planner: GPS=%s, waypoints=/gpsrobot/real/waypoints'
                               % gps_topic)
        self.get_logger().info('Output=/gpsrobot/real/processed_path, frame=%s; NO MOTOR COMMANDS'
                               % self.frame_id)
        self.get_logger().info('ENU origin file: %s' % self.origin_file)
        self.get_logger().info('Will use persisted origin or first valid UM980 fix; never re-center')
        self.get_logger().info('REAL GPS visualization marker: /gpsrobot/real/gps_marker; '
                               'SPHERE = position ONLY, not robot heading')

    def load_origin(self) -> Optional[Tuple[float, float]]:
        if not self.origin_file.exists():
            return None
        raw = json.loads(self.origin_file.read_text(encoding='utf-8'))
        latitude = float(raw['latitude'])
        longitude = float(raw['longitude'])
        if not (math.isfinite(latitude) and math.isfinite(longitude)
                and -90.0 <= latitude <= 90.0 and -180.0 <= longitude <= 180.0):
            raise ValueError('Invalid persisted ENU origin; fix the file explicitly')
        self.get_logger().info('Loaded ENU origin: %.9f %.9f' % (latitude, longitude))
        return latitude, longitude

    def save_origin(self, origin: Tuple[float, float]) -> None:
        self.origin_file.parent.mkdir(parents=True, exist_ok=True)
        temp_file = self.origin_file.with_suffix(self.origin_file.suffix + '.tmp')
        try:
            with temp_file.open('w', encoding='utf-8') as handle:
                json.dump({'latitude': origin[0], 'longitude': origin[1],
                           'frame_id': self.frame_id, 'source': 'first_valid_real_um980_fix'}, handle, indent=2)
                handle.write('\n')
                handle.flush()
                os.fsync(handle.fileno())
            temp_file.replace(self.origin_file)
        finally:
            if temp_file.exists():
                temp_file.unlink()

    def publish_origin(self) -> None:
        if self.origin is None:
            return
        message = Float64MultiArray()
        message.data = [self.origin[0], self.origin[1]]
        self.origin_pub.publish(message)

    def on_gps(self, msg: NavSatFix) -> None:
        valid = (
            msg.status.status >= NavSatStatus.STATUS_FIX
            and math.isfinite(msg.latitude)
            and math.isfinite(msg.longitude)
            and -90.0 <= msg.latitude <= 90.0
            and -180.0 <= msg.longitude <= 180.0
        )
        if not valid:
            self.clear_marker('GPS invalid')
            return

        if self.origin is None:
            new_origin = (float(msg.latitude), float(msg.longitude))
            try:
                self.save_origin(new_origin)
            except OSError as exc:
                self.get_logger().error('Cannot persist ENU origin; ignoring GPS until fixed: %s' % exc)
                return
            self.origin = new_origin
            self.publish_origin()
            self.get_logger().info('Fixed and saved ENU origin: lat=%.9f lon=%.9f'
                                   % self.origin)
            if self.route is not None:
                self.publish_path()

        self.last_valid_fix_at = time.monotonic()
        east, north = wgs84_to_enu(msg.latitude, msg.longitude, *self.origin)
        marker = self.make_marker(Marker.ADD)
        marker.pose.position.x = east
        marker.pose.position.y = north
        marker.pose.position.z = 0.35
        marker.scale.x = 0.7
        marker.scale.y = 0.7
        marker.scale.z = 0.7
        marker.color.r = 0.0
        marker.color.g = 0.85
        marker.color.b = 1.0
        marker.color.a = 1.0
        # Marker expires if GPS stops even when this Python node also stops.
        marker.lifetime.sec = 3
        self.marker_pub.publish(marker)
        self.marker_visible = True
        gps_pose = PoseWithCovarianceStamped()
        gps_pose.header = marker.header
        gps_pose.pose.pose.position.x = east
        gps_pose.pose.pose.position.y = north
        gps_pose.pose.pose.orientation.w = 1.0  # Placeholder, NOT a measured heading
        # NavSatFix from the current UM980 NMEA node has UNKNOWN covariance.
        # Conservative placeholders; NEVER auto-fuse this in EKF as calibrated GPS.
        for index in (0, 7, 14, 21, 28, 35):
            gps_pose.pose.covariance[index] = 1e6
        self.gps_pose_pub.publish(gps_pose)

        if self.last_valid_fix_at - self.last_marker_log_at >= 5.0:
            self.last_marker_log_at = self.last_valid_fix_at
            self.get_logger().info('REAL GPS MARKER: x=%.2f m y=%.2f m (map); '
                                   'position only; no heading estimate' % (east, north))

    def make_marker(self, action: int) -> Marker:
        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'gpsrobot_real_um980_position'
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = action
        marker.pose.orientation.w = 1.0
        return marker

    def clear_marker(self, reason: str) -> None:
        self.last_valid_fix_at = None
        if self.marker_visible:
            self.marker_pub.publish(self.make_marker(Marker.DELETE))
            self.marker_visible = False
            self.get_logger().warning('%s: robot GPS marker removed' % reason)

    def check_gps_timeout(self) -> None:
        if (self.last_valid_fix_at is not None
                and time.monotonic() - self.last_valid_fix_at > 3.0):
            self.clear_marker('No fresh GPS for 3 seconds')

    def on_waypoints(self, msg: Float64MultiArray) -> None:
        try:
            route = parse_waypoints(msg.data)
        except (ValueError, TypeError) as error:
            self.get_logger().error('Rejected route: %s' % error)
            return
        self.route = route
        self.get_logger().info('Received %d WGS84 route points' % len(route))
        if self.origin is None:
            self.get_logger().warning('Route stored; waiting for first REAL GPS fix')
            return
        self.publish_path()

    def publish_path(self) -> None:
        if self.origin is None or self.route is None:
            return
        xy = [wgs84_to_enu(lat, lon, *self.origin) for lat, lon in self.route]
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = self.frame_id
        length_m = 0.0
        previous_yaw = 0.0
        for i, (east, north) in enumerate(xy):
            if i < len(xy) - 1:
                dx, dy = xy[i + 1][0] - east, xy[i + 1][1] - north
                if math.hypot(dx, dy) > 1e-6:
                    previous_yaw = math.atan2(dy, dx)
                length_m += math.hypot(dx, dy)
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = east
            pose.pose.position.y = north
            pose.pose.position.z = 0.0
            pose.pose.orientation.z = math.sin(previous_yaw / 2.0)
            pose.pose.orientation.w = math.cos(previous_yaw / 2.0)
            path.poses.append(pose)
        # The last point faces the final segment, not an estimated robot heading.
        if len(path.poses) > 1:
            path.poses[-1].pose.orientation = path.poses[-2].pose.orientation
        self.path_pub.publish(path)
        self.get_logger().info(
            'PATH READY FOR VISUALIZATION ONLY: %d points, %.2f m; '
            'start=(%.2f, %.2f), end=(%.2f, %.2f), frame=%s'
            % (len(xy), length_m, *xy[0], *xy[-1], self.frame_id))


def main() -> None:
    rclpy.init()
    node = None
    try:
        node = RealPathPlanner()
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
