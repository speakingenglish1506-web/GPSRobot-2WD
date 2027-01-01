
#!/usr/bin/env python3
"""
GPSRobot - Simulated GPS Bridge

Convert ROS 2 Ackermann wheel odometry into GPS coordinates.

Simulation configuration:
- GPS origin: 18.758828, 105.693563
- Gazebo spawn position: (0.0, 0.0)
- Gazebo spawn yaw: 1.4363 rad
- Odometry frame: local vehicle odometry
- GPS output: /gpsrobot/sim/fix

This node is intended for simulation only.
"""

import math

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, NavSatStatus


class SimGpsBridge(Node):

    def __init__(self):
        super().__init__("gpsrobot_sim_gps_bridge")

        # GPS origin.
        self.originLat = 18.758828
        self.originLon = 105.693563

        # Fixed odometry origin for the current simulation.
        self.originX = 0.0
        self.originY = 0.0

        # Initial Gazebo vehicle heading.
        self.spawnYaw = 1.4363

        self.earthRadius = 6378137.0

        self.lastOdom = None

        # Subscribe to Ackermann odometry.
        self.odomSub = self.create_subscription(
            Odometry,
            "/ackermann_steering_controller/odometry",
            self.onOdom,
            10
        )

        # Publish simulated GPS.
        self.gpsPub = self.create_publisher(
            NavSatFix,
            "/gpsrobot/sim/fix",
            10
        )

        # GPS update rate: 5 Hz.
        self.timer = self.create_timer(
            0.2,
            self.publishGps
        )

        self.get_logger().info(
            "GPSRobot Sim GPS Bridge started."
        )

        self.get_logger().info(
            f"GPS origin: {self.originLat:.6f}, "
            f"{self.originLon:.6f}"
        )

        self.get_logger().info(
            f"Gazebo spawn yaw: "
            f"{math.degrees(self.spawnYaw):.2f} deg"
        )

        self.get_logger().info(
            "Waiting for Ackermann odometry..."
        )

    # --------------------------------------------------------
    # ODOMETRY CALLBACK
    # --------------------------------------------------------

    def onOdom(self, msg):

        self.lastOdom = msg

    # --------------------------------------------------------
    # ROTATE ODOMETRY INTO ENU
    # --------------------------------------------------------

    def odomToEnu(self, odomX, odomY):

        dx = odomX - self.originX
        dy = odomY - self.originY

        c = math.cos(self.spawnYaw)
        s = math.sin(self.spawnYaw)

        east = dx * c - dy * s
        north = dx * s + dy * c

        return east, north

    # --------------------------------------------------------
    # CONVERT ENU INTO GPS
    # --------------------------------------------------------

    def enuToGps(self, east, north):

        latitude = self.originLat + math.degrees(
            north / self.earthRadius
        )

        longitude = self.originLon + math.degrees(
            east / (
                self.earthRadius
                * math.cos(math.radians(self.originLat))
            )
        )

        return latitude, longitude

    # --------------------------------------------------------
    # PUBLISH SIMULATED GPS
    # --------------------------------------------------------

    def publishGps(self):

        if self.lastOdom is None:
            return

        pose = self.lastOdom.pose.pose.position

        if not (
            math.isfinite(pose.x)
            and math.isfinite(pose.y)
        ):
            return

        # Rotate local odometry into world ENU.
        east, north = self.odomToEnu(
            pose.x,
            pose.y
        )

        # Convert meters into GPS coordinates.
        latitude, longitude = self.enuToGps(
            east,
            north
        )

        fix = NavSatFix()

        fix.header.stamp = self.lastOdom.header.stamp
        fix.header.frame_id = "gps_link"

        fix.status.status = NavSatStatus.STATUS_FIX
        fix.status.service = NavSatStatus.SERVICE_GPS

        fix.latitude = latitude
        fix.longitude = longitude
        fix.altitude = 0.0

        # Conservative: covariance is not measured in simulation.
        fix.position_covariance_type = (
            NavSatFix.COVARIANCE_TYPE_UNKNOWN
        )

        self.gpsPub.publish(fix)

    # --------------------------------------------------------
    # OPTIONAL DEBUG OUTPUT
    # --------------------------------------------------------

    def printPosition(self):

        if self.lastOdom is None:
            return

        pose = self.lastOdom.pose.pose.position

        east, north = self.odomToEnu(
            pose.x,
            pose.y
        )

        latitude, longitude = self.enuToGps(
            east,
            north
        )

        self.get_logger().info(
            f"ODOM=({pose.x:.3f}, {pose.y:.3f}) "
            f"ENU=({east:.3f}, {north:.3f}) "
            f"GPS=({latitude:.8f}, {longitude:.8f})"
        )


def main(args=None):

    rclpy.init(args=args)

    node = SimGpsBridge()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
