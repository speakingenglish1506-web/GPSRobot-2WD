#!/usr/bin/env python3
"""GPS ENU XY for an EKF *preview*, NOT a calibrated GNSS measurement.

Reads the original GPS ENU pose untouched. Assigns a clearly provisional
10 m 1-sigma horizontal error (100 m^2 variance) for visualization-only
fusion. Do NOT use this value for navigation or claim GNSS accuracy.
Never publishes motor commands or transforms.
"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped


class PreviewGps(Node):
    def __init__(self):
        super().__init__('gpsrobot_gps_pose_preview')
        self.publisher = self.create_publisher(
            PoseWithCovarianceStamped,
            '/gpsrobot/real/gps_enu_pose_preview', 10)
        self.create_subscription(
            PoseWithCovarianceStamped,
            '/gpsrobot/real/gps_enu_pose', self.on_gps, 10)
        self.get_logger().warning(
            'PREVIEW ONLY: assumed GPS horizontal sigma = 10 m, NOT measured. '
            'GPS yaw is NOT used. No TF and no motor control.')

    def on_gps(self, source):
        if source.header.frame_id != 'map':
            self.get_logger().error('GPS pose is not in map; skipping')
            return
        xy = (source.pose.pose.position.x, source.pose.pose.position.y)
        if not all(math.isfinite(v) for v in xy):
            return
        result = PoseWithCovarianceStamped()
        result.header = source.header
        result.pose.pose.position.x = xy[0]
        result.pose.pose.position.y = xy[1]
        result.pose.pose.orientation.w = 1.0  # NOT a measured yaw
        # x and y provisional variance; other pose fields are NOT fused.
        result.pose.covariance = [0.0] * 36
        for idx in (14, 21, 28, 35):
            result.pose.covariance[idx] = 1e6
        result.pose.covariance[0] = 100.0
        result.pose.covariance[7] = 100.0
        self.publisher.publish(result)


def main():
    rclpy.init()
    node = PreviewGps()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
