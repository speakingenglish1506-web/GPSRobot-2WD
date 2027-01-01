#!/usr/bin/env python3
"""Relay ONLY the real IMU gyroscope in robot base coordinates for EKF.

ASSUMPTION: HWT905 sensor axes are physically aligned with base_link:
+X forward, +Y left, +Z up. Absolute yaw is published separately for global preview only.
No motor commands. Does not read the serial port.
"""
import math
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import Imu

# Empirical offset from two indoor references; not verified true north.
HEADING_OFFSET_DEG = 309.78

def enuYaw(q):
    values = (q.x, q.y, q.z, q.w)
    if not all(math.isfinite(v) for v in values):
        return None
    if not .99 <= math.sqrt(sum(v*v for v in values)) <= 1.01:
        return None
    raw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    angle = raw + math.radians(90.0-HEADING_OFFSET_DEG)
    return math.atan2(math.sin(angle), math.cos(angle))
import rclpy
from rclpy.node import Node


class GyroRelay(Node):
    def __init__(self):
        super().__init__('gpsrobot_gyro_for_ekf')
        self.publisher = self.create_publisher(Imu, '/gpsrobot/real/imu_gyro_for_ekf', 10)
        self.headingPub = self.create_publisher(
            PoseWithCovarianceStamped, '/gpsrobot/real/heading_enu_preview', 10)
        self.subscription = self.create_subscription(
            Imu, '/gpsrobot/sensors/imu/data', self.on_imu, 10)
        self.count = 0
        self.get_logger().info('Gyro relay: /gpsrobot/sensors/imu/data -> '
                               '/gpsrobot/real/imu_gyro_for_ekf (ONLY gyro Z will be fused)')

    def on_imu(self, source):
        result = Imu()
        result.header.stamp = source.header.stamp
        # A virtual body-aligned gyroscope message. Only valid if sensor axes align.
        result.header.frame_id = 'base_link'
        result.orientation.w = 1.0
        result.orientation_covariance[0] = -1.0   # Absolute orientation not used
        result.linear_acceleration_covariance[0] = -1.0  # Accel not used
        result.angular_velocity = source.angular_velocity
        # Provisional / conservative variance: (0.2 rad/s)^2; NOT calibrated.
        result.angular_velocity_covariance = [
            1e6, 0.0, 0.0,
            0.0, 1e6, 0.0,
            0.0, 0.0, 0.04,
        ]
        self.publisher.publish(result)
        # Sensor is assumed fixed, +X forward and +Z up.
        stamp = source.header.stamp.sec*10**9 + source.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds-stamp)/1e9
        yaw = enuYaw(source.orientation)
        if source.header.frame_id == 'imu_link' and -.1 <= age <= .5 and yaw is not None:
            heading = PoseWithCovarianceStamped()
            heading.header.stamp = source.header.stamp
            heading.header.frame_id = 'map'
            heading.pose.pose.orientation.z = math.sin(yaw/2)
            heading.pose.pose.orientation.w = math.cos(yaw/2)
            for i in (0, 7, 14, 21, 28):
                heading.pose.covariance[i] = 1e6
            # Conservative provisional variance; not a measured accuracy.
            heading.pose.covariance[35] = math.radians(20.)**2
            self.headingPub.publish(heading)
        self.count += 1
        if self.count == 1:
            self.get_logger().info('First real IMU gyro relayed to EKF')


def main():
    rclpy.init()
    node = GyroRelay()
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

