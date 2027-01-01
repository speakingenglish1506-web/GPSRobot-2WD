#!/usr/bin/env python3
"""Relay ONLY the real IMU gyroscope in robot base coordinates for EKF.

ASSUMPTION: HWT905 sensor axes are physically aligned with base_link:
+X forward, +Y left, +Z up. No absolute yaw is fused here.
No motor commands. Does not read the serial port.
"""
from sensor_msgs.msg import Imu
import rclpy
from rclpy.node import Node


class GyroRelay(Node):
    def __init__(self):
        super().__init__('gpsrobot_gyro_for_ekf')
        self.publisher = self.create_publisher(Imu, '/gpsrobot/real/imu_gyro_for_ekf', 10)
        self.subscription = self.create_subscription(
            Imu, '/gpsrobot/sensors/imu/data', self.on_imu, 10)
        self.count = 0
        self.get_logger().info('Gyro relay: /gpsrobot/sensors/imu/data -> '
                               '/gpsrobot/real/imu_gyro_for_ekf (ONLY gyro Z will be fused)')

    def on_imu(self, source):
        result = Imu()
        result.header = source.header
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
