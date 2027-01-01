#!/usr/bin/env python3

import math
import json
import time
import urllib.request

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64, String


class IMUBridge(Node):

    def __init__(self):
        super().__init__('gpsrobot_imu_ros_bridge')

        self.imu_pub = self.create_publisher(
            Imu,
            '/gpsrobot/real/imu_gyro_for_ekf',
            qos_profile_sensor_data
        )

        self.yaw_pub = self.create_publisher(
            Float64,
            '/gpsrobot/real/imu_yaw_relative',
            10
        )

        self.status_pub = self.create_publisher(
            String,
            '/gpsrobot/real/imu_status',
            10
        )

        self.last_sample = None
        self.timer = self.create_timer(0.05, self.update)

        self.get_logger().info(
            'IMU V2 ROS2 BRIDGE STARTED'
        )

    def publish_status(self, data):
        msg = String()
        msg.data = json.dumps(data, allow_nan=False)
        self.status_pub.publish(msg)

    def update(self):
        try:
            with urllib.request.urlopen(
                'http://127.0.0.1:8771/state',
                timeout=0.1
            ) as response:
                d = json.load(response)

            sample = float(d['sample_monotonic_s'])
            age = time.monotonic() - sample

            valid = (
                d.get('valid') is True
                and d.get('ready') is True
                and d.get('hold') is False
                and 0 <= age <= 0.25
            )

            if not valid:
                self.publish_status({
                    'valid': False,
                    'reason': 'IMU NOT READY, HOLD OR STALE'
                })
                return

            yaw = float(d['yaw_relative_rad'])
            wz = float(d['yaw_rate_rad_s'])

            if not all(map(math.isfinite, (yaw, wz))):
                raise ValueError('Invalid IMU values')

            if self.last_sample == sample:
                return

            self.last_sample = sample

            msg = Imu()

            stamp_ns = (
                self.get_clock().now().nanoseconds
                - int(age * 1e9)
            )

            msg.header.stamp.sec = stamp_ns // 1000000000
            msg.header.stamp.nanosec = stamp_ns % 1000000000
            msg.header.frame_id = 'base_link'

            # No absolute orientation measurement
            msg.orientation.w = 1.0
            msg.orientation_covariance[0] = -1.0

            # Yaw rate, ENU convention
            msg.angular_velocity.z = wz

            # Provisional covariance, not calibrated
            msg.angular_velocity_covariance = [
                1e6, 0.0, 0.0,
                0.0, 1e6, 0.0,
                0.0, 0.0, 1e-4
            ]

            # No acceleration measurement
            msg.linear_acceleration_covariance[0] = -1.0

            self.imu_pub.publish(msg)

            y = Float64()
            y.data = yaw
            self.yaw_pub.publish(y)

            self.publish_status({
                'valid': True,
                'generation': d['generation'],
                'sample_monotonic_s': sample,
                'sample_age_s': age,
                'yaw_relative_rad': yaw,
                'yaw_relative_deg': math.degrees(yaw),
                'yaw_rate_rad_s': wz,
                'hold': False,
                'absolute_verified': False
            })

        except Exception as e:
            self.publish_status({
                'valid': False,
                'reason': str(e)
            })


def main():
    rclpy.init()
    node = IMUBridge()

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
