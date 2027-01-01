#!/usr/bin/env python3
"""Wheel odometry from GPSRobot ESP32 STATUS messages; visualization only."""
import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String


class WheelOdometryNode(Node):
    def __init__(self):
        super().__init__('gpsrobot_wheel_odom_real')
        self.wheel_diameter = 0.20
        self.wheel_track = float(
            self.declare_parameter('wheel_track', 0.389).value)
        if not math.isfinite(self.wheel_track) or self.wheel_track <= 0:
            raise ValueError('Invalid wheel track')
        self.counts_per_rev_left = float(
            self.declare_parameter('counts_per_rev_left', 998.4).value)
        self.counts_per_rev_right = float(
            self.declare_parameter('counts_per_rev_right', 998.4).value)
        if not all(math.isfinite(v) and v > 0 for v in (
                self.counts_per_rev_left, self.counts_per_rev_right)):
            raise ValueError('Invalid encoder calibration')
        self.encoder_sign1 = -1.0
        self.encoder_sign2 = -1.0
        self.meters_per_count_left = (
            math.pi * self.wheel_diameter / self.counts_per_rev_left)
        self.meters_per_count_right = (
            math.pi * self.wheel_diameter / self.counts_per_rev_right)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_counts = None
        self.last_time_ns = None
        self.message_count = 0

        self.publisher = self.create_publisher(
            Odometry, '/gpsrobot/real/wheel_odom', 10
        )
        self.subscription = self.create_subscription(
            String, '/gpsrobot/real/esp32_status', self.on_status, 10
        )
        self.get_logger().info('Wheel odom: ESP32 STATE -> /gpsrobot/real/wheel_odom; no motor commands or TF')

    def on_status(self, msg):
        if not msg.data.startswith('STATE,'):
            return
        try:
            fields = dict(field.split('=', 1) for field in msg.data.split(',')[1:] if '=' in field)
            count_left = int(fields['count1'])
            count_right = int(fields['count2'])
        except (KeyError, ValueError):
            self.get_logger().warning('Invalid encoder STATE; ignored')
            return

        now = self.get_clock().now()
        now_ns = now.nanoseconds
        counts = (count_left, count_right)
        linear_velocity = 0.0
        angular_velocity = 0.0

        if self.last_counts is not None:
            dt = (now_ns - self.last_time_ns) / 1e9
            dc_left = count_left - self.last_counts[0]
            dc_right = count_right - self.last_counts[1]
            if 0.0 < dt <= 5.0 and max(abs(dc_left), abs(dc_right)) < 5000:
                dl = dc_left * self.encoder_sign1 * self.meters_per_count_left
                dr = dc_right * self.encoder_sign2 * self.meters_per_count_right
                ds = (dl + dr) / 2.0
                dtheta = (dr - dl) / self.wheel_track

                if abs(dtheta) < 1e-9:
                    self.x += ds * math.cos(self.yaw)
                    self.y += ds * math.sin(self.yaw)
                else:
                    radius = ds / dtheta
                    self.x += radius * (math.sin(self.yaw + dtheta) - math.sin(self.yaw))
                    self.y -= radius * (math.cos(self.yaw + dtheta) - math.cos(self.yaw))

                self.yaw = math.atan2(math.sin(self.yaw + dtheta), math.cos(self.yaw + dtheta))
                linear_velocity = ds / dt
                angular_velocity = dtheta / dt
            else:
                self.get_logger().warning('Skipped encoder jump or stale STATE; rebasing counters')

        self.last_counts = counts
        self.last_time_ns = now_ns

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2)
        odom.twist.twist.linear.x = linear_velocity
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.angular.z = angular_velocity
        # Provisional covariances for visualization only; not calibrated for EKF.
        for index in (14, 21, 28):
            odom.pose.covariance[index] = 1e6
            odom.twist.covariance[index] = 1e6
        odom.pose.covariance[0] = 0.25
        odom.pose.covariance[7] = 0.25
        odom.pose.covariance[35] = 0.25
        odom.twist.covariance[0] = 0.25
        odom.twist.covariance[7] = 0.01  # Nonholonomic constraint.
        odom.twist.covariance[35] = 0.25
        self.publisher.publish(odom)

        self.message_count += 1
        if self.message_count % 5 == 0:
            self.get_logger().info(
                f'count1={count_left}, count2={count_right}, '
                f'x={self.x:.3f} m, y={self.y:.3f} m, yaw={math.degrees(self.yaw):.1f} deg'
            )


def main():
    rclpy.init()
    node = WheelOdometryNode()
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
