#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Float64MultiArray


class FourWDHelper(Node):

    def __init__(self):
        super().__init__('four_wd_helper')

        # Thông số xe hiện tại
        self.wheelbase = 2.8
        self.track_width = 1.5
        self.wheel_radius = 0.325

        self.timeout = 2.0

        self.last_cmd_time = self.get_clock().now()

        self.front_right_speed = 0.0
        self.front_left_speed = 0.0

        # Nhận cùng lệnh mà Ackermann controller đang nhận
        self.subscription = self.create_subscription(
            TwistStamped,
            '/ackermann_steering_controller/reference',
            self.cmd_callback,
            10
        )

        # Gửi tốc độ cho 2 bánh trước
        self.publisher = self.create_publisher(
            Float64MultiArray,
            '/front_wheel_velocity_controller/commands',
            10
        )

        self.timer = self.create_timer(
            0.05,
            self.publish_front_wheels
        )

        self.get_logger().info('4WD helper started')

    def cmd_callback(self, msg):

        v = msg.twist.linear.x
        w = msg.twist.angular.z

        self.last_cmd_time = self.get_clock().now()

        # Xe đứng yên
        if abs(v) < 1e-6:
            self.front_right_speed = 0.0
            self.front_left_speed = 0.0
            return

        half_track = self.track_width / 2.0

        # Tốc độ tuyến tính tại bánh trước phải
        vx_fr = v + w * half_track
        vy_fr = w * self.wheelbase

        # Tốc độ tuyến tính tại bánh trước trái
        vx_fl = v - w * half_track
        vy_fl = w * self.wheelbase

        speed_fr = math.sqrt(
            vx_fr * vx_fr +
            vy_fr * vy_fr
        )

        speed_fl = math.sqrt(
            vx_fl * vx_fl +
            vy_fl * vy_fl
        )

        # Giữ chiều tiến / lùi
        direction = 1.0 if v >= 0.0 else -1.0

        # Đổi m/s -> rad/s
        self.front_right_speed = (
            direction * speed_fr / self.wheel_radius
        )

        self.front_left_speed = (
            direction * speed_fl / self.wheel_radius
        )

    def publish_front_wheels(self):

        elapsed = (
            self.get_clock().now() -
            self.last_cmd_time
        ).nanoseconds / 1e9

        # Nếu mất lệnh quá lâu thì dừng bánh trước
        if elapsed > self.timeout:
            self.front_right_speed = 0.0
            self.front_left_speed = 0.0

        msg = Float64MultiArray()

        msg.data = [
            self.front_right_speed,
            self.front_left_speed
        ]

        self.publisher.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = FourWDHelper()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()