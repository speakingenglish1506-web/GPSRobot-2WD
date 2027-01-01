#!/usr/bin/env python3

import serial
import rclpy

from rclpy.node import Node
from std_msgs.msg import String


class STM32Bridge(Node):

    def __init__(self):
        super().__init__('stm32_bridge')

        self.declare_parameter('port', '/dev/ttyUSB1')
        self.declare_parameter('baud', 115200)

        self.port = (
            self.get_parameter('port')
            .get_parameter_value()
            .string_value
        )

        self.baud = (
            self.get_parameter('baud')
            .get_parameter_value()
            .integer_value
        )

        self.serial_port = serial.Serial(
            port=self.port,
            baudrate=self.baud,
            bytesize=8,
            parity=serial.PARITY_NONE,
            stopbits=1,
            timeout=1.0
        )

        self.serial_port.reset_input_buffer()
        self.serial_port.reset_output_buffer()

        self.subscription = self.create_subscription(
            String,
            '/stm32/cmd',
            self.command_callback,
            10
        )

        self.response_publisher = self.create_publisher(
            String,
            '/stm32/response',
            10
        )

        self.get_logger().info(
            f'STM32 bridge started: {self.port} @ {self.baud}'
        )

    def command_callback(self, msg):

        command = msg.data.strip().upper()

        if command == '':
            return

        self.get_logger().info(
            f'ROS 2 -> STM32: {command}'
        )

        #
        # Chỉ gửi CR ở cuối.
        # Không gửi CR+LF để tránh lệnh bị lặp.
        #
        tx_data = (command + '\r').encode('utf-8')

        self.serial_port.reset_input_buffer()

        self.serial_port.write(tx_data)

        self.serial_port.flush()

        #
        # STM32 trả dạng:
        # ACK:FORWARD\r\n
        #
        rx_data = self.serial_port.read_until(b'\n')

        response = rx_data.decode(
            'utf-8',
            errors='replace'
        ).strip()

        if response == '':
            response = 'NO_RESPONSE'

        self.get_logger().info(
            f'STM32 -> ROS 2: {response}'
        )

        ros_response = String()

        ros_response.data = response

        self.response_publisher.publish(
            ros_response
        )

    def destroy_node(self):

        if self.serial_port.is_open:
            self.serial_port.close()

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = STM32Bridge()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()