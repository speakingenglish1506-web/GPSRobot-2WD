#!/usr/bin/env python3

import sys
import time

import rclpy
from rclpy.node import Node

from std_msgs.msg import String

from PyQt5.QtCore import QTimer, Qt
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QApplication,
    QWidget,
    QLabel,
    QPushButton,
    QGridLayout,
    QVBoxLayout,
    QHBoxLayout,
    QFrame
)


class VehicleGuiNode(Node):

    def __init__(self):
        super().__init__('vehicle_gui')

        self.command_publisher = self.create_publisher(
            String,
            '/stm32/cmd',
            10
        )

        self.response_subscription = self.create_subscription(
            String,
            '/stm32/response',
            self.response_callback,
            10
        )

        self.last_response = 'Chưa có phản hồi'
        self.last_response_time = 0.0

        self.response_callback_gui = None

    def send_command(self, command):

        msg = String()
        msg.data = command

        self.command_publisher.publish(msg)

        self.get_logger().info(
            f'GUI -> STM32: {command}'
        )

    def response_callback(self, msg):

        self.last_response = msg.data

        self.last_response_time = time.time()

        self.get_logger().info(
            f'STM32 -> GUI: {msg.data}'
        )

        if self.response_callback_gui is not None:
            self.response_callback_gui(msg.data)


class VehicleControlGui(QWidget):

    def __init__(self, ros_node):
        super().__init__()

        self.ros_node = ros_node

        self.ros_node.response_callback_gui = (
            self.update_response
        )

        self.last_command = 'NONE'

        self.init_ui()

        self.ros_timer = QTimer()

        self.ros_timer.timeout.connect(
            self.process_ros
        )

        self.ros_timer.start(20)

        self.status_timer = QTimer()

        self.status_timer.timeout.connect(
            self.update_connection_status
        )

        self.status_timer.start(500)

    def init_ui(self):

        self.setWindowTitle(
            'ROS 2 Vehicle Control'
        )

        self.resize(
            700,
            600
        )

        main_layout = QVBoxLayout()

        title = QLabel(
            'ROS 2 VEHICLE CONTROL'
        )

        title.setAlignment(
            Qt.AlignCenter
        )

        title.setFont(
            QFont(
                'Arial',
                22,
                QFont.Bold
            )
        )

        main_layout.addWidget(title)

        line1 = QFrame()

        line1.setFrameShape(
            QFrame.HLine
        )

        main_layout.addWidget(line1)

        status_layout = QGridLayout()

        ros_text = QLabel(
            'ROS 2:'
        )

        self.ros_status = QLabel(
            'RUNNING'
        )

        stm_text = QLabel(
            'STM32:'
        )

        self.stm_status = QLabel(
            'WAITING'
        )

        status_layout.addWidget(
            ros_text,
            0,
            0
        )

        status_layout.addWidget(
            self.ros_status,
            0,
            1
        )

        status_layout.addWidget(
            stm_text,
            1,
            0
        )

        status_layout.addWidget(
            self.stm_status,
            1,
            1
        )

        main_layout.addLayout(
            status_layout
        )

        line2 = QFrame()

        line2.setFrameShape(
            QFrame.HLine
        )

        main_layout.addWidget(line2)

        control_layout = QGridLayout()

        self.forward_button = QPushButton(
            '▲\nTIẾN\n(W)'
        )

        self.left_button = QPushButton(
            '◀ TRÁI\n(A)'
        )

        self.stop_button = QPushButton(
            'STOP\nSPACE'
        )

        self.right_button = QPushButton(
            'PHẢI ▶\n(D)'
        )

        self.backward_button = QPushButton(
            '▼\nLÙI\n(S)'
        )

        buttons = [
            self.forward_button,
            self.left_button,
            self.stop_button,
            self.right_button,
            self.backward_button
        ]

        for button in buttons:

            button.setMinimumHeight(
                90
            )

            button.setFont(
                QFont(
                    'Arial',
                    14,
                    QFont.Bold
                )
            )

        self.stop_button.setMinimumHeight(
            100
        )

        control_layout.addWidget(
            self.forward_button,
            0,
            1
        )

        control_layout.addWidget(
            self.left_button,
            1,
            0
        )

        control_layout.addWidget(
            self.stop_button,
            1,
            1
        )

        control_layout.addWidget(
            self.right_button,
            1,
            2
        )

        control_layout.addWidget(
            self.backward_button,
            2,
            1
        )

        main_layout.addLayout(
            control_layout
        )

        line3 = QFrame()

        line3.setFrameShape(
            QFrame.HLine
        )

        main_layout.addWidget(line3)

        info_layout = QGridLayout()

        info_layout.addWidget(
            QLabel('Lệnh hiện tại:'),
            0,
            0
        )

        self.command_label = QLabel(
            'NONE'
        )

        info_layout.addWidget(
            self.command_label,
            0,
            1
        )

        info_layout.addWidget(
            QLabel('STM32 phản hồi:'),
            1,
            0
        )

        self.response_label = QLabel(
            'Chưa có phản hồi'
        )

        info_layout.addWidget(
            self.response_label,
            1,
            1
        )

        main_layout.addLayout(
            info_layout
        )

        help_label = QLabel(
            'W = Tiến    '
            'S = Lùi    '
            'A = Trái    '
            'D = Phải    '
            'SPACE = STOP'
        )

        help_label.setAlignment(
            Qt.AlignCenter
        )

        main_layout.addWidget(
            help_label
        )

        self.setLayout(
            main_layout
        )

        self.forward_button.clicked.connect(
            lambda: self.send_command(
                'FORWARD'
            )
        )

        self.backward_button.clicked.connect(
            lambda: self.send_command(
                'BACKWARD'
            )
        )

        self.left_button.clicked.connect(
            lambda: self.send_command(
                'LEFT'
            )
        )

        self.right_button.clicked.connect(
            lambda: self.send_command(
                'RIGHT'
            )
        )

        self.stop_button.clicked.connect(
            lambda: self.send_command(
                'STOP'
            )
        )

    def send_command(self, command):

        self.last_command = command

        self.command_label.setText(
            command
        )

        self.response_label.setText(
            'Đang chờ STM32...'
        )

        self.ros_node.send_command(
            command
        )

    def update_response(self, response):

        self.response_label.setText(
            response
        )

    def update_connection_status(self):

        elapsed = (
            time.time()
            -
            self.ros_node.last_response_time
        )

        if elapsed < 3.0:

            self.stm_status.setText(
                'CONNECTED'
            )

        else:

            self.stm_status.setText(
                'WAITING'
            )

    def process_ros(self):

        rclpy.spin_once(
            self.ros_node,
            timeout_sec=0.0
        )

    def keyPressEvent(self, event):

        if event.isAutoRepeat():
            return

        key = event.key()

        if key == Qt.Key_W:

            self.send_command(
                'FORWARD'
            )

        elif key == Qt.Key_S:

            self.send_command(
                'BACKWARD'
            )

        elif key == Qt.Key_A:

            self.send_command(
                'LEFT'
            )

        elif key == Qt.Key_D:

            self.send_command(
                'RIGHT'
            )

        elif key == Qt.Key_Space:

            self.send_command(
                'STOP'
            )

    def closeEvent(self, event):

        self.ros_node.send_command(
            'STOP'
        )

        event.accept()


def main(args=None):

    rclpy.init(args=args)

    ros_node = VehicleGuiNode()

    app = QApplication(
        sys.argv
    )

    window = VehicleControlGui(
        ros_node
    )

    window.show()

    exit_code = app.exec_()

    ros_node.destroy_node()

    rclpy.shutdown()

    sys.exit(
        exit_code
    )


if __name__ == '__main__':
    main()