#!/usr/bin/env python3

import time
import cv2
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


class CameraNode(Node):

    def __init__(self):
        super().__init__('gpsrobot_camera_node')

        self.cap = cv2.VideoCapture(
            '/dev/gpsrobot_camera',
            cv2.CAP_V4L2
        )

        if not self.cap.isOpened():
            self.cap.release()
            raise RuntimeError('Cannot open C920')

        self.cap.set(
            cv2.CAP_PROP_FOURCC,
            cv2.VideoWriter_fourcc(*'MJPG')
        )

        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_FPS, 30)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        self.publisher = self.create_publisher(
            CompressedImage,
            '/gpsrobot/camera/image_raw/compressed',
            qos_profile_sensor_data
        )

        self.frames = 0
        self.lastTime = time.monotonic()
        self.timer = self.create_timer(
            1.0 / 30.0,
            self.readCamera
        )

        self.get_logger().info('C920 CAMERA READY')

    def readCamera(self):
        ret, frame = self.cap.read()

        if not ret:
            self.get_logger().error(
                'Camera frame lost',
                throttle_duration_sec=2.0
            )
            return

        stamp = self.get_clock().now().to_msg()

        ok, encoded = cv2.imencode(
            '.jpg',
            frame,
            [cv2.IMWRITE_JPEG_QUALITY, 80]
        )

        if not ok:
            return

        msg = CompressedImage()
        msg.header.stamp = stamp
        msg.header.frame_id = 'camera_link'
        msg.format = 'jpeg'
        msg.data = encoded.tobytes()

        self.publisher.publish(msg)

        self.frames += 1
        now = time.monotonic()
        elapsed = now - self.lastTime

        if elapsed >= 2.0:
            fps = self.frames / elapsed

            self.get_logger().info(
                f'CAMERA OK | '
                f'{frame.shape[1]}x{frame.shape[0]} | '
                f'FPS={fps:.1f}'
            )

            self.frames = 0
            self.lastTime = now

    def destroy_node(self):
        self.cap.release()
        super().destroy_node()


def main():
    rclpy.init()
    node = None

    try:
        node = CameraNode()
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
