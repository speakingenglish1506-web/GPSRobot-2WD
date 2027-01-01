#!/usr/bin/env python3
import math
import json
import time
import statistics
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String


class IMUBiasV3(Node):
    def __init__(self):
        super().__init__('gpsrobot_imu_bias_v3')

        self.bias = 0.0
        self.calibrated = False
        self.generation = None
        self.imu_valid = False
        self.imu_status_time = 0.0

        self.create_subscription(
            String,
            '/gpsrobot/real/imu_status',
            self.on_imu_status,
            10
        )
        self.rows = deque()
        self.state = None
        self.state_time = 0.0
        self.stationary_since = None

        self.pub = self.create_publisher(
            Imu,
            '/gpsrobot/real/imu_corrected_v3',
            qos_profile_sensor_data
        )

        self.create_subscription(
            Imu,
            '/gpsrobot/real/imu_gyro_for_ekf',
            self.on_imu,
            qos_profile_sensor_data
        )

        self.create_subscription(
            String,
            '/gpsrobot/real/esp32_status',
            self.on_state,
            10
        )

        self.get_logger().info(
            'IMU BIAS V3: waiting for stationary calibration'
        )

    def on_imu_status(self, msg):
        try:
            d = json.loads(msg.data)
            gen = d.get('generation')
            valid = d.get('valid') is True and gen is not None
        except (ValueError, TypeError):
            valid = False
            gen = None

        if not valid or gen != self.generation:
            self.bias = 0.0
            self.calibrated = False
            self.rows.clear()

        self.generation = gen
        self.imu_valid = valid
        self.imu_status_time = time.monotonic()

    def on_state(self, msg):
        if not msg.data.startswith('STATE,'):
            return

        try:
            d = dict(
                x.split('=', 1)
                for x in msg.data.split(',')[1:]
                if '=' in x
            )

            counts = (
                int(d['count1']),
                int(d['count2'])
            )

            stopped = (
                int(d['mode']) == 0
                and float(d['pwm1']) == 0
                and float(d['pwm2']) == 0
                and abs(float(d['rpm1'])) < 0.01
                and abs(float(d['rpm2'])) < 0.01
            )

            now = time.monotonic()

            unchanged = (
                self.state is not None
                and counts == self.state[0]
                and now - self.state_time <= 2.0
            )

            if stopped and unchanged:
                if self.stationary_since is None:
                    self.stationary_since = now
            else:
                self.stationary_since = None
                self.rows.clear()

            self.state = (counts, stopped)
            self.state_time = now

        except (KeyError, ValueError):
            self.state = None
            self.stationary_since = None
            self.rows.clear()

    def on_imu(self, msg):
        now = time.monotonic()
        if (not self.imu_valid
                or now-self.imu_status_time > 0.25):
            self.calibrated = False
            self.rows.clear()
            return

        wz = msg.angular_velocity.z

        if not math.isfinite(wz):
            return

        stationary = (
            self.state is not None
            and self.state[1]
            and now - self.state_time <= 1.5
            and self.stationary_since is not None
            and now - self.stationary_since >= 5.0
        )

        if stationary and abs(wz) < math.radians(1.0):
            self.rows.append((now, wz))

            while self.rows and now - self.rows[0][0] > 15.0:
                self.rows.popleft()

            if (
                len(self.rows) >= 150
                and self.rows[-1][0] - self.rows[0][0] >= 14.0
            ):
                values = [v for _, v in self.rows]
                candidate = statistics.mean(values)
                noise = statistics.stdev(values)

                if noise <= math.radians(0.25):
                    if not self.calibrated:
                        self.bias = candidate
                        self.calibrated = True
                    else:
                        self.bias = (
                            0.8 * self.bias
                            + 0.2 * candidate
                        )

                    self.get_logger().info(
                        f'BIAS={math.degrees(self.bias):.6f} deg/s | '
                        f'STD={math.degrees(noise):.6f} deg/s'
                    )

                self.rows.clear()
        else:
            self.rows.clear()

        if not self.calibrated:
            return

        msg.angular_velocity.z = wz - self.bias
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = IMUBiasV3()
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
