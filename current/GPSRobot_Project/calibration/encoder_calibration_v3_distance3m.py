#!/usr/bin/env python3
import csv
import json
import math
import time
import uuid
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from sensor_msgs.msg import CompressedImage


class CalibrationV3(Node):
    def __init__(self):
        super().__init__('encoder_calibration_v3')

        self.session = uuid.uuid4().hex
        self.seq = 0
        self.press = 0
        self.imu = None
        self.state = None
        self.imu_rx = 0.0
        self.state_rx = 0.0
        self.camera_rx = 0.0
        self.fault = None
        self.generation = None

        self.pub = self.create_publisher(
            String,
            '/gpsrobot/control/manual_speed_request_v1', 10
        )

        self.stop_pub = self.create_publisher(
            String, '/gpsrobot/control/stop_request', 10
        )

        self.create_subscription(
            String, '/gpsrobot/real/imu_status',
            self.on_imu, 10
        )

        self.create_subscription(
            String, '/gpsrobot/real/esp32_status',
            self.on_state, 10
        )

        self.create_subscription(
            String, '/gpsrobot/control/manual_guard',
            self.on_guard, 10
        )

        self.create_subscription(
            CompressedImage,
            '/gpsrobot/camera/image_raw/compressed',
            self.on_camera, qos_profile_sensor_data
        )

    def on_camera(self, msg):
        self.camera_rx = time.monotonic()

    def on_imu(self, msg):
        try:
            self.imu = json.loads(msg.data)
            self.imu_rx = time.monotonic()
        except Exception:
            self.imu = None

    def on_state(self, msg):
        if msg.data.startswith(
            ('FAULT', 'ERR', 'WATCHDOG')
        ):
            self.fault = msg.data

        if msg.data.startswith('STATE,'):
            self.state = dict(
                x.split('=', 1)
                for x in msg.data.split(',')[1:]
                if '=' in x
            )
            self.state_rx = time.monotonic()

    def on_guard(self, msg):
        try:
            data = json.loads(msg.data)
            if data.get('session') == self.session:
                self.fault = data.get(
                    'reason', 'MANUAL GUARD STOP'
                )
        except Exception:
            self.fault = 'Invalid guard feedback'

    def send(self, direction='STOP', released=True):
        self.seq += 1
        msg = String()
        msg.data = json.dumps({
            'session': self.session,
            'seq': self.seq,
            'press': self.press,
            'dir': direction,
            'released': released,
            'speed': 8 if direction == 'STOP' else 30,
            'turn': 40,
            'stamp_ns': time.monotonic_ns()
        })
        self.pub.publish(msg)

    def spin_for(self, duration):
        end = time.monotonic() + duration
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)

    def check(self):
        now = time.monotonic()

        if self.fault:
            raise RuntimeError(self.fault)

        if self.imu is None:
            raise RuntimeError('No IMU')

        if self.imu.get('valid') is not True:
            raise RuntimeError('IMU invalid')

        if self.imu.get('hold') is not False:
            raise RuntimeError('IMU HOLD')

        if now - self.imu_rx > 0.25:
            raise RuntimeError('IMU timeout')

        stamp = float(self.imu['sample_monotonic_s'])
        yaw = float(self.imu['yaw_relative_rad'])
        rate = float(self.imu['yaw_rate_rad_s'])

        if not all(math.isfinite(x)
                   for x in (stamp, yaw, rate)):
            raise RuntimeError('IMU nonfinite')

        if not 0 <= now - stamp <= 0.25:
            raise RuntimeError('IMU stale')

        if self.generation is not None:
            if self.imu['generation'] != self.generation:
                raise RuntimeError('IMU reset')

        if now - self.camera_rx > 0.5:
            raise RuntimeError('Camera timeout')

        if self.state is None or now-self.state_rx > 1.5:
            raise RuntimeError('ESP32 status timeout')

    def stop(self):
        for _ in range(10):
            self.send('STOP')
            self.spin_for(0.05)

    def emergency_stop(self):
        msg = String()
        msg.data = 'ENCODER_V3_ABORT'
        self.stop_pub.publish(msg)
        self.stop()

    def idle(self):
        return (
            self.state is not None
            and int(self.state['mode']) == 0
            and int(self.state['pwm1']) == 0
            and int(self.state['pwm2']) == 0
        )


def main():
    rclpy.init()
    node = CalibrationV3()

    path = Path.home() / 'GPSRobot_Project/calibration'
    file = path / (
        'encoder_v3_distance3m_' +
        datetime.now().strftime('%Y%m%d_%H%M%S') +
        '.csv'
    )

    try:
        node.spin_for(3)
        node.check()

        if not node.idle():
            raise RuntimeError('ESP32 not IDLE')

        print('PRECHECK OK')
        print('IMU, CAMERA, ESP32: OK')
        print('Van toc dat: 0.30 m/s')
        print('Quang duong dat: 3.00 m')
        print('Cho xac nhan bat dau bai thu.')
        print('CSV:', file)

        node.generation = node.imu['generation']

        input("Kiem tra khu vuc an toan, nhan ENTER de chay: ")

        node.spin_for(1)
        node.check()

        if not node.idle():
            raise RuntimeError("ESP32 not IDLE")

        node.stop()
        node.check()

        if not node.idle():
            raise RuntimeError("ESP32 not IDLE after STOP")

        node.press += 1

        with file.open('w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow([
                'phase', 'time_s', 'count1', 'count2',
                'yaw_rad', 'yaw_rate_rad_s',
                'rpm1', 'rpm2', 'pwm1', 'pwm2',
                'mode'
            ])

            yaw0 = float(node.imu['yaw_relative_rad'])
            start = time.monotonic()

            def record(phase):
                s = node.state
                i = node.imu
                writer.writerow([
                    phase,
                    time.monotonic()-start,
                    s['count1'],
                    s['count2'],
                    i['yaw_relative_rad'],
                    i['yaw_rate_rad_s'],
                    s['rpm1'],
                    s['rpm2'],
                    s['pwm1'],
                    s['pwm2'],
                    s['mode']
                ])
                f.flush()

            count1_start = int(node.state['count1'])
            count2_start = int(node.state['count2'])

            target = 3.0
            cpr1 = 1102.0
            cpr2 = 1040.0
            circumference = math.pi * 0.20

            def distance():
                n1 = count1_start - int(node.state['count1'])
                n2 = count2_start - int(node.state['count2'])
                d1 = n1 * circumference / cpr1
                d2 = n2 * circumference / cpr2
                return (d1 + d2) / 2.0

            record("START")

            try:
                while distance() < target - 0.35:
                    if time.monotonic()-start > 25:
                        raise RuntimeError("Distance timeout")

                    if distance() < -0.02:
                        raise RuntimeError("Encoder direction error")

                    print(
                        f"Quang duong: {distance():.3f} / 3.000 m",
                        end=chr(13), flush=True
                    )
                    node.check()
                    node.send("FORWARD", released=False)
                    node.spin_for(0.05)
                    node.check()
                    record("RUN")

                    yaw = float(node.imu['yaw_relative_rad'])
                    error = math.atan2(
                        math.sin(yaw-yaw0),
                        math.cos(yaw-yaw0)
                    )

                    if abs(error) > math.radians(10):
                        raise RuntimeError("Heading deviation > 10 deg")

            finally:
                node.stop()

            deadline = time.monotonic()+5
            stable = 0
            previous = None
            last_rx = -1

            while time.monotonic() < deadline:
                node.spin_for(0.1)
                node.check()
                record("STOP")

                if node.state_rx == last_rx:
                    continue

                last_rx = node.state_rx

                current = (
                    node.state['count1'],
                    node.state['count2']
                )

                if node.idle() and current == previous:
                    stable += 1
                else:
                    stable = 0

                previous = current

                if stable >= 2:
                    break
            else:
                raise RuntimeError("Stop not confirmed")

            record("END")
            print()
            print(f"QUANG DUONG ENCODER: {distance():.3f} m")

        print("XE DA DUNG")
        print("DA LUU:", file)

    except (Exception, KeyboardInterrupt) as e:
        print('DUNG KIEM TRA:', e)
        if rclpy.ok():
            node.emergency_stop()

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
