#!/usr/bin/env python3
import csv
import os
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
        super().__init__('encoder_calibration_v52')

        self.session = os.environ['GPSROBOT_V4_CALIBRATION_SESSION']
        self.speed_centi = 30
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
            'speed': 8 if direction == 'STOP' else self.speed_centi,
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

        if self.state is None or now-self.state_rx > 0.30:
            raise RuntimeError('ESP32 status timeout')

    def stop(self):
        for _ in range(10):
            self.send('STOP')
            self.spin_for(0.05)

    def emergency_stop(self):
        msg = String()
        msg.data = 'ENCODER_V52_ABORT'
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
        'encoder_v52_3m_' +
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
                'mode', 'distance_m', 'speed_cmd_m_s',
                'fault', 'imu_valid'
            ])

            yaw0 = float(node.imu['yaw_relative_rad'])
            start = time.monotonic()

            def record(phase):
                s = node.state or {}
                i = node.imu or {}
                writer.writerow([
                    phase,
                    time.monotonic()-start,
                    s.get('count1', ''),
                    s.get('count2', ''),
                    i.get('yaw_relative_rad', ''),
                    i.get('yaw_rate_rad_s', ''),
                    s.get('rpm1', ''),
                    s.get('rpm2', ''),
                    s.get('pwm1', ''),
                    s.get('pwm2', ''),
                    s.get('mode', ''),
                    safe_distance(),
                    node.speed_centi/100.0 if phase == 'RUN' else 0.0,
                    node.fault or '',
                    i.get('valid', False)
                ])
                f.flush()

            n10 = int(node.state['count1'])
            n20 = int(node.state['count2'])

            k1 = math.pi * 0.20 / 1102.0
            k2 = math.pi * 0.20 / 1040.0

            def distance():
                d1 = (n10-int(node.state['count1'])) * k1
                d2 = (n20-int(node.state['count2'])) * k2
                return (d1+d2)/2.0

            def safe_distance():
                try:
                    return distance()
                except (KeyError, TypeError, ValueError):
                    return ''

            last_motion = time.monotonic()
            last_counts = (n10, n20)
            active_seen = False

            record("START")

            try:
                while distance() < 2.95:
                    if time.monotonic()-start > 25:
                        raise RuntimeError("Distance timeout")

                    d = distance()

                    if d < -0.02:
                        raise RuntimeError("Encoder direction error")

                    if d < 2.10:
                        speed = 30
                    elif d < 2.70:
                        speed = round(30-20*(d-2.10)/0.60)
                    else:
                        speed = 10

                    node.speed_centi = max(
                        10, min(node.speed_centi, speed)
                    )

                    print(
                        f"S={d:.3f}/3.000 m | "
                        f"V={node.speed_centi/100:.2f} m/s",
                        end=chr(13), flush=True
                    )
                    node.check()
                    node.send("FORWARD", released=False)
                    node.spin_for(0.05)
                    node.check()
                    record("RUN")

                    now = time.monotonic()
                    mode = int(node.state['mode'])

                    counts = (
                        int(node.state['count1']),
                        int(node.state['count2'])
                    )

                    if counts != last_counts:
                        last_motion = now
                        last_counts = counts

                    if mode == 2:
                        active_seen = True

                    if active_seen and mode != 2:
                        raise RuntimeError(
                            'ESP32 stopped during RUN'
                        )

                    if now-start > 1.5 and not active_seen:
                        raise RuntimeError(
                            'ESP32 did not enter RUN mode'
                        )

                    if now-last_motion > 1.2:
                        raise RuntimeError(
                            'Encoder movement timeout'
                        )

                    yaw = float(node.imu['yaw_relative_rad'])
                    error = math.atan2(
                        math.sin(yaw-yaw0),
                        math.cos(yaw-yaw0)
                    )

                    if abs(error) > math.radians(10):
                        raise RuntimeError("Heading deviation > 10 deg")

            except (Exception, KeyboardInterrupt) as exc:
                original_fault = str(exc) or 'KeyboardInterrupt'
                if rclpy.ok():
                    node.emergency_stop()
                    node.fault = original_fault
                    record("ABORT")
                    for _ in range(30):
                        node.spin_for(0.1)
                        node.fault = original_fault
                        record("ABORT_STOP")
                raise
            finally:
                if rclpy.ok():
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

                if (
                    node.idle()
                    and abs(float(node.state['rpm1'])) < 0.7
                    and abs(float(node.state['rpm2'])) < 0.7
                    and current == previous
                ):
                    stable += 1
                else:
                    stable = 0

                previous = current

                if stable >= 10:
                    break
            else:
                raise RuntimeError("Stop not confirmed")

            record("END")
            print()
            print(f"ENCODER DISTANCE = {distance():.3f} m")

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
