#!/usr/bin/env python3
import math
import time
import json
import statistics
from pathlib import Path
from datetime import datetime

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

DIAMETER = 0.200
TRIALS = 3


class Calibration(Node):
    def __init__(self):
        super().__init__('gpsrobot_encoder_calibration_v3')
        self.latest = None
        self.create_subscription(
            String,
            '/gpsrobot/real/esp32_status',
            self.callback,
            10
        )

    def callback(self, msg):
        if not msg.data.startswith('STATE,'):
            return

        try:
            d = dict(
                x.split('=', 1)
                for x in msg.data.split(',')[1:]
                if '=' in x
            )

            self.latest = {
                'count1': int(d['count1']),
                'count2': int(d['count2']),
                'stopped': (
                    int(d['mode']) == 0
                    and float(d['pwm1']) == 0
                    and float(d['pwm2']) == 0
                    and abs(float(d['rpm1'])) < 0.01
                    and abs(float(d['rpm2'])) < 0.01
                ),
                'time': time.monotonic()
            }
        except (KeyError, ValueError):
            self.latest = None

    def snapshot(self):
        self.latest = None
        start = time.monotonic()
        stable_since = None
        previous = None

        while time.monotonic() - start < 12:
            rclpy.spin_once(self, timeout_sec=0.1)
            now = time.monotonic()
            d = self.latest

            if (
                d is None
                or not d['stopped']
                or now - d['time'] > 1.5
            ):
                stable_since = None
                previous = None
                continue

            counts = (d['count1'], d['count2'])

            if counts != previous:
                previous = counts
                stable_since = now

            if now - stable_since >= 2.0:
                return counts

        raise RuntimeError(
            'No stable stopped encoder state'
        )


def main():
    rclpy.init()
    node = Calibration()
    results = []

    try:
        print('\n===== ENCODER CALIBRATION V3 =====')
        print('Read-only. No motor commands.')
        print('Wheel diameter:', DIAMETER, 'm')

        for i in range(TRIALS):
            print(f'\n===== TRIAL {i+1}/{TRIALS} =====')

            input(
                'Xe dung yen tai vach xuat phat. '
                'Nhan ENTER: '
            )

            c0 = node.snapshot()
            print('START COUNTS:', c0)

            input(
                'Lai xe tien thang den vach dich, '
                'STOP tren App, sau do nhan ENTER: '
            )

            c1 = node.snapshot()
            print('END COUNTS:', c1)

            distance = float(input(
                'Nhap quang duong thuc te (m): '
            ))

            if not math.isfinite(distance) or distance < 2:
                raise ValueError(
                    'Distance must be at least 2 m'
                )

            dc1 = c1[0] - c0[0]
            dc2 = c1[1] - c0[1]

            if dc1 == 0 or dc2 == 0:
                raise RuntimeError('Encoder count is zero')

            n1 = abs(dc1) * math.pi * DIAMETER / distance
            n2 = abs(dc2) * math.pi * DIAMETER / distance

            row = {
                'trial': i+1,
                'distance_m': distance,
                'delta_count1': dc1,
                'delta_count2': dc2,
                'counts_per_rev_1': n1,
                'counts_per_rev_2': n2
            }

            results.append(row)

            print(f'Delta count 1: {dc1}')
            print(f'Delta count 2: {dc2}')
            print(f'Encoder 1: {n1:.4f} count/rev')
            print(f'Encoder 2: {n2:.4f} count/rev')

        a = [r['counts_per_rev_1'] for r in results]
        b = [r['counts_per_rev_2'] for r in results]

        m1 = statistics.mean(a)
        m2 = statistics.mean(b)

        cv1 = statistics.stdev(a) / m1 * 100
        cv2 = statistics.stdev(b) / m2 * 100

        repeatability_pass = max(cv1, cv2) <= 1.0

        print('\n===== FINAL CALIBRATION =====')
        print(f'Encoder 1: {m1:.6f} count/rev')
        print(f'Encoder 2: {m2:.6f} count/rev')
        print(f'CV encoder 1: {cv1:.4f}%')
        print(f'CV encoder 2: {cv2:.4f}%')
        print('REPEATABILITY:',
              'PASS' if repeatability_pass else 'FAIL')

        path = (
            Path.home() / 'GPSRobot_Project/logs'
            / (
                'encoder_calibration_v3_'
                + datetime.now().strftime('%Y%m%d_%H%M%S')
                + '.json'
            )
        )

        path.parent.mkdir(parents=True, exist_ok=True)

        path.write_text(json.dumps({
            'wheel_diameter_m': DIAMETER,
            'counts_per_rev_1': m1,
            'counts_per_rev_2': m2,
            'cv1_percent': cv1,
            'cv2_percent': cv2,
            'repeatability_pass': repeatability_pass,
            'trials': results
        }, indent=2))

        print('Saved:', path)
        print('Parameters NOT applied automatically.')

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
