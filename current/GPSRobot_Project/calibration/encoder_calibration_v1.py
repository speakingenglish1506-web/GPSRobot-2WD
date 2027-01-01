#!/usr/bin/env python3

import csv
import re
import time
import statistics
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class EncoderCalibration(Node):

    def __init__(self):
        super().__init__('encoder_calibration_v1')

        self.counts = None
        self.received = 0.0
        self.sequence = 0

        self.sub = self.create_subscription(
            String,
            '/gpsrobot/real/esp32_status',
            self.callback,
            10
        )

    def callback(self, msg):
        a = re.search(r'\bcount1=(-?\d+)', msg.data)
        b = re.search(r'\bcount2=(-?\d+)', msg.data)
        mode = re.search(r'\bmode=(\d+)', msg.data)
        p1 = re.search(r'\bpwm1=(-?\d+)', msg.data)
        p2 = re.search(r'\bpwm2=(-?\d+)', msg.data)

        if not all((a, b, mode, p1, p2)):
            return

        if any(int(m.group(1)) != 0 for m in (mode, p1, p2)):
            raise RuntimeError('ESP32 không ở trạng thái IDLE/PWM=0')

        self.counts = (
            int(a.group(1)),
            int(b.group(1))
        )

        self.received = time.monotonic()
        self.sequence += 1

    def read_counts(self):
        deadline = time.monotonic() + 8
        last_sequence = self.sequence
        samples = []

        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

            if self.sequence == last_sequence:
                continue

            last_sequence = self.sequence

            if time.monotonic() - self.received > 2:
                continue

            samples.append(self.counts)
            samples = samples[-3:]

            if len(samples) == 3 and len(set(samples)) == 1:
                return samples[-1]

        raise RuntimeError(
            'Không nhận được encoder ổn định. '
            'Kiểm tra Serial Bridge và giữ bánh đứng yên.'
        )


def main():

    rclpy.init()
    node = EncoderCalibration()

    try:
        print('\n===== GPSROBOT ENCODER CALIBRATION V1 =====')
        print('Ngắt nguồn động lực. Chỉ cấp USB ESP32.')
        print('Quay bánh bằng tay theo chiều tiến.')
        print('Thông số hiện tại: 998.4 xung/vòng\n')

        turns = 10
        reference = 998.4
        rows = []

        print('Đang chờ encoder...')
        print('Encoder hiện tại:', node.read_counts())

        for index, name in enumerate(['TRAI', 'PHAI']):

            for trial in range(1, 4):

                print(f'\n--- BANH {name} | LAN {trial}/3 ---')

                input('Giữ bánh đứng yên, nhấn Enter bắt đầu...')
                before = node.read_counts()

                print('Số xung ban đầu:', before)

                input(
                    f'Quay bánh {name} đúng {turns} vòng '
                    'theo chiều tiến, dừng bánh rồi nhấn Enter...'
                )

                after = node.read_counts()

                delta = after[index] - before[index]
                other = after[1-index] - before[1-index]

                if delta == 0:
                    raise RuntimeError('Encoder không thay đổi.')

                if abs(other) > 2:
                    raise RuntimeError(
                        'Bánh còn lại đã chuyển động. Đo lại.'
                    )

                cpr = abs(delta) / turns
                sign = 1 if delta > 0 else -1
                error = (cpr-reference)/reference*100

                rows.append({
                    'wheel': name,
                    'trial': trial,
                    'turns': turns,
                    'before': before[index],
                    'after': after[index],
                    'delta': delta,
                    'counts_per_rev': cpr,
                    'encoder_sign': sign,
                    'deviation_percent': error
                })

                print(f'Tổng xung       : {delta}')
                print(f'Xung/vòng       : {cpr:.3f}')
                print(f'Dấu encoder     : {sign}')
                print(f'Lệch cấu hình   : {error:+.2f}%')

        print('\n========== KET QUA ==========')

        for name in ['TRAI', 'PHAI']:

            selected = [r for r in rows if r['wheel'] == name]
            values = [r['counts_per_rev'] for r in selected]
            signs = {r['encoder_sign'] for r in selected}

            mean = statistics.mean(values)
            spread = (max(values)-min(values))/mean*100

            print(f'\nBánh {name}:')
            print(f'  Trung bình: {mean:.3f} xung/vòng')
            print(f'  Nhỏ nhất  : {min(values):.3f}')
            print(f'  Lớn nhất  : {max(values):.3f}')
            print(f'  Độ phân tán: {spread:.3f}%')
            print(f'  Dấu encoder: {signs}')

            if spread > 1 or len(signs) != 1:
                print('  CANH BAO: Cần đo lại.')

        path = Path.home() / 'GPSRobot_Project' / 'calibration'
        filename = path / (
            'encoder_' +
            datetime.now().strftime('%Y%m%d_%H%M%S') +
            '.csv'
        )

        with filename.open('w', newline='') as f:
            writer = csv.DictWriter(
                f, fieldnames=list(rows[0].keys())
            )
            writer.writeheader()
            writer.writerows(rows)

        print('\nĐã lưu báo cáo:', filename)
        print('Chưa tự động thay đổi thông số xe.')

    except (KeyboardInterrupt, RuntimeError) as e:
        print('\nDừng đo:', e)

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
