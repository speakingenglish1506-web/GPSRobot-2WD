#!/usr/bin/env python3
"""HWT905 RS485 relative heading test; read-only Modbus 03. No ROS or GPS.
The operator supplies approximate geometric reference angles, not true north.
"""
import csv
import datetime
import json
import math
import os
from pathlib import Path
import shutil
import statistics
import struct
import subprocess
import time

PORT = '/dev/gpsrobot_imu'
BAUD = 230400


def crc16(data):
    crc = 0xffff
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xa001 if crc & 1 else crc >> 1
    return crc


def request(body):
    raw = bytes.fromhex(body)
    return raw + crc16(raw).to_bytes(2, 'little')


def decode(data, count):
    if len(data) != 5 + 2*count or data[:3] != bytes((0x50, 3, 2*count)):
        return None
    if crc16(data[:-2]) != int.from_bytes(data[-2:], 'little'):
        return None
    return struct.unpack('>' + 'h'*count, data[3:-2])


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def summarize(rows):
    a = [r['yaw_deg'] for r in rows]
    if not a:
        raise ValueError('No valid samples')
    c = statistics.mean(math.cos(math.radians(x)) for x in a)
    s = statistics.mean(math.sin(math.radians(x)) for x in a)
    if math.hypot(c, s) < .8:
        raise ValueError('Heading not concentrated; cannot calculate reliable mean')
    mean = math.degrees(math.atan2(s, c))
    dev = sorted(abs(wrap(x - mean)) for x in a)
    return {'samples': len(a), 'mean_yaw_deg': mean,
            'rms_deg': math.sqrt(statistics.mean(v*v for v in dev)),
            'p95_deg': dev[math.ceil(.95*len(dev))-1],
            'max_deviation_deg': dev[-1],
            'gyro_z_mean_deg_s': statistics.mean(r['gyro_z_deg_s'] for r in rows),
            'gyro_z_std_deg_s': statistics.pstdev(r['gyro_z_deg_s'] for r in rows),
            'mean_roll_deg': statistics.mean(r['roll_deg'] for r in rows),
            'mean_pitch_deg': statistics.mean(r['pitch_deg'] for r in rows)}


def read(dev, body, n):
    dev.reset_input_buffer()
    dev.write(request(body))
    return decode(dev.read(5+2*n), n)


def capture(dev, seconds, phase, target, writer):
    start = time.monotonic()
    deadline = start + seconds
    tick = start
    rows = []
    bad = 0
    while time.monotonic() < deadline:
        v = read(dev, '50 03 00 37 00 09', 9)
        if v is None:
            bad += 1
        else:
            row = {'phase': phase, 'target_deg': target,
                   't_s': time.monotonic()-start,
                   'roll_deg': v[6]*180/32768, 'pitch_deg': v[7]*180/32768,
                   'yaw_deg': v[8]*180/32768, 'gyro_z_deg_s': v[2]*2000/32768}
            writer.writerow(row)
            rows.append(row)
        tick += .2
        time.sleep(max(0, tick-time.monotonic()))
    return rows, bad


def run():
    import serial
    os.umask(0o077)
    path = Path(PORT).resolve(strict=True)
    if not path.is_char_device():
        raise RuntimeError(f'Not a serial device: {path}')
    if shutil.which('fuser') and subprocess.run(['fuser',str(path)],capture_output=True).returncode == 0:
        raise RuntimeError(f'Port busy: {path}. Stop old ROS/test processes first.')
    out = Path.home()/'GPSRobot_Backups'/('IMU_ROTATION_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    out.mkdir(parents=True)
    report = {'reference': 'Manual geometric relative angle only, NOT surveyed true north', 'points': [], 'complete': False}
    print(f'Report folder: {out}', flush=True)
    try:
        with serial.Serial(PORT, BAUD, timeout=.15, write_timeout=.2, exclusive=True) as dev, (out/'imu.csv').open('w',newline='',encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=['phase','target_deg','t_s','roll_deg','pitch_deg','yaw_deg','gyro_z_deg_s'])
            writer.writeheader()
            mode = read(dev, '50 03 00 24 00 01',1)
            report['mode'] = mode[0] if mode else None
            if report['mode'] != 0:
                raise RuntimeError(f'Expected mode 0 (9-axis per current driver), got {report["mode"]}. No settings changed.')
            print('Mode 0; only read-register requests. 5 Hz polling.', flush=True)
            input('Align IMU +X to your 0-degree reference, flat and stationary. Press Enter: ')
            print('Initial settling: 20 s. Do not move.', flush=True)
            warm, bad = capture(dev,20,'warmup',0,writer)
            report['warmup_valid'] = len(warm)
            report['warmup_invalid'] = bad
            if len(warm)<90:
                raise RuntimeError('Insufficient valid warmup samples')
            zero = None
            for target in (0,90,180,270,360):
                if target:
                    input(f'Rotate IMU +X to {target} deg COUNTERCLOCKWISE from original 0, viewed from above. Hold flat; press Enter: ')
                print(f'{target} deg: settle 5 s, then capture 10 s. Do not touch.',flush=True)
                settle, bad1 = capture(dev,5,'settle',target,writer)
                rows,bad2 = capture(dev,10,'measure',target,writer)
                f.flush()
                if len(rows)<45 or len(settle)<22:
                    raise RuntimeError(f'Insufficient valid samples at {target} deg')
                stats = summarize(rows)
                if zero is None: zero=stats['mean_yaw_deg']
                relative = wrap(stats['mean_yaw_deg']-zero)
                stats.update(target_deg=target,relative_yaw_deg=relative,
                             relative_error_deg=wrap(relative-target), invalid_frames=bad1+bad2)
                report['points'].append(stats)
                print(f'Target {target:3d} | Raw mean {stats["mean_yaw_deg"]:8.3f} | Relative {relative:8.3f} | Error {stats["relative_error_deg"]:+7.3f} | P95 {stats["p95_deg"]:.3f} | Max {stats["max_deviation_deg"]:.3f}',flush=True)
            report['complete']=True
            report['max_abs_relative_error_deg']=max(abs(p['relative_error_deg']) for p in report['points'])
            report['return_to_zero_error_deg']=report['points'][-1]['relative_error_deg']
            report['note']='Relative comparison assumes accurate manual reference and positive CCW yaw. No absolute heading accuracy claim.'
    finally:
        (out/'report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
        print('\n===== IMU ROTATION REPORT =====')
        print(json.dumps(report,indent=2))
        print(f'Saved: {out}')


if __name__ == '__main__':
    try:
        run()
    except (KeyboardInterrupt, EOFError):
        print('Stopped; no configuration modified.')
        raise SystemExit(1)
    except Exception as e:
        print(f'TEST STOPPED: {e}')
        raise SystemExit(1)
