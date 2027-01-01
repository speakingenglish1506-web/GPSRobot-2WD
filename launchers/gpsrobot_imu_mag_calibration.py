#!/usr/bin/env python3
"""HWT905-RS485 magnetic calibration; no ROS or motor commands."""
import time

PORT = '/dev/gpsrobot_imu'
BAUD = 230400


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return crc.to_bytes(2, 'little')


def packet(reg, value):
    body = bytes([0x50, 0x06]) + reg.to_bytes(2, 'big') + value.to_bytes(2, 'big')
    return body + crc16(body)


def write_reg(s, reg, value):
    request = packet(reg, value)
    s.reset_input_buffer()
    s.write(request)
    s.flush()
    reply = s.read(8)
    if reply != request:
        raise RuntimeError(f'ACK failed for 0x{reg:02X}: {reply.hex(" ")}')
    print(f'ACK 0x{reg:02X} = 0x{value:04X}', flush=True)
    time.sleep(0.5)


def run(s):
    active = False
    try:
        write_reg(s, 0x69, 0xB588)
        active = True  # Even if ACK is lost, attempt to exit calibration.
        write_reg(s, 0x01, 0x0007)
        print('MAGNETIC CALIBRATION STARTED')
        for axis in ('X', 'Y', 'Z'):
            input(f'Xoay cham quanh truc {axis} 3 vong (360 do/vong), xong nhan Enter: ')
        input('Dat IMU nam yen. Nhan Enter de ket thuc va luu hieu chuan: ')
        write_reg(s, 0x69, 0xB588)
        write_reg(s, 0x01, 0x0000)
        active = False
        write_reg(s, 0x00, 0x0000)
        print('CALIBRATION COMMANDS ACKNOWLEDGED (accuracy not verified)')
    finally:
        if active:
            try:
                write_reg(s, 0x69, 0xB588)
                write_reg(s, 0x01, 0x0000)
                print('Exited calibration; no save command sent. RAM settings may have changed.')
            except Exception as exc:
                print(f'WARNING: cannot confirm exit from calibration: {exc}')


def main():
    import serial
    print('HWT905-RS485: magnetic calibration; writes and saves sensor settings.')
    print('Stop other IMU readers. Check the voltage on the device label.')
    print('Keep away from steel, magnets, motors and laptop; use a nonmagnetic surface.')
    if input('Da xac nhan nguon dung thong so va san sang? Go YES: ').strip() != 'YES':
        print('Cancelled; no commands sent.')
        return 0
    try:
        with serial.Serial(PORT, BAUD, timeout=0.5, write_timeout=1, exclusive=True) as s:
            run(s)
        return 0
    except (KeyboardInterrupt, EOFError):
        print('\nInterrupted. Inspect messages above for exit status.')
        return 1
    except Exception as exc:
        print(f'ERROR: {exc}. Device state may be uncertain; do not assume saved.')
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
