import serial
import time
import select
import sys
import re
import csv
import math
from datetime import datetime
from pathlib import Path

PORT = "/dev/gpsrobot_esp32"
BAUD = 115200
V = 1.0
MAX_TIME = 30.0
CPR_OLD = 998.4

def send(cmd):
    ser.write((cmd + "\n").encode())

def receive():
    lines = []
    while ser.in_waiting:
        line = ser.readline().decode(errors="replace").strip()
        if line:
            lines.append(line)
    return lines

def stop():
    for _ in range(3):
        send("STOP")
        time.sleep(0.05)

def get_state():
    send("STATUS")
    deadline = time.monotonic() + 0.25
    while time.monotonic() < deadline:
        for line in receive():
            if line.startswith(("FAULT", "ERR", "WATCHDOG")):
                raise RuntimeError(line)
            if line.startswith("STATE,"):
                return dict(re.findall(
                    r"(\w+)=(-?\d+(?:\.\d+)?)", line
                ))
        time.sleep(0.005)
    raise RuntimeError("Mat phan hoi STATUS")

def counts(state):
    return int(state["count1"]), int(state["count2"])

def settled_counts():
    stop()
    receive()
    previous = None
    stable = 0
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        state = get_state()
        current = counts(state)

        if (
            current == previous
            and int(state["mode"]) == 0
            and int(state["pwm1"]) == 0
            and int(state["pwm2"]) == 0
        ):
            stable += 1
        else:
            stable = 0

        if stable >= 5:
            return current

        previous = current
        time.sleep(0.2)

    raise RuntimeError("Banh chua dung on dinh")

with serial.Serial(
    PORT, BAUD, timeout=0.03, write_timeout=0.1
) as ser:
    try:
        time.sleep(2)
        stop()
        ser.reset_input_buffer()
        send("PING")
        time.sleep(0.2)

        if "PONG GPSROBOT_MANUAL_SPEED_S2" not in receive():
            raise RuntimeError("Sai firmware S2")

        print("\n=== GPSROBOT ENCODER CALIBRATION V2 ===")
        print("Van toc dat:", V, "m/s")
        print("Gioi han moi luot:", MAX_TIME, "giay")
        print("Hai banh se quay dong thoi.")
        print("ENTER de dung, Ctrl+C de huy.")

        results = []

        for trial in range(1, 4):
            print(f"\n===== LAN DO {trial}/3 =====")
            print("Danh dau vi tri bat dau cua hai banh.")
            input("Khi xe da ke chac chan, nhan ENTER de chay: ")

            start1, start2 = settled_counts()
            send("ARM")
            time.sleep(0.05)

            if "OK ARM" not in receive():
                raise RuntimeError("ARM that bai")

            start_time = time.monotonic()
            last_display = 0

            try:
                while True:
                    now = time.monotonic()
                    elapsed = now - start_time

                    if elapsed >= MAX_TIME:
                        print("\nHet thoi gian do.")
                        break

                    if select.select([sys.stdin], [], [], 0)[0]:
                        sys.stdin.readline()
                        break

                    send(f"V={V:.2f},0.0")
                    state = get_state()

                    if int(state["mode"]) != 2:
                        raise RuntimeError("ESP32 khong o RUN")

                    c1, c2 = counts(state)

                    if now - last_display >= 0.5:
                        print(
                            f"\rT={elapsed:5.1f}s | "
                            f"ENC1={c1-start1:7d} | "
                            f"ENC2={c2-start2:7d} | "
                            f"RPM1={state['rpm1']} | "
                            f"RPM2={state['rpm2']}   ",
                            end="", flush=True
                        )
                        last_display = now

                    time.sleep(0.05)

            finally:
                stop()

            end1, end2 = settled_counts()
            delta1 = end1 - start1
            delta2 = end2 - start2

            print("\nDA DUNG HAI BANH")
            print("Delta encoder 1:", delta1)
            print("Delta encoder 2:", delta2)

            n1 = float(input("So vong thuc te banh 1: "))
            n2 = float(input("So vong thuc te banh 2: "))

            if not all(
                math.isfinite(n) and n > 0 for n in (n1, n2)
            ):
                raise ValueError("So vong khong hop le")

            if delta1 == 0 or delta2 == 0:
                raise RuntimeError("Encoder khong co xung")

            cpr1 = abs(delta1) / n1
            cpr2 = abs(delta2) / n2

            results.append([
                trial, n1, n2, delta1, delta2, cpr1, cpr2
            ])

            print(f"CPR banh 1 = {cpr1:.3f}")
            print(f"CPR banh 2 = {cpr2:.3f}")

        print("\n===== KET QUA HIEU CHUAN =====")

        for wheel, index in [(1, 5), (2, 6)]:
            values = [r[index] for r in results]
            mean = sum(values) / len(values)
            spread = 100 * (max(values)-min(values)) / mean

            print(f"\nBANH {wheel}")
            print(f"CPR trung binh: {mean:.3f}")
            print(f"Do phan tan: {spread:.3f}%")
            print(f"CPR cu: {CPR_OLD}")
            print("Dat do lap lai" if spread <= 0.5
                  else "Can do lai")

        folder = Path.home() / "GPSRobot_Project/calibration"
        path = folder / (
            "encoder_" + datetime.now().strftime(
                "%Y%m%d_%H%M%S"
            ) + ".csv"
        )

        with path.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                "trial", "turns1", "turns2",
                "delta1", "delta2", "cpr1", "cpr2"
            ])
            writer.writerows(results)

        print("\nDa luu:", path)

    except KeyboardInterrupt:
        print("\nDA HUY")
    except Exception as e:
        print("\nLOI:", e)
    finally:
        stop()
        print("\nDa gui lenh STOP.")

