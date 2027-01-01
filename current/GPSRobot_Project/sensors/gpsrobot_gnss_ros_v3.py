#!/usr/bin/env python3
import os
import math
import time
import json
import importlib.util
from pathlib import Path

import serial
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String

spec = importlib.util.spec_from_file_location(
    "gnss_v4", os.environ["GNSS_V4"])
v4 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(v4)

def ecef(lat, lon):
    a = 6378137.0
    e2 = 0.00669437999014
    p, l = map(math.radians, (lat, lon))
    n = a / math.sqrt(1-e2*math.sin(p)**2)
    return (
        n*math.cos(p)*math.cos(l),
        n*math.cos(p)*math.sin(l),
        n*(1-e2)*math.sin(p)
    )

def enu(lat, lon, lat0, lon0):
    p, l = map(math.radians, (lat0, lon0))
    d = [a-b for a,b in zip(
        ecef(lat, lon), ecef(lat0, lon0))]
    x,y,z = d
    east = -math.sin(l)*x + math.cos(l)*y
    north = (
        -math.sin(p)*math.cos(l)*x
        -math.sin(p)*math.sin(l)*y
        +math.cos(p)*z
    )
    return east, north


# GNSS_FRESHNESS_V1 -- bounded drain of serial input + relative epoch-phase gate.
# Host receipt timestamp is NOT a verified absolute GNSS time. The gate detects
# accumulating relative backlog, not a constant unknown receiver-internal latency.
class _GPSRobotEpochGate:
    def __init__(self):
        self.best = None
        self.last_epoch = None
        self.last_rx = None
        self.warm = []
        self.ready = False
        self.lag = None

    def interrupt(self):
        self.warm.clear()
        self.ready = False

    def observe(self, epoch, rx):
        if not all(isinstance(x,(int,float)) and math.isfinite(x) for x in (epoch,rx)):
            self.interrupt()
            return False, "GNSS_BAD_EPOCH"
        if self.last_epoch is not None and epoch <= self.last_epoch:
            if epoch == self.last_epoch:
                return False, "GNSS_DUPLICATE_EPOCH"
            self.interrupt()
            return False, "GNSS_EPOCH_REVERSED"
        phase = rx-epoch
        if self.best is None:
            self.best = phase
        elif phase < self.best:
            if self.best-phase > .20:
                self.interrupt()
            self.best = phase
        self.lag = max(0.,phase-self.best)
        gap = self.last_epoch is not None and (
            epoch-self.last_epoch > .350001 or not 0 < rx-self.last_rx <= .45)
        self.last_epoch, self.last_rx = epoch,rx
        if self.lag > .35:
            self.interrupt()
            return False, "GNSS_EPOCH_BACKLOG"
        if gap:
            self.interrupt()
        if not self.ready:
            self.warm.append((epoch,rx,phase))
            # 3 seconds of near-real-time epochs required before publishing fixes.
            while len(self.warm)>1 and rx-self.warm[1][1]>=3.:
                self.warm.pop(0)
            if len(self.warm)>100:
                self.warm=self.warm[-100:]
            if self.warm[-1][1]-self.warm[0][1] >= 3. and len(self.warm)>=20:
                ep = self.warm[-1][0]-self.warm[0][0]
                wall = self.warm[-1][1]-self.warm[0][1]
                spread=max(a[2] for a in self.warm)-min(a[2] for a in self.warm)
                if abs(ep-wall)<=.15 and spread<=.35:
                    self.ready=True
                    self.warm.clear()
            if not self.ready:
                return False, "GNSS_EPOCH_WARMUP"
        return True, "GNSS_EPOCH_FRESH_RELATIVE"

def _gpsrobot_frames(buffer, chunk):
    # Preserve partial lines, drop unrelated NMEA, select only the newest BESTNAVA.
    buf=buffer+chunk
    parts=buf.split(b'\n')
    remainder=parts.pop()
    if len(remainder)>4096:
        raise ValueError("GNSS_PARTIAL_FRAME_OVERFLOW")
    frames=[x.strip() for x in parts if x.startswith(b'#BESTNAVA,')]
    if any(len(x)>4096 for x in frames):
        raise ValueError("GNSS_FRAME_OVERFLOW")
    return remainder,frames

class GNSS(Node):
    def __init__(self):
        super().__init__("gpsrobot_gnss_ros_v3")

        self.fix = self.create_publisher(
            NavSatFix, "/gpsrobot/real/gps_fix_v3", 10)

        self.pose = self.create_publisher(
            PoseWithCovarianceStamped,
            "/gpsrobot/real/gps_enu_pose_v3", 10)

        self.status = self.create_publisher(
            String, "/gpsrobot/real/gps_status_v3", 10)

        self.origin_file = (
            Path.home() / "GPSRobot_Project"
            / "localization/enu_origin_v3_trial.json"
        )

        self.origin = None
        if self.origin_file.exists():
            self.origin = json.loads(
                self.origin_file.read_text())

        self.samples = []
        self.last_epoch = None
        self.last_valid = None
        self.last_report = 0.0
        self.bad = 0

        self.ser = serial.Serial(
            "/dev/gpsrobot_gps", 115200,
            timeout=0, write_timeout=1,
            exclusive=True
        )

        self.ser.reset_input_buffer()
        self.ser.write(b"BESTNAVA 0.1\r\n")
        self.ser.flush()

        self._rx_partial = b""
        self._epoch_gate = _GPSRobotEpochGate()
        self._rx_bytes = self._rx_frames = self._rx_discarded = 0
        self._last_wait_report = 0.0
        self.timer = self.create_timer(
            0.02, self.read_gps)

        self.get_logger().info(
            "GNSS V3 started; waiting for valid BESTNAVA")

    def report(self, valid, reason, **extra):
        extra.setdefault("transport_version", "GNSS_FRESHNESS_V1")
        extra.setdefault("epoch_ready", self._epoch_gate.ready)
        extra.setdefault("warm_count", len(self._epoch_gate.warm))
        extra.setdefault("warm_span_s", self._epoch_gate.warm[-1][1]-self._epoch_gate.warm[0][1] if self._epoch_gate.warm else 0.)
        extra.setdefault("epoch_lag_growth_s", self._epoch_gate.lag)
        extra.setdefault("rx_bytes_total", self._rx_bytes)
        extra.setdefault("rx_bestnav_frames_total", self._rx_frames)
        extra.setdefault("rx_discarded_old_frames_total", self._rx_discarded)
        msg = String()
        msg.data = json.dumps(dict(
            valid=valid, reason=reason,
            bad=self.bad, **extra))
        self.status.publish(msg)

    def read_gps(self):
        now = time.monotonic()
        try:
            waiting = self.ser.in_waiting
            if waiting > 65536:
                self.ser.reset_input_buffer()
                self._rx_partial = b""
                self._epoch_gate.interrupt()
                self.samples.clear()
                self.last_valid = None
                self.report(False, "GNSS_SERIAL_OVERFLOW")
                return
            chunk = self.ser.read(waiting) if waiting else b""
            now = time.monotonic()
            self._rx_partial, frames = _gpsrobot_frames(self._rx_partial, chunk)
        except (serial.SerialException, OSError, ValueError) as exc:
            self._rx_partial = b""
            self._epoch_gate.interrupt()
            self.samples.clear()
            self.last_valid = None
            self.report(False, "GNSS_SERIAL_ERROR", transport_error=str(exc))
            return
        self._rx_bytes += len(chunk)
        self._rx_frames += len(frames)
        if not frames:
            if self.last_valid is None or now-self.last_valid > .35:
                self.samples.clear()
                if self._epoch_gate.ready:
                    self._epoch_gate.interrupt()
                if now-self._last_wait_report >= .2:
                    self._last_wait_report = now
                    self.report(False, "WAITING_OR_STALE")
            return
        self._rx_discarded += len(frames)-1
        line = frames[-1].decode("ascii", errors="replace")
        data = v4.parse(line)
        if data is None:
            self.bad += 1
            self.samples.clear()
            self._epoch_gate.interrupt()
            self.last_valid = None
            self.report(False, "INVALID_BESTNAV")
            return

        t,lat,lon,n,e,speed,course,sd = data

        epoch_ok, epoch_reason = self._epoch_gate.observe(t, now)
        if not epoch_ok:
            if epoch_reason == "GNSS_DUPLICATE_EPOCH":
                if self._epoch_gate.last_rx is None or now-self._epoch_gate.last_rx > .35:
                    self._epoch_gate.interrupt()
                    self.samples.clear()
                    self.report(False, "GNSS_DUPLICATE_STALE")
                return
            self.samples.clear()
            self.last_valid = None
            self.report(False, epoch_reason, rejected_gnss_epoch_s=t)
            return


        if self.last_epoch is not None:
            dt = t-self.last_epoch
            if dt == 0:
                return
            if dt < 0 or dt > 0.35:
                self.samples.clear()

        self.last_epoch = t
        self.last_valid = now
        stamp = self.get_clock().now().to_msg()

        fix = NavSatFix()
        fix.header.stamp = stamp
        fix.header.frame_id = "gps_link"
        fix.status.status = NavSatStatus.STATUS_FIX
        fix.latitude = lat
        fix.longitude = lon
        fix.altitude = float("nan")
        fix.position_covariance = [
            e*e,0.,0.,0.,n*n,0.,0.,0.,1e6]
        fix.position_covariance_type = (
            NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN)
        self.fix.publish(fix)

        if self.origin is None:
            if speed is None or speed > 0.03:
                self.samples.clear()
            else:
                self.samples.append((t,lat,lon))

            elapsed = (
                t-self.samples[0][0]
                if self.samples else 0.0)

            if elapsed >= 30 and len(self.samples)>=240:
                self.origin = {
                    "lat": sum(r[1] for r in self.samples)
                           /len(self.samples),
                    "lon": sum(r[2] for r in self.samples)
                           /len(self.samples)
                }
                self.origin_file.write_text(
                    json.dumps(self.origin, indent=2))
                self.get_logger().info(
                    "Trial ENU origin saved")
            else:
                self.report(True, "ANCHORING",
                            seconds=elapsed)
                return

        x,y = enu(
            lat,lon,self.origin["lat"],
            self.origin["lon"])

        pose = PoseWithCovarianceStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = "map"
        pose.pose.pose.position.x = x
        pose.pose.pose.position.y = y
        pose.pose.pose.orientation.w = 1.0

        cov = [0.0]*36
        cov[0] = max(e*e, 1.0)
        cov[7] = max(n*n, 1.0)
        for i in (14,21,28,35):
            cov[i] = 1e6
        pose.pose.covariance = cov
        self.pose.publish(pose)

        self.report(
            True, "ENU_PREVIEW",
            x=x, y=y,
            sigma_e=e, sigma_n=n,
            speed=speed,
            course_deg=course,
            doppler_sd=sd,
            gnss_epoch_s=t,
            sample_monotonic_s=now,
            doppler_valid=(
                speed is not None
                and course is not None
                and sd is not None
                and all(map(math.isfinite, (speed, course, sd)))
            ),
            course_enu_rad=(
                math.atan2(
                    math.sin(math.radians(90-course)),
                    math.cos(math.radians(90-course))
                )
                if course is not None else None
            ),
            absolute_heading_verified=False
        )

        if now-self.last_report >= 5:
            self.last_report = now
            self.get_logger().info(
                f"ENU x={x:.3f} y={y:.3f} "
                f"sigmaE={e:.3f} sigmaN={n:.3f}")

def main():
    rclpy.init()
    node = GNSS()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.ser.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()
