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
            timeout=0.12, write_timeout=1,
            exclusive=True
        )

        self.ser.reset_input_buffer()
        self.ser.write(b"BESTNAVA 0.1\r\n")
        self.ser.flush()

        self.timer = self.create_timer(
            0.02, self.read_gps)

        self.get_logger().info(
            "GNSS V3 started; waiting for valid BESTNAVA")

    def report(self, valid, reason, **extra):
        msg = String()
        msg.data = json.dumps(dict(
            valid=valid, reason=reason,
            bad=self.bad, **extra))
        self.status.publish(msg)

    def read_gps(self):
        now = time.monotonic()
        try:
            line = self.ser.readline().decode(
                "ascii", errors="replace").strip()
        except serial.SerialException as exc:
            self.report(False, str(exc))
            return

        if not line.startswith("#BESTNAVA,"):
            if (self.last_valid is None or
                    now-self.last_valid > 1.5):
                self.samples.clear()
                self.report(False, "WAITING_OR_STALE")
            return

        data = v4.parse(line)
        if data is None:
            self.bad += 1
            self.samples.clear()
            self.report(False, "INVALID_BESTNAV")
            return

        t,lat,lon,n,e,speed,course,sd = data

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
