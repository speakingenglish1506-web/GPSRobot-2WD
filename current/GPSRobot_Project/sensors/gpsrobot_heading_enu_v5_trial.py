#!/usr/bin/env python3
import math
import time
import json
from pathlib import Path
from collections import deque

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped

def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))

def deg(a):
    return math.degrees(a)

def low_speed_quality(speed,sd,vx):
    return (all(map(math.isfinite,(speed,sd,vx))) and speed>=.20
            and vx>=.18 and 0<sd<=min(.05,.10*speed)
            and abs(vx-speed)<=max(.05,.20*speed))

class HeadingENU(Node):
    def __init__(self):
        super().__init__("gpsrobot_heading_enu_v5_trial")

        self.imu = None
        self.odom = None
        self.generation = None
        self.offset = None
        self.heading_sent = False
        self.rows = deque()
        self.last_epoch = None
        self.last_log = 0.0

        self.output = (
            Path.home() / "GPSRobot_Project"
            / "localization/heading_enu_v5_trial.json"
        )

        self.create_subscription(
            String,
            "/gpsrobot/real/imu_status",
            self.on_imu, 20)

        self.create_subscription(
            Odometry,
            "/gpsrobot/real/wheel_odom_v3",
            self.on_odom, 20)

        self.create_subscription(
            String,
            "/gpsrobot/real/gps_status_v3",
            self.on_gps, 20)

        self.pub = self.create_publisher(
            String,
            "/gpsrobot/real/heading_enu_status_v4",
            10)

        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            "/gpsrobot/real/heading_enu_pose_v4", 10)

        self.create_timer(0.1, self.publish_heading)

        self.get_logger().info(
            "TRIAL: supervised forward 0.25-0.30 m/s, outdoor validation pending")

    def invalidate(self):
        self.offset = None
        self.heading_sent = False
        self.rows.clear()
        self.last_epoch = None
        self.output.unlink(missing_ok=True)

    def on_imu(self, msg):
        try:
            d = json.loads(msg.data)
            if not d.get("valid") or d.get("hold"):
                self.imu = None
                self.invalidate()
                return

            g = d["generation"]

            if g != self.generation:
                self.invalidate()
                self.generation = g

            yaw = float(d["yaw_relative_rad"])
            wz = float(d["yaw_rate_rad_s"])
            ts = float(d["sample_monotonic_s"])

            if not all(map(math.isfinite, (yaw, wz, ts))):
                raise ValueError("Invalid IMU")

            self.imu = (ts, yaw, wz)

        except (ValueError, KeyError, TypeError):
            self.imu = None
            self.invalidate()

    def on_odom(self, msg):
        age=(self.get_clock().now().nanoseconds
             -(msg.header.stamp.sec*10**9+msg.header.stamp.nanosec))/1e9
        vx=msg.twist.twist.linear.x
        if (msg.header.frame_id != "odom" or msg.child_frame_id != "base_link"
                or not math.isfinite(vx) or not -.1<=age<=.5):
            self.odom=None
            self.rows.clear()
            self.last_epoch=None
            return
        self.odom=(time.monotonic(),vx)

    def log(self, text):
        now = time.monotonic()
        if now - self.last_log >= 1.0:
            self.last_log = now
            self.get_logger().info(text)

    def on_gps(self, msg):
        if self.offset is not None:
            return

        try:
            d = json.loads(msg.data)
            now = time.monotonic()

            if not (
                d.get("valid")
                and d.get("doppler_valid")
                and self.imu is not None
                and self.odom is not None
            ):
                self.rows.clear()
                return

            ts, yaw, wz = self.imu
            ot, vx = self.odom

            speed = float(d["speed"])
            sd = float(d["doppler_sd"])
            course = float(d["course_enu_rad"])
            epoch = float(d["gnss_epoch_s"])
            gt = float(d["sample_monotonic_s"])

            if not all(map(math.isfinite, (
                speed, sd, course, epoch, gt, vx
            ))):
                raise ValueError("Invalid GNSS")

            if not (
                0 <= now-ts <= 0.25
                and 0 <= now-gt <= 0.30
                and abs(gt-ts) <= 0.15
                and 0 <= now-ot <= 0.50
                and low_speed_quality(speed,sd,vx)
                and abs(wz) <= 0.05
            ):
                self.rows.clear()
                self.last_epoch = None
                self.log(
                    f"WAIT | GPS={speed:.3f} "
                    f"wheel={vx:.3f} "
                    f"wz={wz:.4f} sd={sd:.4f}"
                )
                return

            if self.last_epoch is not None:
                dt = epoch-self.last_epoch
                if dt == 0:
                    return
                if dt < 0 or dt > 0.35:
                    self.rows.clear()

            self.last_epoch = epoch

            delta = wrap(course-yaw)
            self.rows.append((epoch, delta, course))

            while (
                self.rows
                and epoch-self.rows[0][0] > 4.0
            ):
                self.rows.popleft()

            span = epoch-self.rows[0][0]
            n = len(self.rows)

            self.log(
                f"COLLECTING | {span:.1f}s "
                f"| {n} samples | GPS={speed:.3f}"
            )

            if span < 3.0 or n < 25:
                return

            mean = math.atan2(
                sum(math.sin(r[1]) for r in self.rows),
                sum(math.cos(r[1]) for r in self.rows)
            )

            std = math.sqrt(
                sum(wrap(r[1]-mean)**2
                    for r in self.rows)/n
            )

            cmean = math.atan2(
                sum(math.sin(r[2]) for r in self.rows),
                sum(math.cos(r[2]) for r in self.rows)
            )

            cstd = math.sqrt(
                sum(wrap(r[2]-cmean)**2
                    for r in self.rows)/n
            )

            if deg(std) > 3.0 or deg(cstd) > 3.0:
                self.log(
                    f"UNSTABLE | offset_std={deg(std):.2f} "
                    f"course_std={deg(cstd):.2f} deg"
                )
                return

            self.offset = mean

            result = {
                "generation": self.generation,
                "offset_rad": mean,
                "offset_deg": deg(mean),
                "heading_enu_deg": deg(wrap(yaw+mean)),
                "offset_std_deg": deg(std),
                "course_std_deg": deg(cstd),
                "samples": n,
                "duration_s": span,
                "method": "GNSS_DOPPLER_FORWARD_IMU",
                "independently_verified": False
            }

            tmp = self.output.with_suffix(".tmp")
            tmp.write_text(json.dumps(result, indent=2))
            tmp.replace(self.output)

            self.get_logger().info(
                "========== HEADING ALIGNED ==========")
            self.get_logger().info(
                json.dumps(result, indent=2))
            self.get_logger().info(
                "STOP VEHICLE SAFELY")

        except (ValueError, KeyError, TypeError):
            self.rows.clear()
            self.last_epoch = None

    def publish_heading(self):
        now = time.monotonic()

        if self.imu is None or not (
            0 <= now-self.imu[0] <= 0.25
        ):
            self.invalidate()

        valid = (
            self.offset is not None
            and self.imu is not None
        )

        result = {
            "valid": valid,
            "aligned": valid,
            "generation": self.generation,
            "independently_verified": False
        }

        if valid:
            yaw = wrap(self.imu[1]+self.offset)

            if (not self.heading_sent
                    and self.pose_pub.get_subscription_count() > 0):

                pose = PoseWithCovarianceStamped()
                age = now - self.imu[0]

                from rclpy.duration import Duration
                pose.header.stamp = (
                    self.get_clock().now()
                    - Duration(seconds=age)
                ).to_msg()

                pose.header.frame_id = "map"
                pose.pose.pose.orientation.z = math.sin(yaw/2)
                pose.pose.pose.orientation.w = math.cos(yaw/2)

                cov = [0.0]*36
                for i in (0,7,14,21,28):
                    cov[i] = 1e6

                cov[35] = math.radians(5.0)**2
                pose.pose.covariance = cov

                self.pose_pub.publish(pose)
                self.heading_sent = True

                self.get_logger().info(
                    "ENU HEADING SENT TO GLOBAL EKF")

            result.update({
                "yaw_enu_rad": yaw,
                "yaw_enu_deg": deg(yaw),
                "yaw_rate_rad_s": self.imu[2],
                "offset_rad": self.offset,
                "sample_monotonic_s": self.imu[0]
            })

        msg = String()
        msg.data = json.dumps(result)
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = HeadingENU()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()
