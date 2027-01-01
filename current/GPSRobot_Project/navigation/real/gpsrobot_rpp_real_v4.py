#!/usr/bin/env python3
import math
import hashlib
import struct

# LIVE_PREVIEW_ACK_V5
def route_digest(points):
    if not isinstance(points,(list,tuple)) or not 4<=len(points)<=2000 or len(points)%2:
        raise ValueError("invalid route size")
    h=hashlib.sha256()
    for i,value in enumerate(points):
        if type(value) not in (int,float) or not math.isfinite(value) or abs(value)>(90 if i%2==0 else 180):
            raise ValueError("invalid waypoint")
        h.update(struct.pack("!d",float(value) if value else 0.0))
    return h.hexdigest()

import json
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Float64MultiArray
from geometry_msgs.msg import TwistStamped

from rpp_core_v4 import build_plan, Controller

ROOT = Path.home() / "GPSRobot_Project"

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
    x,y,z = [
        a-b for a,b in zip(
            ecef(lat,lon), ecef(lat0,lon0))
    ]
    return (
        -math.sin(l)*x+math.cos(l)*y,
        -math.sin(p)*math.cos(l)*x
        -math.sin(p)*math.sin(l)*y
        +math.cos(p)*z
    )

def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))

class Preview(Node):
    def __init__(self):
        super().__init__("gpsrobot_rpp_real_v4")

        self.plan = None
        self.route_digest = None
        self.controller = Controller()
        self.last_tick = None
        self.pose = None
        self.odom_at = 0.
        self.data = {}
        self.last_log = 0.

        self.origin = json.loads(
            (ROOT / "localization/enu_origin_v3_trial.json")
            .read_text()
        )

        self.create_subscription(
            Odometry,
            "/gpsrobot/localization/odometry_global_v3",
            self.on_odom, 10)

        self.create_subscription(
            Float64MultiArray,
            "/gpsrobot/nav/waypoints",
            self.on_route, 10)

        for key, topic in (
            ("gps", "/gpsrobot/real/gps_status_v3"),
            ("imu", "/gpsrobot/real/imu_status"),
            ("heading", "/gpsrobot/real/heading_enu_status_v4")
        ):
            self.create_subscription(
                String, topic,
                lambda msg, k=key: self.on_status(k,msg),
                10)

        self.cmd = self.create_publisher(
            TwistStamped,
            "/gpsrobot/diagnostics/rpp_real_candidate_v4",
            10)

        self.status = self.create_publisher(
            String,
            "/gpsrobot/diagnostics/rpp_real_status_v4",
            10)

        self.create_timer(.1, self.tick)

        self.get_logger().warning(
            "REAL RPP PREVIEW - MOTOR DISABLED")

    def on_status(self, key, msg):
        try:
            d = json.loads(msg.data)
            if not isinstance(d, dict):
                raise ValueError()
            self.data[key] = (time.monotonic(), d)
        except (ValueError, TypeError):
            self.data.pop(key, None)

    def fresh(self, key, timeout):
        row = self.data.get(key)
        if row is None:
            return None
        if not 0 <= time.monotonic()-row[0] <= timeout:
            return None
        return row[1]

    def on_route(self, msg):
        self.plan = None
        self.route_digest = None
        self.controller.reset()
        self.last_tick = None

        try:
            nums = list(msg.data)
            if not nums:
                self.get_logger().info("ROUTE CLEARED")
                return
            if not 4 <= len(nums) <= 2000:
                raise ValueError("Invalid route size")
            if len(nums)%2:
                raise ValueError("Invalid waypoint pairs")

            coords = list(zip(nums[::2], nums[1::2]))

            if any(
                not (-90 <= a <= 90 and -180 <= b <= 180)
                for a,b in coords
            ):
                raise ValueError("Invalid coordinates")

            pts = [
                enu(a,b,self.origin["lat"],self.origin["lon"])
                for a,b in coords
            ]

            digest = route_digest(nums)
            self.plan = build_plan(pts)
            self.route_digest = digest

            self.get_logger().info(
                f"ROUTE ACCEPTED: {self.plan.s[-1]:.2f} m")

        except (ValueError, TypeError, OverflowError) as exc:
            self.get_logger().warning(str(exc))

    def on_odom(self, msg):
        self.pose = None

        if msg.header.frame_id != "map":
            return
        if msg.child_frame_id != "base_link":
            return

        stamp = (
            msg.header.stamp.sec*10**9
            + msg.header.stamp.nanosec
        )

        age = (
            self.get_clock().now().nanoseconds-stamp
        )/1e9

        if not -.1 <= age <= .5:
            return

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        wz = msg.twist.twist.angular.z

        if not all(map(math.isfinite, (
            p.x,p.y,q.x,q.y,q.z,q.w,vx,vy,wz
        ))):
            return

        norm = math.hypot(q.x,q.y,q.z,q.w)
        if not .99 <= norm <= 1.01:
            return

        yaw = math.atan2(
            2*(q.w*q.z+q.x*q.y),
            1-2*(q.y*q.y+q.z*q.z)
        )

        self.pose = ((p.x,p.y),yaw,math.hypot(vx,vy),wz)
        self.odom_at = time.monotonic()

    def guard(self):
        gps = self.fresh("gps", .5)
        imu = self.fresh("imu", .25)
        heading = self.fresh("heading", .35)

        if not gps or gps.get("valid") is not True:
            return "GPS_INVALID"

        if not imu or imu.get("valid") is not True:
            return "IMU_INVALID"

        if imu.get("hold") is not False:
            return "IMU_HOLD"

        if not heading or heading.get("aligned") is not True:
            return "HEADING_NOT_ALIGNED"

        if heading.get("valid") is not True:
            return "HEADING_INVALID"

        if heading.get("generation") != imu.get("generation"):
            return "HEADING_GENERATION_MISMATCH"

        now = time.monotonic()

        try:
            for data, limit in (
                (gps,.5), (imu,.25), (heading,.25)
            ):
                if not 0 <= now-float(
                    data["sample_monotonic_s"]
                ) <= limit:
                    return "SENSOR_STALE"

            if self.pose is None or now-self.odom_at > .5:
                return "GLOBAL_ODOM_INVALID"

            err = wrap(
                self.pose[1]-float(heading["yaw_enu_rad"])
            )

            if not math.isfinite(err):
                return "HEADING_INVALID"

            if abs(err) > math.radians(15):
                return "GLOBAL_HEADING_MISMATCH"

        except (ValueError, TypeError, KeyError):
            return "INVALID_SENSOR_DATA"

        if self.plan is None:
            return "WAIT_ROUTE"

        return "PREVIEW_READY"

    def tick(self):
        state = self.guard()
        v = w = 0.

        now = time.monotonic()
        dt = .1 if self.last_tick is None else now-self.last_tick
        self.last_tick = now
        if state == "PREVIEW_READY":
            try:
                v,w,state = self.controller.step(self.plan,*self.pose,dt)
            except (ValueError, TypeError, ArithmeticError) as exc:
                v,w,state = self.controller.halt("INVALID_RPP")
                self.get_logger().error(str(exc))
        else:
            self.controller.unavailable()
        if self.controller.latched is not None:
            v=w=0.
            if state == "PREVIEW_READY":
                state=self.controller.latched

        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = "base_link"
        cmd.twist.linear.x = float(v)
        cmd.twist.angular.z = float(w)
        self.cmd.publish(cmd)

        data = {
            "mode": "REAL_PREVIEW",
            "motor_enabled": False,
            "state": state,
            "route_ready": self.plan is not None,
            "route_digest": self.route_digest,
            "sample_monotonic_s": time.monotonic(),
            "preview_v": v,
            "preview_w": w,
            "controller": "RPP_V2_STATEFUL_V4",
            "rearm_required": self.controller.latched is not None,
            "corner_index": self.controller.corner_index,
            "corners_total": len(self.plan.corners) if self.plan else 0,
            "remaining_m": self.controller.remaining,
            "deviation_m": self.controller.deviation
        }

        msg = String()
        msg.data = json.dumps(data)
        self.status.publish(msg)

        now = time.monotonic()
        if now-self.last_log >= 2:
            self.last_log = now
            self.get_logger().info(msg.data)

def main():
    rclpy.init()
    node = Preview()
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
