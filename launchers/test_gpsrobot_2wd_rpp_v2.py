#!/usr/bin/env python3
"""Safe, single-run RPP V2 route smoke test for GPSRobot 2WD Gazebo.

Run only while exactly one 2WD RPP V2 system is active. No Firebase.
Creates a ~1-metre forward reference path from the current EKF pose,
converts it with the project's WGS84 helper, then submits route and START.
On error/timeout/interruption, publishes STOP. Does not change project files.
"""

import math
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry, Path as RosPath
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, Float64MultiArray, String


ROOT = Path.home() / "GPSRobot_Versions/GPSRobot_SIM_2WD_PLANET"
NAV = ROOT / "GPSRobot_Project/navigation/gpsrobot_rpp_v2_debug"
sys.path.insert(0, str(NAV))
from gpsrobot_local_wgs84 import gps_xy, xy_to_gps  # noqa: E402


class RouteTest(Node):
    def __init__(self):
        super().__init__("gpsrobot_2wd_one_metre_test")
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(Odometry, "/gpsrobot/localization/odometry", self.got_odom, qos_profile_sensor_data)
        self.create_subscription(RosPath, "/gpsrobot/nav/processed_path", self.got_plan, reliable)
        self.create_subscription(String, "/gpsrobot/nav/status", self.got_status, status_qos)
        self.route_pub = self.create_publisher(Float64MultiArray, "/gpsrobot/nav/waypoints", reliable)
        self.start_pub = self.create_publisher(Bool, "/gpsrobot/nav/start", reliable)
        self.cmd_pub = self.create_publisher(TwistStamped, "/diff_drive_controller/cmd_vel", reliable)
        self.odom = None
        self.odom_seen = 0.0
        self.status = None
        self.status_seen = 0.0
        self.goal = None
        self.plan_seen = False
        self.plan_since = 0.0

    def got_odom(self, msg):
        self.odom = msg
        self.odom_seen = time.monotonic()

    def got_plan(self, msg):
        if self.goal is None or not msg.poses or time.monotonic() < self.plan_since:
            return
        p = msg.poses[-1].pose.position
        if math.hypot(p.x - self.goal[0], p.y - self.goal[1]) < 0.05:
            self.plan_seen = True

    def got_status(self, msg):
        if msg.data != self.status:
            print("[RPP]", msg.data, flush=True)
        self.status = msg.data
        self.status_seen = time.monotonic()

    def position(self):
        if self.odom is None:
            raise RuntimeError("Chua nhan EKF odometry")
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        if not all(math.isfinite(v) for v in (p.x, p.y, yaw)):
            raise RuntimeError("Gia tri EKF khong hop le")
        return p.x, p.y, yaw

    def stop(self):
        for _ in range(4):
            m = Bool(data=False)
            self.start_pub.publish(m)
            cmd = TwistStamped()
            cmd.header.stamp.sec = 0
            cmd.header.stamp.nanosec = 0
            self.cmd_pub.publish(cmd)
            rclpy.spin_once(self, timeout_sec=0.10)
        print("[STOP] Da gui yeu cau dung xe")


def wait_for(n, predicate, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(n, timeout_sec=0.10)
        if predicate():
            return True
    return False


def main():
    if not NAV.is_dir():
        print("[LOI] Khong tim thay thu muc RPP V2 trong ban 2WD")
        return 1
    rclpy.init()
    n = RouteTest()
    started = False
    try:
        print("===== KIEM TRA HE THONG 2WD =====")
        ready = wait_for(n, lambda: (
            n.odom is not None
            and n.status is not None
            and n.count_subscribers("/gpsrobot/nav/waypoints") == 1
            and n.count_subscribers("/gpsrobot/nav/start") == 1
            and n.count_publishers("/gpsrobot/nav/status") == 1
        ), 10.0)
        if not ready:
            raise RuntimeError("Khong thay duy nhat mot node RPP V2 nhan waypoint va START; kiem tra launch/SIM cu")
        if n.status != "STOPPED":
            raise RuntimeError(f"RPP dang o trang thai {n.status}; khong tu dong gui START")
        if time.monotonic() - n.odom_seen > 1.5:
            raise RuntimeError("EKF khong cap nhat")
        tw = n.odom.twist.twist
        if abs(tw.linear.x) > 0.02 or abs(tw.angular.z) > 0.05:
            raise RuntimeError("Robot chua dung yen; khong gui tuyen moi")

        x, y, yaw = n.position()
        goal = (x + math.cos(yaw), y + math.sin(yaw))
        pts = [xy_to_gps(x, y), xy_to_gps(*goal)]
        for target, ll in zip([(x, y), goal], pts):
            back = gps_xy(*ll)
            if math.dist(back, target) > 0.03:
                raise RuntimeError("WGS84 <> XY khong khop: kiem tra goc toa do GPS/EKF")
        n.goal = goal
        print(f"EKF hien tai : x={x:.3f} m, y={y:.3f} m, yaw={math.degrees(yaw):.1f} do")
        print(f"Dich thu nghiem: x={goal[0]:.3f} m, y={goal[1]:.3f} m (cach 1.0 m)")
        print("Waypoints [lat,lon] :", [round(v, 9) for ll in pts for v in ll])

        n.plan_since = time.monotonic()
        payload = Float64MultiArray(data=[float(v) for ll in pts for v in ll])
        for _ in range(3):
            n.route_pub.publish(payload)
            rclpy.spin_once(n, timeout_sec=0.15)
        if not wait_for(n, lambda: n.plan_seen, 6.0):
            raise RuntimeError("RPP khong phat processed_path ung voi dich moi; KHONG START")
        if n.status != "STOPPED":
            raise RuntimeError(f"Trang thai khong con STOPPED: {n.status}; KHONG START")
        if time.monotonic() - n.odom_seen > 1.5:
            raise RuntimeError("EKF mat du lieu truoc START")

        print("[OK] RPP da nhan tuyen; gui START")
        n.start_pub.publish(Bool(data=True))
        started = True
        began = time.monotonic()
        running_seen = False
        while time.monotonic() - began < 60.0:
            rclpy.spin_once(n, timeout_sec=0.15)
            if n.status == "RUNNING":
                running_seen = True
            elif n.status == "ARRIVED":
                px, py, _ = n.position()
                print(f"[ARRIVED] EKF cuoi: ({px:.3f}, {py:.3f}) m")
                print(f"[ARRIVED] Sai lech XY theo EKF: {math.hypot(px-goal[0], py-goal[1]):.3f} m")
                print("[OK] Test RPP V2 hoan thanh. Can quan sat Gazebo de xac nhan chuyen dong thuc.")
                return 0
            elif n.status and n.status.startswith("ERROR"):
                raise RuntimeError(f"RPP bao loi: {n.status}")
            if not running_seen and time.monotonic() - began > 6.0:
                raise RuntimeError("RPP khong xac nhan RUNNING sau START")
        raise RuntimeError("Het thoi gian theo doi; robot chua bao ARRIVED")
    except (KeyboardInterrupt, RuntimeError) as exc:
        print("[CHUA DAT]", str(exc) or "Bi ngat bang ban phim")
        if started:
            n.stop()
        return 1
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
