#!/usr/bin/env python3
import math
import time
import json
import urllib.request
import rclpy

from rclpy.node import Node
from std_msgs.msg import String

URL = "http://127.0.0.1:8771"

class Recovery(Node):
    def __init__(self):
        super().__init__("gpsrobot_imu_recovery_v4")
        self.counts = None
        self.state_time = 0.0
        self.stationary_since = None
        self.stable_since = None
        self.requested = False
        self.generation = None
        self.last_sample = None
        self.last_report = 0.0

        self.pub = self.create_publisher(
            String, "/gpsrobot/real/imu_recovery_status", 10)

        self.create_subscription(
            String, "/gpsrobot/real/esp32_status",
            self.on_state, 10)

        self.create_subscription(
            String, "/gpsrobot/real/imu_recovery_request",
            self.on_request, 10)

        self.create_timer(0.1, self.update)

    def on_request(self, msg):
        self.requested = msg.data == "RECOVER"
        self.stable_since = None

    def on_state(self, msg):
        if not msg.data.startswith("STATE,"):
            return
        now = time.monotonic()
        try:
            d = dict(x.split("=",1)
                     for x in msg.data.split(",")[1:]
                     if "=" in x)
            counts = (int(d["count1"]), int(d["count2"]))
            stopped = (
                int(d["mode"]) == 0
                and float(d["pwm1"]) == 0
                and float(d["pwm2"]) == 0
                and abs(float(d["rpm1"])) < 0.01
                and abs(float(d["rpm2"])) < 0.01
            )
            stable = (
                stopped and counts == self.counts
                and now-self.state_time <= 1.5
            )
            if stable:
                if self.stationary_since is None:
                    self.stationary_since = now
            else:
                self.stationary_since = None
                self.stable_since = None
            self.counts = counts
            self.state_time = now
        except (KeyError, ValueError):
            self.stationary_since = None
            self.stable_since = None

    def report(self, state, **extra):
        m = String()
        m.data = json.dumps(dict(
            state=state,
            generation=self.generation,
            absolute_verified=False,
            **extra))
        self.pub.publish(m)
        now = time.monotonic()
        if now-self.last_report >= 2:
            self.last_report = now
            self.get_logger().info(m.data)

    def update(self):
        now = time.monotonic()
        try:
            with urllib.request.urlopen(
                    URL+"/state", timeout=0.2) as r:
                d = json.load(r)

            gen = d.get("generation")
            if gen != self.generation:
                self.generation = gen
                self.stable_since = None
                self.last_sample = None

            if d.get("ready") is True:
                self.requested = False
                self.stable_since = None
                self.report("READY_RELATIVE_ONLY")
                return

            age = now-float(d["sample_monotonic_s"])
            gyro = [float(d[k]) for k in
                    ("raw_gx","raw_gy","raw_gz")]
            angles = [float(d[k]) for k in
                      ("roll","pitch")]

            stationary = (
                self.stationary_since is not None
                and now-self.stationary_since >= 5
                and now-self.state_time <= 1.5
            )

            sample = d["sample_monotonic_s"]
            safe = (
                d.get("valid") is True
                and 0 <= age <= 0.25
                and all(map(math.isfinite, gyro+angles))
                and max(map(abs, angles)) <= 8
                and max(map(abs, gyro)) <= 0.5
                and stationary
                and sample != self.last_sample
            )
            self.last_sample = sample

            if not self.requested or not safe:
                self.stable_since = None
                self.report("LOCKED",
                            requested=self.requested,
                            stationary=stationary)
                return

            if self.stable_since is None:
                self.stable_since = now

            elapsed = now-self.stable_since
            if elapsed < 5:
                self.report("CHECKING", seconds=elapsed)
                return

            self.requested = False
            self.stable_since = None

            req = urllib.request.Request(
                URL+"/reset", method="POST")
            with urllib.request.urlopen(
                    req, timeout=0.5) as r:
                r.read()

            self.report("RESET_SENT_HEADING_INVALID")

        except Exception as e:
            self.stable_since = None
            self.report("UNAVAILABLE", reason=str(e))

def main():
    rclpy.init()
    node = Recovery()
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
