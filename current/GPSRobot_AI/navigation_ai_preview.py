import json
import math
import sys
import time

from pathlib import Path

sys.path.insert(
    0,
    str(Path.home() /
        "GPSRobot_Project/navigation/real")
)

from rpp_align_preview import (
    build_plan, candidate, Align
)

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def review(ai, age):

    if ai is None or not -0.1 <= age <= 2.0:
        return "STOP_AI_STALE"

    if ai.get("camera_ok") is not True:
        return "STOP_CAMERA"

    if ai.get("road_detected") is not True:
        return "STOP_NO_ROAD"

    count = ai.get("obstacle_count")

    if type(count) is not int or count < 0:
        return "STOP_INVALID_AI"

    if count > 0:
        return "STOP_OBJECT_DETECTED"

    return "PREVIEW_ONLY"


class NavigationAI(Node):

    def __init__(self):

        super().__init__(
            "gpsrobot_navigation_ai_preview"
        )

        # TUYEN DUONG GIA LAP 10 MET
        self.plan = build_plan([
            (0., 0.), (10., 0.)
        ])

        self.align = Align()

        self.ai = None
        self.received = 0.

        self.create_subscription(
            String,
            "/gpsrobot/ai/status",
            self.ai_cb,
            10
        )

        self.pub = self.create_publisher(
            String,
            "/gpsrobot/diagnostics/navigation_ai",
            10
        )

        self.create_timer(1., self.tick)

    def ai_cb(self, msg):

        self.ai = None

        try:

            data = json.loads(msg.data)

            stamp = (
                int(data["stamp_sec"]) * 10**9
                + int(data["stamp_nanosec"])
            )

            age = (
                self.get_clock().now().nanoseconds
                - stamp
            ) / 1e9

            if -0.1 <= age <= 2.0:

                self.ai = data
                self.received = time.monotonic()

        except (
            ValueError, TypeError,
            KeyError, AttributeError
        ):
            pass

    def tick(self):

        age = time.monotonic() - self.received

        state = review(self.ai, age)

        # VI TRI VA HUONG GIA LAP
        v, w, rpp_state = candidate(
            self.plan,
            (2., 0.),
            0.,
            0.,
            self.align
        )

        if not all(
            math.isfinite(a) for a in (v, w)
        ):
            v = w = 0.
            state = "STOP_INVALID_RPP"

        if state != "PREVIEW_ONLY":
            pv = pw = 0.
        else:
            pv, pw = v, w

        data = {
            "mode": "VIRTUAL_POSE_REAL_AI",
            "motor_enabled": False,
            "state": state,
            "rpp_state": rpp_state,
            "rpp_v": round(v, 3),
            "rpp_w": round(w, 3),
            "preview_v": round(pv, 3),
            "preview_w": round(pw, 3),
            "road_detected": (
                self.ai or {}
            ).get("road_detected"),
            "obstacles": (
                self.ai or {}
            ).get("obstacle_count")
        }

        msg = String()
        msg.data = json.dumps(data)

        self.pub.publish(msg)

        self.get_logger().info(msg.data)


rclpy.init()
node = NavigationAI()

try:
    rclpy.spin(node)

except KeyboardInterrupt:
    pass

finally:
    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()
