#!/usr/bin/env python3
"""Receive REAL GPSRobot waypoint requests from Firebase into ROS 2.

This is a route *reception* bridge, NOT a route planner or motor controller.
It never publishes /gpsrobot/real/cmd_vel or a navigation START command.

Run from ~/GPSRobot_Project/firebase after sourcing ROS 2 Jazzy.
It reuses the project's existing Firebase login helpers.
"""

import math
import time
import urllib.error
from typing import List, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64MultiArray

from firebase_ros_commands import Firebase, load_firebase_credentials

COMMAND_PATH = "robot/command"
RESULT_PATH = "robot/ros_command_result"
WAYPOINT_TOPIC = "/gpsrobot/real/waypoints"


def validate_route(command: dict) -> Tuple[str, List[float]]:
    """Validate the app's flat [lat, lon, lat, lon, ...] format."""
    if command.get("action") != "WAYPOINTS":
        return "REJECTED_ACTION_REAL_RECEIVER_ONLY", []

    values = command.get("waypoints")
    if not isinstance(values, list) or not 4 <= len(values) <= 2000:
        return "REJECTED_WAYPOINT_COUNT", []
    if len(values) % 2 != 0:
        return "REJECTED_ODD_COORDINATE_COUNT", []

    points = []
    for index in range(0, len(values), 2):
        lat = values[index]
        lon = values[index + 1]
        if isinstance(lat, bool) or isinstance(lon, bool):
            return "REJECTED_COORDINATE_TYPE", []
        if not isinstance(lat, (int, float)) or not isinstance(lon, (int, float)):
            return "REJECTED_COORDINATE_TYPE", []
        lat = float(lat)
        lon = float(lon)
        if not math.isfinite(lat) or not math.isfinite(lon):
            return "REJECTED_NONFINITE_COORDINATE", []
        if not -90.0 <= lat <= 90.0 or not -180.0 <= lon <= 180.0:
            return "REJECTED_COORDINATE_RANGE", []
        points.extend((lat, lon))
    return "ROUTE_RECEIVED_REAL", points


class RealWaypointReceiver(Node):
    def __init__(self):
        super().__init__("gpsrobot_firebase_waypoints_real")
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.route_pub = self.create_publisher(Float64MultiArray, WAYPOINT_TOPIC, qos)
        self.get_logger().info(
            "READ-ONLY NAVIGATION: receives routes; NO START and NO motor commands"
        )
        self.get_logger().info("ROS 2 waypoints topic: " + WAYPOINT_TOPIC)

    def publish_route(self, coords: List[float]) -> None:
        message = Float64MultiArray()
        message.data = coords
        self.route_pub.publish(message)
        self.get_logger().info(
            "REAL waypoint list received: %d points (WGS84 lat/lon); NOT a drive-ready path"
            % (len(coords) // 2)
        )


def main() -> None:
    key, email, password = load_firebase_credentials()
    try:
        firebase = Firebase(key, email, password)
    finally:
        del password

    try:
        initial = firebase.get(COMMAND_PATH)
    except (urllib.error.HTTPError, OSError, TimeoutError) as exc:
        print("FIREBASE INITIAL READ FAILED:", type(exc).__name__, str(exc), flush=True)
        return

    seen_id = initial.get("id") if isinstance(initial, dict) else None
    print("[OK] Firebase connected. Skipping old command ID on startup.", flush=True)
    rclpy.init()
    node = RealWaypointReceiver()
    try:
        while rclpy.ok():
            try:
                command = firebase.get(COMMAND_PATH)
            except (urllib.error.HTTPError, OSError, TimeoutError) as exc:
                node.get_logger().warning("Firebase read failed: " + type(exc).__name__)
                time.sleep(0.5)
                continue

            if not isinstance(command, dict):
                time.sleep(0.25)
                continue
            command_id = command.get("id")
            if not isinstance(command_id, str) or not command_id or command_id == seen_id:
                time.sleep(0.25)
                continue

            seen_id = command_id
            outcome, coords = validate_route(command)
            action = command.get("action", "UNKNOWN")
            if outcome == "ROUTE_RECEIVED_REAL":
                node.publish_route(coords)

            # Acknowledge reception only: NO REAL route has been planned and
            # no motion or start command has been executed.
            response = {
                "id": command_id,
                "action": action,
                "validation": "VALID" if outcome == "ROUTE_RECEIVED_REAL" else "REJECTED",
                "outcome": outcome,
                "received": outcome == "ROUTE_RECEIVED_REAL",
                "executed": False,
                "updated_at": {".sv": "timestamp"},
            }
            try:
                firebase.put(RESULT_PATH, response)
                node.get_logger().info("Firebase result: " + outcome)
            except (urllib.error.HTTPError, OSError, TimeoutError) as exc:
                node.get_logger().error("Firebase acknowledgment failed: " + type(exc).__name__)
            time.sleep(0.25)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
