#!/usr/bin/env python3
"""Display the driven robot trajectory in RViz2 from ROS 2 odometry.

Input:  /diff_drive_controller/odom (nav_msgs/Odometry)
Output: /gpsrobot/actual_path (nav_msgs/Path)
Works with ROS 2 Jazzy, uses only standard installed ROS 2 messages.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped

ODOM_TOPIC = '/gpsrobot/localization/odometry'
PATH_TOPIC = '/gpsrobot/actual_path'
MIN_DISTANCE_M = 0.03
MAX_POINTS = 10000


class ActualPath(Node):
    def __init__(self):
        super().__init__('gpsrobot_rviz_actual_path')
        self.path = Path()
        self.last_xy = None
        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.publisher = self.create_publisher(Path, PATH_TOPIC, qos)
        self.subscription = self.create_subscription(Odometry, ODOM_TOPIC, self.on_odom, 10)
        self.get_logger().info('Tracking %s -> %s' % (ODOM_TOPIC, PATH_TOPIC))
        self.get_logger().info('Start moving the robot; path records NEW motion only.')

    def on_odom(self, odom: Odometry):
        frame = odom.header.frame_id or 'odom'
        if self.path.poses and frame != self.path.header.frame_id:
            self.get_logger().warning('Odometry frame changed; clearing previous path.')
            self.path.poses.clear()
            self.last_xy = None

        x = odom.pose.pose.position.x
        y = odom.pose.pose.position.y
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        if self.last_xy is not None:
            if math.hypot(x - self.last_xy[0], y - self.last_xy[1]) < MIN_DISTANCE_M:
                return

        pose = PoseStamped()
        pose.header = odom.header
        pose.header.frame_id = frame
        pose.pose = odom.pose.pose
        self.path.header = odom.header
        self.path.header.frame_id = frame
        self.path.poses.append(pose)
        if len(self.path.poses) > MAX_POINTS:
            del self.path.poses[:len(self.path.poses) - MAX_POINTS]
        self.last_xy = (x, y)
        self.publisher.publish(self.path)


def main():
    rclpy.init()
    node = ActualPath()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
