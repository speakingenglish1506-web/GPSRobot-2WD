#!/usr/bin/env python3
"""SIM ONLY: display EKF horizontal position in legacy Android GPSRobot.
No motor commands or TF. Not a physical GNSS receiver output.
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix

LAT0, LON0 = 18.758828, 105.693563
R = 6378137.0
TOPIC = '/gpsrobot/sim/fix'


def xy_to_gps(x, y):
    return LAT0 + math.degrees(y / R), LON0 + math.degrees(x / (R * math.cos(math.radians(LAT0))))


class AndroidPosition(Node):
    def __init__(self):
        super().__init__('gpsrobot_ekf_android', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.estimate = None
        self.raw = None
        self.create_subscription(Odometry, '/gpsrobot/localization/odometry', self.on_ekf, qos_profile_sensor_data)
        self.create_subscription(NavSatFix, '/gpsrobot/sensors/gps/fix', self.on_raw, qos_profile_sensor_data)
        self.pub = self.create_publisher(NavSatFix, TOPIC, 10)
        self.create_timer(0.2, self.tick)
        self.reported = False
        self.get_logger().info('EKF ANDROID BRIDGE READY (SIM ONLY). Waiting for current EKF and GPS.')

    def fresh(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        return now > 0 and stamp > 0 and abs(now - stamp) <= 1.0

    def on_ekf(self, msg):
        p = msg.pose.pose.position
        self.estimate = msg if msg.header.frame_id == 'odom' and self.fresh(msg) and math.isfinite(p.x) and math.isfinite(p.y) else None

    def on_raw(self, msg):
        self.raw = msg if self.fresh(msg) and msg.status.status >= 0 and math.isfinite(msg.altitude) and -90 <= msg.latitude <= 90 and -180 <= msg.longitude <= 180 else None

    def tick(self):
        others = [p for p in self.get_publishers_info_by_topic(TOPIC)
                  if p.node_name != self.get_name() or p.node_namespace != self.get_namespace()]
        if others or len(self.get_publishers_info_by_topic(TOPIC)) > 1:
            self.get_logger().error('Another GPS publisher exists on ' + TOPIC + '; stop the old GPS simulator before proceeding.', throttle_duration_sec=5.0)
            return
        if self.estimate is None or self.raw is None or not self.fresh(self.estimate) or not self.fresh(self.raw):
            return
        p = self.estimate.pose.pose.position
        lat, lon = xy_to_gps(p.x, p.y)
        if not (-90 <= lat <= 90 and -180 <= lon <= 180):
            return
        msg = NavSatFix()
        msg.header.stamp = self.estimate.header.stamp
        msg.header.frame_id = self.raw.header.frame_id or 'gps_link'
        # Virtual horizontal fix for the existing app; altitude comes from raw GPS, not EKF.
        msg.latitude, msg.longitude = lat, lon
        msg.altitude = self.raw.altitude
        msg.status.status = 0  # valid simulated display fix, NOT an RTK claim
        msg.status.service = 0
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        self.pub.publish(msg)
        if not self.reported:
            self.get_logger().info(f'ANDROID POSITION ACTIVE: lat={lat:.9f}, lon={lon:.9f} -> {TOPIC}')
            self.reported = True


def main():
    rclpy.init()
    node = AndroidPosition()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
