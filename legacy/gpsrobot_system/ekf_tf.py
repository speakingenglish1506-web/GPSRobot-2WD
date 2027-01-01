#!/usr/bin/env python3
"""GPSRobot simulation-only EKF sidecar. Run with ROS 2 Jazzy sourced.
Does not change TF, control topics, or existing source files.
"""
import math
import os
import signal
import subprocess
import tempfile
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.parameter import Parameter
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix

LAT0, LON0 = 18.758828, 105.693563
R = 6378137.0  # same local approximation as current Pure Pursuit
GPS_STD_M = 0.05  # provisional filter weights, not injected noise/specifications
IMU_YAW_STD = math.radians(2.0)
IMU_GYRO_STD = 0.02
WHEEL_V_STD = 0.03

PARAMS = '''gpsrobot_ekf:
  ros__parameters:
    use_sim_time: true
    frequency: 30.0
    sensor_timeout: 0.5
    two_d_mode: true
    print_diagnostics: true
    publish_tf: true
    publish_acceleration: false
    map_frame: map
    odom_frame: odom
    base_link_frame: base_footprint
    world_frame: odom
    odom0: /gpsrobot/localization/wheel_input
    odom0_config: [false, false, false, false, false, false, true, false, false, false, false, false, false, false, false]
    odom0_differential: false
    odom0_relative: false
    odom0_queue_size: 10
    imu0: /gpsrobot/localization/imu_input
    imu0_config: [false, false, false, false, false, true, false, false, false, false, false, true, false, false, false]
    imu0_differential: false
    imu0_relative: false
    imu0_queue_size: 20
    pose0: /gpsrobot/localization/gps_pose
    pose0_config: [true, true, false, false, false, false, false, false, false, false, false, false, false, false, false]
    pose0_differential: false
    pose0_relative: false
    pose0_queue_size: 10
'''

def gps_xy(lat, lon):
    return (math.radians(lon-LON0)*R*math.cos(math.radians(LAT0)), math.radians(lat-LAT0)*R)


def diag(values):
    n = len(values)
    return [float(values[i]) if i == j else 0.0 for i in range(n) for j in range(n)]


class Inputs(Node):
    def __init__(self):
        super().__init__('gpsrobot_ekf_inputs', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.gps_pub = self.create_publisher(PoseWithCovarianceStamped, '/gpsrobot/localization/gps_pose', 10)
        self.imu_pub = self.create_publisher(Imu, '/gpsrobot/localization/imu_input', 10)
        self.wheel_pub = self.create_publisher(Odometry, '/gpsrobot/localization/wheel_input', 10)
        self.create_subscription(NavSatFix, '/gpsrobot/sensors/gps/fix', self.gps, qos_profile_sensor_data)
        self.create_subscription(Imu, '/gpsrobot/sensors/imu/data', self.imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/diff_drive_controller/odom', self.wheel, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/gpsrobot/localization/odometry', self.filtered, 10)
        self.count = dict(gps=0, imu=0, wheel=0, filtered=0)
        self.last = None
        self.create_timer(3.0, self.report)
        self.get_logger().info('EKF INPUTS READY (simulation only). No cmd_vel; EKF publishes TF.')

    def fresh(self, msg, key):
        now = self.get_clock().now().nanoseconds * 1e-9
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if now <= 0:
            return False
        if abs(now-stamp) > 2.0:
            self.get_logger().warning(f'{key}: timestamp mismatch (sim={now:.2f}, msg={stamp:.2f}); skipped', throttle_duration_sec=5.0)
            return False
        return True

    def gps(self, msg):
        if not self.fresh(msg,'GPS') or msg.status.status < 0 or not (-90 <= msg.latitude <= 90 and -180 <= msg.longitude <= 180):
            return
        # Model verified: GPS is vertically above base centre; x/y lever arm zero.
        # Planar approximation; raw antenna height is deliberately not fused.
        x,y = gps_xy(msg.latitude,msg.longitude)
        out=PoseWithCovarianceStamped()
        out.header.stamp=msg.header.stamp
        out.header.frame_id='odom'
        out.pose.pose.position.x=x
        out.pose.pose.position.y=y
        out.pose.pose.orientation.w=1.0
        out.pose.covariance=diag([GPS_STD_M**2, GPS_STD_M**2, 1e3, 1e3, 1e3, 1e3])
        self.gps_pub.publish(out)
        self.count['gps']+=1

    def imu(self,msg):
        if not self.fresh(msg,'IMU') or msg.orientation_covariance[0] == -1 or msg.angular_velocity_covariance[0] == -1:
            return
        q=msg.orientation
        norm=math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
        if not math.isfinite(norm) or norm < 1e-6 or not math.isfinite(msg.angular_velocity.z):
            return
        q.x/=norm; q.y/=norm; q.z/=norm; q.w/=norm
        msg.orientation_covariance=diag([1e3,1e3,IMU_YAW_STD**2])
        msg.angular_velocity_covariance=diag([1e3,1e3,IMU_GYRO_STD**2])
        self.imu_pub.publish(msg)
        self.count['imu']+=1

    def wheel(self,msg):
        if not self.fresh(msg,'WHEEL') or not math.isfinite(msg.twist.twist.linear.x):
            return
        # Only forward velocity is fused. No absolute wheel pose/yaw double counting.
        cov=list(msg.twist.covariance)
        cov[0]=WHEEL_V_STD**2
        msg.twist.covariance=cov
        self.wheel_pub.publish(msg)
        self.count['wheel']+=1

    def filtered(self,msg):
        p=msg.pose.pose.position; q=msg.pose.pose.orientation
        yaw=math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
        self.last=(p.x,p.y,yaw)
        self.count['filtered']+=1

    def report(self):
        out='waiting for EKF output' if self.last is None else f'x={self.last[0]:.3f} m, y={self.last[1]:.3f} m, yaw={self.last[2]:.1f} deg'
        self.get_logger().info(' | '.join(f'{k}={v}' for k,v in self.count.items())+' | '+out)


def main():
    with tempfile.TemporaryDirectory(prefix='gpsrobot_ekf_') as td:
        param=Path(td)/'ekf.yaml'; param.write_text(PARAMS)
        # Separate process group for clean Ctrl+C shutdown of this sidecar only.
        child=subprocess.Popen(['ros2','run','robot_localization','ekf_node','--ros-args','-r','__node:=gpsrobot_ekf','--params-file',str(param),'-r','odometry/filtered:=/gpsrobot/localization/odometry'], start_new_session=True)
        node=None
        try:
            rclpy.init()
            node=Inputs()
            while rclpy.ok() and child.poll() is None:
                rclpy.spin_once(node,timeout_sec=0.25)
            if child.poll() is not None:
                raise RuntimeError(f'ekf_node exited with code {child.returncode}')
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            if child.poll() is None:
                os.killpg(child.pid,signal.SIGINT)
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid,signal.SIGTERM)
                    child.wait(timeout=5)

if __name__=='__main__':
    main()
