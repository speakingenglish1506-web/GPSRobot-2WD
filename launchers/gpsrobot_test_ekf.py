#!/usr/bin/env python3
"""SIM ONLY: 2 m straight using EKF position and yaw.
Run a single Pure Pursuit controller before starting. Sends STOP on exit.
"""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Bool, Float64MultiArray, String
from nav_msgs.msg import Odometry

R=6378137.0
LAT0,LON0=18.758828,105.693563


class TurnTest(Node):
    def __init__(self):
        super().__init__('gpsrobot_ekf_straight_test')
        qos=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.VOLATILE)
        self.wp=self.create_publisher(Float64MultiArray,'/gpsrobot/nav/waypoints',qos)
        self.start=self.create_publisher(Bool,'/gpsrobot/nav/start',qos)
        self.create_subscription(Odometry,'/gpsrobot/localization/odometry',self.odom_cb,qos)
        self.create_subscription(String,'/gpsrobot/nav/status',self.status_cb,qos)
        self.pose=None
        self.odom_t=0.0
        self.status='UNKNOWN'; self.status_t=0.0

    def odom_cb(self,m):
        p=m.pose.pose.position; q=m.pose.pose.orientation
        if m.header.frame_id == 'odom' and all(math.isfinite(a) for a in (p.x,p.y,q.x,q.y,q.z,q.w)):
            h=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            self.pose=(p.x,p.y,h); self.odom_t=time.monotonic()

    def status_cb(self,m):
        if self.status!=m.data: print('NAV:',m.data,flush=True)
        self.status=m.data; self.status_t=time.monotonic()

    def send(self,v):
        m=Bool(); m.data=v; self.start.publish(m)

    def spin_for(self,secs):
        end=time.monotonic()+secs
        while rclpy.ok() and time.monotonic()<end:
            rclpy.spin_once(self,timeout_sec=0.05)


def main():
    rclpy.init(); n=TurnTest(); armed=False
    try:
        print('Waiting for EKF and controller (up to 12 s)...',flush=True)
        end=time.monotonic()+12
        while rclpy.ok() and time.monotonic()<end:
            n.spin_for(0.1)
            if n.pose and n.status != 'UNKNOWN' and n.wp.get_subscription_count() == 1 and n.start.get_subscription_count() == 1: break
        now=time.monotonic()
        if not (n.pose and now-n.odom_t<2 and n.status != 'UNKNOWN' and now-n.status_t<2 and n.wp.get_subscription_count() == 1 and n.start.get_subscription_count() == 1):
            print('Cannot start: missing EKF/status or not exactly one navigation subscriber.'); return 2
        if n.status=='RUNNING':
            print('Robot is already following a route; STOP it before running this test.'); return 2
        n.send(False); armed=True; n.spin_for(1.0)
        if time.monotonic()-n.odom_t>2: print('Sensor data stale.'); return 2
        x,y,yaw=n.pose
        lat=LAT0+math.degrees(y/R); lon=LON0+math.degrees(x/(R*math.cos(math.radians(LAT0))))
        east=2*math.cos(yaw); north=2*math.sin(yaw)
        pts=[(0,0),(east/2,north/2),(east,north)]
        m=Float64MultiArray(); m.data=[v for e,no in pts for v in (lat+math.degrees(no/R),lon+math.degrees(e/(R*math.cos(math.radians(LAT0)))))]
        print('Test: 2 m straight along current EKF heading.',flush=True)
        n.wp.publish(m); n.spin_for(1.0)
        t0=time.monotonic(); n.send(True)
        running=False; report=0
        while rclpy.ok() and time.monotonic()-t0<35:
            n.spin_for(0.1); elapsed=time.monotonic()-t0
            if n.status_t>=t0 and n.status=='RUNNING': running=True
            if n.status_t>=t0 and n.status.startswith('ERROR:'): print('FAILED:',n.status); return 3
            if running and n.status=='ARRIVED': print('RESULT: ARRIVED (EKF/controller estimate, not independent ground truth).'); return 0
            if not running and elapsed>6: print('FAILED: no RUNNING acknowledgement.'); return 3
            if running and n.status=='STOPPED': print('STOPPED before arrival.'); return 3
            if time.monotonic()-n.odom_t>2:
                print('FAILED: EKF stale. Sending STOP.'); return 3
            if elapsed-report>=3 and n.pose:
                report=elapsed; print(f'{elapsed:.0f}s | EKF displacement={math.hypot(n.pose[0]-x,n.pose[1]-y):.2f} m | {n.status}',flush=True)
        print('TIMEOUT: sending STOP.'); return 4
    except KeyboardInterrupt:
        return 130
    finally:
        if armed and rclpy.ok():
            for _ in range(3): n.send(False); n.spin_for(0.15)
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=='__main__':
    raise SystemExit(main())
