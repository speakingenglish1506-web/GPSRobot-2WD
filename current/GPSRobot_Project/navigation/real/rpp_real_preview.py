#!/usr/bin/env python3
"""Diagnostic-only RPP preview. Never connects to a motor command topic."""
import math
import time
from pathlib import Path
import sys
sys.path.insert(0, str(Path.home() / 'GPSRobot_Project/navigation/gpsrobot_system_rpp_v2'))
from path_geometry import arclength, project, at, clamp, wrap
from speed_plan import SpeedPlan

CFG = dict(max_linear_velocity=.25, max_angular_velocity=.5,
           max_acceleration=.2, max_deceleration=.2,
           max_lateral_acceleration=.15, max_wheel_velocity=.4,
           wheel_separation=.389, lookahead_min=1.0,
           lookahead_max=2.0, lookahead_time=1.5,
           preview_distance=5., brake_margin_factor=.7)
GOAL_TOL = 1.0  # provisional diagnostic setting, not a GNSS accuracy claim
MAX_OFF_ROUTE = 3.0

def build_plan(points):
    clean = []
    for x,y in points:
        if not all(math.isfinite(z) for z in (x,y)):
            raise ValueError('Nonfinite path')
        if not clean or math.dist(clean[-1],(x,y)) > 1e-6:
            clean.append((x,y))
    if len(clean)<2 or len(clean)>10000:
        raise ValueError('Invalid path size')
    if arclength(clean)[-1]>2000:
        raise ValueError('Preview route too long')
    return SpeedPlan(clean, CFG)

def candidate(plan, xy, yaw, measured_v):
    if not all(math.isfinite(z) for z in (*xy,yaw,measured_v)):
        return 0.,0.,'INVALID_POSE'
    d,s=project(plan.p,plan.s,xy)
    if d>MAX_OFF_ROUTE: return 0.,0.,f'OFF_ROUTE {d:.2f}m'
    if plan.corners:
        return 0.,0.,'SHARP_CORNER_ROUTE_NOT_SUPPORTED_IN_THIS_PREVIEW'
    rem=plan.s[-1]-s
    dist=math.dist(xy,plan.p[-1])
    if dist<=GOAL_TOL and rem<=GOAL_TOL:
        return 0.,0.,'NEAR_GOAL_PREVIEW'
    if rem<.05: return 0.,0.,'END_PROJECTION_REVIEW'
    L=clamp(abs(measured_v)*CFG['lookahead_time'],CFG['lookahead_min'],CFG['lookahead_max'])
    k=plan.preview(s,plan.s[-1],min(CFG['preview_distance'],max(.6,L)))
    L=clamp(L/(1+.65*k),CFG['lookahead_min'],CFG['lookahead_max'])
    x,y=at(plan.p,plan.s,min(plan.s[-1],s+L))
    dx,dy=x-xy[0],y-xy[1]
    err=wrap(math.atan2(dy,dx)-yaw)
    if abs(err)>1.: return 0.,0.,f'HEADING_REVIEW {math.degrees(err):.1f}deg'
    curv=2*math.sin(err)/max(.06,math.hypot(dx,dy))
    v=min(CFG['max_linear_velocity'],plan.speed(s),math.sqrt(2*CFG['max_deceleration']*CFG['brake_margin_factor']*max(0.,rem)))
    if abs(curv)>1e-6:
        v=min(v,math.sqrt(CFG['max_lateral_acceleration']/abs(curv)),CFG['max_angular_velocity']/abs(curv),CFG['max_wheel_velocity']/(1+.5*CFG['wheel_separation']*abs(curv)))
    return v,v*curv,f'PREVIEW d={d:.2f}m L={L:.2f}m rem={rem:.2f}m'

def self_test():
    p=build_plan([(0,0),(10,0)])
    v,w,_=candidate(p,(0,0),0,0)
    assert v>0 and abs(w)<1e-9
    assert candidate(p,(0,4),0,0)[:2]==(0.,0.)
    assert candidate(p,(9.5,0),0,0)[:2]==(0.,0.)
    assert candidate(p,(0,0),math.pi,0)[:2]==(0.,0.)
    assert candidate(build_plan([(0,0),(5,0),(5,5)]),(0,0),0,0)[:2]==(0.,0.)
    v,w,_=candidate(p,(3,.5),0,0)
    assert v>0 and w<0
    assert max(abs(v-w*.389/2),abs(v+w*.389/2))<=.4+1e-9
    print('PASS: straight, off-route, goal, reversed heading, sharp corner rejection, lateral error')

def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from nav_msgs.msg import Path, Odometry
    from geometry_msgs.msg import TwistStamped
    class Preview(Node):
        def __init__(self):
            super().__init__('gpsrobot_rpp_real_preview')
            self.plan=None; self.pose=None; self.received=0.; self.last_log=0.
            qos=QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(Path,'/gpsrobot/real/processed_path',self.path_cb,qos)
            self.create_subscription(Odometry,'/gpsrobot/localization/global_preview',self.odom_cb,10)
            self.pub=self.create_publisher(TwistStamped,'/gpsrobot/real/rpp_candidate_preview',10)
            self.create_timer(.2,self.tick)
            self.get_logger().warning('DIAGNOSTIC ONLY: heading unvalidated; no motor output')
        def path_cb(self,m):
            self.plan=None
            if m.header.frame_id!='map' or any(p.header.frame_id not in ('','map') for p in m.poses):
                self.get_logger().warning('Path frame rejected'); return
            try: self.plan=build_plan([(p.pose.position.x,p.pose.position.y) for p in m.poses])
            except ValueError as e: self.get_logger().warning(str(e)); return
            self.get_logger().info(f'Path accepted: {self.plan.s[-1]:.2f} m')
        def odom_cb(self,m):
            self.pose=None
            if m.header.frame_id!='map': return
            p=m.pose.pose.position; q=m.pose.pose.orientation
            n=math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
            if not math.isfinite(n) or n<.99 or n>1.01: return
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            self.pose=((p.x,p.y),yaw,m.twist.twist.linear.x)
            self.received=time.monotonic()
        def tick(self):
            now=time.monotonic(); v=w=0.; status='WAIT_PATH_OR_POSE'
            if self.plan and self.pose and now-self.received<1.:
                v,w,status=candidate(self.plan,*self.pose)
            out=TwistStamped(); out.header.stamp=self.get_clock().now().to_msg(); out.header.frame_id='base_link'
            out.twist.linear.x=v; out.twist.angular.z=w; self.pub.publish(out)
            if now-self.last_log>=1.:
                self.get_logger().info(f'{status} | hypothetical v={v:.3f} w={w:.3f} | NOT FOR MOTION')
                self.last_log=now
    rclpy.init(); node=Preview()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__':
    if '--self-test' in sys.argv: self_test()
    else: main()
