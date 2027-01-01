#!/usr/bin/env python3
"""Diagnostic-only RPP preview. Never connects to a motor command topic."""
import math
import time
from pathlib import Path
import sys
sys.path.insert(0, str(Path.home() / 'GPSRobot_Project/navigation/gpsrobot_system_rpp_v2'))
from path_geometry import arclength, project, at, clamp, wrap
from speed_plan import SpeedPlan
from align_core import Align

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

def candidate(plan, xy, yaw, measured_v, align):
    if not all(math.isfinite(z) for z in (*xy,yaw,measured_v)):
        align.reset()
        return 0.,0.,'INVALID_POSE'
    d,s=project(plan.p,plan.s,xy)
    if d>MAX_OFF_ROUTE:
        align.reset()
        return 0.,0.,f'OFF_ROUTE {d:.2f}m'
    if plan.corners:
        align.reset()
        return 0.,0.,'SHARP_CORNER_ROUTE_NOT_SUPPORTED_IN_THIS_PREVIEW'
    rem=plan.s[-1]-s
    dist=math.dist(xy,plan.p[-1])
    if dist<=GOAL_TOL and rem<=GOAL_TOL:
        align.reset()
        return 0.,0.,'NEAR_GOAL_PREVIEW'
    if rem<.05:
        align.reset()
        return 0.,0.,'END_PROJECTION_REVIEW'
    L=clamp(abs(measured_v)*CFG['lookahead_time'],CFG['lookahead_min'],CFG['lookahead_max'])
    k=plan.preview(s,plan.s[-1],min(CFG['preview_distance'],max(.6,L)))
    L=clamp(L/(1+.65*k),CFG['lookahead_min'],CFG['lookahead_max'])
    x,y=at(plan.p,plan.s,min(plan.s[-1],s+L))
    dx,dy=x-xy[0],y-xy[1]
    err=wrap(math.atan2(dy,dx)-yaw)
    if math.hypot(dx,dy)<.06:
        align.reset()
        return 0.,0.,'TARGET_TOO_CLOSE'
    w_align, mode = align.step(err, measured_v)
    if mode != 'TRACK':
        return 0.,w_align,f'{mode} err={math.degrees(err):.2f}deg'
    if abs(err)>1.:
        align.reset()
        return 0.,0.,'HEADING_REVIEW' 
    curv=2*math.sin(err)/max(.06,math.hypot(dx,dy))
    v=min(CFG['max_linear_velocity'],plan.speed(s),math.sqrt(2*CFG['max_deceleration']*CFG['brake_margin_factor']*max(0.,rem)))
    if abs(curv)>1e-6:
        v=min(v,math.sqrt(CFG['max_lateral_acceleration']/abs(curv)),CFG['max_angular_velocity']/abs(curv),CFG['max_wheel_velocity']/(1+.5*CFG['wheel_separation']*abs(curv)))
    return v,v*curv,f'PREVIEW d={d:.2f}m L={L:.2f}m rem={rem:.2f}m'

def self_test():
    # Virtual robot: feedback is its own integrated pose, not physical motion.
    for initial in (0., math.pi/2, -math.pi/2, math.pi):
        plan=build_plan([(0,0),(10,0)])
        align=Align(); x=y=v=w=0.; yaw=initial; rotated=False; tracked=False
        for i in range(4000):
            v,w,status=candidate(plan,(x,y),yaw,v,align)
            assert math.isfinite(v) and math.isfinite(w)
            assert abs(w)<=.5+1e-9 and abs(v)<=.25+1e-9
            assert max(abs(v-w*.389/2),abs(v+w*.389/2))<=.4+1e-9
            if status.startswith('ALIGN err'):
                assert v==0.; rotated=True
            if status.startswith('PREVIEW '): tracked=True
            if status=='NEAR_GOAL_PREVIEW': break
            x+=v*math.cos(yaw+w*.1)*.2; y+=v*math.sin(yaw+w*.1)*.2
            yaw=wrap(yaw+w*.2)
        assert status=='NEAR_GOAL_PREVIEW', (initial,status,x,y)
        assert tracked and (initial==0. or rotated)
        print(f'PASS virtual start yaw={math.degrees(initial):.0f} deg -> goal, {i+1} ticks')
    plan=build_plan([(0,0),(10,0)])
    assert candidate(plan,(0,4),0.,0.,Align())[:2]==(0.,0.)
    assert candidate(plan,(9.5,0),0.,0.,Align())[:2]==(0.,0.)
    assert candidate(build_plan([(0,0),(5,0),(5,5)]),(0,0),0.,0.,Align())[:2]==(0.,0.)
    print('PASS guards: off route, near goal, unsupported sharp corner')


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from nav_msgs.msg import Path, Odometry
    from geometry_msgs.msg import TwistStamped
    class Preview(Node):
        def __init__(self):
            super().__init__('gpsrobot_navigation_align_preview')
            self.align=Align(); self.path_key=None
            self.plan=None; self.pose=None; self.received=0.; self.last_log=0.
            qos=QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(Path,'/gpsrobot/real/processed_path',self.path_cb,qos)
            self.create_subscription(Odometry,'/gpsrobot/localization/global_preview',self.odom_cb,10)
            self.pub=self.create_publisher(TwistStamped,'/gpsrobot/diagnostics/align_candidate',10)
            self.create_timer(.2,self.tick)
            self.get_logger().warning('DIAGNOSTIC ONLY: heading unvalidated; no motor output')
        def path_cb(self,m):
            if m.header.frame_id!='map' or any(p.header.frame_id not in ('','map') for p in m.poses):
                self.plan=None; self.path_key=None; self.align.reset()
                self.get_logger().warning('Path frame rejected'); return
            key=tuple((p.pose.position.x,p.pose.position.y) for p in m.poses)
            if key==self.path_key and self.plan is not None: return
            self.align.reset(); self.plan=None; self.path_key=None
            try: self.plan=build_plan(key)
            except ValueError as e: self.get_logger().warning(str(e)); return
            self.path_key=key
            self.get_logger().info(f'Path accepted: {self.plan.s[-1]:.2f} m')
        def odom_cb(self,m):
            self.pose=None
            if m.header.frame_id!='map': return
            stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec
            age=(self.get_clock().now().nanoseconds-stamp)/1e9
            if not -.1<=age<=1.: return
            p=m.pose.pose.position; q=m.pose.pose.orientation
            n=math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
            if not math.isfinite(n) or n<.99 or n>1.01: return
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            self.pose=((p.x,p.y),yaw,m.twist.twist.linear.x)
            self.received=time.monotonic()
        def tick(self):
            now=time.monotonic(); v=w=0.; status='WAIT_PATH_OR_POSE'
            if self.plan and self.pose and now-self.received<1.:
                v,w,status=candidate(self.plan,*self.pose,self.align)
            else: self.align.reset()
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
