#!/usr/bin/env python3
"""Indoor kinematic bench only. No motor commands or real localization writes."""
import math
import sys
from rpp_real_preview import build_plan, candidate, CFG, wrap

class Bench:
    def __init__(self, points):
        self.plan = build_plan(points)
        a,b = self.plan.p[:2]
        self.x,self.y = a
        self.yaw = math.atan2(b[1]-a[1],b[0]-a[0])
        self.v = self.w = 0.0
        self.done = False
        self.status = 'READY'

    def step(self, dt):
        if self.done:
            return
        v,w,status = candidate(self.plan,(self.x,self.y),self.yaw,self.v)
        self.status = status
        if not status.startswith('PREVIEW '):
            self.v = self.w = 0.0
            self.done = True
            return
        self.v,self.w = v,w
        mid = self.yaw + w*dt/2
        self.x += v*math.cos(mid)*dt
        self.y += v*math.sin(mid)*dt
        self.yaw = wrap(self.yaw+w*dt)

    def wheels(self):
        h = CFG['wheel_separation']/2
        return self.v-self.w*h,self.v+self.w*h


def self_test():
    for points in [[(0,0),(10,0)], [(0,0),(5,0),(10,2)]]:
        b=Bench(points)
        for _ in range(3000):
            b.step(.1)
            assert max(map(abs,b.wheels())) <= CFG['max_wheel_velocity']+1e-8
            if b.done: break
        assert b.status == 'NEAR_GOAL_PREVIEW', b.status
        assert b.v == b.w == 0
        assert math.dist((b.x,b.y),points[-1])<=1.0
    b=Bench([(0,0),(5,0),(5,5)])
    b.step(.1)
    assert b.done and b.status.startswith('SHARP_CORNER')
    print('PASS: straight, gentle turn, goal stop, wheel limit, sharp corner rejection')


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from nav_msgs.msg import Path
    from geometry_msgs.msg import PoseStamped, TwistStamped
    class BenchNode(Node):
        def __init__(self):
            super().__init__('gpsrobot_rpp_bench')
            self.bench=None
            self.key=None
            self.log_ticks=0
            qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(Path,'/gpsrobot/real/processed_path',self.on_path,qos)
            self.pose_pub=self.create_publisher(PoseStamped,'/gpsrobot/bench/pose',10)
            self.vel_pub=self.create_publisher(TwistStamped,'/gpsrobot/bench/velocity_preview',10)
            self.create_timer(.1,self.tick)
            self.get_logger().info('BENCH ONLY: select destination in app; no motor output')
        def on_path(self,msg):
            if msg.header.frame_id!='map' or any(p.header.frame_id not in ('','map') for p in msg.poses):
                self.bench=None; self.key=None
                self.get_logger().warning('Invalid path frame'); return
            key=tuple((p.pose.position.x,p.pose.position.y) for p in msg.poses)
            if key==self.key: return
            self.key=key; self.bench=None
            try: self.bench=Bench(key)
            except ValueError as e:
                self.get_logger().warning(str(e)); return
            self.get_logger().info(f'BENCH ROUTE: {self.bench.plan.s[-1]:.2f} m, virtual start and heading')
        def tick(self):
            b=self.bench
            if b: b.step(.1)
            out=TwistStamped(); out.header.stamp=self.get_clock().now().to_msg(); out.header.frame_id='bench_robot'
            if b: out.twist.linear.x=b.v; out.twist.angular.z=b.w
            self.vel_pub.publish(out)
            if not b: return
            pose=PoseStamped(); pose.header.stamp=out.header.stamp; pose.header.frame_id='map'
            pose.pose.position.x=b.x; pose.pose.position.y=b.y
            pose.pose.orientation.z=math.sin(b.yaw/2); pose.pose.orientation.w=math.cos(b.yaw/2)
            self.pose_pub.publish(pose)
            self.log_ticks+=1
            if self.log_ticks%10==0:
                l,r=b.wheels()
                self.get_logger().info(f'{b.status} | v={b.v:.3f} w={b.w:.3f} | L={l:.3f} R={r:.3f} m/s | VIRTUAL ONLY')
    rclpy.init(); node=BenchNode()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__':
    if '--self-test' in sys.argv: self_test()
    else: main()
