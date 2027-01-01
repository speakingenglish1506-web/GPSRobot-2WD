"""GPSRobot custom RPP V2; Gazebo only, no obstacle detection or hardware safety."""
import math,time,json
from pathlib import Path
import rclpy
from rclpy.executors import ExternalShutdownException
from baseline_pp import GPSRobotDiffPurePursuit, MAX_OFF_ROUTE_M
from path_geometry import clamp,wrap,project,at
from speed_plan import SpeedPlan
from nav_msgs.msg import Path as RosPath
from geometry_msgs.msg import PoseStamped

class RegulatedPPV2(GPSRobotDiffPurePursuit):
    def __init__(self):
        self.cfg=json.loads(Path(__file__).with_name('runtime_params.json').read_text())
        self.measured_v=None; self.measured_w=None
        super().__init__()
        self.plan=None; self.corners=[]; self.corner_index=0; self.v=self.w=0.; self.last_tick=None; self.settle=0.; self.rotating=False
        self.plan_pub=self.create_publisher(RosPath,'/gpsrobot/nav/processed_path',1)
        self.last_plan=0.
        self.get_logger().info(f'RPP V2 READY: SIM ONLY; effective max speed={self.cfg["max_linear_velocity"]:.2f} m/s; no obstacle avoidance.')
    def on_odom(self,msg):
        super().on_odom(msg)
        t=msg.twist.twist
        if self.odom_at is not None and all(math.isfinite(x) for x in (t.linear.x,t.linear.y,t.angular.z)):
            self.measured_v=math.hypot(t.linear.x,t.linear.y); self.measured_w=abs(t.angular.z)
        else: self.measured_v=self.measured_w=None
    def halt(self,status):
        self.v=self.w=0.; self.rotating=False; self.settle=0.
        super().halt(status)
    def on_waypoints(self,msg):
        super().on_waypoints(msg)
        self.v=self.w=0.; self.corner_index=0; self.rotating=False; self.settle=0.; self.plan=None
        if len(self.path)<2: return
        raw=len(self.path); self.plan=SpeedPlan(self.path,self.cfg); self.path=self.plan.p; self.corners=self.plan.corners
        self.arclen=self.plan.s; self.route_length=self.arclen[-1]
        self.get_logger().info(f'V2 PATH: {raw} -> {len(self.path)} points, {len(self.corners)} sharp corners; speed envelope prepared.')
        self.publish_plan()
    def publish_plan(self):
        if not self.path: return
        m=RosPath(); m.header.frame_id='odom'; m.header.stamp=self.get_clock().now().to_msg()
        for i,(x,y) in enumerate(self.path):
            p=PoseStamped(); p.header=m.header; p.pose.position.x=x; p.pose.position.y=y
            a,b=self.path[max(0,i-1)],self.path[min(len(self.path)-1,i+1)]; h=math.atan2(b[1]-a[1],b[0]-a[0]); p.pose.orientation.z=math.sin(h/2); p.pose.orientation.w=math.cos(h/2); m.poses.append(p)
        self.plan_pub.publish(m)
    def on_start(self,msg):
        if not msg.data: self.halt('STOPPED'); return
        if self.running: return
        if not self.plan or not self.sensors_ready() or self.measured_v is None: self.halt('ERROR: SENSOR_OR_ROUTE_LOST'); return
        d,s=project(self.path,self.arclen,self.xy)
        if math.dist(self.xy,self.path[0])<.4: s=0.; d=math.dist(self.xy,self.path[0])
        if d>MAX_OFF_ROUTE_M: self.halt('ERROR: OFF_ROUTE'); return
        if self.measured_v>self.cfg['stopped_linear'] or self.measured_w>self.cfg['stopped_angular']: self.halt('ERROR: ROBOT_NOT_STOPPED'); return
        self.progress=s; self.corner_index=sum(c[0]<s-.08 for c in self.corners); self.rotating=False; self.settle=0.; self.v=self.w=0.; self.last_tick=None
        self.running=True; self.publish_status('RUNNING',force=True)
    def stopped(self):
        return self.measured_v is not None and self.measured_w is not None and self.measured_v<=self.cfg['stopped_linear'] and self.measured_w<=self.cfg['stopped_angular'] and self.v<.005 and abs(self.w)<.01
    def move(self,v_req,w_req,dt,curv=None):
        c=self.cfg; self.v=clamp(v_req,max(0.,self.v-c['max_deceleration']*dt),self.v+c['max_acceleration']*dt)
        if curv is not None: w_req=self.v*curv
        # Limit yaw rate and wheel speed even while slowing. Safety limits override yaw slew if necessary.
        w_bound=min(c['max_angular_velocity'], max(0.,(c['max_wheel_velocity']-self.v)*2/c['wheel_separation']),c['max_lateral_acceleration']/max(self.v,.001))
        self.w=clamp(clamp(w_req,self.w-c['max_angular_acceleration']*dt,self.w+c['max_angular_acceleration']*dt),-w_bound,w_bound)
        self.publish_cmd(self.v,self.w); self.publish_status('RUNNING')
    def tick(self):
        t=self.get_clock().now().nanoseconds/1e9
        dt=.05 if self.last_tick is None else clamp(t-self.last_tick,0.,.10); self.last_tick=t
        now=time.monotonic(); c=self.cfg
        if now-self.last_plan>2: self.last_plan=now; self.publish_plan()
        if not self.running: self.publish_cmd(0.,0.); self.publish_status(self.status); return
        if not self.sensors_ready() or self.measured_v is None or self.measured_w is None:
            now_diag = time.monotonic()
            def age(value):
                return 'NONE' if value is None else f'{now_diag-value:.3f}s'
            self.get_logger().error(
                'DIAGNOSTIC STOP: '
                f'GPS={age(self.fix_at)}, '
                f'IMU={age(self.imu_at)}, '
                f'WHEEL={age(self.wheel_at)}, '
                f'EKF={age(self.odom_at)}, '
                f'XY={self.xy}, YAW={self.yaw}, '
                f'MEASURED_V={self.measured_v}, '
                f'MEASURED_W={self.measured_w}, '
                f'PATH_POINTS={len(self.path)}'
            )
            self.halt('ERROR: SENSOR_OR_ROUTE_LOST')
            return
        corner=self.corners[self.corner_index] if self.corner_index<len(self.corners) else None
        end=corner[0] if corner else self.route_length; target_end=corner[1] if corner else self.path[-1]
        d,s=project(self.path,self.arclen,self.xy,max(0.,self.progress-.45),min(end,self.progress+max(1.2,c['max_linear_velocity']*.8)))
        if d>MAX_OFF_ROUTE_M: self.halt('ERROR: OFF_ROUTE'); return
        self.progress=max(self.progress,s); rem=max(0.,end-self.progress); distance=math.dist(self.xy,target_end)
        tol=c['corner_tolerance'] if corner else c['goal_tolerance']
        # A position AND low measured speed are required. If inertia carries us beyond tolerance, reacquire the endpoint.
        if self.rotating:
            err=wrap(corner[2]-self.yaw)
            self.move(0.,clamp(1.6*err,-.40,.40) if abs(err)>.045 else 0.,dt)
            if abs(err)<=.045 and self.stopped():
                self.progress=end; self.corner_index+=1; self.rotating=False; self.settle=0.
            return
        if rem<=max(.10,2*tol) and distance<=tol*.8:
            self.move(0.,0.,dt)
            if self.stopped(): self.settle+=dt
            else: self.settle=0.
            if self.settle>=c['settle_time']:
                if corner: self.rotating=True; self.settle=0.
                else: self.halt('ARRIVED')
            return
        self.settle=0.
        # Steering lookahead and braking preview are independent. The route profile already anticipates all upcoming restrictions.
        L=clamp(max(self.measured_v,self.v)*c['lookahead_time'],c['lookahead_min'],c['lookahead_max'])
        k=self.plan.preview(self.progress,end,min(c['preview_distance'],max(.60,L)))
        L=clamp(L/(1+.65*k),c['lookahead_min'],c['lookahead_max'])
        if corner and rem<.7: L=min(L,.30)
        x,y=at(self.path,self.arclen,min(end,self.progress+L)); dx=x-self.xy[0]; dy=y-self.xy[1]
        err=wrap(math.atan2(dy,dx)-self.yaw); curv=2*math.sin(err)/max(.06,math.hypot(dx,dy))
        # The speed at the exact stop vertex is zero; allow low-speed reacquisition when projection reaches it early.
        envelope=self.plan.speed(self.progress)
        if self.corner_index and rem>.15 and self.progress-self.corners[self.corner_index-1][0]<.10:
            envelope=max(envelope,min(.10,self.plan.speed(min(end,self.progress+.10))))
        if rem<.10 and distance>tol*.8: envelope=max(envelope,min(.07,1.2*distance))
        a=c['max_deceleration']*c['brake_margin_factor']; braking=math.sqrt(2*a*max(0.,distance-tol*.50)) if rem<max(c['preview_distance'],self.measured_v**2/(2*a)+.5) else c['max_linear_velocity']
        # Smooth final approach. Curvature constraints apply to steering curvature as well as the path speed envelope.
        v_req=min(c['max_linear_velocity'],c['max_wheel_velocity'],envelope,braking,1.2*distance if rem<.5 else c['max_linear_velocity'])
        if abs(curv)>1e-6: v_req=min(v_req,math.sqrt(c['max_lateral_acceleration']/abs(curv)),c['max_angular_velocity']/abs(curv),c['max_wheel_velocity']/(1+.5*c['wheel_separation']*abs(curv)))
        if abs(err)>1.0 or (abs(err)>.35 and self.v<.012 and abs(self.w)>.08):
            self.move(0.,clamp(1.3*err,-.40,.40) if self.v<.012 and self.measured_v<c['stopped_linear'] else 0.,dt)
        else: self.move(v_req,0.,dt,curv)
        if now-self.last_log>1.0:
            self.last_log=now; self.get_logger().info(f'RUNNING: remain={distance:.2f}m, deviation={d:.2f}m, v={self.v:.3f}m/s, measured={self.measured_v:.3f}m/s, omega={self.w:.3f}rad/s, lookahead={L:.2f}m, profile={envelope:.2f}m/s')

def main():
    rclpy.init(); n=RegulatedPPV2()
    try: rclpy.spin(n)
    except (KeyboardInterrupt,ExternalShutdownException): pass
    finally:
        if rclpy.ok(): n.halt('STOPPED')
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__=='__main__': main()
