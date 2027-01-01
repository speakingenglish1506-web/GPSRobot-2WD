"""Custom regulated/adaptive PP, SIM ONLY; not the Nav2 plugin."""
import math,time
import rclpy
from rclpy.executors import ExternalShutdownException
from baseline_pp import GPSRobotDiffPurePursuit, ARRIVAL_RADIUS_M, MAX_OFF_ROUTE_M
from path_geometry import clamp,wrap,arclength,resample,project,at,ahead_curvature
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped

class RegulatedPP(GPSRobotDiffPurePursuit):
    def __init__(self):
        super().__init__()
        self.corners=[]; self.corner_index=0; self.rotating=False; self.v=0.; self.w=0.; self.last_tick=None
        self.plan_pub=self.create_publisher(Path,'/gpsrobot/nav/processed_path',1)
        self.last_plan=0.
        self.get_logger().info('REGULATED PP READY: SIM ONLY; adaptive 0.05-0.25 m; no collision avoidance.')
    def halt(self,status):
        self.v=self.w=0.; self.rotating=False
        super().halt(status)
    def on_waypoints(self,msg):
        super().on_waypoints(msg)
        self.v=self.w=0.; self.corner_index=0; self.rotating=False
        self.corners=[]
        if len(self.path)<2: return
        raw=len(self.path); self.path,self.corners=resample(self.path); self.arclen=arclength(self.path); self.route_length=self.arclen[-1]
        self.get_logger().info(f'PATH ADAPTIVE: {raw} -> {len(self.path)} points, {len(self.corners)} sharp corners; geometry preserved')
        self.publish_plan()
    def publish_plan(self):
        if not self.path: return
        m=Path(); m.header.frame_id='odom'; m.header.stamp=self.get_clock().now().to_msg()
        for i,(x,y) in enumerate(self.path):
            p=PoseStamped(); p.header=m.header; p.pose.position.x=x; p.pose.position.y=y
            a,b=self.path[max(0,i-1)],self.path[min(len(self.path)-1,i+1)]; h=math.atan2(b[1]-a[1],b[0]-a[0]); p.pose.orientation.z=math.sin(h/2); p.pose.orientation.w=math.cos(h/2); m.poses.append(p)
        self.plan_pub.publish(m)
    def on_start(self,msg):
        if not msg.data: self.halt('STOPPED'); return
        if not self.path or not self.sensors_ready(): self.halt('ERROR: SENSOR_OR_ROUTE_LOST'); return
        # Select initial progress only; bound forward search during movement.
        d,s=project(self.path,self.arclen,self.xy)
        if math.dist(self.xy,self.path[0])<.4: s=0.; d=math.dist(self.xy,self.path[0])
        if d>MAX_OFF_ROUTE_M: self.halt('ERROR: OFF_ROUTE'); return
        self.progress=s; self.corner_index=sum(c[0]<s-.08 for c in self.corners); self.rotating=False; self.v=self.w=0.; self.last_tick=None
        self.running=True; self.publish_status('RUNNING',force=True)
    def tick(self):
        now_sim=self.get_clock().now().nanoseconds/1e9
        dt=.05 if self.last_tick is None else clamp(now_sim-self.last_tick,.001,.1); self.last_tick=now_sim
        now=time.monotonic()
        if now-self.last_plan>2: self.last_plan=now; self.publish_plan()
        if not self.running:
            self.publish_cmd(0.,0.); self.publish_status(self.status); return
        if not self.sensors_ready(): self.halt('ERROR: SENSOR_OR_ROUTE_LOST'); return
        corner=self.corners[self.corner_index] if self.corner_index<len(self.corners) else None
        end=corner[0] if corner else self.route_length
        d,s=project(self.path,self.arclen,self.xy,max(0.,self.progress-.45),min(end,self.progress+1.2))
        if d>MAX_OFF_ROUTE_M: self.halt('ERROR: OFF_ROUTE'); return
        self.progress=max(self.progress,s)
        goal=math.dist(self.xy,self.path[-1]); rem=max(0.,self.route_length-self.progress)
        if not corner and goal<=ARRIVAL_RADIUS_M and rem<=.35: self.halt('ARRIVED'); return
        # Stop at genuine polygon corners, then turn in place along outgoing tangent.
        if corner and (self.rotating or (end-self.progress<=.12 and math.dist(self.xy,corner[1])<=.10)):
            self.rotating=True; self.v=0.
            err=wrap(corner[2]-self.yaw)
            if abs(err)<math.radians(5):
                self.progress=end; self.corner_index+=1; self.rotating=False; self.w=0.; self.publish_cmd(0.,0.); return
            request=clamp(1.6*err,-.40,.40)
            self.w=clamp(request,self.w-1.4*dt,self.w+1.4*dt); self.publish_cmd(0.,self.w); self.publish_status('RUNNING'); return
        k=ahead_curvature(self.path,self.arclen,self.progress,end)
        dist_end=max(0.,end-self.progress)
        L=clamp((.28+2.35*abs(self.v))/(1+.70*k),.25,.70)
        if corner and dist_end<.7: L=min(L,.30)
        x,y=at(self.path,self.arclen,min(end,self.progress+L)); dx=x-self.xy[0]; dy=y-self.xy[1]
        err=wrap(math.atan2(dy,dx)-self.yaw); dist=max(.07,math.hypot(dx,dy)); curv=2*math.sin(err)/dist
        if abs(err)>1.0 or (abs(err)>.35 and abs(self.v)<.012 and abs(self.w)>.08):
            v_req=0.; w_req=clamp(1.3*err,-.4,.4)
        else:
            v_req=min(.18,max(.055,.18/(1+.55*max(k,abs(curv)))))
            # Preserve commanded curvature while enforcing angular bound.
            v_req=min(v_req,.55/max(abs(curv),1e-6))
            if corner: v_req=min(v_req,max(.035,.55*math.dist(self.xy,corner[1])))
            else: v_req=min(v_req,max(.045,.45*goal))
            w_req=None
        self.v=clamp(v_req,max(0.,self.v-.35*dt),self.v+.20*dt)
        if w_req is not None:
            # Rotate only after braking; braking itself remains on the current heading.
            w_req=0. if self.v>.012 else w_req
        else:
            self.v=min(self.v,.55/max(abs(curv),1e-6)); w_req=self.v*curv
        self.w=clamp(w_req,self.w-1.4*dt,self.w+1.4*dt)
        self.publish_cmd(self.v,self.w); self.publish_status('RUNNING')
        if now-self.last_log>1.0:
            self.last_log=now; self.get_logger().info(f'RUNNING: remain={goal:.2f}m, deviation={d:.2f}m, v={self.v:.3f}m/s, omega={self.w:.3f}rad/s, lookahead={L:.2f}m')

def main():
    rclpy.init(); n=RegulatedPP()
    try: rclpy.spin(n)
    except (KeyboardInterrupt,ExternalShutdownException): pass
    finally:
        if rclpy.ok(): n.halt('STOPPED')
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__=='__main__': main()
