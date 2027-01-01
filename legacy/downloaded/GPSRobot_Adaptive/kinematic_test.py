"""Offline ideal unicycle integrator, mocked ROS. No Gazebo or hardware validation."""
import ast,math,sys,time,types
from path_geometry import *
class Base:
    def publish_status(self,s,**kw): self.status=s
    def publish_cmd(self,v,w): self.cmd=(v,w)
    def halt(self,s): self.running=False; self.publish_status(s); self.publish_cmd(0,0)
    def sensors_ready(self): return True
    def get_clock(self): return types.SimpleNamespace(now=lambda:types.SimpleNamespace(nanoseconds=int(self.t*1e9)))
    def get_logger(self): return types.SimpleNamespace(info=lambda x:None)
ns=dict(globals(), GPSRobotDiffPurePursuit=Base,ARRIVAL_RADIUS_M=.25,MAX_OFF_ROUTE_M=4.)
tree=ast.parse(open('regulated_pp.py').read()); tree.body=[n for n in tree.body if isinstance(n,ast.ClassDef)]; exec(compile(tree,'test','exec'),ns)
for name in CASES:
    p=route(name); obj=ns['RegulatedPP'].__new__(ns['RegulatedPP']); obj.path,obj.corners=resample(p); obj.arclen=arclength(obj.path); obj.route_length=obj.arclen[-1]; obj.xy=(0.,0.); obj.yaw=0.; obj.t=0.; obj.last_plan=math.inf; obj.last_log=math.inf; obj.cmd=(0,0); obj.on_start(types.SimpleNamespace(data=True)); maxerr=0
    for i in range(20000):
        obj.t+=.05; obj.tick(); v,w=obj.cmd; obj.xy=(obj.xy[0]+.05*v*math.cos(obj.yaw+.025*w),obj.xy[1]+.05*v*math.sin(obj.yaw+.025*w)); obj.yaw=wrap(obj.yaw+.05*w); maxerr=max(maxerr,project(p,arclength(p),obj.xy)[0]); assert 0<=v<=.180001 and abs(w)<=.550001
        if not obj.running: break
    print(name,obj.status,obj.t,round(math.dist(obj.xy,p[-1]),3),round(maxerr,3),flush=True); assert obj.status=='ARRIVED'
