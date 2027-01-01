"""Tests actual controller class with simulated ideal unicycle and stub ROS base. No real ROS/Gazebo."""
import ast,math,time,types,yaml
from pathlib import Path
from path_geometry import *
from speed_plan import SpeedPlan
class Base:
    def publish_status(self,s,**kw): self.status=s
    def publish_cmd(self,v,w): self.cmd=(v,w)
    def halt(self,s): self.running=False; self.publish_status(s); self.publish_cmd(0.,0.)
    def sensors_ready(self): return True
    def get_clock(self): return types.SimpleNamespace(now=lambda:types.SimpleNamespace(nanoseconds=int(self.t*1e9)))
    def get_logger(self): return types.SimpleNamespace(info=lambda x:None)
ns=dict(globals(),GPSRobotDiffPurePursuit=Base,MAX_OFF_ROUTE_M=4.)
tree=ast.parse(Path(__file__).with_name('regulated_pp_v2.py').read_text()); tree.body=[n for n in tree.body if isinstance(n,ast.ClassDef)]; exec(compile(tree,'test','exec'),ns)
base=yaml.safe_load(Path(__file__).with_name('navigation_params.yaml').read_text())
for cap in (.18,.30,.50,.75,1.,1.5):
    for name in CASES:
        p=route(name) if name!='long_straight' else [(0.,0.),(12.,0.)]; cfg=dict(base,max_linear_velocity=cap); o=ns['RegulatedPPV2'].__new__(ns['RegulatedPPV2']); o.cfg=cfg; o.plan=SpeedPlan(p,cfg); o.path=o.plan.p; o.corners=o.plan.corners; o.arclen=o.plan.s; o.route_length=o.arclen[-1]; o.xy=p[0]; o.yaw=0.; o.t=0.; o.last_plan=math.inf; o.last_log=math.inf; o.cmd=(0.,0.); o.measured_v=o.measured_w=0.; o.running=False; o.on_start(types.SimpleNamespace(data=True)); maxerr=peak=0.; prev=0.; errors=[]
        for i in range(12000):
            o.t+=.05; o.tick(); v,w=o.cmd
            assert 0<=v<=cap+1e-6 and abs(w)<=cfg['max_angular_velocity']+1e-6
            assert v-prev<=cfg['max_acceleration']*.05+1e-6 and prev-v<=cfg['max_deceleration']*.05+1e-6, (v,prev)
            assert v+.5*cfg['wheel_separation']*abs(w)<=cfg['max_wheel_velocity']+1e-6
            assert v*abs(w)<=cfg['max_lateral_acceleration']+1e-6
            o.xy=(o.xy[0]+.05*v*math.cos(o.yaw+.025*w),o.xy[1]+.05*v*math.sin(o.yaw+.025*w)); o.yaw=wrap(o.yaw+.05*w); o.measured_v=v; o.measured_w=abs(w); prev=v
            e=project(p,arclength(p),o.xy)[0]; maxerr=max(maxerr,e); peak=max(peak,v); errors.append(e)
            if not o.running: break
        g=math.dist(o.xy,p[-1]); rmse=math.sqrt(sum(e*e for e in errors)/len(errors))
        print(f'{cap:.2f} {name:14s} {o.status:12s} t={o.t:6.1f} peak={peak:.3f} goal={g:.3f} rmse={rmse:.3f} max={maxerr:.3f}',flush=True)
        assert o.status=='ARRIVED' and g<=cfg['goal_tolerance'] and o.cmd==(0.,0.),(o.xy,o.yaw,o.progress,o.corner_index)
        if name=='long_straight': assert peak>=cap-.001
