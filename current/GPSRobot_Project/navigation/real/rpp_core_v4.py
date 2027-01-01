"""Diagnostic-only RPP: pure math, no ROS or motor output."""
import math
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'gpsrobot_system_rpp_v2'))
from path_geometry import arclength, project, at, clamp, wrap
from speed_plan import SpeedPlan

CFG = dict(max_linear_velocity=.25, max_angular_velocity=.5,
           max_acceleration=.2, max_deceleration=.2,
           max_lateral_acceleration=.15, max_wheel_velocity=.4,
           wheel_separation=.389, lookahead_min=.45,
           lookahead_max=1.5, lookahead_time=2.,
           preview_distance=5., brake_margin_factor=.7)
MAX_OFF_ROUTE=3.
GOAL_TOL=1.0
CORNER_TOL=.25
STOP_V=.025
STOP_W=.07

def build_plan(points):
    clean=[]
    for x,y in points:
        if not all(map(math.isfinite,(x,y))): raise ValueError('Nonfinite route')
        if not clean or math.dist(clean[-1], (x,y))>.01:
            clean.append((x,y))
    if not 2<=len(clean)<=1000: raise ValueError('Invalid route size')
    if not .3<=arclength(clean)[-1]<=2000.: raise ValueError('Invalid route length')
    return SpeedPlan(clean,CFG)

class Controller:
    def __init__(self):
        self.reset()
    def reset(self):
        self.v=self.w=self.progress=self.settle=0.
        self.corner_index=0
        self.phase='ALIGN'
        self.started=False
        self.latched=None
        self.remaining=None
        self.deviation=None
    def halt(self,why):
        self.latched=why
        self.v=self.w=0.
        return 0.,0.,why
    def unavailable(self):
        if self.started and self.latched is None:
            return self.halt('REARM_NEW_ROUTE')
        self.v=self.w=0.
        return self.v,self.w,self.latched
    def move(self,v,w,dt,state,curv=None):
        self.v=clamp(v,max(0.,self.v-CFG['max_deceleration']*dt),
                     min(CFG['max_linear_velocity'],self.v+CFG['max_acceleration']*dt))
        if curv is not None: w=self.v*curv
        bound=min(CFG['max_angular_velocity'],
                  2*max(0.,CFG['max_wheel_velocity']-self.v)/CFG['wheel_separation'],
                  CFG['max_lateral_acceleration']/max(.001,self.v))
        self.w=clamp(clamp(w,self.w-1.*dt,self.w+1.*dt),-bound,bound)
        return self.v,self.w,state
    def stopped(self,vm,wm):
        return abs(vm)<=STOP_V and abs(wm)<=STOP_W and self.v<.005 and abs(self.w)<.01
    def step(self,plan,xy,yaw,vm,wm,dt):
        if self.latched is not None: return 0.,0.,self.latched
        if not all(map(math.isfinite,(*xy,yaw,vm,wm,dt))) or not 0<dt<=.25:
            return self.halt('INVALID_OR_STALE')
        if not self.started:
            if math.dist(xy,plan.p[0])>MAX_OFF_ROUTE: return self.halt('OFF_ROUTE_START')
            if abs(vm)>STOP_V or abs(wm)>STOP_W: return 0.,0.,'WAIT_STOP'
            self.started=True
        corner=plan.corners[self.corner_index] if self.corner_index<len(plan.corners) else None
        end=corner[0] if corner else plan.s[-1]
        target=corner[1] if corner else plan.p[-1]
        begin=plan.corners[self.corner_index-1][0] if self.corner_index else 0.
        # Remain on the current segment, limit progress across intersections.
        d,s=project(plan.p,plan.s,xy,max(begin,self.progress-.5),
                    min(end,self.progress+max(.45,2*abs(vm)*dt)))
        self.deviation=d
        if d>MAX_OFF_ROUTE: return self.halt('OFF_ROUTE')
        self.progress=max(self.progress,s)
        rem=max(0.,end-self.progress)
        self.remaining=max(0.,plan.s[-1]-self.progress)
        dist=math.dist(xy,target)
        tol=CORNER_TOL if corner else GOAL_TOL
        if self.phase=='TURN':
            if dist>tol+.1: return self.halt('CORNER_POSITION_LOST')
            err=wrap(corner[2]-yaw)
            w=clamp(1.4*err,-.4,.4) if abs(err)>math.radians(4) else 0.
            if abs(vm)>STOP_V: w=0.
            out=self.move(0.,w,dt,'TURN_CORNER')
            self.settle=self.settle+dt if abs(err)<=math.radians(4) and self.stopped(vm,wm) else 0.
            if self.settle>=.4:
                self.corner_index+=1; self.progress=end
                self.phase='ALIGN'; self.settle=0.
            return out
        if self.phase=='BRAKE':
            if dist>tol+.1: return self.halt('STOP_POSITION_LOST')
            out=self.move(0.,0.,dt,'BRAKE_CORNER' if corner else 'BRAKE_GOAL')
            self.settle=self.settle+dt if self.stopped(vm,wm) else 0.
            if self.settle>=.4:
                if corner: self.phase='TURN'; self.settle=0.
                else: return self.halt('ARRIVED')
            return out
        if rem<=tol and dist<=tol*.8:
            self.phase='BRAKE'; self.settle=0.
            return self.move(0.,0.,dt,'BRAKE_CORNER' if corner else 'BRAKE_GOAL')
        L=clamp(max(abs(vm),self.v)*CFG['lookahead_time'],CFG['lookahead_min'],CFG['lookahead_max'])
        k=plan.preview(self.progress,end,min(CFG['preview_distance'],max(.6,L)))
        L=clamp(L/(1+.65*k),CFG['lookahead_min'],CFG['lookahead_max'])
        if corner and rem<.7: L=min(L,.30)
        x,y=at(plan.p,plan.s,min(end,self.progress+L))
        length=math.hypot(x-xy[0],y-xy[1])
        if length<.04: return self.halt('TARGET_TOO_CLOSE')
        err=wrap(math.atan2(y-xy[1],x-xy[0])-yaw)
        if self.phase=='TRACK' and abs(err)>math.radians(55):
            self.phase='ALIGN'; self.settle=0.
        if self.phase=='ALIGN':
            if abs(vm)>STOP_V or self.v>=.005:
                self.settle=0.
                return self.move(0.,0.,dt,'ALIGN_WAIT_STOP')
            w=clamp(1.4*err,-.4,.4) if abs(err)>math.radians(5) else 0.
            out=self.move(0.,w,dt,'ALIGN')
            self.settle=self.settle+dt if abs(err)<=math.radians(5) and self.stopped(vm,wm) else 0.
            if self.settle>=.4: self.phase='TRACK'; self.settle=0.
            return out
        curv=2*math.sin(err)/max(.06,length)
        envelope=plan.speed(self.progress)
        # SpeedPlan is zero exactly at a completed corner: use next segment's forward envelope.
        if self.corner_index and self.progress-begin<.10 and rem>.15:
            envelope=max(envelope,min(.10,plan.speed(min(end,begin+.10))))
        if rem<.10 and dist>tol*.8:
            envelope=max(envelope,min(.07,dist*.5))
        a=CFG['max_deceleration']*CFG['brake_margin_factor']
        brake=math.sqrt(2*a*max(0.,dist-tol*.5))
        v=min(CFG['max_linear_velocity'],envelope,brake)
        if abs(curv)>1e-6:
            v=min(v,math.sqrt(CFG['max_lateral_acceleration']/abs(curv)),
                  CFG['max_angular_velocity']/abs(curv),
                  CFG['max_wheel_velocity']/(1+.5*CFG['wheel_separation']*abs(curv)))
        return self.move(v,0.,dt,'TRACK',curv)

def self_test():
    arc=[(2+1.2*math.sin(i*math.pi/24),1.2*(1-math.cos(i*math.pi/24))) for i in range(13)]
    cases=[
        ('straight',[(0.,0.),(4.,0.)],0.),
        ('initial_reverse_heading',[(0.,0.),(4.,0.)],math.pi),
        ('left_90',[(0.,0.),(3.,0.),(3.,3.)],0.),
        ('right_90',[(0.,0.),(3.,0.),(3.,-3.)],0.),
        ('rounded',[(0.,0.)]+arc+[(3.2,4.)],0.),
        ('two_sharp',[(0.,0.),(3.,0.),(3.,3.),(6.,3.)],0.),
        ('short',[(0.,0.),(.8,0.)],0.)
    ]
    for name,pts,yaw in cases:
        p=build_plan(pts); c=Controller(); x=y=v=w=0.
        states=set()
        for i in range(12000):
            v,w,state=c.step(p,(x,y),yaw,v,w,.1)
            states.add(state)
            assert 0<=v<=.2500001 and abs(w)<=.5000001,(name,v,w)
            assert max(abs(v-w*.389/2),abs(v+w*.389/2))<=.4000001
            if state=='ARRIVED': break
            if c.latched: raise AssertionError((name,state,x,y,c.progress))
            x+=v*math.cos(yaw+w*.05)*.1; y+=v*math.sin(yaw+w*.05)*.1
            yaw=wrap(yaw+w*.1)
        assert state=='ARRIVED',(name,state,x,y,c.progress)
        assert math.dist((x,y),pts[-1])<=GOAL_TOL+.1 and v==w==0.
        if p.corners: assert 'TURN_CORNER' in states and c.corner_index==len(p.corners)
        print(f'PASS {name}: {i+1} ticks, final distance={math.dist((x,y),pts[-1]):.3f} m')
    p=build_plan([(0,0),(5,0)])
    c=Controller()
    assert c.step(p,(0,4),0,0,0,.1)==(0.,0.,'OFF_ROUTE_START')
    c.reset(); c.step(p,(0,0),0,0,0,.1); c.unavailable()
    assert c.step(p,(0,0),0,0,0,.1)==(0.,0.,'REARM_NEW_ROUTE')
    c.reset(); assert c.step(p,(0,0),0,0,0,.1)[2]=='ALIGN'
    c.reset(); assert c.step(p,(float('nan'),0),0,0,0,.1)[2]=='INVALID_OR_STALE'
    print('PASS off-route, invalid pose, fault latch and new route')
if __name__=='__main__': self_test()
