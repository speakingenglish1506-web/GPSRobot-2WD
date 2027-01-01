"""Geometry-based speed envelope, independent of ROS. No obstacle detection."""
import math
from bisect import bisect_left, bisect_right
from path_geometry import arclength, resample, at, clamp


def curvature(a,b,c):
    u=(b[0]-a[0],b[1]-a[1]); z=(c[0]-b[0],c[1]-b[1])
    den=math.hypot(*u)*math.hypot(*z)*math.dist(a,c)
    return 0. if den<1e-9 else 2*abs(u[0]*z[1]-u[1]*z[0])/den

class SpeedPlan:
    def __init__(self,raw,cfg):
        self.p,self.corners=resample(raw); self.s=arclength(self.p); self.cfg=cfg
        self.stop_s=[c[0] for c in self.corners]+[self.s[-1]]
        self.k=[]; self.limit=[]
        # Estimate curvature in a fixed metric window; do not count a real sharp turn as an arc.
        for s in self.s:
            a=at(self.p,self.s,max(0.,s-.20)); b=at(self.p,self.s,s); c=at(self.p,self.s,min(self.s[-1],s+.20))
            k=curvature(a,b,c); self.k.append(k)
            v=min(cfg['max_linear_velocity'],cfg['max_wheel_velocity'])
            if k>1e-6:
                v=min(v,math.sqrt(cfg['max_lateral_acceleration']/k),cfg['max_angular_velocity']/k,cfg['max_wheel_velocity']/(1+.5*cfg['wheel_separation']*k))
            if min(abs(s-z) for z in self.stop_s)<1e-7: v=0.
            self.limit.append(v)
        # Backward pass propagates all future speed restrictions, including exact stop vertices.
        a=cfg['max_deceleration']*cfg['brake_margin_factor']
        for i in range(len(self.s)-2,-1,-1):
            self.limit[i]=min(self.limit[i],math.sqrt(self.limit[i+1]**2+2*a*(self.s[i+1]-self.s[i])))
    def speed(self,s):
        s=clamp(s,0.,self.s[-1]); i=min(len(self.s)-2,max(0,bisect_right(self.s,s)-1))
        f=(s-self.s[i])/max(1e-9,self.s[i+1]-self.s[i]); return math.sqrt(max(0.,(1-f)*self.limit[i]**2+f*self.limit[i+1]**2))
    def preview(self,s,end,distance):
        lo=max(0,bisect_left(self.s,max(0.,s-.1))-1); hi=min(len(self.s),bisect_right(self.s,min(end,s+distance))+1)
        return max(self.k[lo:hi],default=0.)
