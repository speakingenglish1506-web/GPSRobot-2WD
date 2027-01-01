"""Simulation path geometry. Preserve the input polyline, never invent road geometry."""
import math
from bisect import bisect_right

def wrap(a): return math.atan2(math.sin(a), math.cos(a))
def clamp(x,a,b): return max(a,min(b,x))
def arclength(p):
    s=[0.]
    for a,b in zip(p,p[1:]): s.append(s[-1]+math.dist(a,b))
    return s

def features(p):
    sharp=[]; bends=[0.]*len(p)
    s=arclength(p)
    for i in range(1,len(p)-1):
        a,b,c=p[i-1:i+2]; u=s[i]-s[i-1]; v=s[i+1]-s[i]
        if min(u,v)<1e-8: continue
        h1=math.atan2(b[1]-a[1],b[0]-a[0]); h2=math.atan2(c[1]-b[1],c[0]-b[0]); turn=abs(wrap(h2-h1))
        bends[i]=2*math.sin(turn)/max(math.dist(a,c),1e-8)
        if turn>=math.radians(45): sharp.append((s[i],b,h2,turn))
    return bends,sharp

def resample(p):
    s=arclength(p); bends,sharp=features(p); sharp_s=[a[0] for a in sharp]
    out=[p[0]]
    for i,(a,b) in enumerate(zip(p,p[1:])):
        lo,hi=s[i:i+2]; length=hi-lo
        if length<1e-8: continue
        cuts={lo,hi}
        # Add boundaries of local slow/dense zones; don't make entire long straights dense.
        for z in sharp_s:
            for x in (z-.6,z-.2,z+.2,z+.6):
                if lo<x<hi: cuts.add(x)
        if lo<s[-1]-.5<hi: cuts.add(s[-1]-.5)
        cuts=sorted(cuts)
        k=max(bends[i],bends[i+1]) if length<=.8 else 0.
        for l,r in zip(cuts,cuts[1:]):
            d=min((abs((l+r)/2-z) for z in sharp_s),default=math.inf)
            step=.05 if d<=.2+1e-8 else .10 if d<=.6+1e-8 or s[-1]-(l+r)/2<=.5 or k>=.9 else .15 if k>=.15 else .25
            n=max(1,math.ceil((r-l)/step-1e-10))
            for j in range(1,n+1):
                f=(l+(r-l)*j/n-lo)/length
                out.append(b if abs(f-1)<1e-9 else (a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1])))
    return out,sharp

def project(p,s,xy,lo=0.,hi=math.inf):
    lo=clamp(lo,0,s[-1]); hi=clamp(hi,lo,s[-1]); best=(math.inf,lo)
    start=max(0,bisect_right(s,lo)-1)
    for i in range(start,len(p)-1):
        if s[i]>hi: break
        a,b=p[i:i+2]; length=s[i+1]-s[i]
        if length<=1e-9: continue
        dx,dy=b[0]-a[0],b[1]-a[1]
        u=clamp(((xy[0]-a[0])*dx+(xy[1]-a[1])*dy)/length**2,max(0.,(lo-s[i])/length),min(1.,(hi-s[i])/length))
        d=math.hypot(xy[0]-a[0]-u*dx,xy[1]-a[1]-u*dy)
        if d<best[0]: best=(d,s[i]+u*length)
    return best

def at(p,s,q):
    q=clamp(q,0,s[-1]); i=min(len(p)-2,max(0,bisect_right(s,q)-1)); a,b=p[i:i+2]; f=(q-s[i])/max(s[i+1]-s[i],1e-12)
    return a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1])

def ahead_curvature(p,s,q,end):
    # Use change of chord direction over fixed metric span (not waypoint count).
    a=at(p,s,q); b=at(p,s,min(q+.30,end)); c=at(p,s,min(q+.60,end))
    if min(math.dist(a,b),math.dist(b,c),math.dist(a,c))<.04: return 0.
    t=wrap(math.atan2(c[1]-b[1],c[0]-b[0])-math.atan2(b[1]-a[1],b[0]-a[0]))
    return abs(2*math.sin(t)/math.dist(a,c))

def route(name):
    p=[(0.,0.)]; h=0.
    def line(d):
        x,y=p[-1]; p.append((x+d*math.cos(h),y+d*math.sin(h)))
    def turn(deg):
        nonlocal h
        h+=math.radians(deg)
    def arc(r,deg):
        nonlocal h
        total=math.radians(deg); sign=1 if total>0 else -1
        n=math.ceil(abs(total)*r/.12); x,y=p[-1]; old=h
        for i in range(1,n+1):
            a=old+total*i/n
            p.append((x+sign*r*(math.sin(a)-math.sin(old)),y+sign*r*(math.cos(old)-math.cos(a))))
        h+=total
    if name=='straight': line(4)
    elif name=='long_straight': line(12)
    elif name=='sharp': line(3); turn(90); line(3)
    elif name=='rounded': line(2); arc(.8,90); line(2)
    elif name=='curve': line(1); arc(1.8,85); line(1)
    elif name=='s': line(1); arc(1.,65); arc(1.,-65); line(1)
    elif name=='oblique': line(2); turn(-60); line(2)
    elif name=='uturn': line(2); arc(.9,180); line(2)
    elif name=='mixed':
        line(2); turn(90); line(2); arc(.8,-90); line(1.4); arc(1.5,65); arc(1.,-65); line(1.5); turn(-60); line(1.5); arc(.9,180); line(1.5)
    else: raise ValueError(name)
    return p

CASES=('straight','sharp','rounded','curve','s','oblique','uturn','mixed','long_straight')
