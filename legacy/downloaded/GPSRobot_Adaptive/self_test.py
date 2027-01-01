import math
from path_geometry import *
from benchmark import self_test
self_test()
for name in CASES:
    p=route(name); q,c=resample(p); s=arclength(p); t=arclength(q)
    assert abs(s[-1]-t[-1])<1e-8
    assert max(math.dist(a,b) for a,b in zip(q,q[1:]))<=.25000001
    assert all(any(math.dist(a,b)<1e-8 for b in q) for a in p)
    assert all(project(p,s,a)[0]<1e-8 for a in q)
    assert q[0]==p[0] and q[-1]==p[-1]
    if name in ('sharp','oblique'): assert len(c)==1
    if name in ('straight','rounded','curve','s','uturn'): assert len(c)==0
    if name=='mixed': assert len(c)==2
    print(f'{name:9s} {s[-1]:6.2f}m {len(p):3d} -> {len(q):3d} vertices, {len(c)} sharp corners')
