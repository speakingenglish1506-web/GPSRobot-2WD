"""Route identity and freshness gate. This is a timestamp binding, not geometry validation."""
import re
ROUTE_TTL_SEC = 1800 # ROUTE_TIMING_V5_2

def valid_id(x):return isinstance(x,str) and re.fullmatch(r'[0-9a-f]{32}',x) is not None

def health_ok(d,now_ns):
    if not isinstance(d,dict) or d.get('valid') is not True or not valid_id(d.get('route_id')):return False
    sec,nsec,pub=(d.get(k) for k in ('stamp_sec','stamp_nanosec','published_ns'))
    if any(type(x) is not int for x in (sec,nsec,pub)) or not 0<=nsec<10**9:return False
    stamp=sec*10**9+nsec
    return 0<=now_ns-stamp<3*10**9 and 0<=stamp-pub<ROUTE_TTL_SEC*10**9

def bound_id(health,path_ns,now,now_ns):
    if health is None or type(path_ns) is not int:return None
    received,d=health
    if not 0<=now-received<3 or not health_ok(d,now_ns):return None
    if not d['published_ns']<=path_ns<=now_ns or now_ns-path_ns>=ROUTE_TTL_SEC*10**9:return None
    return d['route_id']


def endpoint_ok(origin,health,path_end):
    """Conservative trial check, using the archived map origin convention.
    A differing projection/origin or clipped endpoint fails closed.
    This does not validate every point along the path.
    """
    import math
    try:
        if origin.get('frame_id')!='map':return False
        lat0,lon0=origin['latitude'],origin['longitude']
        lat,lon=health['goal']; x,y=path_end
        if not all(type(v) in (int,float) and math.isfinite(v) for v in (lat0,lon0,lat,lon,x,y)):return False
        if not all(-90<=v<=90 for v in (lat0,lat)) or not all(-180<=v<=180 for v in (lon0,lon)):return False
        a=6378137.0; e2=0.0066943799901413165
        def ecef(lat,lon):
            p,l=math.radians(lat),math.radians(lon); N=a/math.sqrt(1-e2*math.sin(p)**2)
            return N*math.cos(p)*math.cos(l),N*math.cos(p)*math.sin(l),N*(1-e2)*math.sin(p)
        p,l=math.radians(lat0),math.radians(lon0)
        dx,dy,dz=(i-j for i,j in zip(ecef(lat,lon),ecef(lat0,lon0)))
        ex=-math.sin(l)*dx+math.cos(l)*dy
        ny=-math.sin(p)*math.cos(l)*dx-math.sin(p)*math.sin(l)*dy+math.cos(p)*dz
        return math.hypot(ex-x,ny-y)<=1.0
    except (AttributeError,KeyError,TypeError,ValueError,OverflowError):return False
