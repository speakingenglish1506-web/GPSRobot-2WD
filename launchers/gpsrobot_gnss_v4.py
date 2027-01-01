#!/usr/bin/env python3
"""GPS V4 diagnostic: raw absolute position + short-term Doppler displacement.
NOT an absolute-position correction or an AUTO navigation output.
No PVT/PPP changes, no SAVECONFIG, no motors, no ROS.
"""
import argparse, csv, json, math, statistics as st, time, zlib, tarfile, io
from pathlib import Path
from datetime import datetime

def parse(line):
    try:
        if not line.startswith('#BESTNAVA,'): return None
        body, cs = line[1:].rsplit('*',1)
        if len(cs)!=8 or (zlib.crc32(body.encode('ascii'),0xffffffff)^0xffffffff)!=int(cs,16): return None
        h,p=body.split(';',1); h=h.split(','); f=p.split(',')
        if h[2]!='GPS' or h[3]!='FINE': return None
        t=int(h[4])*604800+float(h[5])/1000
        if f[0]!='SOL_COMPUTED' or f[1]!='SINGLE' or f[6]!='WGS84': return None
        lat,lon,n,e=map(float,(f[2],f[3],f[8],f[9]))
        if not all(map(math.isfinite,(t,lat,lon,n,e))) or not (-90<lat<90 and -180<=lon<=180 and 0<n<100 and 0<e<100): return None
        speed=course=sd=None
        if len(f)>=30 and f[21]=='SOL_COMPUTED' and f[22]=='DOPPLER_VELOCITY':
            v,c,s=map(float,(f[25],f[26],f[29]))
            if all(map(math.isfinite,(v,c,s))) and 0<=v<100 and 0<=c<=360 and 0<s<=0.2:
                speed,course,sd=v,c,s
        return t,lat,lon,n,e,speed,course,sd
    except (ValueError,IndexError,UnicodeError): return None

class Local:
    def __init__(self,lat,lon):
        self.lat=lat;self.lon=lon
        p=math.radians(lat); a=6378137.; e2=0.00669437999014; w=math.sqrt(1-e2*math.sin(p)**2)
        self.n=math.pi/180*a*(1-e2)/w**3;self.e=math.pi/180*a/w*math.cos(p)
    def xy(self,lat,lon): return ((lon-self.lon+180)%360-180)*self.e,(lat-self.lat)*self.n
    def ll(self,x,y): return self.lat+y/self.n, (self.lon+x/self.e+180)%360-180


class Relative:
    """Trapezoidal velocity integration; no deadband or forced stationary hold.
    Gaps invalidate the segment; never silently re-anchor it.
    """
    def __init__(self,t,speed,course):
        self.t=t; self.v=self.velocity(speed,course); self.x=self.y=0.; self.valid=True
    @staticmethod
    def velocity(speed,course):
        a=math.radians(course); return speed*math.sin(a),speed*math.cos(a)
    def update(self,t,speed,course):
        dt=t-self.t
        if dt<=0:return None
        if not self.valid or dt>.35 or speed is None or course is None:
            self.valid=False;return None
        v=self.velocity(speed,course)
        self.x+=(v[0]+self.v[0])*.5*dt;self.y+=(v[1]+self.v[1])*.5*dt
        self.t=t;self.v=v
        return self.x,self.y

def scatter(p):
    if len(p)<2:return None
    cx=st.mean(x for x,y in p);cy=st.mean(y for x,y in p)
    r=sorted(math.hypot(x-cx,y-cy) for x,y in p)
    return dict(rms_m=math.sqrt(st.mean(v*v for v in r)),p95_m=r[math.ceil(.95*len(r))-1],first_last_m=math.dist(p[0],p[-1]),max_m=r[-1])

def analyze(warm,measure):
    # rows: t,lat,lon,n,e,speed,course,sd; static anchor is an estimate only.
    if len(warm)<240 or warm[-1][0]-warm[0][0]<27 or any(r[5] is None for r in warm):
        raise ValueError('Insufficient warmup data')
    if max(b[0]-a[0] for a,b in zip(warm,warm[1:]))>.35:raise ValueError('Warmup gap')
    if sorted(r[5] for r in warm)[math.ceil(.95*len(warm))-1]>.03:raise ValueError('Warmup not stationary enough for this experiment')
    lat=st.mean(r[1] for r in warm);lon=st.mean(r[2] for r in warm);local=Local(lat,lon)
    rel=Relative(warm[-1][0],warm[-1][5],warm[-1][6]); raw=[]; relative=[]; rows=[]
    for r in measure:
        t,la,lo,n,e,s,c,sd=r; xy=local.xy(la,lo); q=rel.update(t,s,c)
        raw.append(xy)
        if q is not None:relative.append(q)
        rows.append((t,la,lo,*xy,s,c,sd,*(q if q is not None else (None,None)),*(local.ll(*q) if q is not None else (None,None))))
    good=len(relative)==len(raw) and len(raw)>1 and rel.valid
    speed=[r[5] for r in measure if r[5] is not None]
    result=dict(samples=len(raw),relative_valid=good,raw=scatter(raw),relative=scatter(relative) if good else None,anchor_lat=lat,anchor_lon=lon,raw_reported_horizontal_sigma_median_m=st.median(math.hypot(r[3],r[4]) for r in measure) if measure else None,speed_p95_m_s=sorted(speed)[math.ceil(.95*len(speed))-1] if speed else None,span_s=measure[-1][0]-measure[0][0] if len(measure)>1 else 0,mean_raw_vs_relative_offset_m=math.dist(tuple(st.mean(q[i] for q in raw) for i in (0,1)),tuple(st.mean(q[i] for q in relative) for i in (0,1))) if good else None,note='Relative displacement is NOT absolute accuracy. Anchor bias and Doppler drift remain. No AUTO use.')
    return result,rows

def replay(path):
    with tarfile.open(path) as f:
        m=[m for m in f.getmembers() if m.isfile() and m.name.endswith('/samples.csv')]
        if len(m)!=1:raise ValueError('Expected one samples.csv')
        d=list(csv.DictReader(io.TextIOWrapper(f.extractfile(m[0]),encoding='utf-8')))
    def row(r):return tuple(float(r[k]) for k in ('gps_time_s','raw_lat','raw_lon','sigma_n_m','sigma_e_m','speed_m_s','course_deg','speed_std_m_s'))
    w=[row(r) for r in d if r['phase']=='warmup'];m=[row(r) for r in d if r['phase']=='measure'];result,_=analyze(w,m)
    print(json.dumps(result,indent=2))

def selftest():
    s='#BESTNAVA,79,GPS,FINE,2448,116549000,0,0,18,18;SOL_COMPUTED,SINGLE,18.67653615183,105.70165963283,5.1362,-24.0242,WGS84,1.5897,1.8664,2.4728,"0",0.000,0.000,41,28,28,0,1,12,11,51,SOL_COMPUTED,DOPPLER_VELOCITY,0.000,0.000,0.0014,331.518903,-0.0021,0.0227,0.0212*b9e57893'
    assert parse(s) and not parse(s.replace('1.5897','1.5898'))
    for speed in (.02,.1,1.):
        f=Relative(0,speed,90)
        for i in range(1,601):q=f.update(i/10,speed,90)
        assert abs(q[0]-60*speed)<1e-9 and abs(q[1])<1e-9
        assert f.update(60.,speed,90) is None and f.valid
        assert f.update(60.5,speed,90) is None and not f.valid
    f=Relative(0,0,0)
    for i in range(1,301):q=f.update(i/10,.005,90)
    assert .14<q[0]<.16 # even small velocity bias accumulates; not frozen
    print('PASS: CRC, 0.02/0.1/1 m/s, duplicate, gap, velocity bias accumulation')

def run():
    import serial
    folder=Path.home()/'GPSRobot_Backups'/('GNSS_V4_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));folder.mkdir(parents=True)
    print('Report:',folder,flush=True)
    warm=[];measure=[];bad=0;last_epoch=None
    with serial.Serial('/dev/gpsrobot_gps',115200,timeout=.15,write_timeout=1,exclusive=True) as s, (folder/'raw.log').open('w',buffering=1) as log:
        def read():
            line=s.readline().decode('ascii',errors='replace').strip()
            if line:log.write(f'{time.monotonic():.6f} {line}\n')
            return line
        def cmd(c):
            print('SEND:',c,flush=True);s.write((c+'\r\n').encode());s.flush();end=time.monotonic()+3;ack=False
            while time.monotonic()<end:
                l=read()
                if l.upper().startswith('$COMMAND,'+c.upper()+',RESPONSE: OK*'):ack=True
            return ack
        try:
            if not cmd('BESTNAVA 0.1'):raise RuntimeError('BESTNAVA 10Hz ACK missing')
            start=last=time.monotonic();print('Keep antenna stationary: 30s anchor + 120s independent validation',flush=True)
            while time.monotonic()-start<150:
                line=read();now=time.monotonic();elapsed=now-start
                if line.startswith('#BESTNAVA,'):
                    p=parse(line)
                    if p is None:bad+=1
                    elif last_epoch is None or p[0]>last_epoch:
                        last_epoch=p[0];(warm if elapsed<30 else measure).append(p)
                if now-last>=15:
                    print(f'{elapsed:.0f}/150s | anchor={len(warm)} | validation={len(measure)} | rejected={bad}',flush=True);last=now
        finally:
            try:
                if not cmd('BESTNAVA 1'):print('WARNING: cannot confirm 1Hz restore',flush=True)
            except Exception as exc:print('WARNING: restore failed:',exc,flush=True)
    with (folder/'input.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['phase','t','lat','lon','sigma_n','sigma_e','speed','course','speed_std']);w.writerows(('warmup',*r) for r in warm);w.writerows(('measure',*r) for r in measure)
    result,rows=analyze(warm,measure)
    result['rejected_nav']=bad;result['static_test_valid']=bool(result['relative_valid'] and len(measure)>=1100 and result['span_s']>=115 and bad==0 and result['speed_p95_m_s'] is not None and result['speed_p95_m_s']<=.03)
    result['relative_scatter_target_10cm']=bool(result['static_test_valid'] and result['relative']['rms_m']<=.1)
    with (folder/'comparison.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['gps_time','raw_lat','raw_lon','raw_e_from_anchor','raw_n_from_anchor','speed','course','speed_std','relative_e','relative_n','estimated_lat_from_anchor','estimated_lon_from_anchor']);w.writerows(rows)
    (folder/'report.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2));print('Report:',folder)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--self-test',action='store_true');p.add_argument('--replay');a=p.parse_args()
    if a.self_test:selftest()
    elif a.replay:replay(a.replay)
    else:
        try:run()
        except KeyboardInterrupt:print('\nStopped; no AUTO output')
        except Exception as exc:raise SystemExit('V4 stopped: '+str(exc))
