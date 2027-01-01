#!/usr/bin/env python3
"""GPS-only A/B experiment, no ROS, no motor, no automatic position hold.
Uses BESTNAV position + Doppler velocity. Configuration is not saved to flash.
"""
import argparse, csv, json, math, re, statistics as st, time, zlib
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

class Filter:
    """Velocity-aided adaptive complementary filter, not a certified KF.
    No zero-motion clamp. Long gaps reinitialize, never extrapolate stale data.
    """
    def __init__(self): self.last=None;self.pos=None;self.velocity=None
    def update(self,t,x,y,n,e,speed,course):
        v=(speed*math.sin(math.radians(course)),speed*math.cos(math.radians(course))) if speed is not None else None
        dt=t-self.last if self.last is not None else 0
        if self.last is not None and dt<=0: return None
        reset=self.pos is None or dt>2.5
        if reset: self.pos=(x,y)
        else:
            # Do not assume RMC/course is body heading; velocity is geographic.
            vv=tuple((a+b)/2 for a,b in zip(v,self.velocity)) if v is not None and self.velocity is not None else None
            px,py=self.pos
            if vv is not None: px+=vv[0]*dt;py+=vv[1]*dt
            # Weaker absolute corrections when receiver reports higher uncertainty.
            # If velocity unavailable, use a shorter time constant to limit lag.
            base=4. if vv is not None else .7
            tau=max(.4,min(8.,base*math.hypot(n,e)/2.0))
            k=-math.expm1(-dt/tau)
            dx,dy=x-px,y-py
            # Bound influence of extreme innovations, not a hard rejection.
            limit=max(1.,4*math.hypot(n,e)); r=math.hypot(dx,dy)
            scale=min(1.,limit/max(r,1e-12))
            self.pos=px+k*dx*scale,py+k*dy*scale
        self.last=t;self.velocity=v
        return *self.pos,reset

def scatter(points):
    if len(points)<2: return None
    cx=st.mean(x for x,y in points);cy=st.mean(y for x,y in points)
    r=sorted(math.hypot(x-cx,y-cy) for x,y in points)
    return dict(rms_m=math.sqrt(st.mean(v*v for v in r)),p95_m=r[math.ceil(.95*len(r))-1],max_m=r[-1],center_e_m=cx,center_n_m=cy,first_last_m=math.dist(points[0],points[-1]))

def summary(rows,duration):
    if not rows: return {'samples':0,'valid_comparison':False}
    raw=scatter([(r[1],r[2]) for r in rows]); filt=scatter([(r[3],r[4]) for r in rows]); times=[r[0] for r in rows]
    span=times[-1]-times[0]; gaps=[b-a for a,b in zip(times,times[1:])]
    speeds=[r[5] for r in rows if r[5] is not None]
    p95=sorted(speeds)[math.ceil(.95*len(speeds))-1] if speeds else None
    valid=len(rows)>=duration*.8 and span>=duration*.9 and max(gaps,default=999)<=2.5 and len(speeds)>=len(rows)*.9 and p95 is not None and p95<.08 and sum(r[7] for r in rows)==0
    return dict(samples=len(rows),span_s=span,rate_hz=(len(rows)-1)/span if span else 0,max_gap_s=max(gaps,default=None),speed_p95_m_s=p95,velocity_valid_fraction=len(speeds)/len(rows),reported_horizontal_sigma_median_m=st.median(r[6] for r in rows),raw=raw,filtered=filt,valid_comparison=valid,static_target_10cm=bool(valid and filt and filt['rms_m']<=.1))

def selftest():
    s='#BESTNAVA,79,GPS,FINE,2448,116549000,0,0,18,18;SOL_COMPUTED,SINGLE,18.67653615183,105.70165963283,5.1362,-24.0242,WGS84,1.5897,1.8664,2.4728,"0",0.000,0.000,41,28,28,0,1,12,11,51,SOL_COMPUTED,DOPPLER_VELOCITY,0.000,0.000,0.0014,331.518903,-0.0021,0.0227,0.0212*b9e57893'
    p=parse(s); assert p and p[5]==.0014 and p[7]==.0212 and not parse(s.replace('1.5897','1.5898'))
    L=Local(p[1],p[2]); assert math.dist(L.ll(*L.xy(p[1]+.00001,p[2]+.00001)),(p[1]+.00001,p[2]+.00001))<1e-10
    f=Filter(); raw=[];filtered=[]
    for i in range(1500):
        t=i*.1;x=.4*math.sin(i*1.71);y=.3*math.cos(i*2.39)
        q=f.update(t,x,y,1.5,1.5,0.,0.)
        if i>=300: raw.append((x,y));filtered.append(q[:2])
    a=scatter(raw)['rms_m'];b=scatter(filtered)['rms_m']; assert b<a*.2
    f=Filter()
    for i in range(100):
        q=f.update(i*.1,i*.1,0,1,1,1,90)
        assert abs(q[0]-i*.1)<1e-8
    assert f.update(9.9,0,0,1,1,0,0) is None
    assert f.update(20,99,10,1,1,0,0)==(99,10,True)
    print(f'SELFTEST PASS: real CRC, ENU, stationary synthetic RMS {a:.4f} -> {b:.4f} m, constant velocity, duplicates, gaps')


def run(duration):
    import serial
    folder=Path.home()/'GPSRobot_Backups'/('GNSS_V3_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    folder.mkdir(parents=True)
    print('Report:',folder,flush=True)
    with serial.Serial('/dev/gpsrobot_gps',115200,timeout=.15,write_timeout=1,exclusive=True) as s, (folder/'raw.log').open('w',buffering=1) as log, (folder/'samples.csv').open('w',newline='') as csvfile:
        writer=csv.writer(csvfile);writer.writerow(['mode','phase','gps_time_s','raw_lat','raw_lon','raw_e_m','raw_n_m','filtered_lat','filtered_lon','filtered_e_m','filtered_n_m','sigma_n_m','sigma_e_m','speed_m_s','course_deg','speed_std_m_s','reset'])
        def read():
            line=s.readline().decode('ascii',errors='replace').strip()
            if line:log.write(f'{time.monotonic():.6f} {line}\n')
            return line
        def cmd(c,required=True,seconds=3):
            print('SEND:',c,flush=True);s.write((c+'\r\n').encode('ascii'));s.flush();lines=[];end=time.monotonic()+seconds
            while time.monotonic()<end:
                line=read();lines.append(line)
                if line.lower().startswith('$command,'):print(line,flush=True)
            ack=any(l.upper().startswith('$COMMAND,'+c.upper()+',RESPONSE: OK*') for l in lines)
            if required and not ack:raise RuntimeError('ACK not confirmed: '+c)
            return ack, '\n'.join(lines)
        _,before=cmd('CONFIG',seconds=5);(folder/'config_before.txt').write_text(before)
        def pvt(text):
            m=re.findall(r'\bPVTALG\s+\b(AUTO|MULTI|SINGLE)\b',text.upper());return m[-1] if m else None
        old=pvt(before); print('Original PVT:',old or 'UNKNOWN',flush=True)
        changed=False; results={}; origin=None
        try:
            cmd('CONFIG PPP DISABLE')
            if not cmd('BESTNAVA 0.1',False)[0]:cmd('BESTNAVA 1')
            # Compare the same antenna/environment; restore original PVT at exit.
            modes=['AUTO','MULTI'] if old else ['CURRENT_UNKNOWN']
            for mode in modes:
                if mode!='CURRENT_UNKNOWN':
                    changed=True;cmd('CONFIG PVTALG '+mode)
                    _,conf=cmd('CONFIG',seconds=5);(folder/f'config_{mode}.txt').write_text(conf)
                    if pvt(conf)!=mode:raise RuntimeError('PVT readback not confirmed: '+mode)
                f=Filter();rows=[];bad=0;start=time.monotonic();last=start;last_epoch=None
                print(f'=== {mode}: warmup 30s + measure {duration}s ===',flush=True)
                while time.monotonic()-start<30+duration:
                    line=read();now=time.monotonic();elapsed=now-start
                    if line.startswith('#BESTNAVA,'):
                        p=parse(line)
                        if p is None:bad+=1
                        elif last_epoch is None or p[0]>last_epoch:
                            t,lat,lon,n,e,speed,course,sd=p;last_epoch=t
                            if origin is None:origin=Local(lat,lon)
                            x,y=origin.xy(lat,lon);q=f.update(t,x,y,n,e,speed,course)
                            if q:
                                fx,fy,reset=q;flat,flon=origin.ll(fx,fy);phase='warmup' if elapsed<30 else 'measure'
                                writer.writerow([mode,phase,t,lat,lon,x,y,flat,flon,fx,fy,n,e,speed,course,sd,int(reset)])
                                if phase=='measure':rows.append((t,x,y,fx,fy,speed,math.hypot(n,e),int(reset)))
                    if now-last>=15:
                        last=now; print(f'{mode} {elapsed:.0f}/{30+duration}s | samples={len(rows)} | invalid/non-SINGLE NAV={bad}',flush=True);csvfile.flush()
                result=summary(rows,duration);result['rejected_or_non_single_nav']=bad;results[mode]=result
                print(json.dumps(result,indent=2),flush=True)
                (folder/'report.json').write_text(json.dumps(results,indent=2))
        finally:
            try:
                if changed and old:
                    cmd('CONFIG PVTALG '+old);_,conf=cmd('CONFIG',seconds=5);(folder/'config_restored.txt').write_text(conf)
                    if pvt(conf)!=old:print('WARNING: original PVT readback not confirmed',flush=True)
                cmd('BESTNAVA 1')
            except Exception as exc:print('WARNING: restore failed:',exc,flush=True)
            print('PPP remains disabled if command succeeded. No SAVECONFIG. Report:',folder,flush=True)
    print('Static scatter is NOT absolute position accuracy. Compare valid modes only; no automatic winner.',flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--self-test',action='store_true');p.add_argument('--duration',type=int,default=120);a=p.parse_args()
    if a.self_test:selftest()
    elif a.duration<60:p.error('duration >=60s')
    else:run(a.duration)
