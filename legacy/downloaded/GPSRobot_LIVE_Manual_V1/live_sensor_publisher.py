#!/usr/bin/env python3
"""Preview telemetry only. Never writes robot/command or robot/telemetry."""
import json, math, sys, time, urllib.request
from pathlib import Path
PATH = 'robot/sensor_preview_v3'

def state(port):
    try:
        with urllib.request.urlopen(f'http://127.0.0.1:{port}/state', timeout=.7) as response:
            d=json.load(response)
        return d if isinstance(d,dict) else {}
    except (OSError, ValueError): return {}

def number(v):
    return float(v) if type(v) in (int,float) and math.isfinite(v) else None

def point(p):
    if not isinstance(p,(list,tuple)) or len(p)!=2: return None
    a,b=map(number,p)
    if a is None or b is None or not -90<=a<=90 or not -180<=b<=180:return None
    return {'lat':a,'lon':b}

def payload(g,i):
    raw=point(g.get('raw')) if g.get('valid') is True else None
    rel=point(g.get('relative')) if raw else None
    h=number(i.get('estimate'))
    ready=i.get('ready') is True and i.get('valid') is True and i.get('level') is True and h is not None and 0<=h<360
    return {'active':True,'updated_at':{'.sv':'timestamp'},'source':'V4_V2_PREVIEW_ONLY',
            'gps':{'valid':raw is not None,'raw':raw,'relative':rel,'sigma_m':number(g.get('sigma'))},
            'imu':{'ready':ready,'bearing_deg':h if ready else None,'enu_rad':number(i.get('enu_rad')) if ready else None,
                   'gz_deg_s':number(i.get('gz')) if ready else None,'warning':i.get('warning') is True,
                   'hold':i.get('hold') is True,'absolute_verified':False}}

def mode_status(): # GPS_FALLBACK_V1
    try:
        d=json.loads((Path.home()/'GPSRobot_AI/gps_fallback_preview.json').read_text())
        if not 0<=time.monotonic()-d['monotonic']<1. or d.get('manual_live') is not True or d.get('auto_live') is not False or d.get('preview_only') is not False:return None
        return {k:d[k] for k in ('mode','requested_mode','reason','gps_ok','gps_reason','gps_stable','fallback_latched','fallback_event','fallback_cause','preview_only','motor_enabled','manual_live','auto_live')}
    except (OSError,ValueError,TypeError,KeyError):return None

def main():
    root=Path.home()/'GPSRobot_Project'/'firebase'
    sys.path.insert(0,str(root))
    from firebase_credentials import load_firebase_credentials
    from firebase_command_monitor import Firebase
    key,email,password=load_firebase_credentials()
    try: fb=Firebase(key,email,password)
    finally: del password
    print('PREVIEW ONLY -> '+PATH+' | Ctrl+C để dừng',flush=True)
    last=0
    try:
        while True:
            start=time.monotonic()
            d=payload(state(8768),state(8771))
            try:
                d['mode_safety']=mode_status()
                fb.put(PATH,d)
                if start-last>=5:
                    print('Firebase OK | GPS:',d['gps']['valid'],'V4:',bool(d['gps']['relative']),'IMU:',d['imu']['bearing_deg'],flush=True)
                    last=start
            except Exception as exc:
                print('Firebase lỗi:',type(exc).__name__,'HTTP',getattr(exc,'code','-'),flush=True)
                time.sleep(2)
            time.sleep(max(0,1-(time.monotonic()-start)))
    except KeyboardInterrupt: pass
    finally:
        try:fb.put(PATH,{'active':False,'updated_at':{'.sv':'timestamp'}})
        except Exception:pass
if __name__=='__main__':main()
