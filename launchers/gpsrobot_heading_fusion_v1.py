#!/usr/bin/env python3
"""Experimental GNSS course + gyro heading, read-only, no ROS or motor control."""
import argparse
import collections
import csv
import datetime as dt
import json
import math
import os
from pathlib import Path
import shutil
import statistics as st
import struct
import subprocess
import threading
import time

GPS = '/dev/gpsrobot_gps'
IMU = '/dev/gpsrobot_imu'


def crc16(data):
    crc = 0xffff
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xa001 if crc & 1 else crc >> 1
    return crc


def request(hexstr):
    body = bytes.fromhex(hexstr)
    return body + crc16(body).to_bytes(2, 'little')


def imu_values(data, count):
    if (len(data) != 5 + 2*count or data[:3] != bytes((0x50, 3, 2*count))
            or crc16(data[:-2]) != int.from_bytes(data[-2:], 'little')):
        return None
    return struct.unpack('>' + 'h'*count, data[3:-2])


def nmea_fields(line):
    if not line.startswith('$') or '*' not in line:
        return None
    body, supplied = line[1:].rsplit('*', 1)
    if len(supplied) != 2:
        return None
    checksum = 0
    for ch in body:
        checksum ^= ord(ch)
    try:
        return body.split(',') if checksum == int(supplied, 16) else None
    except ValueError:
        return None


def coord(s, h, latitude):
    n = 2 if latitude else 3
    if h not in ('NS' if latitude else 'EW') or len(h) != 1 or len(s) < n+3:
        raise ValueError('coordinate')
    deg, minute = int(s[:n]), float(s[n:])
    v = deg + minute/60
    if not 0 <= minute < 60 or not 0 <= v <= (90 if latitude else 180):
        raise ValueError('coordinate')
    return -v if h in ('S','W') else v


def gga(f, t):
    if len(f) < 13:
        raise ValueError('short GGA')
    q, sats = int(f[6] or 0), int(f[7] or 0)
    hdop = float(f[8]) if f[8] else None
    if hdop is not None and (not math.isfinite(hdop) or hdop < 0):
        hdop = None
    lat = lon = None
    if q in (1,2,4,5):
        lat, lon = coord(f[2],f[3],True), coord(f[4],f[5],False)
    return {'t_s':t,'utc':f[1],'quality':q,'satellites':sats,'hdop':hdop,'lat':lat,'lon':lon}


def ecef(lat,lon):
    lat,lon = map(math.radians,(lat,lon))
    a = 6378137.0
    f = 1/298.257223563
    e2 = f*(2-f)
    n = a/math.sqrt(1-e2*math.sin(lat)**2)
    return (n*math.cos(lat)*math.cos(lon),n*math.cos(lat)*math.sin(lon),n*(1-e2)*math.sin(lat))


def enu(lat,lon,lat0,lon0):
    dx,dy,dz = (x-y for x,y in zip(ecef(lat,lon),ecef(lat0,lon0)))
    p,l = map(math.radians,(lat0,lon0))
    return (-math.sin(l)*dx+math.cos(l)*dy,
            -math.sin(p)*math.cos(l)*dx-math.sin(p)*math.sin(l)*dy+math.cos(p)*dz)


def percentile(values,p):
    a=sorted(values)
    if not a: return None
    k=(len(a)-1)*p
    i=int(k)
    return a[i]+(a[min(i+1,len(a)-1)]-a[i])*(k-i)


def wrap(a): return (a+180)%360-180


def rate(rows):
    if len(rows)<2 or rows[-1]['t_s']<=rows[0]['t_s']: return None
    return (len(rows)-1)/(rows[-1]['t_s']-rows[0]['t_s'])


def gps_summary(rows):
    valid=[r for r in rows if r['lat'] is not None]
    # Count distinct consecutive epochs; repeated talkers/messages can duplicate a fix.
    epochs=[]
    for r in rows:
        if r['utc'] and (not epochs or r['utc'] != epochs[-1]['utc']):
            epochs.append(r)
    s={'gga_count':len(rows),'valid_count':len(valid),'gga_hz':rate(rows),
       'gga_epoch_hz':rate(epochs),'quality_counts':dict(collections.Counter(r['quality'] for r in rows))}
    for name in ('satellites','hdop'):
        a=[r[name] for r in valid if r[name] is not None]
        s[name+'_median']=st.median(a) if a else None
        s[name+'_min']=min(a) if a else None
        s[name+'_max']=max(a) if a else None
    if valid:
        lat0,lon0=valid[0]['lat'],valid[0]['lon']
        xy=[enu(r['lat'],r['lon'],lat0,lon0) for r in valid]
        mx,my=map(st.mean,zip(*xy))
        rad=[math.hypot(x-mx,y-my) for x,y in xy]
        s.update({'scatter_rms_m':math.sqrt(st.mean(v*v for v in rad)),
                  'scatter_p95_m':percentile(rad,.95),'scatter_max_m':max(rad),
                  'first_last_m':math.dist(xy[0],xy[-1]),
                  'east_span_m':max(x for x,y in xy)-min(x for x,y in xy),
                  'north_span_m':max(y for x,y in xy)-min(y for x,y in xy)})
    return s


def imu_summary(rows):
    s={'valid_count':len(rows),'imu_hz':rate(rows)}
    if not rows:return s
    a=[r['yaw_deg'] for r in rows]
    c=st.mean(math.cos(math.radians(x)) for x in a)
    q=st.mean(math.sin(math.radians(x)) for x in a)
    s['yaw_resultant']=math.hypot(c,q)
    mean=math.degrees(math.atan2(q,c))
    diff=[wrap(x-mean) for x in a]
    s.update({'raw_yaw_circular_mean_deg':mean,'yaw_rms_about_mean_deg':math.sqrt(st.mean(x*x for x in diff)),
              'yaw_abs_p95_about_mean_deg':percentile([abs(x) for x in diff],.95),
              'yaw_span_about_mean_deg':max(diff)-min(diff), 'yaw_first_last_delta_deg':wrap(a[-1]-a[0]),
              'gyro_z_mean_deg_s':st.mean(r['gyro_z_deg_s'] for r in rows),
              'gyro_z_std_deg_s':st.pstdev(r['gyro_z_deg_s'] for r in rows)})
    return s


def write_csv(path, rows, fields):
    with path.open('w', newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)


def circ(a):
    return math.degrees(math.atan2(sum(math.sin(math.radians(x)) for x in a),sum(math.cos(math.radians(x)) for x in a)))


def rmc(f,t):
    if len(f)<9 or f[2]!='A' or (len(f)>12 and f[12]=='N'): return None
    v=float(f[7])*.514444; c=float(f[8]); epoch=float(f[1])
    if not all(map(math.isfinite,(v,c,epoch))) or v<0 or not 0<=c<=360: return None
    return dict(t_s=t,epoch=epoch,speed=v,yaw=wrap(90-c))


def integrate(rows,a,b,bias):
    # Integrate measured body Z for nearly level motion; no silent gap filling.
    if b<a: return None
    if len(rows)<2 or a<rows[0]['t_s'] or b>rows[-1]['t_s']:return None
    z=0.; covered=0.
    for u,v in zip(rows,rows[1:]):
        t0,t1=u['t_s'],v['t_s']; lo=max(a,t0); hi=min(b,t1)
        if hi<=lo:continue
        dt=t1-t0
        if not 0<dt<=.2 or max(abs(u['roll_deg']),abs(v['roll_deg']),abs(u['pitch_deg']),abs(v['pitch_deg']))>10:return None
        g0=u['gyro_z_deg_s']; g1=v['gyro_z_deg_s']
        gl=g0+(g1-g0)*(lo-t0)/dt; gh=g0+(g1-g0)*(hi-t0)/dt
        z+=((gl+gh)/2-bias)*(hi-lo);covered+=hi-lo
    return z if abs(covered-(b-a))<1e-5 else None


def leg_reference(gps,course,imu,start,end,bias):
    # Only matched epochs, usable GNSS fixes, moving forward on straight leg.
    fixes={float(r['utc']):r for r in gps if r['utc'] and r['lat'] is not None and start<=r['t_s']<=end}
    candidates={}
    for r in course:
        if not start+3<=r['t_s']<=end-3 or r['speed']<.8:continue
        g=fixes.get(r['epoch'])
        if not g or abs(g['t_s']-r['t_s'])>1 or g['satellites']<10 or g['hdop'] is None or not 0<g['hdop']<=2:continue
        candidates[r['epoch']]=(r,g)
    pairs=sorted(candidates.values(),key=lambda x:x[0]['t_s'])
    if len(pairs)<8:return {'usable':False,'reason':'Not enough matched moving GNSS epochs','samples':len(pairs)}
    c=[r['yaw'] for r,g in pairs]; yaw=circ(c)
    p95=percentile([abs(wrap(x-yaw)) for x in c],.95)
    g0=pairs[0][1]; xy=[enu(g['lat'],g['lon'],g0['lat'],g0['lon']) for r,g in pairs]
    n=min(3,len(xy)//2); x0,y0=map(st.mean,zip(*xy[:n])); x1,y1=map(st.mean,zip(*xy[-n:])); d=math.hypot(x1-x0,y1-y0)
    pos_yaw=math.degrees(math.atan2(y1-y0,x1-x0))
    a,b=pairs[0][0]['t_s'],pairs[-1][0]['t_s']; turn=integrate(imu,a,b,bias)
    cross=abs(wrap(yaw-pos_yaw)); span=b-a
    # Check continuity, net and absolute angular motion, not just net turn.
    rates=[abs(r['gyro_z_deg_s']-bias) for r in imu if a<=r['t_s']<=b]
    rate95=percentile(rates,.95)
    usable=(d>=12 and span>=7 and p95<=8 and cross<=8 and turn is not None and abs(turn)<=10 and rate95 is not None and rate95<=5)
    return dict(usable=usable,samples=len(pairs),distance_m=d,course_enu_deg=yaw,position_bearing_enu_deg=pos_yaw,course_p95_deg=p95,course_vs_position_deg=cross,gyro_turn_deg=turn,gyro_rate_p95_deg_s=rate95,anchor_t_s=b,reason='Provisional consistency gates passed' if usable else 'Straight-leg consistency gates not met')


def run_fusion():
    import serial
    os.umask(0o077)
    ports=[Path(p).resolve(strict=True) for p in (GPS,IMU)]
    if ports[0]==ports[1] or not all(p.is_char_device() for p in ports):raise RuntimeError('Invalid serial ports')
    for p in ports:
        if shutil.which('fuser') and subprocess.run(['fuser',str(p)],capture_output=True).returncode==0:raise RuntimeError(f'Port busy: {p}. Stop ROS/other tests.')
    out=Path.home()/'GPSRobot_Backups'/('HEADING_FUSION_V1_'+dt.datetime.now().strftime('%Y%m%d_%H%M%S_%f'));out.mkdir(parents=True)
    gr=[];ir=[];cr=[];gst=[];bad=collections.Counter();names=collections.Counter(); phases=[];report={'complete':False,'note':'Experimental heading only. COG is travel direction, assumes forward straight motion and aligned +X. Not surveyed truth, not for navigation.'}; anchor=None; bias=None
    print('Ngoai troi, khu vuc khep kin, duong thang trong 35-45m. Gan cung GPS va IMU, +X huong tien, giu nam ngang. Khong chay dong co. Nho nguoi ho tro neu can.',flush=True)
    print('DUNG YEN 25s -> DI THANG 35s -> DUNG VA QUAY 180 do 12s -> DI THANG VE 35s. Khong di lui hay xoay rieng IMU. Neu khong du cho, Ctrl+C.',flush=True)
    input('San sang, nhan Enter: ')
    try:
        with serial.Serial(GPS,115200,timeout=0,exclusive=True) as gp,serial.Serial(IMU,230400,timeout=.04,write_timeout=.2,exclusive=True) as im,(out/'nmea.log').open('w') as log:
            gp.reset_input_buffer();buf=bytearray();req=request('50 03 00 37 00 09');start=time.monotonic()
            def now():return time.monotonic()-start
            def capture(label,seconds):
                a=now();end=a+seconds;tick=time.monotonic();last=-1
                print('\n>>> '+label,flush=True)
                while now()<end:
                    waiting=gp.in_waiting
                    if waiting:buf.extend(gp.read(min(waiting,8192)))
                    while b'\n' in buf:
                        raw,_,tail=buf.partition(b'\n');buf[:]=tail
                        try:
                            line=raw.decode('ascii').strip();f=nmea_fields(line)
                            if not f:bad['nmea_invalid']+=1;continue
                            t=now();log.write(f'{t:.6f} {line}\n');names[f[0]]+=1
                            if f[0].endswith('GGA'):gr.append(gga(f,t))
                            elif f[0].endswith('RMC'):
                                r=rmc(f,t)
                                if r:cr.append(r)
                            elif f[0].endswith('GST'):gst.append(line)
                        except (ValueError,IndexError,UnicodeError,OverflowError):bad['nmea_parse']+=1
                    if len(buf)>32768:buf.clear();bad['overflow']+=1
                    im.reset_input_buffer();im.write(req);v=imu_values(im.read(23),9)
                    if v is None:bad['imu_invalid']+=1
                    else:ir.append(dict(t_s=now(),roll_deg=v[6]*180/32768,pitch_deg=v[7]*180/32768,yaw_deg=v[8]*180/32768,gyro_z_deg_s=v[2]*2000/32768))
                    left=math.ceil(end-now())
                    if left!=last and left%5==0:
                        last=left;msg=f'{label} | {left}s | GPS={len(gr)} IMU={len(ir)}'
                        if anchor and ir:
                            d=integrate(ir,anchor['anchor_t_s'],ir[-1]['t_s'],bias)
                            msg+=f' | Heading preview={((90-anchor["course_enu_deg"]-d)%360):.2f} deg' if d is not None else ' | Heading INVALID'
                        print(msg,flush=True)
                    tick+=.05;tick=max(tick,time.monotonic());time.sleep(max(0,tick-time.monotonic()))
                phases.append(dict(label=label,start=a,end=now()));return a,now()
            a,b=capture('DUNG YEN - giu nguyen',25)
            rest=[r['gyro_z_deg_s'] for r in ir if a+5<=r['t_s']<=b]
            if len(rest)<200 or st.pstdev(rest)>.5 or abs(st.mean(rest))>1:raise RuntimeError('Stationary gyro bias not trustworthy')
            bias=st.mean(rest);report['gyro_bias_deg_s']=bias
            a,b=capture('DI THANG TIEN - giu +X theo huong di',35)
            first=leg_reference(gr,cr,ir,a,b,bias);report['outbound']=first
            print('OUTBOUND:',json.dumps(first),flush=True)
            if first['usable']:anchor=first;print('HEADING INITIALIZED - preview only',flush=True)
            else:print('HEADING NOT INITIALIZED - still record return',flush=True)
            capture('DUNG VA QUAY 180 DO - huong ve diem dau',12)
            a,b=capture('DI THANG TIEN VE - khong di lui',35)
            second=leg_reference(gr,cr,ir,a,b,bias);report['return']=second
            if anchor and second['usable']:
                d=integrate(ir,anchor['anchor_t_s'],second['anchor_t_s'],bias)
                if d is not None:
                    pred=wrap(anchor['course_enu_deg']+d)
                    report['return_check']={'predicted_enu_deg':pred,'gps_course_enu_deg':second['course_enu_deg'],'difference_deg':wrap(pred-second['course_enu_deg']),'gyro_integrated_deg':d,'note':'Return COG is a separate segment, not absolute ground truth; no correction applied before comparison.'}
            report['complete']=True
    except KeyboardInterrupt:report['error']='Interrupted'
    except (RuntimeError,OSError,ValueError) as e:report['error']=str(e)
    finally:
        write_csv(out/'gps.csv',gr,['t_s','utc','quality','satellites','hdop','lat','lon'])
        write_csv(out/'imu.csv',ir,['t_s','roll_deg','pitch_deg','yaw_deg','gyro_z_deg_s'])
        write_csv(out/'rmc.csv',cr,['t_s','epoch','speed','yaw'])
        report.update(gps_hz=rate(gr),imu_hz=rate(ir),nmea_types=dict(names),invalid_counts=dict(bad),gst_count=len(gst),quality_counts=dict(collections.Counter(r['quality'] for r in gr)),phases=phases)
        (out/'report.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');print('\n===== HEADING FUSION EXPERIMENT =====');print(json.dumps(report,indent=2,allow_nan=False));print('Saved:',out)
    return 0 if report['complete'] and 'return_check' in report else 1


def selftest():
    assert crc16(request('50 03 00 37 00 09'))==0
    packet=bytes.fromhex('50 03 12')+struct.pack('>9h',*range(9));packet+=crc16(packet).to_bytes(2,'little');assert imu_values(packet,9)==tuple(range(9))
    assert nmea_fields('$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47')
    assert abs(wrap(circ([179,-179]))+180)<1e-6
    ir=[dict(t_s=i/20,gyro_z_deg_s=10,roll_deg=0,pitch_deg=0) for i in range(201)]
    assert abs(integrate(ir,.02,9.92,1)-89.1)<1e-6
    assert integrate(ir[:30]+ir[50:],0,10,0) is None
    ir=[dict(t_s=i/20,gyro_z_deg_s=0,roll_deg=0,pitch_deg=0) for i in range(701)]
    gr=[dict(t_s=i,utc=str(i),lat=18.,lon=105.+i*1.2/105902,satellites=25,hdop=.9,quality=1) for i in range(35)]
    cr=[dict(t_s=i,epoch=float(i),speed=1.2,yaw=0) for i in range(35)]
    assert leg_reference(gr,cr,ir,0,35,0)['usable']
    for r in cr:r['yaw']=90
    assert not leg_reference(gr,cr,ir,0,35,0)['usable']
    print('PASS: CRC, NMEA, circular angle, gyro integration, gap rejection, synthetic straight course and inconsistent course rejection')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--self-test',action='store_true');a=p.parse_args()
    if a.self_test:selftest()
    else:
        try:raise SystemExit(run_fusion())
        except (OSError,RuntimeError,ImportError,EOFError) as e:raise SystemExit(f'ERROR: {e}')
