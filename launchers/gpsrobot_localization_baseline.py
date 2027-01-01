#!/usr/bin/env python3
"""Stationary GPSRobot sensor baseline. No ROS, motors, device configuration writes.
GNSS receive only; IMU Modbus function 03 (read registers) only.
"""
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


def run(seconds):
    import serial
    os.umask(0o077)
    ports=[Path(p).resolve(strict=True) for p in (GPS,IMU)]
    if ports[0]==ports[1]: raise RuntimeError('GPS and IMU resolve to the same device')
    for p in ports:
        if not p.is_char_device(): raise RuntimeError(f'Not a serial device: {p}')
        if shutil.which('fuser'):
            check=subprocess.run(['fuser',str(p)],capture_output=True,text=True)
            if check.returncode==0: raise RuntimeError(f'Port busy: {p}; stop old ROS nodes first')
    out=Path.home()/'GPSRobot_Backups'/('LOCALIZATION_BASELINE_'+dt.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    out.mkdir(parents=True)
    gr,ir=[],[]
    names=collections.Counter(); bad=collections.Counter(); errors=[]; mode=None
    stop=threading.Event()
    with serial.Serial(GPS,115200,timeout=.05,exclusive=True) as gp, serial.Serial(IMU,230400,timeout=.15,write_timeout=.2,exclusive=True) as im:
        # Same read-only register commands as current HWT905 driver.
        im.reset_input_buffer();im.write(request('50 03 00 24 00 01'))
        m=imu_values(im.read(7),1)
        if m is not None:mode=m[0]
        gp.reset_input_buffer()
        start=time.monotonic(); deadline=start+seconds
        def gps_worker():
            buf=bytearray()
            try:
                with (out/'nmea_valid.log').open('w',encoding='ascii') as log:
                    while not stop.is_set() and time.monotonic()<deadline:
                        buf.extend(gp.read(min(max(gp.in_waiting,1),8192)))
                        while b'\n' in buf:
                            raw,_,tail=buf.partition(b'\n');buf=bytearray(tail)
                            try:line=raw.decode('ascii').strip()
                            except UnicodeError:bad['nmea_decode']+=1;continue
                            fields=nmea_fields(line)
                            if fields is None:bad['nmea_invalid']+=1;continue
                            t=time.monotonic()-start
                            log.write(f'{t:.6f} {line}\n')
                            names[fields[0]]+=1
                            if fields[0].endswith('GGA'):
                                try:gr.append(gga(fields,t))
                                except (ValueError,IndexError,OverflowError):bad['gga_parse']+=1
                        if len(buf)>32768:buf.clear();bad['nmea_overflow']+=1
            except Exception as e:errors.append(f'GPS: {e}');stop.set()
        def imu_worker():
            req=request('50 03 00 37 00 09')
            next_poll=start
            try:
                while not stop.is_set() and time.monotonic()<deadline:
                    im.reset_input_buffer();im.write(req)
                    v=imu_values(im.read(23),9)
                    if v is None:bad['imu_invalid_or_timeout']+=1
                    else:
                        ir.append({'t_s':time.monotonic()-start,'roll_deg':v[6]*180/32768,
                                   'pitch_deg':v[7]*180/32768,'yaw_deg':v[8]*180/32768,
                                   'gyro_z_deg_s':v[2]*2000/32768})
                    next_poll+=.2
                    if next_poll<time.monotonic():next_poll=time.monotonic()
                    stop.wait(max(0,next_poll-time.monotonic()))
            except Exception as e:errors.append(f'IMU: {e}');stop.set()
        workers=[threading.Thread(target=fn) for fn in (gps_worker,imu_worker)]
        for w in workers:w.start()
        print(f'GPS {ports[0]}, IMU {ports[1]}, mode={mode} (0=9-axis per existing driver)',flush=True)
        print(f'Stationary test {seconds}s; no motor or configuration commands.',flush=True)
        interrupted=False
        try:
            while time.monotonic()<deadline and not stop.is_set():
                stop.wait(min(10,max(0,deadline-time.monotonic())))
                print(f'Elapsed {min(seconds,time.monotonic()-start):.0f}/{seconds}s | GGA={len(gr)} | IMU={len(ir)}',flush=True)
        except KeyboardInterrupt:interrupted=True
        finally:
            stop.set()
            for w in workers:w.join()
        elapsed=time.monotonic()-start
    write_csv(out/'gps.csv',gr,['t_s','utc','quality','satellites','hdop','lat','lon'])
    write_csv(out/'imu.csv',ir,['t_s','roll_deg','pitch_deg','yaw_deg','gyro_z_deg_s'])
    summary={'duration_s':round(elapsed,2),'interrupted':interrupted,'errors':errors,
             'gps':gps_summary(gr),'nmea_types':dict(names),'invalid_counts':dict(bad),
             'imu_mode_raw':mode,'imu':imu_summary(ir),
             'note':'Stationary scatter/relative yaw stability ONLY; no absolute accuracy reference. No covariance calibration yet.'}
    (out/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print(json.dumps(summary,indent=2,allow_nan=False))
    print('Report:',out)
    if errors or interrupted or not any(r['lat'] is not None for r in gr) or not ir:
        print('===== BASELINE INCOMPLETE =====');return 1
    print('===== BASELINE CAPTURE COMPLETE (NOT ACCURACY PASS) =====');return 0


def self_test():
    assert request('50 03 00 37 00 09').hex()=='50030037000939a6' or crc16(request('50 03 00 37 00 09'))==0
    body=bytes.fromhex('50 03 12')+struct.pack('>9h',*range(9))
    packet=body+crc16(body).to_bytes(2,'little')
    assert imu_values(packet,9)==tuple(range(9))
    assert imu_values(packet[:-1]+bytes([packet[-1]^1]),9) is None
    f=nmea_fields('$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47')
    assert f and abs(gga(f,0)['lat']-48.1173)<1e-8
    assert nmea_fields('$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*46') is None
    assert abs(enu(18,105.00001,18,105)[0]-1.059)<.01
    rows=[{'t_s':i,'yaw_deg':a,'gyro_z_deg_s':0} for i,a in enumerate([179,-179,180])]
    assert imu_summary(rows)['yaw_span_about_mean_deg']<2.01
    g=[gga(f,i) for i in range(3)]
    assert gps_summary(g)['scatter_max_m']==0 and gps_summary(g)['gga_hz']==1
    print('SELF TEST PASS: NMEA checksum/GGA, Modbus CRC/frame, ENU, stationary statistics, wraparound')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--seconds',type=int,default=120);p.add_argument('--self-test',action='store_true');a=p.parse_args()
    if a.self_test:self_test()
    else:
        if not 10<=a.seconds<=3600:p.error('--seconds must be 10..3600')
        try:raise SystemExit(run(a.seconds))
        except (OSError,RuntimeError,ImportError) as e:raise SystemExit(f'ERROR: {e}')
