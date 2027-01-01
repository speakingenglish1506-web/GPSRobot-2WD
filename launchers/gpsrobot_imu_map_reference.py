#!/usr/bin/env python3
"""Read-only HWT905 approximate geographic heading reference check."""
import csv, datetime, json, math, os, shutil, statistics, struct, subprocess, time
from pathlib import Path

PORT = '/dev/gpsrobot_imu'
RATE = 20

def crc16(data):
    c = 0xffff
    for b in data:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ (0xa001 if c & 1 else 0)
    return c

def request(reg, n):
    p = struct.pack('>BBHH', 0x50, 3, reg, n)
    return p + crc16(p).to_bytes(2, 'little')

def decode(p, n):
    if len(p) != 5+2*n or p[:3] != bytes((0x50,3,2*n)) or crc16(p[:-2]) != int.from_bytes(p[-2:], 'little'):
        return None
    return struct.unpack('>'+str(n)+'h', p[3:-2])

def read(s, reg, n):
    s.reset_input_buffer()
    s.write(request(reg,n))
    return decode(s.read(5+2*n),n)

def wrap(x): return (x+180)%360-180

def summarize(rows):
    if len(rows)<100: raise RuntimeError('Too few valid samples in final 8 seconds')
    y = math.degrees(math.atan2(sum(math.sin(math.radians(r['yaw_deg'])) for r in rows),sum(math.cos(math.radians(r['yaw_deg'])) for r in rows)))
    err = sorted(abs(wrap(r['yaw_deg']-y)) for r in rows)
    out = {k:statistics.mean(r[k] for r in rows) for k in ('hx','hy','hz','norm_lsb','roll_deg','pitch_deg','gz_deg_s')}
    out.update(yaw_deg=y, yaw_p95_deg=err[math.ceil(.95*len(err))-1], samples=len(rows))
    return out

def bearing(a,b):
    p,q=math.radians(a[0]),math.radians(b[0]); d=math.radians(b[1]-a[1])
    x=math.sin(d)*math.cos(q); y=math.cos(p)*math.sin(q)-math.sin(p)*math.cos(q)*math.cos(d)
    h=math.sin((q-p)/2)**2+math.cos(p)*math.cos(q)*math.sin(d/2)**2
    return math.degrees(math.atan2(x,y))%360, 6371008.8*2*math.asin(math.sqrt(min(1,max(0,h))))

def coord(prompt):
    a=tuple(float(x) for x in input(prompt).replace(',', ' ').split())
    if len(a)!=2 or not all(math.isfinite(x) for x in a) or abs(a[0])>90 or abs(a[1])>180: raise ValueError('Nhap vi do, kinh do')
    return a

def run():
    import serial
    a=coord('Toa do dau A cua duong thang (lat, lon): ')
    b=coord('Toa do dau B cua duong thang (lat, lon): ')
    ref,dist=bearing(a,b)
    if dist<50: raise ValueError('Chon duong tham chieu dai it nhat 50m; khong can di bo.')
    print(f'Bearing A->B: {ref:.2f} deg; length {dist:.1f} m')
    port=Path(PORT).resolve(strict=True)
    if not port.is_char_device(): raise RuntimeError('Not a serial device')
    if shutil.which('fuser') and subprocess.run(['fuser',str(port)],capture_output=True).returncode==0: raise RuntimeError('IMU port busy')
    folder=Path.home()/'GPSRobot_Backups'/('IMU_MAP_REF_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'));folder.mkdir(parents=True)
    report={'complete':False,'reference_bearing_deg':ref,'reference_length_m':dist,'note':'Approximate map reference, not surveyed truth. +X mounting assumption: heading=90-yaw. No permanent calibration.', 'points':[]}
    try:
        with serial.Serial(PORT,230400,timeout=.04,write_timeout=.2,exclusive=True) as s:
            mode=read(s,0x24,1)
            if mode!=(0,): raise RuntimeError(f'Expected 9-axis mode 0, got {mode}')
            for label,target,prompt in [('forward',ref,'Giu IMU nam ngang, +X song song duong A->B'),('reverse',(ref+180)%360,'Xoay IMU 180 do tai cung vi tri, +X huong B->A')]:
                input(prompt+'. Nhan Enter: '); start=time.monotonic(); end=start+15; tick=start; rows=[]; bad=0
                print('Giu yen 15 giay...',flush=True)
                while time.monotonic()<end:
                    v=read(s,0x37,9); t=time.monotonic()
                    if v is None: bad+=1
                    elif t>=start+7:
                        gx,gy,gz,hx,hy,hz,r,p,y=v
                        rows.append(dict(hx=hx,hy=hy,hz=hz,norm_lsb=math.hypot(hx,hy,hz),roll_deg=r*180/32768,pitch_deg=p*180/32768,yaw_deg=y*180/32768,gz_deg_s=gz*2000/32768))
                    tick=max(tick+1/RATE,time.monotonic());time.sleep(max(0,tick-time.monotonic()))
                q=summarize(rows); heading=(90-q['yaw_deg'])%360
                q.update(point=label,reference_deg=target,heading_assuming_x_enu_deg=heading,reference_minus_heading_deg=wrap(target-heading),invalid_frames=bad)
                report['points'].append(q)
                print(json.dumps(q,indent=2))
            p,q=report['points']; report['reverse_error_after_forward_offset_deg']=wrap(q['reference_minus_heading_deg']-p['reference_minus_heading_deg']);report['complete']=True
    finally:
        (folder/'report.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2));print('Report:',folder)

if __name__=='__main__':
    if '--self-test' in __import__('sys').argv:
        assert abs(bearing((0,0),(0,1))[0]-90)<1e-8
        assert abs(bearing((0,0),(1,0))[0])<1e-8
        assert wrap(359)==-1
        assert request(0x37,9)[:6]==bytes.fromhex('50 03 00 37 00 09')
        print('Self-test passed: cardinal bearing, wrap, request header')
    else:
        try: run()
        except (KeyboardInterrupt,EOFError): print('Stopped; no configuration writes.'); raise SystemExit(1)
        except Exception as e: print('STOP:',e); raise SystemExit(1)
