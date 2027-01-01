#!/usr/bin/env python3
"""Read-only HWT905 field repeatability test at a fixed physical heading."""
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

def run():
    import serial
    os.umask(0o077)
    port=Path(PORT).resolve(strict=True)
    if not port.is_char_device(): raise RuntimeError('Not a serial device')
    if shutil.which('fuser') and subprocess.run(['fuser',str(port)],capture_output=True).returncode==0: raise RuntimeError('IMU port busy; stop other readers')
    folder=Path.home()/'GPSRobot_Backups'/('IMU_FIELD_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    folder.mkdir(parents=True)
    report={'complete':False,'note':'Keep the same physical heading and tilt. Differences indicate repeatability/environment sensitivity, not absolute accuracy. Magnetic registers in LSB.', 'points':[]}
    fields=['point','t_s','hx','hy','hz','norm_lsb','roll_deg','pitch_deg','yaw_deg','gz_deg_s']
    print('Dat IMU nam ngang, tren mat phi kim loai. Danh dau mot huong co dinh bang duong thang; giu +X song song duong nay o moi vi tri.')
    print('Chi tinh tien IMU, KHONG xoay. Giu laptop va vat kim loai xa IMU; tranh keo cang day.')
    print('Report:',folder)
    try:
        with serial.Serial(PORT,230400,timeout=.04,write_timeout=.2,exclusive=True) as s, (folder/'imu.csv').open('w',newline='') as f:
            mode=read(s,0x24,1); report['mode']=mode[0] if mode else None
            if mode!=(0,): raise RuntimeError(f'Expected 9-axis mode 0, got {mode}')
            w=csv.DictWriter(f,fieldnames=fields); w.writeheader(); start=time.monotonic()
            for label, prompt, duration in [('A','Dat IMU tai A, danh dau huong +X',35),('B','Tinh tien sang B cach A khoang 0.5-1 m, giu dung huong +X',20),('C','Tinh tien sang C cach A khoang 0.5-1 m theo huong khac, giu nguyen +X',20),('A_return','Quay lai dung vi tri A va dung huong +X ban dau',20)]:
                input(prompt+'. Nhan Enter: ')
                rows=[]; bad=0; end=time.monotonic()+duration; tick=time.monotonic(); last=None
                while time.monotonic()<end:
                    left=math.ceil(end-time.monotonic())
                    if left!=last and left%5==0: print(f'{label}: giu yen {left}s',flush=True); last=left
                    v=read(s,0x37,9)
                    if v is None: bad+=1
                    else:
                        gx,gy,gz,hx,hy,hz,roll,pitch,yaw=v
                        r=dict(point=label,t_s=time.monotonic()-start,hx=hx,hy=hy,hz=hz,norm_lsb=math.sqrt(hx*hx+hy*hy+hz*hz),roll_deg=roll*180/32768,pitch_deg=pitch*180/32768,yaw_deg=yaw*180/32768,gz_deg_s=gz*2000/32768)
                        rows.append(r); w.writerow(r)
                    tick=max(tick+1/RATE,time.monotonic()); time.sleep(max(0,tick-time.monotonic()))
                f.flush()
                cutoff=end-start-8
                p=summarize([r for r in rows if r['t_s']>=cutoff]); p.update(point=label,invalid_frames=bad,total_valid=len(rows))
                base=report['points'][0] if report['points'] else p
                p['yaw_delta_from_A_deg']=wrap(p['yaw_deg']-base['yaw_deg'])
                p['norm_delta_from_A_pct']=100*(p['norm_lsb']/base['norm_lsb']-1) if base['norm_lsb']>0 else None
                report['points'].append(p)
                print(f"{label}: yaw={p['yaw_deg']:.3f} deg, delta={p['yaw_delta_from_A_deg']:+.3f} deg, norm={p['norm_lsb']:.1f} LSB",flush=True)
            report['complete']=True
    finally:
        (folder/'report.json').write_text(json.dumps(report,indent=2))
        print('\n===== FIELD REPORT =====\n'+json.dumps(report,indent=2)); print('Saved:',folder)

if __name__=='__main__':
    try: run()
    except (KeyboardInterrupt,EOFError): print('Stopped; no configuration writes.'); raise SystemExit(1)
    except Exception as e: print('STOP:',e); raise SystemExit(1)
