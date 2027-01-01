#!/usr/bin/env python3
"""Read-only HWT905 RS485 diagnostics: continuous gyro, magnetic registers and yaw.
No setting writes, no ROS, no motors. Reference is manually marked relative angle.
"""
import csv, datetime, json, math, os, shutil, statistics, struct, subprocess, time
from pathlib import Path

PORT='/dev/gpsrobot_imu'
RATE=20

def crc16(b):
    c=0xffff
    for x in b:
        c ^= x
        for _ in range(8):
            c=(c>>1)^0xa001 if c&1 else c>>1
    return c

def packet(reg,n):
    b=struct.pack('>BBHH',0x50,3,reg,n)
    return b+crc16(b).to_bytes(2,'little')

def decode(b,n):
    if len(b)!=5+2*n or b[:3]!=bytes((0x50,3,2*n)) or crc16(b[:-2])!=int.from_bytes(b[-2:],'little'):
        return None
    return struct.unpack('>'+str(n)+'h',b[3:-2])

def read(s,reg,n):
    s.reset_input_buffer()
    s.write(packet(reg,n))
    return decode(s.read(5+2*n),n)

def wrap(x): return (x+180)%360-180

def circ(a):
    return math.degrees(math.atan2(sum(math.sin(math.radians(x)) for x in a),sum(math.cos(math.radians(x)) for x in a)))

def integral(rows,bias):
    total=0.; gaps=0
    for a,b in zip(rows,rows[1:]):
        dt=b['t_s']-a['t_s']
        if not 0<dt<=.2: gaps+=1; continue
        total+=dt*((a['gz_deg_s']+b['gz_deg_s'])/2-bias)
    return total,gaps

def summary(rows):
    if not rows: raise RuntimeError('No samples in endpoint window')
    out={k:statistics.mean(r[k] for r in rows) for k in ('hx','hy','hz','mag_norm_lsb','gz_deg_s','roll_deg','pitch_deg')}
    out['yaw_deg']=circ([r['yaw_deg'] for r in rows]); out['samples']=len(rows)
    return out

def run():
    import serial
    os.umask(0o077)
    port=Path(PORT).resolve(strict=True)
    if not port.is_char_device(): raise RuntimeError('Not a serial device')
    if shutil.which('fuser') and subprocess.run(['fuser',str(port)],capture_output=True).returncode==0: raise RuntimeError('IMU port busy; stop other readers')
    out=Path.home()/'GPSRobot_Backups'/('IMU_MAG_DIAG_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')); out.mkdir(parents=True)
    report={'complete':False,'note':'Manual relative angles; magnetic registers in LSB, not calibrated uT; gyro integration approximate for flat rotation; no absolute heading certification.'}
    rows=[]; bad=0; endpoints=[]
    print('Dat IMU tren mat phi kim loai, xa laptop/dong co/sat. Danh dau 4 huong vuong goc tren giay. Khong thay doi tam xoay.',flush=True)
    print('Moi lan ROTATE: xoay trai dung 90 do trong 8 giay. HOLD: giu yen 12 giay. Khong nhan Enter giua cac giai doan.',flush=True)
    print('Report:',out,flush=True)
    try:
        with serial.Serial(PORT,230400,timeout=.04,write_timeout=.2,exclusive=True) as s, (out/'imu.csv').open('w',newline='') as f:
            mode=read(s,0x24,1); report['mode']=mode[0] if mode else None
            if mode!=(0,): raise RuntimeError(f'Expected 9-axis mode 0, got {mode}; no settings changed')
            input('Dat +X theo moc 0 do, nam ngang, nhan Enter de bat dau: ')
            fields=['t_s','phase','target_deg','gx_deg_s','gy_deg_s','gz_deg_s','hx','hy','hz','mag_norm_lsb','roll_deg','pitch_deg','yaw_deg']
            w=csv.DictWriter(f,fieldnames=fields); w.writeheader(); start=time.monotonic()
            def capture(sec,phase,target):
                nonlocal bad
                end=time.monotonic()+sec; tick=time.monotonic(); part=[]; last=-1
                while time.monotonic()<end:
                    left=math.ceil(end-time.monotonic())
                    if left!=last and (phase=='ROTATE' or left%5==0): print(f'{phase} {target:3d} deg | {left}s',flush=True); last=left
                    v=read(s,0x37,9)
                    if v is None: bad+=1
                    else:
                        gx,gy,gz,hx,hy,hz,roll,pitch,yaw=v
                        row=dict(t_s=time.monotonic()-start,phase=phase,target_deg=target,gx_deg_s=gx*2000/32768,gy_deg_s=gy*2000/32768,gz_deg_s=gz*2000/32768,hx=hx,hy=hy,hz=hz,mag_norm_lsb=math.sqrt(hx*hx+hy*hy+hz*hz),roll_deg=roll*180/32768,pitch_deg=pitch*180/32768,yaw_deg=yaw*180/32768)
                        w.writerow(row); rows.append(row); part.append(row)
                    tick+=1/RATE
                    if tick<time.monotonic(): tick=time.monotonic()
                    time.sleep(max(0,tick-time.monotonic()))
                f.flush()
                return part
            print('WARMUP: giu yen 25 giay.',flush=True)
            warm=capture(25,'WARMUP',0)
            if len(warm)<250: raise RuntimeError('Too few warmup frames')
            zero=capture(10,'HOLD',0); endpoints.append((0,zero))
            if len(zero)<100: raise RuntimeError('Too few baseline frames')
            for target in (90,180,270,360):
                print(f'>>> ROTATE NOW: xoay trai them 90 do den moc {target} trong 8 giay!',flush=True)
                capture(8,'ROTATE',target)
                print(f'>>> STOP: giu yen tai moc {target} trong 12 giay.',flush=True)
                endpoints.append((target,capture(12,'HOLD',target)))
            bias=statistics.mean(r['gz_deg_s'] for r in zero if r['t_s']>=zero[-1]['t_s']-5)
            base=summary([r for r in zero if r["t_s"]>=zero[-1]["t_s"]-5]); report['gyro_z_bias_deg_s']=bias; report['points']=[]
            for target,part in endpoints:
                if len(part)<100: raise RuntimeError(f'Too few endpoint frames at {target}')
                window=[r for r in part if r['t_s']>=part[-1]['t_s']-5]
                p=summary(window); p['target_deg']=target
                p['yaw_relative_deg']=wrap(p['yaw_deg']-base['yaw_deg']); p['yaw_error_deg']=wrap(p['yaw_relative_deg']-target)
                segment=[r for r in rows if zero[0]['t_s']<=r['t_s']<=part[-1]['t_s']]
                p['gyro_integrated_deg'],p['integration_gaps']=integral(segment,bias)
                report['points'].append(p)
            active=[r for r in rows if r['phase']!='WARMUP']; norm=[r['mag_norm_lsb'] for r in active]
            report['mag_norm_lsb_min_median_max']=[min(norm),statistics.median(norm),max(norm)]
            report['mag_axis_min_max_lsb']={k:[min(r[k] for r in active),max(r[k] for r in active)] for k in ('hx','hy','hz')}
            report['mag_int16_endpoint_count']=sum(any(r[k] in (-32768,32767) for k in ('hx','hy','hz')) for r in active)
            report['valid_frames']=len(rows); report['invalid_frames']=bad
            report['received_hz']=(len(rows)-1)/(rows[-1]['t_s']-rows[0]['t_s'])
            report['complete']=True
    finally:
        report['valid_frames']=len(rows); report['invalid_frames']=bad
        (out/'report.json').write_text(json.dumps(report,indent=2))
        print('\n===== MAG AND GYRO DIAGNOSTIC =====\n'+json.dumps(report,indent=2)); print('Saved:',out)

if __name__=='__main__':
    try: run()
    except (KeyboardInterrupt,EOFError): print('Stopped. No configuration writes.'); raise SystemExit(1)
    except Exception as e: print('STOP:',e); raise SystemExit(1)
