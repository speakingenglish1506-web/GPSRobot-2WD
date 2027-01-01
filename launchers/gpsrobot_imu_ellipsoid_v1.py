#!/usr/bin/env python3
"""Read-only HWT905 field calibration candidate. No absolute heading or motor output."""
import argparse, csv, datetime, json, math, struct, time
from pathlib import Path
import numpy as np


def crc16(data):
    c=0xffff
    for b in data:
        c ^= b
        for _ in range(8):
            c=(c>>1)^0xa001 if c&1 else c>>1
    return c


def read(s, reg, n):
    p=struct.pack('>BBHH',0x50,3,reg,n)
    s.reset_input_buffer()
    s.write(p+crc16(p).to_bytes(2,'little'))
    r=s.read(5+2*n)
    if len(r)!=5+2*n or r[:3]!=bytes((0x50,3,2*n)) or crc16(r[:-2])!=int.from_bytes(r[-2:],'little'):
        return None
    return struct.unpack('>'+str(n)+'h',r[3:-2])


def fit(x):
    x=np.asarray(x,dtype=float)
    if len(x)<300 or np.any(~np.isfinite(x)) or np.any(np.abs(x)>=32767):
        raise ValueError('Too few samples, nonfinite or saturated magnetometer')
    o=x.mean(axis=0); scale=np.sqrt(np.mean(np.sum((x-o)**2,axis=1)))
    if scale<=0: raise ValueError('No field variation')
    u=(x-o)/scale; a,b,c=u.T
    d=np.column_stack([a*a,b*b,c*c,2*a*b,2*a*c,2*b*c,a,b,c])
    v,_,rank,s=np.linalg.lstsq(d,np.ones(len(u)),rcond=None)
    if rank!=9 or s[-1]/s[0]<1e-4: raise ValueError('Insufficient 3D coverage')
    A=np.array([[v[0],v[3],v[4]],[v[3],v[1],v[5]],[v[4],v[5],v[2]]]); l=v[6:]
    if np.min(np.linalg.eigvalsh(A))<=0: raise ValueError('Fit not a positive ellipsoid')
    center=-.5*np.linalg.solve(A,l); k=1+center@A@center
    if k<=0: raise ValueError('Invalid ellipsoid scale')
    lam,U=np.linalg.eigh(A/k)
    C=(U*np.sqrt(lam))@U.T/scale
    if np.linalg.cond(C)>10: raise ValueError('Excessive correction conditioning')
    return o+scale*center,C


def metrics(x, bias, C):
    x=np.asarray(x,dtype=float)
    if len(x)<200 or np.any(np.abs(x)>=32767): raise ValueError('Too few validation samples or saturation')
    z=(x-bias)@C.T; radius=np.linalg.norm(z,axis=1)
    if np.min(radius)<1e-9: raise ValueError('Zero field after calibration')
    unit=z/radius[:,None]
    octants=len(set(map(tuple,unit>=0)))
    coverage=float(np.linalg.eigvalsh(unit.T@unit/len(unit))[0])
    raw=np.linalg.norm(x,axis=1); raw_med=np.median(raw)
    return dict(samples=len(x),octants=octants,coverage_min_eigenvalue=coverage,
                raw_radius_p95_pct=float(np.percentile(abs(raw/raw_med-1),95)*100),
                corrected_radius_p95_pct=float(np.percentile(abs(radius-1),95)*100),
                corrected_radius_max_pct=float(np.max(abs(radius-1))*100))


def selftest():
    r=np.random.default_rng(42)
    def sample(n):
        y=r.normal(size=(n,3)); y/=np.linalg.norm(y,axis=1)[:,None]
        S=np.array([[1100,130,30],[130,800,-100],[30,-100,950]])
        return y@S.T+np.array([200,-400,80])+r.normal(0,1,(n,3))
    b,C=fit(sample(1200)); m=metrics(sample(600),b,C)
    assert np.linalg.norm(b-[200,-400,80])<2 and m['corrected_radius_p95_pct']<1
    try: fit(np.tile([1,2,3],(500,1)))
    except ValueError: pass
    else: raise AssertionError('constant field accepted')
    try: fit(np.column_stack([r.normal(size=(500,2)),np.zeros(500)]))
    except ValueError: pass
    else: raise AssertionError('planar data accepted')
    assert crc16(bytes.fromhex('50 03 00 3D 00 03'))==0x8699
    print('SELFTEST PASS',m)


def run():
    import serial
    out=Path.home()/'GPSRobot_Backups'/('IMU_ELLIPSOID_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    out.mkdir(parents=True)
    print('Report:',out,flush=True)
    print('Chi doc thanh ghi. Khong ghi hieu chuan vao IMU. Khong can di bo.',flush=True)
    with serial.Serial('/dev/gpsrobot_imu',230400,timeout=.04,write_timeout=.2,exclusive=True) as s, (out/'samples.csv').open('w',newline='') as f:
        w=csv.writer(f); w.writerow(['phase','t_s','gx','gy','gz','hx','hy','hz','roll','pitch','yaw'])
        if read(s,0x24,1)!=(0,): raise RuntimeError('Cannot confirm 9-axis mode')
        def capture(name,seconds):
            start=time.monotonic(); end=start+seconds; tick=start; rows=[]; invalid=0; last=-1
            while time.monotonic()<end:
                left=math.ceil(end-time.monotonic())
                if left!=last and left%5==0: print(name,left,'s',flush=True); last=left
                v=read(s,0x37,9)
                if v is None: invalid+=1
                else:
                    rows.append(v); w.writerow([name,time.monotonic()-start,*v])
                tick=max(tick+.05,time.monotonic()); time.sleep(max(0,tick-time.monotonic()))
            f.flush()
            if len(rows)<seconds*15 or invalid>0.05*(len(rows)+invalid): raise RuntimeError('Too many lost frames or low sample rate')
            return np.array(rows)
        input('Dat IMU xa sat/dong co/laptop, tren mat phi kim, nhan Enter. Giu yen 25 giay: ')
        warm=capture('WARMUP',25)
        input('Nhan Enter, xoay cham IMU moi huong 3D (ca lat nguoc), giu tam tai cho trong 60 giay: ')
        a=capture('FIT',60)
        input('Nhan Enter, xoay 3D them 30 giay theo thu tu khac, van cung vi tri: ')
        v=capture('VALIDATION',30)
        bias,C=fit(a[:,3:6]); m1=metrics(a[:,3:6],bias,C); m2=metrics(v[:,3:6],bias,C)
        ok=all(m['octants']==8 and m['coverage_min_eigenvalue']>=.10 and m['corrected_radius_p95_pct']<=5 and m['corrected_radius_max_pct']<=15 for m in (m1,m2))
        report=dict(candidate_radial_quality_pass=bool(ok),fit=m1,validation=m2,gyro_bias_deg_s=np.median(warm[-200:,:3],axis=0).tolist(),note='Radial fit quality only; not heading accuracy. Axes, true north, magnetic environment and installation remain unverified.')
        report['gyro_bias_deg_s']=[g*2000/32768 for g in report['gyro_bias_deg_s']]
        if ok:
            report['bias_lsb']=bias.tolist(); report['correction_to_unit_field']=C.tolist()
            (out/'mag_candidate.json').write_text(json.dumps(report,indent=2))
        (out/'report.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(report,indent=2),flush=True)
        print('CANDIDATE SAVED (NOT HEADING PASS)' if ok else 'CANDIDATE REJECTED; no calibration saved',flush=True)
        print('Report:',out)

if __name__=='__main__':
    p=argparse.ArgumentParser(); p.add_argument('--selftest',action='store_true'); a=p.parse_args()
    if a.selftest: selftest()
    else: run()
