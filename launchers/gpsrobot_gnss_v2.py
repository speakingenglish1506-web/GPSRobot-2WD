#!/usr/bin/env python3
"""Standalone GPS-only ROS 2 diagnostic driver. No navigation or motor output."""
import argparse
from collections import Counter
from decimal import Decimal, InvalidOperation
import math
import time


def fields(line):
    if not line.startswith('$') or '*' not in line:
        return None
    body, cs = line[1:].rsplit('*', 1)
    crc = 0
    for ch in body:
        crc ^= ord(ch)
    try:
        if len(cs) != 2 or crc != int(cs, 16):
            return None
    except ValueError:
        return None
    return body.split(',')


def epoch(s):
    # Decimal normalizes trailing zeroes, without floating point tolerance.
    if len(s.split('.')[0]) != 6 or not s.split('.')[0].isdigit():
        raise ValueError('UTC epoch')
    t = Decimal(s)
    if not t.is_finite() or int(s[:2]) >= 24 or int(s[2:4]) >= 60 or Decimal(s[4:]) >= 61:
        raise ValueError('UTC epoch')
    return t


def coordinate(s, h, lat):
    n = 2 if lat else 3
    if h not in ('NS' if lat else 'EW') or len(h) != 1 or len(s) < n+2:
        raise ValueError('coordinate')
    d, m = int(s[:n]), float(s[n:])
    a = d + m/60
    if not math.isfinite(m) or not 0 <= m < 60 or not 0 <= a <= (90 if lat else 180):
        raise ValueError('coordinate')
    return -a if h in ('S','W') else a


def parse_gga(f):
    if len(f) < 13:
        raise ValueError('GGA fields')
    key = epoch(f[1]); q = int(f[6] or 0); sats = int(f[7] or 0)
    hdop = float(f[8] or 'nan')
    if q not in (1,2,4,5):
        return key, (q,sats,hdop,math.nan,math.nan,math.nan)
    lat = coordinate(f[2],f[3],True); lon = coordinate(f[4],f[5],False)
    alt = float(f[9])+float(f[11]) if f[9] and f[11] and f[10]==f[12]=='M' else math.nan
    return key,(q,sats,hdop,lat,lon,alt)


def parse_gst(f):
    if len(f) < 9:
        raise ValueError('GST fields')
    key = epoch(f[1]); n,e,u = map(float,f[6:9])
    if not all(math.isfinite(x) and 0 < x <= 100000 for x in (e,n,u)):
        raise ValueError('GST sigma')
    return key,(e*e,n*n,u*u)


class Matcher:
    def __init__(self):
        self.gga = {}; self.gst = {}; self.done = {}
    def add(self, kind, key, value, now, stamp=None):
        if key in self.done:
            return []
        if kind == 'GGA':
            self.gga[key] = (now,value,stamp)
            if value[0] not in (1,2,4,5):
                return [self.take(key,now,None)]
        else:
            self.gst[key] = (now,value)
        if key in self.gga and key in self.gst:
            g,s = self.gga[key],self.gst[key]
            if abs(g[0]-s[0]) <= .35:
                return [self.take(key,now,s[1])]
        return []
    def take(self,key,now,cov):
        _,v,stamp = self.gga.pop(key)
        self.gst.pop(key,None); self.done[key]=now
        return key,v,stamp,cov
    def expire(self,now):
        out=[self.take(k,now,None) for k,v in list(self.gga.items()) if now-v[0]>.35]
        self.gst={k:v for k,v in self.gst.items() if now-v[0]<=.35}
        self.done={k:v for k,v in self.done.items() if now-v<3.0}
        return out


def selftest():
    g= 'GNGGA,075050.00,1840.59225442,N,10542.09862602,E,1,28,0.5,15.6586,M,-24.0242,M,,'.split(',')
    s= 'GNGST,075050.00,3.23,2.38,2.33,19.6255,1.717,1.695,2.484'.split(',')
    k,v=parse_gga(g); ks,c=parse_gst(s)
    assert k==ks and abs(v[3]-18.6765375736667)<1e-10 and abs(v[5]+8.3656)<1e-9
    assert c==(1.695**2,1.717**2,2.484**2)
    m=Matcher(); assert not m.add('GGA',k,v,0,'stamp')
    assert not m.add('GST',k-Decimal('.1'),c,.1)
    assert m.add('GST',ks,c,.2)[0][3]==c
    assert not m.add('GGA',k,v,.21)
    m=Matcher(); m.add('GGA',k,v,0); assert m.expire(.36)[0][3] is None
    m=Matcher(); m.add('GST',k,c,0); assert m.add('GGA',k,v,.1)[0][3]==c
    m=Matcher(); bad=(0,0,math.nan,math.nan,math.nan,math.nan); assert m.add('GGA',k,bad,0)[0][3] is None
    assert fields('$GNGGA,1*00') is None
    try: parse_gst(s[:-1]+['0'])
    except ValueError: pass
    else: raise AssertionError('zero sigma accepted')
    print('SELFTEST PASS: epoch matching, covariance axes, timeout, duplicate, invalid fix, checksum')


def run(configure):
    import serial
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import NavSatFix, NavSatStatus
    from std_msgs.msg import Int8
    class Reader(Node):
        def __init__(self):
            super().__init__('gpsrobot_gnss_v2_diagnostic')
            self.pub=self.create_publisher(NavSatFix,'/gpsrobot/localization_v2/fix',10)
            self.qpub=self.create_publisher(Int8,'/gpsrobot/localization_v2/gnss_quality',10)
            self.s=serial.Serial('/dev/gpsrobot_gps',115200,timeout=0,write_timeout=1,exclusive=True)
            self.buf=bytearray(); self.m=Matcher(); self.count=Counter(); self.last=None
            self.last_rx=None; self.start=time.monotonic(); self.report=self.start; self.prev=Counter(); self.stale=False
            if configure:
                for cmd in ('GPGGA 0.1','GPRMC 0.1','GPGST 0.1'):
                    self.s.write((cmd+'\r\n').encode()); self.s.flush(); time.sleep(.15)
            self.create_timer(.01,self.poll)
            print('GNSS V2 ONLY; no motor/TF/EKF; Ctrl+C to stop. No SAVECONFIG.',flush=True)
        def publish(self,item):
            key,(q,sats,hdop,lat,lon,alt),stamp,cov=item
            valid=q in (1,2,4,5) and math.isfinite(lat) and math.isfinite(lon)
            msg=NavSatFix(); msg.header.stamp=stamp; msg.header.frame_id='gps_antenna'
            msg.status.status=NavSatStatus.STATUS_FIX if valid else NavSatStatus.STATUS_NO_FIX
            msg.latitude=lat; msg.longitude=lon; msg.altitude=alt
            msg.position_covariance_type=NavSatFix.COVARIANCE_TYPE_UNKNOWN
            if valid and cov is not None:
                msg.position_covariance=[cov[0],0.,0.,0.,cov[1],0.,0.,0.,cov[2]]
                msg.position_covariance_type=NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
                self.count['matched']+=1
            self.pub.publish(msg); qm=Int8(); qm.data=q; self.qpub.publish(qm)
            self.count['published']+=1; self.count['valid']+=int(valid)
            self.last=(key,q,sats,hdop,lat,lon,cov)
        def poll(self):
            now=time.monotonic()
            try:
                n=self.s.in_waiting
                if n: self.buf.extend(self.s.read(min(n,32768)))
            except (serial.SerialException,OSError) as exc:
                self.get_logger().error(f'Serial failure: {exc}'); self.timer_stop(); return
            if len(self.buf)>65536:
                self.buf.clear(); self.count['overflow']+=1
            while b'\n' in self.buf:
                raw,_,tail=self.buf.partition(b'\n'); self.buf=bytearray(tail)
                line=raw.decode('ascii',errors='replace').strip()
                if not line.startswith('$'): continue
                f=fields(line)
                if f is None: self.count['bad_checksum']+=1; continue
                kind=f[0][-3:]
                if kind not in ('GGA','GST','RMC'): continue
                self.count[kind]+=1
                if kind=='RMC': continue
                try: key,val=(parse_gga if kind=='GGA' else parse_gst)(f)
                except (ValueError,InvalidOperation,OverflowError): self.count['bad_data']+=1; continue
                if kind=='GGA': self.last_rx=now; self.stale=False
                for item in self.m.add(kind,key,val,now,self.get_clock().now().to_msg() if kind=='GGA' else None): self.publish(item)
            for item in self.m.expire(now): self.publish(item)
            if now-(self.last_rx if self.last_rx is not None else self.start)>1.0 and not self.stale:
                self.stale=True
                self.publish((None,(0,0,math.nan,math.nan,math.nan,math.nan),self.get_clock().now().to_msg(),None))
                self.get_logger().warning('GGA stale > 1s: NO FIX')
            if now-self.report>=5:
                dt=now-self.report; d=self.count-self.prev; self.report=now; self.prev=self.count.copy()
                print(f'GGA={d["GGA"]/dt:.2f}Hz GST={d["GST"]/dt:.2f}Hz RMC={d["RMC"]/dt:.2f}Hz | matched={d["matched"]}/{d["valid"]} valid fixes | bad_crc_total={self.count["bad_checksum"]} bad_data_total={self.count["bad_data"]} overflow={self.count["overflow"]}',flush=True)
                if self.last:
                    k,q,sv,h,lat,lon,c=self.last
                    print(f'UTC={k} quality={q} sats={sv} HDOP={h} lat={lat:.9f} lon={lon:.9f} | ENU variance m^2={c} (None=UNKNOWN)',flush=True)
        def timer_stop(self):
            if not self.stale:
                self.publish((None,(0,0,math.nan,math.nan,math.nan,math.nan),self.get_clock().now().to_msg(),None))
            raise RuntimeError('GNSS disconnected; restart after fixing connection')
    rclpy.init(); node=None
    try:
        node=Reader(); rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if node is not None: node.s.close(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__':
    p=argparse.ArgumentParser(); p.add_argument('--self-test',action='store_true'); p.add_argument('--read-only',action='store_true'); a=p.parse_args()
    if a.self_test: selftest()
    else: run(not a.read_only)
