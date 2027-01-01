#!/usr/bin/env python3
"""Patch both already route-fixed V8 launchers. No ROS, serial or firmware writes."""
from pathlib import Path
import os, shutil, subprocess, time, sys, hashlib

PARSER = '''
# PPP-only position source for this trial. BESTNAV reports position and Doppler
# in the same GNSS epoch. Do not mix a separate PPPNAV position with SINGLE.
def ppp_bestnav(line):
    import zlib
    try:
        if not line.startswith('#BESTNAVA,'):return None,'PPP_FRAME'
        payload,crc=line[1:].rsplit('*',1)
        if len(crc)!=8 or (zlib.crc32(payload.encode('ascii'),0xffffffff)^0xffffffff)!=int(crc,16):
            return None,'PPP_CRC'
        header,body=payload.split(';',1);h=header.split(',');f=body.split(',')
        if h[2]!='GPS' or h[3]!='FINE':return None,'PPP_TIME'
        kind=f[1]
        if f[0]!='SOL_COMPUTED':return None,'PPP_NO_SOLUTION'
        if kind!='PPP':return None,'PPP_WAIT_BESTNAV_'+kind[:30]
        if f[6]!='WGS84':return None,'PPP_DATUM'
        t=int(h[4])*604800+float(h[5])/1000
        lat,lon,n,e,vertical=map(float,(f[2],f[3],f[7],f[8],f[9]))
        correction,solution=map(float,(f[11],f[12]))
        if not finite(t,lat,lon,n,e,vertical,correction,solution) or not (
            t>0 and -90<lat<90 and -180<=lon<=180 and 0<n<100 and 0<e<100 and
            0<vertical<100 and 0<correction<=30 and 0<=solution<=.20):
            return None,'PPP_AGE_OR_QUALITY'
        if len(f)<30 or f[21]!='SOL_COMPUTED' or f[22]!='DOPPLER_VELOCITY':
            return None,'PPP_NO_DOPPLER'
        speed,course,sd=map(float,(f[25],f[26],f[29]))
        if not finite(speed,course,sd) or not (0<=speed<100 and 0<=course<=360 and 0<sd<=.2):
            return None,'PPP_DOPPLER_QUALITY'
        return (t,lat,lon,n,e,speed,course,sd),'PPP'
    except (ValueError,IndexError,UnicodeError,OverflowError):
        return None,'PPP_MALFORMED'

def test_ppp_bestnav():
    import zlib
    def frame(kind,correction='8.000',datum='WGS84'):
        s=('BESTNAVA,93,GPS,FINE,2451,291748000,0,0,18,26;SOL_COMPUTED,'+kind+
           ',18.75932470001,105.69506705740,8.2035,-24.1934,'+datum+
           ',0.3295,0.5200,0.7522,"9901",'+correction+
           ',0.000,40,28,28,0,1,12,11,51,SOL_COMPUTED,DOPPLER_VELOCITY,0.000,0.000,0.0089,52.727091,0.0017,0.0318,0.0159')
        return '#'+s+'*%08x'%(zlib.crc32(s.encode('ascii'),0xffffffff)^0xffffffff)
    data,status=ppp_bestnav(frame('PPP'))
    ok(status=='PPP' and data[3:5]==(.3295,.5200),'PPP SIGMA FIELD')
    for frame_bad in (frame('SINGLE'),frame('PPP_CONVERGING'),frame('PPP','31'),frame('PPP','0'),
                      frame('PPP',datum='CGCS2000'),frame('PPP')[:-1],frame('PPP').replace('0.3295','0.0001')):
        ok(ppp_bestnav(frame_bad)[0] is None,'PPP FAIL CLOSED')
'''
PRE = '''    g._GPSRobotEpochGate=EpochGate
    ppp_status=['PPP_WAIT_BESTNAV']
    def checked_parse(line):
        data,ppp_status[0]=ppp_bestnav(line)
        return data
    g.v4.parse=checked_parse
'''
REPORT = '''            if reason=="INVALID_BESTNAV":
                reason=ppp_status[0]
            if valid:
                kw['position_type']='PPP'
'''
EDITS = (
    ('def run_gps():\n', PARSER+'\ndef run_gps():\n'),
    ('    g._GPSRobotEpochGate=EpochGate\n', PRE),
    ('            gate=self._epoch_gate\n            if reason==', '            gate=self._epoch_gate\n'+REPORT+'            if reason=='),
    ("d.get('transport_version')=='GNSS_FRESHNESS_V1' and d.get('doppler_valid') is True and", "d.get('transport_version')=='GNSS_FRESHNESS_V1' and d.get('position_type')=='PPP' and d.get('doppler_valid') is True and"),
    ("    test_tap8()\n", "    test_tap8()\n    test_ppp_bestnav()\n"),
)

def apply(folder):
    pending=[]
    for name in ('GPSRobot_V8.py','GPSRobot_V8_AI.py'):
        p=folder/name
        if not p.is_file():
            print('Chua tai:',name);continue
        s=p.read_text()
        if "def ppp_bestnav(" in s:
            if all(b in s for a,b in EDITS):print('Da sua:',name);continue
            raise SystemExit('Partial patch: '+name)
        if '/gpsrobot/nav/waypoints_v8' not in s:raise SystemExit('Can FIX ROUTE truoc: '+name)
        for a,b in EDITS:
            if s.count(a)!=1:raise SystemExit('Khac ban V8 du kien: '+name)
            s=s.replace(a,b,1)
        compile(s,str(p),'exec')
        pending.append((p,s))
    for p,s in pending:
        backup=p.with_name(p.name+'.bak_ppp_'+time.strftime('%Y%m%d_%H%M%S'))
        shutil.copy2(p,backup)
        tmp=p.with_name(p.name+'.tmp')
        tmp.write_text(s)
        shutil.copymode(p,tmp)
        os.replace(tmp,p)
        print('PPP PATCH PASS:',p.name)
if __name__=='__main__':
    folder=Path(sys.argv[1]) if len(sys.argv)==2 else Path(subprocess.check_output(['xdg-user-dir','DOWNLOAD'],text=True).strip())
    apply(folder)
