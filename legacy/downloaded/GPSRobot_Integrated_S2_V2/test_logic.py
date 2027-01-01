import os, math, json
from pathlib import Path
from manual_gate import ManualGate,V_LIMIT,W_LIMIT
from fallback_core import Fallback
from auto_guard import auto_limits,candidate,authorization
assert not authorization(json.loads(Path(__file__).with_name('auto_authorization.json').read_text()))
assert auto_limits(.15,.3) and not auto_limits(.16,0) and not auto_limits(float('nan'),0) and not auto_limits(.1,.36)
d=dict(reason='LOCAL_RPP_PREVIEW',metric_calibrated=True,v=.12,w=.18)
assert candidate(d,.1)==(.12,.18) and candidate(d,.5) is None and candidate(dict(d,reason='STOP_CAMERA'),.1) is None
f=Fallback();f.update('MANUAL',True,'GPS_OK',0);f.update('AUTO',True,'GPS_OK',3);assert f.mode=='AUTO';f.update('AUTO',False,'GPS_LOST',3.1);assert f.mode=='MANUAL' and f.latched;f.update('AUTO',True,'GPS_OK',8);assert f.mode=='MANUAL'
g=ManualGate(); t=1000000000; session='a'*32
def send(seq,press,dir,released=False):g.accept(dict(session=session,seq=seq,press=press,dir=dir,released=released,speed=V_LIMIT,turn=W_LIMIT,stamp_ns=t),t)
send(1,0,'STOP',True);send(2,1,'FORWARD');assert g.output(t)==(V_LIMIT/100,0);g.stop();send(3,1,'FORWARD');assert g.output(t)==(0,0);send(4,1,'STOP',True);send(5,2,'LEFT');assert g.output(t)==(0,W_LIMIT/100);assert g.output(t+300000000)==(0,0)
print('PASS S2 stage, release/rearm, watchdog, AUTO bounds, stale candidate, GPS fallback, authorization locked')
