from fallback_core import *
f=Fallback(); assert f.mode=='STOP'
f.update('STOP',True,'GPS_OK',1);f.update('STOP',True,'GPS_OK',3.1)
f.update('AUTO',True,'GPS_OK',3.2);assert f.mode=='AUTO'
f.update('AUTO',False,'GPS_FIX_LOST',4);assert f.mode=='MANUAL' and f.latched and f.event
key=f.event;f.update('AUTO',True,'GPS_OK',5);f.update('AUTO',True,'GPS_OK',8);assert f.mode=='MANUAL' and f.event==key
f.update('STOP',True,'GPS_OK',8.1); f.update('AUTO',True,'GPS_OK',8.2);assert f.mode=='AUTO' and not f.latched
f.update('AUTO',False,'GPS_STATUS_STALE',9);assert f.mode=='MANUAL'
assert gps_health((1,{'gps':True,'gps_sigma_m':1.}),1.2)==(True,'GPS_OK')
assert gps_health((1,{'gps':True,'gps_sigma_m':1.}),2)[1]=='GPS_STATUS_STALE'
assert gps_health((1,{'gps':True,'gps_sigma_m':6.}),1.1)[1]=='GPS_QUALITY_LOW'
assert gps_health((1,{'gps':True,'gps_sigma_m':1.}),1.1,True)[1]=='SIMULATED_GPS_LOSS'
assert not gps_health(None,1)[0]
g=ManualRearm();g.reset(10.)
def req(seq,press,dir,release,t):return dict(session='a'*32,seq=seq,press=press,dir=dir,released=release,stamp_ns=int(t*1e9),speed=8,turn=40)
g.receive(req(1,1,'FORWARD',False,10.1),10.1);assert not g.allow((10.1,.08,0),10.1)
g.receive(req(2,1,'STOP',True,10.2),10.2);g.receive(req(3,1,'FORWARD',False,10.3),10.3);assert not g.allow((10.3,.08,0),10.3)
g.receive(req(4,2,'FORWARD',False,10.4),10.4);assert g.allow((10.4,.08,0),10.41)
assert not g.allow((10.4,.08,0),10.8);assert not g.allow((10.4,-.08,0),10.41)
g.reset(11);g.receive(req(5,2,'FORWARD',False,11.1),11.1);assert not g.allow((11.1,.08,0),11.1)
print('PASS GPS loss, timeout, quality, recovery latch, explicit STOP->AUTO, manual release/new press and watchdog')
