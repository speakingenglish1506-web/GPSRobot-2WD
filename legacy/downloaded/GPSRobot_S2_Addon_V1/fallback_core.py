"""Diagnostic-only mode state machine. No motor publisher."""
import math, uuid

MAX_GPS_SIGMA = 5.0  # provisional preview threshold, not measured accuracy
GPS_TIMEOUT = .8
RECOVERY_SEC = 2.

def gps_health(data, now, simulated=False):
    if simulated: return False, 'SIMULATED_GPS_LOSS'
    if data is None: return False, 'GPS_STATUS_MISSING'
    received, d = data
    if not 0 <= now-received < GPS_TIMEOUT: return False, 'GPS_STATUS_STALE'
    if d.get('gps') is not True: return False, 'GPS_FIX_LOST'
    s=d.get('gps_sigma_m')
    if type(s) not in (int,float) or not math.isfinite(s) or not 0<s<=MAX_GPS_SIGMA:
        return False, 'GPS_QUALITY_LOW'
    return True, 'GPS_OK'

class Fallback:
    def __init__(self):
        self.mode='STOP'; self.request='STOP'; self.latched=False; self.event=''; self.cause=''; self.good_since=None; self.changed=0.
    def update(self, request, good, cause, now):
        self.good_since = (now if self.good_since is None else self.good_since) if good else None
        stable=good and now-self.good_since>=RECOVERY_SEC
        changed=request!=self.request; before=self.mode
        if changed:
            self.request=request
            if request=='STOP':
                self.mode='STOP'; self.latched=False; self.event=''; self.cause=''
            elif request=='MANUAL': self.mode='MANUAL'
            elif request=='AUTO':
                if self.latched: self.mode='MANUAL'
                elif stable: self.mode='AUTO'
                else: self.fall(cause if not good else 'GPS_RECOVERY_WAIT')
            else: self.mode='STOP'
        if self.mode=='AUTO' and not good: self.fall(cause)
        if before!=self.mode or changed: self.changed=now
        return before!=self.mode or changed, stable
    def fall(self,cause):
        self.mode='MANUAL'; self.latched=True; self.event=uuid.uuid4().hex; self.cause=cause

class ManualRearm:
    def __init__(self): self.reset(0.)
    def reset(self,now):
        self.since=now; self.release=None; self.active=None; self.last_seq=-1; self.session=None
    def receive(self,d,now):
        try:
            session,seq,press,stamp=d['session'],d['seq'],d['press'],d['stamp_ns']
            direction,release=d['dir'],d['released']
            speed,turn=d['speed'],d['turn']
            if not (isinstance(session,str) and len(session)==32 and all(c in '0123456789abcdef' for c in session) and type(seq)is int and seq>0 and type(press)is int and press>=0 and type(stamp)is int and 0<=now-stamp/1e9<=.2 and stamp/1e9>=self.since and type(release)is bool and direction in ('STOP','FORWARD','BACK','LEFT','RIGHT') and type(speed)is int and 8<=speed<=25 and type(turn)is int and 20<=turn<=60): raise ValueError()
        except (KeyError,TypeError,ValueError): self.active=None; self.release=None; return
        if session!=self.session:
            self.session=session;self.last_seq=-1;self.release=None;self.active=None
        if seq<=self.last_seq:return
        self.last_seq=seq
        if direction=='STOP':
            self.active=None
            if release:self.release=press
            else:self.release=None
            return
        if self.release is None or press<=self.release or release:
            self.active=None;return
        v,w={'FORWARD':(speed/100,0.),'BACK':(-speed/100,0.),'LEFT':(0.,turn/100),'RIGHT':(0.,-turn/100)}[direction]
        self.active=(now,v,w)
    def allow(self, candidate,now):
        if candidate is None or self.active is None:return False
        t,v,w=candidate; a,x,y=self.active
        return 0<=now-a<.25 and 0<=now-t<.25 and t>=self.since and abs(v-x)<1e-6 and abs(w-y)<1e-6
