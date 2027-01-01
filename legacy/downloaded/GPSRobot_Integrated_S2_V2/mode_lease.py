import re
class ModeLease:
    def __init__(self):
        self.session=None; self.seq=-1; self.retired=set(); self.last=None; self.selected='STOP'
    def receive(self,d,now):
        try:
            session,seq,stamp,mode=d['session'],d['seq'],d['stamp_ns'],d['mode']
            if not isinstance(session,str) or not re.fullmatch(r'[0-9a-f]{32}',session) or type(seq) is not int or seq<1 or type(stamp) is not int or not 0<=now-stamp<250_000_000 or mode not in ('AUTO','MANUAL','STOP','HEARTBEAT'):return None
        except (TypeError,KeyError):return None
        if session in self.retired:return None
        if session!=self.session:
            if mode=='HEARTBEAT':return None
            if self.session is not None:self.retired.add(self.session)
            self.session=session;self.seq=-1;self.selected='STOP';self.last=None
        if seq<=self.seq:return None
        self.seq=seq
        if mode=='HEARTBEAT':
            if self.selected=='AUTO' and self.last is not None and 0<=now-self.last<700_000_000:self.last=now
            return None
        self.selected=mode;self.last=now if mode=='AUTO' else None
        return mode
    def fresh(self,now):return self.selected=='AUTO' and self.last is not None and 0<=now-self.last<700_000_000
