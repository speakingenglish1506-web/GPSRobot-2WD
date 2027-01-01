import math

def choose(mode, manual, auto, now):
    if mode not in ('MANUAL', 'AUTO'):
        return 'STOP_SELECTED', 0., 0.
    value = manual if mode == 'MANUAL' else auto
    if value is None:
        return 'WAIT_'+mode, 0., 0.
    received, v, w = value
    if not all(math.isfinite(x) for x in (received,v,w,now)) or not 0 <= now-received < .25:
        return 'STOP_STALE_'+mode, 0., 0.
    if abs(v)>.25 or abs(w)>.6 or max(abs(v-.389*w/2),abs(v+.389*w/2))>.250001:
        return 'STOP_LIMIT',0.,0.
    return mode+'_PREVIEW',v,w

if __name__=='__main__':
    assert choose('STOP',(1,.08,0),(1,.1,.2),1.1)==('STOP_SELECTED',0.,0.)
    assert choose('MANUAL',(1,.08,0),(1,.1,.2),1.1)==('MANUAL_PREVIEW',.08,0)
    assert choose('AUTO',(1,.08,0),(1,.1,.2),1.1)==('AUTO_PREVIEW',.1,.2)
    assert choose('AUTO',(1,.08,0),(1,.1,.2),1.3)[0]=='STOP_STALE_AUTO'
    assert choose('MANUAL',None,(1,.1,.2),1.1)[1:]==(0.,0.)
    assert choose('AUTO',None,(1,.25,.6),1.1)[0]=='STOP_LIMIT'
    assert choose('AUTO',None,(1,float('nan'),0),1.1)[1:]==(0.,0.)
    print('PASS preview mode selection, isolation, timeout, limits and invalid input')
