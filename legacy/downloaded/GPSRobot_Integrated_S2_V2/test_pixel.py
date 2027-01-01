import numpy as np, cv2, math, json
from pathlib import Path
from local_core import preview
from auto_guard import candidate,authorization
H,W=480,640
zero=np.zeros((H,W),np.uint8)
def road(cx):
    m=zero.copy();cv2.fillPoly(m,[np.array([[cx-40,180],[cx+40,180],[cx+170,470],[cx-170,470]],np.int32)],255);return m
for cx,sign in [(320,0),(260,1),(380,-1)]:
    d=preview(road(cx),zero,[],.2,0,None)
    assert d['reason']=='LOCAL_PIXEL_PREVIEW',d
    assert 0<d['v']<=.10 and abs(d['w'])<=.15 and (abs(d['w'])<.001 if not sign else sign*d['w']>0),d
    assert d['metric_calibrated'] is False and d['motor_enabled'] is False and 'local_path' not in d
    assert candidate(d,.1) is not None and candidate(d,.6) is None
    assert candidate(dict(d,v=.11),.1) is None and candidate(dict(d,w=.16),.1) is None
    assert candidate(dict(d,image_space_only=False),.1) is None
    print('PASS pixel center/steering',cx,d['v'],d['w'])
pot=zero.copy();pot[200,320]=255
for name,mask,pothole,objects,v,w in [('no road',zero,zero,[],.2,0),('clipped',np.full_like(zero,255),zero,[],.2,0),('pothole',road(320),pot,[],.2,0),('obstacle',road(320),zero,[{}],.2,0),('route stopped',road(320),zero,[],0,0),('route sharp',road(320),zero,[],.2,.3),('conflict',road(260),zero,[],.2,-.12),('nonfinite',road(320),zero,[],.2,float('nan'))]:
    d=preview(mask,pothole,objects,v,w,None);assert d['v']==d['w']==0 and candidate(d,.1) is None,(name,d);print('PASS',name,d['reason'])
assert not authorization(json.loads(Path(__file__).with_name('auto_authorization.json').read_text()))
print('PASS physical authorization stays locked')
