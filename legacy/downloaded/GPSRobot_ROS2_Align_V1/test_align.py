import math
from align_core import Align

for initial in (0,90,-90,180,-179):
    a=Align(); yaw=math.radians(initial); rotated=False
    for i in range(200):
        w,mode=a.step(-yaw,0.)
        assert abs(w)<=.5
        if mode=='TRACK': break
        yaw=math.atan2(math.sin(yaw+w*.2),math.cos(yaw+w*.2))
        rotated |= w!=0
    assert mode=='TRACK' and abs(yaw)<=math.radians(5)
    assert initial==0 or rotated
    print(f'PASS virtual yaw {initial:+d} deg -> {math.degrees(yaw):+.2f} deg, {i+1} ticks')
a=Align(); assert a.step(.8,.1)==(0.,'WAIT_STOP')
assert a.step(float('nan'),0.)==(0.,'WAIT_DATA')
assert a.step(.8,0.,False)==(0.,'WAIT_DATA')
for _ in range(5): w,m=a.step(0.,0.)
assert m=='TRACK'
assert a.step(math.radians(36),.1)==(0.,'WAIT_STOP')
assert a.step(math.radians(36),0.)[0]>0
print('PASS moving interlock, invalid data, reacquisition and rotation sign')
