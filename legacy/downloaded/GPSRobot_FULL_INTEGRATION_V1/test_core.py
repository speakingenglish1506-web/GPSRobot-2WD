import math
import numpy as np,cv2
from road_center_v1 import self_test
from sensor_bridge import validate
from local_core import preview,calibration
from preview_route import validated
self_test()
g={'valid':True,'raw':[18.,105.],'sigma':.8,'relative':[18.,105.]};i={'valid':True,'ready':True,'level':True,'enu_rad':.2,'warning':False}
assert validate(g,i)['gps'] and validate(g,i)['imu'];assert not validate({},i)['gps'];assert not validate(g,{})['imu'];print('PASS HTTP state guards')
h,w=480,640
m=np.zeros((h,w),np.uint8);cv2.fillPoly(m,[np.array([[280,180],[360,180],[490,470],[150,470]])],255)
z=np.zeros_like(m)
# Synthetic calibration is only used by this test; never shipped as active calibration.
px=[[20,150],[620,150],[20,460],[620,460],[320,200],[320,400]];ground=[[4.5-.008*y,(320-x)*.006] for x,y in px]
cal=calibration(dict(enabled=True,image_size=[w,h],pixels=px,ground_xy_m=ground))
assert preview(m,z,[],.15,0,None)['reason']=='WAIT_METRIC_CALIBRATION'
r=preview(m,z,[],.15,0,cal);assert r['reason']=='LOCAL_RPP_PREVIEW',r;assert r['v']>0 and abs(r['w'])<.01 and not r['motor_enabled'];print('PASS synthetic metric center -> RPP -> wheel RPM')
for mask,pot,objects,v,omega in [(z,z,[],.15,0),(m,m,[],.15,0),(m,z,[{'class':'person'}],.15,0),(m,z,[],0,0),(m,z,[],.15,.4)]:
 r=preview(mask,pot,objects,v,omega,cal);assert r['v']==r['w']==0 and not r['motor_enabled'],r
print('PASS road loss, pothole, object, route stop, conflict')
for dx,sign in [(-40,1),(40,-1)]:
 shifted=np.roll(m,dx,axis=1);r=preview(shifted,z,[],.15,0,cal);assert r['v']>0 and sign*r['w']>0 and sign*(r['rpm_right']-r['rpm_left'])>0,r
print('PASS left and right steering signs')
# MAP_START_V5_TEST_FIX: fixture matches V5 route receiver contract.
route_id = '0123456789abcdef0123456789abcdef'
route = dict(mode='PREVIEW_ONLY', active=True, updated_at=100000,
             route_id=route_id, waypoints=[18,105,18.1,105.1])
assert validated(route,100) == (route_id,[18.,105.,18.1,105.1])
assert validated(route,219) is not None
assert validated(route,221) is not None # ROUTE_TIMING_V5_2
assert validated(route,1899) is not None
assert validated(route,1901) is None
assert validated(route,2000) is None
assert validated(route,97) is None
assert validated({k:v for k,v in route.items() if k!='route_id'},100) is None
assert validated(dict(route,route_id='bad'),100) is None
assert validated(dict(route,active=False),100) is None
assert validated(dict(route,waypoints=[91,105,18.1,105.1]),100) is None
assert validated(dict(route,waypoints=[18,105,18.1]),100) is None
print('PASS MAP START V5 route ID, coordinates, validity and expiry')
