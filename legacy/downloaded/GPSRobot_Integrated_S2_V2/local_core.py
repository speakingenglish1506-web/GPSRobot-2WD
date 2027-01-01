"""Local planning: metric path when calibrated, image-space steering candidate otherwise."""
import math,json
import numpy as np
import cv2
from road_center_v1 import extract

def calibration(d):
    if not isinstance(d,dict) or d.get('enabled') is not True:return None
    size=d['image_size']; a=np.asarray(d['pixels'],dtype=float); b=np.asarray(d['ground_xy_m'],dtype=float)
    if len(size)!=2 or min(size)<40 or a.shape!=b.shape or a.ndim!=2 or a.shape[1]!=2 or len(a)<6 or not np.isfinite(a).all() or not np.isfinite(b).all():raise ValueError('need >=6 measured pairs, image size and finite coordinates')
    if np.any(a<0) or np.any(a[:,0]>=size[0]) or np.any(a[:,1]>=size[1]) or np.any(b[:,0]<=0):raise ValueError('calibration points outside image or behind robot')
    H,_=cv2.findHomography(a,b,0)
    if H is None or not np.isfinite(H).all() or abs(np.linalg.det(H))<1e-12:raise ValueError('degenerate homography')
    pred=cv2.perspectiveTransform(a.reshape(1,-1,2),H)[0]
    if np.max(np.linalg.norm(pred-b,axis=1))>.08:raise ValueError('calibration fit exceeds 8 cm (not an independent validation)')
    hull=cv2.convexHull(a.astype(np.float32));return (tuple(size),H,hull)

def stop(reason,**kw):return dict(reason=reason,v=0.,w=0.,rpm_left=0.,rpm_right=0.,motor_enabled=False,**kw)
def preview(mask,pothole,objects,route_v,route_w,cal):
    r=extract(mask)
    d=dict(road=r['reason'],pixel_error=r['error_px'],metric_calibrated=cal is not None)
    if not r['valid']:return stop('STOP_'+r['reason'],**d)
    if pothole.shape!=mask.shape:return stop('STOP_MASK_SIZE',**d)
    if np.any(pothole):return stop('STOP_POTHOLE',**d)
    if not isinstance(objects,list) or objects:return stop('STOP_OBSTACLE_OR_UNKNOWN',**d)
    if not all(math.isfinite(x) for x in (route_v,route_w)) or route_v<=0:return stop('STOP_GLOBAL_ROUTE_OR_ALIGNMENT',**d)
    if cal is None:return pixel_candidate(r,mask.shape,route_v,route_w,**d)
    size,H,hull=cal
    if tuple(size)!=(mask.shape[1],mask.shape[0]):return stop('STOP_CALIBRATION_IMAGE_SIZE',**d)
    # Require all selected center and edge points inside the measured calibration region.
    rows=[]
    for l,y,rr,c in r['rows']:
        p=[(float(l),float(y)),(float(c),float(y)),(float(rr),float(y))]
        if any(cv2.pointPolygonTest(hull,z,False)<0 for z in p):continue
        xyz=cv2.perspectiveTransform(np.array([p],dtype=float),H)[0]
        if not np.isfinite(xyz).all():continue
        left,mid,right=xyz
        if not (.25<mid[0]<5 and left[1]>right[1] and abs(left[0]-right[0])<.3):continue
        # Require 0.7 m total width as a provisional preview threshold, not measured footprint.
        if left[1]-right[1]<.7:continue
        rows.append((float(mid[0]),float(mid[1])))
    if len(rows)<3:return stop('STOP_GROUND_POINTS',**d)
    rows.sort(); target=min(rows,key=lambda p:abs(math.hypot(*p)-1.2));x,y=target
    k=2*y/(x*x+y*y)
    if abs(k)>2:return stop('STOP_LOCAL_CURVATURE',**d)
    # Global RPP must agree with local steering to within a conservative preview bound.
    if abs(k-route_w/route_v)>.9:return stop('STOP_GLOBAL_LOCAL_CONFLICT',**d)
    v=min(.15,route_v, .35/max(abs(k),1e-9), math.sqrt(.12/max(abs(k),1e-9)), .25/(1+.389/2*abs(k)))
    w=v*k; f=60/(math.pi*.2)
    return dict(reason='LOCAL_RPP_PREVIEW',v=v,w=w,rpm_left=(v-w*.389/2)*f,rpm_right=(v+w*.389/2)*f,motor_enabled=False,target_xy_m=target,local_path=rows,**d)


def pixel_candidate(r, shape, route_v, route_w, **d):
    # Image error is dimensionless, never treated as a metric path or distance.
    # Only follow an unambiguous visible corridor on a gently curving route.
    h,width=shape
    half=(width-1)/2.0
    near=float(np.median([row[3] for row in r['rows'][-3:]]))
    far=float(np.median([row[3] for row in r['rows'][:3]]))
    en=(half-near)/half; ef=(half-far)/half
    curvature=route_w/route_v
    info=dict(d,image_space_only=True,near_error=en,far_error=ef)
    if not all(math.isfinite(t) for t in (en,ef,curvature)):
        return stop('STOP_PIXEL_INVALID',**info)
    if max(abs(en),abs(ef))>.35 or abs(en-ef)>.25:
        return stop('STOP_PIXEL_CORRIDOR',**info)
    if abs(curvature)>.6:
        return stop('STOP_PIXEL_ROUTE_TURN',**info)
    # Positive pixel error means corridor is to the left (positive ROS yaw).
    e=.65*en+.35*ef
    vision_w=0. if abs(e)<.025 else .55*e
    v=min(.10,route_v)*(.65 if max(abs(en),abs(ef))>.18 else 1.)
    route_turn=v*curvature
    if abs(vision_w)>.045 and abs(route_turn)>.025 and vision_w*route_turn<0:
        return stop('STOP_GLOBAL_LOCAL_CONFLICT',**info)
    w=max(-.15,min(.15,vision_w+.35*route_turn))
    f=60/(math.pi*.2)
    return dict(reason='LOCAL_PIXEL_PREVIEW',v=v,w=w,rpm_left=(v-w*.389/2)*f,
                rpm_right=(v+w*.389/2)*f,motor_enabled=False,**info)
