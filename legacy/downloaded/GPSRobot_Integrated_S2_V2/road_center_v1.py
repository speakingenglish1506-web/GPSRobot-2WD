#!/usr/bin/env python3
"""Image-space road center preview. No motor, USB, Firebase, or metric pose output."""
import argparse
import json
import time
import math
import numpy as np
import cv2


def extract(mask):
    h, w = mask.shape
    def invalid(reason):
        return {'valid': False, 'reason': reason, 'rows': [], 'error_px': None, 'error_normalized': None}
    if min(h,w) < 40:
        return invalid('IMAGE_TOO_SMALL')
    b = np.uint8(mask > 0)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(b, 8)
    # Select only a dominant connected region reaching the near-field ROI.
    near = labels[int(.70*h):int(.94*h), :]
    counts = np.bincount(near.ravel(), minlength=n)
    counts[0] = 0
    ids = np.argsort(counts)[::-1]
    if not len(ids) or counts[ids[0]] < .025*h*w:
        return invalid('NO_NEAR_ROAD')
    k = int(ids[0])
    if len(ids)>1 and counts[ids[1]] > .35*counts[k]:
        return invalid('MULTIPLE_ROAD_REGIONS')
    if stats[k,cv2.CC_STAT_AREA] < .04*h*w:
        return invalid('ROAD_TOO_SMALL')
    rows=[]
    for fraction in np.linspace(.50,.86,10):
        y = int(round(fraction*(h-1)))
        xs = np.flatnonzero(labels[y]==k)
        if len(xs)==0: continue
        runs = np.split(xs, np.flatnonzero(np.diff(xs)>1)+1)
        runs = sorted(runs,key=len,reverse=True)
        if len(runs)>1 and len(runs[1]) >= max(4,.15*len(runs[0])):
            return invalid('AMBIGUOUS_ROW')
        r=runs[0]; l,rr=int(r[0]),int(r[-1])
        # Edge touching means the respective road boundary is not observed.
        if l<=1 or rr>=w-2 or rr-l < .08*w: continue
        rows.append([l,y,rr,(l+rr)/2.0])
    if len(rows)<5 or rows[-1][1]<.73*h or rows[0][1]>.65*h:
        return invalid('INSUFFICIENT_VISIBLE_EDGES')
    for a,b in zip(rows,rows[1:]):
        if abs(a[3]-b[3])>.14*w or b[1]-a[1]>.13*h:
            return invalid('DISCONTINUOUS_CENTER')
    # Image coordinate error: positive means target lies to image left.
    near_rows=rows[-3:]
    target=float(np.median([r[3] for r in near_rows]))
    err=(w-1)/2-target
    return {'valid':True,'reason':'ROAD_CENTER_PREVIEW','rows':rows,
            'error_px':float(err),'error_normalized':float(err/((w-1)/2))}


def decode(msg, channels):
    allowed=('mono8','8uc1') if channels==1 else ('bgr8','rgb8')
    if msg.encoding.lower() not in allowed or msg.width<=0 or msg.height<=0:
        raise ValueError('unsupported image encoding/dimensions: '+str(msg.encoding))
    width,height,step=msg.width,msg.height,msg.step
    if step < width*channels or len(msg.data)<height*step:
        raise ValueError('invalid image stride/data')
    a=np.frombuffer(bytes(msg.data),np.uint8,count=height*step).reshape(height,step)
    a=a[:,:width*channels].copy()
    if channels==1: return a.reshape(height,width)
    a=a.reshape(height,width,3)
    return cv2.cvtColor(a,cv2.COLOR_RGB2BGR) if msg.encoding.lower()=='rgb8' else a


def overlay(mask, result, image=None, stale=False):
    h,w=mask.shape
    out=image.copy() if image is not None and image.shape[:2]==mask.shape else np.zeros((h,w,3),np.uint8)
    if image is None or image.shape[:2]!=mask.shape:
        out[mask>0]=(45,100,45)
    valid=result['valid'] and not stale
    if valid:
        rows=result['rows']
        for idx,color in [(0,(0,230,0)),(2,(0,230,0)),(3,(0,220,255))]:
            pts=np.array([[round(r[idx]),r[1]] for r in rows],np.int32)
            cv2.polylines(out,[pts],False,color,3,cv2.LINE_AA)
        for l,y,r,c in rows:
            cv2.circle(out,(round(c),y),4,(0,220,255),-1)
        error=result['error_normalized']
        direction='LEFT' if error>.035 else 'RIGHT' if error<-.035 else 'CENTER'
        label=f'ROAD CENTER | {direction} | {result["error_px"]:+.1f} px'
    else:
        label='INVALID | '+('STALE FRAME' if stale else result['reason'])
    cx=(w-1)//2
    cv2.line(out,(cx,int(.90*h)),(cx,h-1),(255,255,255),2)
    cv2.rectangle(out,(0,0),(w,min(60,h)),(20,20,20),-1)
    scale=max(.35,min(.7,w/850))
    cv2.putText(out,label,(8,22),cv2.FONT_HERSHEY_SIMPLEX,scale,(0,230,255) if valid else (80,80,255),1,cv2.LINE_AA)
    cv2.putText(out,'PIXEL PREVIEW ONLY - NO MOTOR CONTROL',(8,46),cv2.FONT_HERSHEY_SIMPLEX,scale,(255,255,255),1,cv2.LINE_AA)
    return out


def self_test():
    h,w=480,640
    def road(cx):
        m=np.zeros((h,w),np.uint8)
        cv2.fillPoly(m,[np.array([[cx-40,180],[cx+40,180],[cx+170,470],[cx-170,470]],np.int32)],255)
        return m
    cases=[('center',road(320),True,0),('left',road(230),True,1),('right',road(410),True,-1),
           ('empty',np.zeros((h,w),np.uint8),False,None),('clipped',np.full((h,w),255,np.uint8),False,None)]
    split=road(320); split[:,300:340]=0
    cases.append(('split',split,False,None))
    for name,m,valid,sign in cases:
        r=extract(m); assert r['valid']==valid,(name,r)
        if valid:
            e=r['error_normalized']; assert (abs(e)<.02 if sign==0 else sign*e>.1),(name,e)
        out=overlay(m,r); assert out.shape==(h,w,3)
        print('PASS',name,r['reason'],r['error_px'])
    # Verify stride handling and RGB conversion independent of ROS.
    from types import SimpleNamespace
    x=SimpleNamespace(encoding='mono8',width=2,height=2,step=3,data=bytes([1,2,99,3,4,99]))
    assert decode(x,1).tolist()==[[1,2],[3,4]]
    x=SimpleNamespace(encoding='rgb8',width=1,height=1,step=3,data=bytes([1,2,3]))
    assert decode(x,3).tolist()==[[[3,2,1]]]
    print('PASS image decoding')


def run(headless):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    class RoadCenter(Node):
        def __init__(self):
            super().__init__('gpsrobot_road_center_preview')
            self.sub_mask=self.create_subscription(Image,'/gpsrobot/ai/road_mask',self.on_mask,qos_profile_sensor_data)
            self.sub_preview=self.create_subscription(Image,'/gpsrobot/ai/preview',self.on_preview,qos_profile_sensor_data)
            self.pub=self.create_publisher(String,'/gpsrobot/diagnostics/road_center',10)
            self.pub_img=self.create_publisher(Image,'/gpsrobot/diagnostics/road_center_image',qos_profile_sensor_data)
            self.timer=self.create_timer(.2,self.tick)
            self.mask=None; self.header=None; self.result=None; self.last_mask=0.; self.last_log=0.; self.preview=None; self.preview_key=None; self.mask_key=None
            self.get_logger().info('ROAD CENTER PREVIEW ONLY. Waiting for AI road mask. No motor output.')
        @staticmethod
        def key(msg): return (msg.header.stamp.sec,msg.header.stamp.nanosec,msg.header.frame_id)
        def on_preview(self,msg):
            try: self.preview=decode(msg,3); self.preview_key=self.key(msg)
            except ValueError: self.preview=None; self.preview_key=None
        def on_mask(self,msg):
            try:
                self.mask=decode(msg,1); self.result=extract(self.mask)
                self.header=msg.header; self.mask_key=self.key(msg); self.last_mask=time.monotonic()
            except (ValueError,cv2.error) as exc:
                self.mask=None; self.result=None; self.last_mask=0.
                self.get_logger().warning(str(exc))
        def tick(self):
            now=time.monotonic()
            age=now-self.last_mask if self.last_mask else None
            source_age=None
            if self.header is not None:
                ns=self.header.stamp.sec*1_000_000_000+self.header.stamp.nanosec
                if ns>0: source_age=(self.get_clock().now().nanoseconds-ns)/1e9
            stale=age is None or age>2 or source_age is None or not (-.2<=source_age<=2)
            result=self.result if self.result is not None else {'valid':False,'reason':'WAIT_ROAD_MASK','rows':[],'error_px':None,'error_normalized':None}
            payload={k:v for k,v in result.items() if k!='rows'}
            if stale:
                payload.update(valid=False,reason='STALE_ROAD_MASK' if self.result is not None else 'WAIT_ROAD_MASK',error_px=None,error_normalized=None)
            payload.update(mode='IMAGE_PREVIEW_ONLY',motor_enabled=False,metric_calibrated=False,source_age_sec=source_age,receive_age_sec=age,rows=len(result['rows']) if payload['valid'] else 0)
            s=String(); s.data=json.dumps(payload,allow_nan=False); self.pub.publish(s)
            if now-self.last_log>=2:
                self.get_logger().info(s.data); self.last_log=now
            if self.mask is None: return
            frame=overlay(self.mask,result,self.preview if self.preview_key==self.mask_key else None,stale)
            m=Image(); m.header=self.header; m.height,m.width=frame.shape[:2]; m.encoding='bgr8'; m.is_bigendian=0; m.step=m.width*3; m.data=frame.tobytes(); self.pub_img.publish(m)
            if not headless:
                cv2.imshow('GPSRobot - Road Center V1 (preview)',frame)
                cv2.waitKey(1)
    rclpy.init(); node=RoadCenter()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        if not headless: cv2.destroyAllWindows()

if __name__=='__main__':
    p=argparse.ArgumentParser(); p.add_argument('--self-test',action='store_true'); p.add_argument('--headless',action='store_true'); a=p.parse_args()
    if a.self_test: self_test()
    else: run(a.headless)
