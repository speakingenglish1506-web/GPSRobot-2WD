#!/usr/bin/env python3
"""Measure floor homography using existing raw ROS image. Preview configuration only."""
import argparse
import datetime
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import time
import cv2
import numpy as np


def points(distances, half_width):
    return np.array([(x,y) for x in distances for y in (half_width,0.,-half_width)], dtype=np.float64)


def fit(pixels, ground, size):
    a=np.asarray(pixels,dtype=np.float64); b=np.asarray(ground,dtype=np.float64)
    if a.shape!=(9,2) or b.shape!=(9,2) or not np.isfinite(a).all() or not np.isfinite(b).all():
        raise ValueError('Need nine finite point pairs')
    if np.any(a<0) or np.any(a[:,0]>=size[0]) or np.any(a[:,1]>=size[1]):
        raise ValueError('Click outside image')
    if min(np.linalg.norm(a[i]-a[j]) for i in range(9) for j in range(i))<6:
        raise ValueError('Points too close or repeated')
    if cv2.contourArea(cv2.convexHull(a.astype(np.float32)))<500:
        raise ValueError('Calibration area too small')
    # Fit near/far rows; check middle row independently, then refit all nine.
    train=[0,1,2,6,7,8]; check=[3,4,5]
    def solve(ids):
        H,_=cv2.findHomography(a[ids],b[ids],0)
        if H is None or not np.isfinite(H).all() or abs(np.linalg.det(H))<1e-12:
            raise ValueError('Degenerate homography')
        return H
    def errors(H,ids):
        out=cv2.perspectiveTransform(a[ids].reshape(1,-1,2),H)[0]
        return np.linalg.norm(out-b[ids],axis=1)
    validation=float(max(errors(solve(train),check)))
    if not math.isfinite(validation) or validation>.08:
        raise ValueError(f'Middle-row check {validation:.3f} m > 0.08 m; measure/click again')
    H=solve(list(range(9))); residual=float(max(errors(H,list(range(9)))))
    if not math.isfinite(residual) or residual>.08:
        raise ValueError(f'Fit error {residual:.3f} m > 0.08 m')
    return validation,residual


def selftest():
    b=points([1.,2.,3.],.5)
    a=np.array([(320-220*y/x,170+210/x) for x,y in b])
    val,res=fit(a,b,(640,480)); assert max(val,res)<1e-6
    bad=a.copy();bad[4,0]+=80
    try:fit(bad,b,(640,480))
    except ValueError:pass
    else:raise AssertionError('Bad middle-row point accepted')
    try:fit(np.tile(a[0],(9,1)),b,(640,480))
    except ValueError:pass
    else:raise AssertionError('Repeated points accepted')
    print('PASS synthetic projection, middle-row rejection, duplicate rejection')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--distances',type=float,nargs=3,default=[1.,2.,3.],metavar=('NEAR','MID','FAR'))
    p.add_argument('--half-width',type=float,default=.5)
    p.add_argument('--self-test',action='store_true')
    args=p.parse_args()
    if args.self_test:selftest();return
    if not all(math.isfinite(v) for v in [*args.distances,args.half_width]) or not (0<args.distances[0]<args.distances[1]<args.distances[2]<=5 and .1<=args.half_width<=3):p.error('Invalid measured grid')
    download=Path(subprocess.check_output(['xdg-user-dir','DOWNLOAD'],text=True).strip())
    config=download/'GPSRobot_FULL_INTEGRATION_V1/calibration.json'
    if not config.is_file():raise SystemExit(f'Missing {config}')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage
    rclpy.init(); n=Node('gpsrobot_calibration_capture')
    latest=None; frozen=None; clicks=[]; quality=None; message='SPACE: freeze frame | Q: quit'; last_rx=0.
    ground=points(args.distances,args.half_width)
    def receive(m):
        nonlocal latest,last_rx
        age=n.get_clock().now().nanoseconds-(m.header.stamp.sec*10**9+m.header.stamp.nanosec)
        if not 0<=age<500_000_000:return
        frame=cv2.imdecode(np.frombuffer(m.data,dtype=np.uint8),cv2.IMREAD_COLOR)
        if frame is not None and frame.shape[:2]==(480,640):latest=frame;last_rx=time.monotonic()
    sub=n.create_subscription(CompressedImage,'/gpsrobot/camera/image_raw/compressed',receive,qos_profile_sensor_data)
    title='GPSRobot floor calibration - MOTOR POWER OFF'
    def mouse(event,x,y,flags,param):
        nonlocal quality,message
        if event!=cv2.EVENT_LBUTTONDOWN or frozen is None or len(clicks)>=9:return
        if y>=480:return
        clicks.append((x,y)); quality=None
        if len(clicks)==9:
            try:
                quality=fit(clicks,ground,(640,480));message=f'Check {quality[0]*100:.1f} cm | fit {quality[1]*100:.1f} cm | S: save PREVIEW'
            except ValueError as e:message=str(e)+' | U: undo / R: reset'
    print('POWER OFF. Measure from midpoint of drive axle, x forward, y left. Click near row L-C-R, middle L-C-R, far L-C-R.',flush=True)
    print(ground,flush=True)
    try:
        cv2.namedWindow(title,cv2.WINDOW_AUTOSIZE);cv2.setMouseCallback(title,mouse)
        while rclpy.ok():
            rclpy.spin_once(n,timeout_sec=.03)
            frame=(frozen if frozen is not None else latest if time.monotonic()-last_rx<.5 else None)
            canvas=np.zeros((570,640,3),np.uint8)
            if frame is not None:canvas[:480]=frame
            else:cv2.putText(canvas,'Waiting for fresh raw ROS camera frame',(35,240),cv2.FONT_HERSHEY_SIMPLEX,.65,(0,180,255),2)
            for i,(x,y) in enumerate(clicks):
                cv2.circle(canvas,(x,y),5,(0,255,255),2);cv2.putText(canvas,str(i+1),(x+6,y-6),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,255,255),2)
            if frozen is not None and len(clicks)<9:
                i=len(clicks); x,y=ground[i]; line=f'Click P{i+1}: x={x:.2f}m, y={y:+.2f}m ({["LEFT","CENTER","RIGHT"][i%3]})'
            else:line='SPACE freeze | U undo | R reset | Q exit'
            cv2.putText(canvas,line,(10,507),cv2.FONT_HERSHEY_SIMPLEX,.52,(255,255,255),1)
            cv2.putText(canvas,message[:100],(10,539),cv2.FONT_HERSHEY_SIMPLEX,.43,(0,220,255),1)
            cv2.imshow(title,canvas);k=cv2.waitKey(1)&255
            if k in (27,ord('q')):break
            if k==32 and latest is not None and time.monotonic()-last_rx<.5:
                frozen=latest.copy();clicks=[];quality=None;message='Click measured points in displayed order'
            if k==ord('u') and clicks:clicks.pop();quality=None;message='Point removed'
            if k==ord('r'):frozen=None;clicks=[];quality=None;message='SPACE: freeze fresh frame'
            if k==ord('s') and quality is not None and len(clicks)==9:
                d=dict(enabled=True,image_size=[640,480],pixels=clicks,ground_xy_m=ground.tolist(),note='Measured floor plane, PREVIEW ONLY. Not physical safety validation.',middle_row_max_error_m=quality[0],fit_max_error_m=quality[1])
                backup=config.with_name(config.name+'.bak.'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'));shutil.copy2(config,backup)
                temp=config.with_suffix('.tmp');temp.write_text(json.dumps(d,indent=2));os.replace(temp,config)
                print(f'CALIBRATION SAVED (PREVIEW ONLY): {config}\nBackup: {backup}\nMiddle-row check: {quality[0]:.4f} m',flush=True);break
    except KeyboardInterrupt:pass
    finally:cv2.destroyAllWindows();n.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
