#!/usr/bin/env python3
import json, time, os
from pathlib import Path
from fallback_core import Fallback, ManualRearm, gps_health
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String
from preview_core import choose

class Addon(Node):
    def __init__(self):
        super().__init__('gpsrobot_s2_preview_addon')
        self.declare_parameter('mode','STOP')
        self.mode='STOP'; self.manual=None; self.auto=None; self.last_log=0.
        self.fallback=Fallback(); self.rearm=ManualRearm(); self.gps=None
        self.declare_parameter('simulate_gps_loss',False)
        self.create_subscription(String,'/gpsrobot/diagnostics/sensor_http',self.sensor,10)
        self.create_subscription(String,'/gpsrobot/control/manual_speed_request_v1',self.raw_manual,10)
        self.create_subscription(String,'/gpsrobot/control/stop_request',self.global_stop,10)
        self.statefile=Path.home()/'GPSRobot_AI/gps_fallback_preview.json'
        self.last_save=0. # GPS_FALLBACK_V1
        self.jpeg=self.create_publisher(CompressedImage,'/gpsrobot/camera/image_raw/compressed',qos_profile_sensor_data)
        self.status=self.create_publisher(String,'/gpsrobot/diagnostics/mode_preview',10)
        self.create_subscription(Image,'/gpsrobot/ai/preview',self.image,qos_profile_sensor_data)
        self.create_subscription(TwistStamped,'/gpsrobot/diagnostics/manual_candidate',lambda m:self.cmd('manual',m),10)
        self.create_subscription(TwistStamped,'/gpsrobot/diagnostics/local_candidate',lambda m:self.cmd('auto',m),10)
        self.create_timer(.05,self.tick)
        self.get_logger().info('JPEG relay + diagnostic mode selector; NO motor output')
    def fresh(self,m,max_age):
        ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        return 0<=self.get_clock().now().nanoseconds-ns<max_age*1e9
    def image(self,m):
        if not self.fresh(m,.35) or m.encoding not in ('bgr8','rgb8'): return
        w,h,step=m.width,m.height,m.step
        if not 0<w<=1920 or not 0<h<=1080 or step<3*w or len(m.data)!=h*step: return
        try:
            a=np.frombuffer(bytes(m.data),np.uint8).reshape(h,step)[:,:3*w].copy().reshape(h,w,3)
            if m.encoding=='rgb8': a=cv2.cvtColor(a,cv2.COLOR_RGB2BGR)
            ok,jpg=cv2.imencode('.jpg',a,[cv2.IMWRITE_JPEG_QUALITY,75])
            if not ok or not self.fresh(m,.35):return
            out=CompressedImage();out.header=m.header;out.format='jpeg';out.data=jpg.tobytes();self.jpeg.publish(out)
        except (ValueError,cv2.error):return
    def cmd(self,key,m):
        if m.header.frame_id!='base_link' or not self.fresh(m,.25):
            setattr(self,key,None);return
        setattr(self,key,(time.monotonic(),m.twist.linear.x,m.twist.angular.z))
    def sensor(self,m):
        try:
            d=json.loads(m.data); ns=d['stamp_sec']*10**9+d['stamp_nanosec']
            if not isinstance(d,dict) or not 0<=self.get_clock().now().nanoseconds-ns<800_000_000: raise ValueError()
            self.gps=(time.monotonic(),d)
        except (ValueError,TypeError,KeyError,AttributeError):self.gps=None
    def raw_manual(self,m):
        if self.mode!='MANUAL': return
        try:self.rearm.receive(json.loads(m.data),time.monotonic())
        except (ValueError,TypeError,AttributeError):self.rearm.reset(time.monotonic())
    def global_stop(self,m):
        from rclpy.parameter import Parameter
        self.set_parameters([Parameter('mode',value='STOP')]); self.manual=None;self.auto=None
        self.rearm.reset(time.monotonic());self.tick()
    def tick(self):
        now=time.monotonic(); requested=self.get_parameter('mode').value
        good,cause=gps_health(self.gps,now,self.get_parameter('simulate_gps_loss').value)
        changed,stable=self.fallback.update(requested,good,cause,now)
        self.mode=self.fallback.mode
        if changed:
            self.manual=None;self.auto=None;self.rearm.reset(now)
            self.get_logger().warning('MODE '+self.mode+' | '+(self.fallback.cause or cause)+' | NO MOTOR OUTPUT')
        reason,v,w=choose(self.mode,self.manual,self.auto,now)
        if self.mode=='MANUAL' and not self.rearm.allow(self.manual,now):
            reason='WAIT_MANUAL_RELEASE_NEW_PRESS';v=w=0.
        if changed or (self.mode=='AUTO' and not good):v=w=0.
        d={'mode':self.mode,'requested_mode':requested,'reason':reason,'preview_v':v,'preview_w':w,'motor_enabled':False,'manual_candidate':self.manual is not None and now-self.manual[0]<.25,'auto_candidate':self.auto is not None and now-self.auto[0]<.25,'gps_ok':good,'gps_reason':cause,'gps_stable':stable,'fallback_latched':self.fallback.latched,'fallback_event':self.fallback.event,'fallback_cause':self.fallback.cause,'preview_only':True}
        msg=String();msg.data=json.dumps(d,allow_nan=False);self.status.publish(msg)
        if changed or now-self.last_save>=.2:
            self.last_save=now
            try:
                temp=self.statefile.with_suffix('.tmp');temp.write_text(json.dumps(dict(d,monotonic=now)));os.chmod(temp,0o600);os.replace(temp,self.statefile)
            except OSError as e:self.get_logger().error('Mode status file: '+str(e),throttle_duration_sec=5.)
        if changed or now-self.last_log>2:
            self.last_log=now;self.get_logger().info(msg.data)

def main():
    rclpy.init();n=Addon()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
