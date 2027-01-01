#!/usr/bin/env python3
import json, math, time, os
from pathlib import Path
from local_core import calibration,preview,stop
from road_center_v1 import decode

def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from sensor_msgs.msg import Image
    from geometry_msgs.msg import TwistStamped,PoseStamped
    from nav_msgs.msg import Path as RosPath
    class Fusion(Node):
        def __init__(self):
            super().__init__('gpsrobot_full_local_preview');self.cache={};self.cal=calibration(json.loads(Path(os.environ["GPSROBOT_CALIBRATION"]).read_text()));self.last=0.;self.route_mode=os.environ.get('GPSROBOT_ROUTE_MODE','normal-route')
            self.pub=self.create_publisher(String,'/gpsrobot/diagnostics/full_integration',10);self.tw=self.create_publisher(TwistStamped,'/gpsrobot/diagnostics/local_candidate',10);self.path=self.create_publisher(RosPath,'/gpsrobot/diagnostics/local_path',10)
            for key,topic,typ,qos in [('road','/gpsrobot/ai/road_mask',Image,qos_profile_sensor_data),('pothole','/gpsrobot/ai/pothole_mask',Image,qos_profile_sensor_data),('objects','/gpsrobot/ai/obstacles',String,qos_profile_sensor_data),('ai','/gpsrobot/ai/status',String,qos_profile_sensor_data),('sensor','/gpsrobot/diagnostics/sensor_http',String,10),('route','/gpsrobot/diagnostics/align_candidate',TwistStamped,10)]:
                self.create_subscription(typ,topic,lambda m,k=key:self.receive(k,m),qos)
            self.create_subscription(String,'/gpsrobot/diagnostics/route_preview_health',lambda m:self.receive('route_health',m),10)
            self.create_timer(.2,self.tick)
        def receive(self,k,m):
            try:
                if k in ('road','pothole'): stamp=(m.header.stamp.sec,m.header.stamp.nanosec);data=decode(m,1)
                elif k=='route':stamp=(m.header.stamp.sec,m.header.stamp.nanosec);data=(m.twist.linear.x,m.twist.angular.z)
                else:data=json.loads(m.data);stamp=(int(data['stamp_sec']),int(data['stamp_nanosec']))
                if not isinstance(data,dict) and k in ('objects','ai','sensor'):raise ValueError()
                t=time.monotonic();bucket=self.cache.setdefault(k,{});bucket[stamp]=(t,data)
                for old,(received,_) in list(bucket.items()):
                    if t-received>2. or len(bucket)>20:bucket.pop(old,None)
            except (ValueError,TypeError,KeyError,AttributeError):self.cache.pop(k,None)
        def fresh(self,k):
            n=self.get_clock().now().nanoseconds; t=time.monotonic()
            # Route health is a 1 Hz Firebase poll. Keep high-rate sensor/control data at 0.5 s.
            limit=2.5 if k=='route_health' else .5 # ROUTE_TIMING_V5_2
            return {s:d for s,(r,d) in self.cache.get(k,{}).items() if 0<=t-r<limit and 0<=(n-s[0]*10**9-s[1])/1e9<limit}
        def latest(self,k):
            v=self.fresh(k);return v[max(v)] if v else None
        def evaluate(self):
            groups=[self.fresh(k) for k in ('road','pothole','objects','ai')];keys=set(groups[0]).intersection(*groups[1:]);s=self.latest('sensor');route=self.latest('route')
            if self.route_mode=='preview-route':
                health=self.latest('route_health')
                if not (health or {}).get('valid'):return stop('WAIT_PREVIEW_ROUTE',route_reason=(health or {}).get('reason','ROUTE_HEALTH_STALE'))
            if not keys:return stop('WAIT_SYNC_AI',gps_ok=bool(s and s.get('gps')),imu_ok=bool(s and s.get('imu')))
            road,pot,obj,ai=[a[max(keys)] for a in groups]
            if ai.get('camera_ok') is not True or (self.latest('ai') or {}).get('camera_ok') is not True:return stop('STOP_CAMERA')
            if not s or s.get('gps') is not True or s.get('imu') is not True or s.get('imu_warning') is not False or s.get('imu_hold') is True:return stop('STOP_GPS_OR_IMU')
            if ai.get('road_detected') is not True:return stop('STOP_NO_ROAD')
            if route is None:return stop('WAIT_GLOBAL_RPP')
            if not isinstance(obj.get('objects'),list) or ai.get('obstacle_count')!=len(obj['objects']):return stop('STOP_OBSTACLE_DATA')
            return preview(road,pot,obj['objects'],*route,self.cal)
        def tick(self):
            try:d=self.evaluate()
            except Exception as e:d=stop('STOP_INVALID_INPUT',detail=type(e).__name__)
            st=self.get_clock().now().to_msg(); d.update(mode='PREVIEW_ONLY',absolute_heading_verified=False,physical_safety_verified=False,stamp_sec=st.sec,stamp_nanosec=st.nanosec);m=String();m.data=json.dumps(d,allow_nan=False);self.pub.publish(m)
            t=TwistStamped();t.header.stamp=self.get_clock().now().to_msg();t.header.frame_id='base_link';t.twist.linear.x=d['v'];t.twist.angular.z=d['w'];self.tw.publish(t)
            p=RosPath();p.header=t.header
            for x,y in d.get('local_path',[]):a=PoseStamped();a.header=t.header;a.pose.position.x=x;a.pose.position.y=y;a.pose.orientation.w=1.;p.poses.append(a)
            self.path.publish(p)
            if time.monotonic()-self.last>2:self.get_logger().info(m.data);self.last=time.monotonic()
    rclpy.init();n=Fusion()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
