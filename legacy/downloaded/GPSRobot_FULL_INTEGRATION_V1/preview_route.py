#!/usr/bin/env python3
"""Read a dedicated preview route; never writes command or motor topics."""
import json,math,time,sys
from route_binding import valid_id, ROUTE_TTL_SEC # MAP_START_V5 ROUTE_TIMING_V5_2
from pathlib import Path

def validated(d,now):
    if not isinstance(d,dict) or d.get('mode')!='PREVIEW_ONLY' or d.get('active') is not True or not valid_id(d.get('route_id')):return None
    ts=d.get('updated_at'); a=d.get('waypoints')
    if type(ts) not in (float,int) or not math.isfinite(ts) or not -2<=now-ts/1000<=ROUTE_TTL_SEC:return None
    if not isinstance(a,list) or not 4<=len(a)<=2000 or len(a)%2 or not all(type(x) in (int,float) and math.isfinite(x) for x in a):return None
    if any(not -90<=x<=90 for x in a[::2]) or any(not -180<=x<=180 for x in a[1::2]):return None
    return (d['route_id'],[float(x) for x in a])

def rejection_reason(d, now):
    if not isinstance(d,dict):return 'NO_ROUTE'
    if d.get('active') is not True:return 'ROUTE_INACTIVE'
    if d.get('mode')!='PREVIEW_ONLY' or not valid_id(d.get('route_id')):return 'ROUTE_ID_OR_MODE_INVALID'
    ts=d.get('updated_at')
    if type(ts) not in (float,int) or not math.isfinite(ts):return 'ROUTE_TIMESTAMP_INVALID'
    if now-ts/1000 < -2:return 'ROUTE_TIMESTAMP_FUTURE'
    if now-ts/1000 > ROUTE_TTL_SEC:return 'ROUTE_EXPIRED'
    return 'ROUTE_COORDINATES_INVALID'

def main():
    sys.path.insert(0,str(Path.home()/'GPSRobot_Project/firebase'))
    from firebase_credentials import load_firebase_credentials
    from firebase_command_monitor import Firebase
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
    from std_msgs.msg import Float64MultiArray,String
    key,email,password=load_firebase_credentials();fb=Firebase(key,email,password);del password
    if not callable(getattr(fb,'get',None)):raise RuntimeError('Existing Firebase class does not expose get(path); use normal-route mode')
    class Route(Node):
        def __init__(self):
            super().__init__('gpsrobot_preview_route_receiver'); self.pub=self.create_publisher(Float64MultiArray,'/gpsrobot/real/waypoints',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE));self.s=self.create_publisher(String,'/gpsrobot/diagnostics/route_preview_health',10);self.last=None; self.published_ns=None; self.last_reason=None; self.timer=self.create_timer(1.,self.tick)
        def tick(self):
            try:
                d=fb.get('robot/route_preview_v1'); now=time.time(); a=validated(d,now)
                reason='ROUTE_OK' if a else rejection_reason(d,now)
            except Exception as e:
                a=None; reason='FIREBASE_READ_ERROR_'+type(e).__name__
            if reason!=self.last_reason:
                self.get_logger().info(reason);self.last_reason=reason
            if a!=self.last:
                self.last=a
                self.published_ns=self.get_clock().now().nanoseconds if a else None
                m=Float64MultiArray();m.data=a[1] if a else [];self.pub.publish(m)
            st=self.get_clock().now().to_msg();m=String();m.data=json.dumps(dict(valid=a is not None,reason=reason,route_id=a[0] if a else None,published_ns=self.published_ns,goal=a[1][-2:] if a else None,stamp_sec=st.sec,stamp_nanosec=st.nanosec));self.s.publish(m)
    rclpy.init();n=Route()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
