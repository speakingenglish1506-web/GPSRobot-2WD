#!/usr/bin/env python3
"""Read existing V4/V2 HTTP state; do not open USB or write Firebase."""
import math, json, urllib.request, time
from concurrent.futures import ThreadPoolExecutor

def get(port):
    try:
        with urllib.request.urlopen(f'http://127.0.0.1:{port}/state', timeout=.35) as f:
            d=json.load(f)
        return d if isinstance(d,dict) else {}
    except (OSError,ValueError): return {}

def num(v): return type(v) in (int,float) and math.isfinite(v)
def point(p): return isinstance(p,list) and len(p)==2 and all(num(v) for v in p) and -90<p[0]<90 and -180<=p[1]<=180

def validate(g,i):
    gps=g.get('valid') is True and point(g.get('raw')) and num(g.get('sigma')) and 0<g['sigma']<150
    imu=all(i.get(k) is True for k in ('valid','ready','level')) and num(i.get('enu_rad')) and abs(i['enu_rad'])<=math.pi+.001
    return dict(gps=bool(gps),imu=bool(imu),imu_warning=i.get('warning') is not False,imu_hold=i.get('hold') is True,absolute_verified=False,relative_available=bool(gps and point(g.get('relative'))),raw_position=g.get('raw') if gps else None,relative_position=g.get('relative') if gps and point(g.get('relative')) else None,source='V4_RAW_AND_V2_HEADING_PREVIEW')

def main():
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import NavSatFix,NavSatStatus
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from std_msgs.msg import String
    class Bridge(Node):
        def __init__(self):
            super().__init__('gpsrobot_v4_v2_http_bridge'); self.g=self.create_publisher(NavSatFix,'/gps/fix',10); self.h=self.create_publisher(PoseWithCovarianceStamped,'/gpsrobot/real/heading_enu_preview',10); self.s=self.create_publisher(String,'/gpsrobot/diagnostics/sensor_http',10); self.pool=ThreadPoolExecutor(max_workers=2); self.timer=self.create_timer(.2,self.tick)
        def tick(self):
            start=time.monotonic(); a=self.pool.submit(get,8768); b=self.pool.submit(get,8771); g,i=a.result(),b.result(); d=validate(g,i); d['gps_sigma_m']=g.get('sigma') if num(g.get('sigma')) else None # GPS_FALLBACK_V1
            if time.monotonic()-start>.5: d.update(gps=False,imu=False)
            stamp=self.get_clock().now().to_msg(); d.update(stamp_sec=stamp.sec,stamp_nanosec=stamp.nanosec)
            if d['gps']:
                m=NavSatFix(); m.header.stamp=stamp;m.header.frame_id='gps_link';m.status.status=NavSatStatus.STATUS_FIX;m.status.service=NavSatStatus.SERVICE_GPS;m.latitude,m.longitude=g['raw'];m.altitude=float('nan');m.position_covariance=[g['sigma']**2,0.,0.,0.,g['sigma']**2,0.,0.,0.,1e6];m.position_covariance_type=NavSatFix.COVARIANCE_TYPE_APPROXIMATED;self.g.publish(m)
            if d['imu'] and not d['imu_warning']:
                m=PoseWithCovarianceStamped();m.header.stamp=stamp;m.header.frame_id='map';a=i['enu_rad'];m.pose.pose.orientation.z=math.sin(a/2);m.pose.pose.orientation.w=math.cos(a/2);m.pose.covariance=[0.]*36
                for idx in (0,7,14,21,28):m.pose.covariance[idx]=1e6
                m.pose.covariance[35]=math.radians(20)**2;self.h.publish(m)
            s=String();s.data=json.dumps(d);self.s.publish(s)
    rclpy.init();n=Bridge()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.pool.shutdown();n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
