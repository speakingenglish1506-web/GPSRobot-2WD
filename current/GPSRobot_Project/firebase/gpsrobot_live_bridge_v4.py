#!/usr/bin/env python3
"""Preview telemetry only. Never writes robot/command or robot/telemetry."""
import json, math, sys, time, urllib.request
from pathlib import Path
PATH = 'robot/sensor_preview_v3'

def state(port):
    try:
        with urllib.request.urlopen(f'http://127.0.0.1:{port}/state', timeout=.7) as response:
            d=json.load(response)
        return d if isinstance(d,dict) else {}
    except (OSError, ValueError): return {}

def number(v):
    return float(v) if type(v) in (int,float) and math.isfinite(v) else None

def point(p):
    if not isinstance(p,(list,tuple)) or len(p)!=2: return None
    a,b=map(number,p)
    if a is None or b is None or not -90<=a<=90 or not -180<=b<=180:return None
    return {'lat':a,'lon':b}

def payload(g,i):
    raw=point(g.get('raw')) if g.get('valid') is True else None
    rel=point(g.get('relative')) if raw else None
    h=number(i.get('estimate'))
    ready=i.get('ready') is True and i.get('valid') is True and i.get('level') is True and h is not None and 0<=h<360
    return {'active':True,'updated_at':{'.sv':'timestamp'},'source':'V4_V2_PREVIEW_ONLY',
            'gps':{'valid':raw is not None,'raw':raw,'relative':rel,'sigma_m':number(g.get('sigma'))},
            'imu':{'ready':ready,'bearing_deg':h if ready else None,'enu_rad':number(i.get('enu_rad')) if ready else None,
                   'gz_deg_s':number(i.get('gz')) if ready else None,'warning':i.get('warning') is True,
                   'hold':i.get('hold') is True,'absolute_verified':False}}

def mode_status(): # GPS_FALLBACK_V1
    try:
        d=json.loads((Path.home()/'GPSRobot_AI/gps_fallback_preview.json').read_text())
        if not 0<=time.monotonic()-d['monotonic']<1. or d.get('motor_enabled') is not False or d.get('preview_only') is not True:return None
        return {k:d[k] for k in ('mode','requested_mode','reason','gps_ok','gps_reason','gps_stable','fallback_latched','fallback_event','fallback_cause','preview_only','motor_enabled')}
    except (OSError,ValueError,TypeError,KeyError):return None


import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String, Float64MultiArray

class LiveBridge(Node):
    def __init__(self):
        super().__init__("gpsrobot_live_bridge_v4")
        self.fix = None
        self.fix_at = 0.0
        self.status = {}
        self.status_at = 0.0
        self.heading = {}
        self.heading_at = 0.0
        self.route_id = None
        self.initialized = False
        self.route_active = False

        self.create_subscription(
            NavSatFix,
            "/gpsrobot/real/gps_fix_v3",
            self.on_fix, qos_profile_sensor_data)

        self.create_subscription(
            String,
            "/gpsrobot/real/gps_status_v3",
            self.on_status, 10)

        self.create_subscription(
            String,
            "/gpsrobot/real/heading_enu_status_v4",
            self.on_heading, 10)

        self.route_pub = self.create_publisher(
            Float64MultiArray,
            "/gpsrobot/nav/waypoints", 10)

    def on_fix(self, msg):
        lat, lon = msg.latitude, msg.longitude
        self.fix = [lat, lon] if (
            msg.status.status >= 0
            and math.isfinite(lat)
            and math.isfinite(lon)
            and -90 <= lat <= 90
            and -180 <= lon <= 180
        ) else None
        self.fix_at = time.monotonic()

    def on_status(self, msg):
        try:
            self.status = json.loads(msg.data)
            self.status_at = time.monotonic()
        except ValueError:
            self.status = {}

    def on_heading(self, msg):
        try:
            self.heading = json.loads(msg.data)
            self.heading_at = time.monotonic()
        except ValueError:
            self.heading = {}

    def pump(self):
        end = time.monotonic() + 0.2
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def gps(self):
        now = time.monotonic()
        valid = (
            self.fix is not None
            and now - self.fix_at <= 1.0
            and now - self.status_at <= 1.0
            and self.status.get("valid") is True
        )
        e = number(self.status.get("sigma_e"))
        n = number(self.status.get("sigma_n"))
        return {
            "valid": valid,
            "raw": self.fix if valid else None,
            "relative": None,
            "sigma": max(e, n) if e is not None and n is not None else None
        }

    def imu(self):
        i = state(8771)
        age = number(i.get("sample_age_s"))
        if age is None or not 0 <= age <= 0.25:
            i["ready"] = False

        h = self.heading
        if (
            i.get("ready") is True
            and i.get("valid") is True
            and i.get("hold") is not True
            and time.monotonic() - self.heading_at <= 0.35
            and h.get("valid") is True
            and h.get("aligned") is True
            and h.get("generation") == i.get("generation")
        ):
            yaw = number(h.get("yaw_enu_rad"))
            if yaw is not None:
                i["estimate"] = (90 - math.degrees(yaw)) % 360
                i["enu_rad"] = yaw

        # Heading is still provisional.
        i["warning"] = True
        return i

    def clear_route(self):
        if self.route_active:
            self.route_pub.publish(Float64MultiArray())
            self.route_active = False
            print("LIVE ROUTE CLEARED", flush=True)

    def route(self, d):
        rid = d.get("route_id") if isinstance(d, dict) else None

        if not self.initialized:
            self.initialized = True
            self.route_id = rid
            print("LIVE: old route ignored", flush=True)
            return

        if not isinstance(d, dict) or d.get("active") is not True:
            self.clear_route()
            self.route_id = None
            return

        if not isinstance(rid, str) or not rid:
            self.clear_route()
            return

        if rid == self.route_id:
            return

        self.clear_route()

        p = d.get("waypoints")
        valid = (
            d.get("mode") == "PREVIEW_ONLY"
            and isinstance(p, list)
            and 4 <= len(p) <= 2000
            and len(p) % 2 == 0
            and all(number(v) is not None for v in p)
        )

        if valid:
            valid = all(
                -90 <= p[k] <= 90
                and -180 <= p[k+1] <= 180
                for k in range(0, len(p), 2)
            )

        if not valid:
            self.route_id = rid
            print("LIVE ROUTE REJECTED", flush=True)
            return

        if self.route_pub.get_subscription_count() != 1:
            print("LIVE: waiting for RPP subscriber", flush=True)
            return

        msg = Float64MultiArray()
        msg.data = [float(v) for v in p]
        self.route_pub.publish(msg)
        self.route_id = rid
        self.route_active = True

        print(
            "LIVE ROUTE SENT | POINTS:", len(p)//2,
            "| ID:", rid, flush=True
        )


def main():
    root=Path.home()/'GPSRobot_Project'/'firebase'
    sys.path.insert(0,str(root))
    from firebase_credentials import load_firebase_credentials
    from firebase_command_monitor import Firebase
    key,email,password=load_firebase_credentials()
    try: fb=Firebase(key,email,password)
    finally: del password
    print('PREVIEW ONLY -> '+PATH+' | Ctrl+C để dừng',flush=True)
    rclpy.init()
    node = LiveBridge()
    last=0
    try:
        while True:
            start=time.monotonic()
            node.pump()
            d=payload(node.gps(),node.imu())
            try:
                d['mode_safety'] = {
                    'mode': 'MANUAL',
                    'preview_only': True,
                    'motor_enabled': False,
                    'fallback_latched': False
                }
                fb.put(PATH,d)
                node.route(fb.get('robot/route_preview_v1'))
                if start-last>=5:
                    print('Firebase OK | GPS:',d['gps']['valid'],'V4:',bool(d['gps']['relative']),'IMU:',d['imu']['bearing_deg'],flush=True)
                    last=start
            except Exception as exc:
                print('Firebase lỗi:',type(exc).__name__,'HTTP',getattr(exc,'code','-'),flush=True)
                node.clear_route()
                time.sleep(2)
            time.sleep(max(0,1-(time.monotonic()-start)))
    except KeyboardInterrupt: pass
    finally:
        node.clear_route()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        try:fb.put(PATH,{'active':False,'updated_at':{'.sv':'timestamp'}})
        except Exception:pass
if __name__=='__main__':main()
