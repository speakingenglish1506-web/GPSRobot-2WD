#!/usr/bin/env python3
"""Unified S2 development candidate. All ROS outputs are diagnostic ONLY.
Never opens serial or launches existing hardware. Explicitly disallows live AUTO.
"""
import argparse, ast, importlib, json, math, os, re, shutil, subprocess, sys, time, uuid
from pathlib import Path
ROOT=Path.home()/"GPSRobot_Project"
V_LIMIT,W_LIMIT=100,120
OUT="/gpsrobot/diagnostics/unified_s2_candidate_v2"
STATUS="/gpsrobot/diagnostics/unified_s2_status_v2"
AUTH="/gpsrobot/diagnostics/unified_s2_authorization_v2"
RUN_STATES={"ALIGN","ALIGN_WAIT_STOP","TRACK","BRAKE_CORNER","TURN_CORNER","BRAKE_GOAL","WAIT_STOP"}

def load_rpp(root=ROOT):
    sys.path.insert(0,str(root/"navigation/real"))
    from rpp_core_v4 import Controller,build_plan
    return Controller,build_plan

class ManualGate:
    SPEEDS = {'STOP': (0,0), 'FORWARD': (1,0), 'BACK': (-1,0), 'LEFT': (0,1), 'RIGHT': (0,-1)}
    def __init__(self):
        self.command = (0.0, 0.0)
        self.received = None
        self.session = None
        self.retired = set()
        self.seq = -1
        self.press = 0
        self.blocked_press = 0
        self.needs_release = True
        self.locked = False
        self.event = None
        self.speed = 8
        self.turn = 40

    def stop(self, lock=False, reason=None):
        self.command = (0.0, 0.0)
        self.received = None
        self.blocked_press = max(self.blocked_press, self.press)
        self.needs_release = True
        self.locked = self.locked or lock
        if reason and self.session is not None:
            self.event = {'session': self.session, 'press': self.press, 'reason': reason}

    def expire(self, now):
        if self.received is not None and now - self.received >= 250_000_000:
            self.stop(reason='request watchdog')

    def accept(self, data, now):
        self.expire(now)
        if self.locked:
            return
        try:
            session, seq, press = data['session'], data['seq'], data['press']
            direction, released, stamp = data['dir'], data['released'], data['stamp_ns']
            speed, turn = data['speed'], data['turn']
            valid = (isinstance(session, str) and re.fullmatch(r'[0-9a-f]{32}', session)
                     and type(seq) is int and 1 <= seq <= 2**53-1
                     and type(press) is int and 0 <= press <= 2**53-1
                     and isinstance(direction, str) and direction in self.SPEEDS
                     and type(speed) is int and 8 <= speed <= V_LIMIT
                     and type(turn) is int and 20 <= turn <= W_LIMIT
                     and type(released) is bool and (not released or direction == 'STOP')
                     and type(stamp) is int and stamp >= 0)
        except (KeyError, TypeError):
            valid = False
        if not valid:
            self.stop(True, 'invalid request')
            return
        if session in self.retired:
            return
        fresh = 0 <= now-stamp <= 200_000_000
        if session != self.session:
            # No new peer may start by sending a movement command.
            if direction != 'STOP' or not fresh:
                self.stop(reason='unexpected session')
                return
            if self.session is not None:
                self.retired.add(self.session)
            self.stop()
            self.session, self.seq, self.press, self.blocked_press = session, -1, 0, 0
        if seq <= self.seq or press < self.press:
            return
        previous_press = self.press
        self.seq, self.press = seq, press
        if direction == 'STOP':
            self.stop()
            if released and fresh:
                self.needs_release = False
            return
        if not fresh:
            self.stop(reason='stale request')
            return
        if self.needs_release or press <= self.blocked_press:
            self.stop(reason='rearm required')
            return
        if press == previous_press and (speed != self.speed or turn != self.turn):
            self.stop(reason='speed changed during press')
            return
        self.speed, self.turn = speed, turn
        v,w = self.SPEEDS[direction]
        self.command = (v*speed/100, w*turn/100)
        self.received = now

    def output(self, now):
        self.expire(now)
        return (0.0, 0.0) if self.locked else self.command

def ecef(lat, lon):
    a = 6378137.0
    e2 = 0.00669437999014
    p, l = map(math.radians, (lat, lon))
    n = a / math.sqrt(1-e2*math.sin(p)**2)
    return (
        n*math.cos(p)*math.cos(l),
        n*math.cos(p)*math.sin(l),
        n*(1-e2)*math.sin(p)
    )

def enu(lat, lon, lat0, lon0):
    p, l = map(math.radians, (lat0, lon0))
    x,y,z = [
        a-b for a,b in zip(
            ecef(lat,lon), ecef(lat0,lon0))
    ]
    return (
        -math.sin(l)*x+math.cos(l)*y,
        -math.sin(p)*math.cos(l)*x
        -math.sin(p)*math.sin(l)*y
        +math.cos(p)*z
    )

def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))
class UnifiedCore:
    """Owns one candidate command. No ROS, serial, threads or implicit START."""
    def __init__(self,Controller,build_plan):
        self.rpp=Controller(); self.build_plan=build_plan
        self.mode="MANUAL"; self.reason="STARTUP"
        self.instance=uuid.uuid4().hex
        self.route_id=None; self.plan=None
        self.operator=None; self.seq=-1; self.operator_at=None
        self.last_tick=None
        self.wait_release=False
    def stop(self,reason,global_stop=False):
        self.rpp.reset()
        self.operator=None; self.operator_at=None
        if self.mode=="LOCKED" or global_stop:
            self.mode="LOCKED"
        else:
            self.mode="MANUAL_WAIT"
        self.wait_release=True
        self.reason=reason
    def route(self,points):
        if self.mode=="AUTO":
            self.stop("ROUTE_CHANGED")
        self.rpp.reset()
        self.plan=None; self.route_id=None
        try:
            if points:
                self.plan=self.build_plan(points)
                self.route_id=uuid.uuid4().hex
        except (ValueError,TypeError,ArithmeticError):
            self.plan=None
        return self.route_id
    @staticmethod
    def stationary(pose):
        return (pose is not None and abs(pose[2])<=.025 and abs(pose[3])<=.07)
    def manual_release(self,pose,pose_fresh,released):
        if self.mode=="MANUAL_WAIT" and pose_fresh and self.stationary(pose) and released:
            self.mode="MANUAL";self.wait_release=False; self.reason="MANUAL_REARM"
            return True
        return False
    def authorize(self,d,now,guard,pose,manual_idle):
        # Local monotonic timestamp and unique producer/route binding. This is
        # the dry protocol, not a claim of Firebase authentication.
        try:
            action=d["action"]; session=d["session"]; seq=d["seq"]; stamp=d["stamp_monotonic_s"]
            if not (isinstance(session,str) and re.fullmatch("[0-9a-f]{32}",session)
                    and type(seq) is int and 1<=seq<=2**53-1
                    and type(stamp) in (int,float) and math.isfinite(stamp)
                    and 0<=now-stamp<=.25
                    and d["instance"]==self.instance and d["route_id"]==self.route_id):
                return False
        except (ValueError,KeyError,TypeError,OverflowError):
            return False
        if action=="STOP":
            if self.mode=="AUTO" and session==self.operator and seq>self.seq:
                self.seq=seq; self.stop("OPERATOR_STOP")
                return True
            return False
        if self.mode=="LOCKED": return False
        if action=="START":
            # Never rearm after loss with a repeated command or a reused session.
            if (self.mode!="MANUAL" or guard!="PREVIEW_READY" or self.plan is None
                    or not manual_idle or not self.stationary(pose)
                    or session in getattr(self,"used_sessions",set())):
                return False
            if not hasattr(self,"used_sessions"):self.used_sessions=set()
            if len(self.used_sessions)>=4096:return False
            self.used_sessions.add(session)
            self.mode="AUTO";self.reason="AUTO_STARTED"
            self.operator=session;self.seq=seq;self.operator_at=stamp
            self.rpp.reset();self.last_tick=None
            return True
        if action=="HEARTBEAT" and self.mode=="AUTO" and session==self.operator and seq>self.seq:
            self.seq=seq;self.operator_at=stamp
            return True
        return False
    def step(self,now,guard,pose,manual_cmd=(0.,0.),manual_takeover=False):
        if self.mode=="LOCKED":return 0.,0.,self.reason
        if self.mode=="MANUAL_WAIT":return 0.,0.,self.reason
        if self.mode=="MANUAL":return (*manual_cmd,"MANUAL")
        if manual_takeover:
            self.stop("MANUAL_TAKEOVER");return 0.,0.,self.reason
        if guard!="PREVIEW_READY" or self.plan is None:
            self.stop(guard);return 0.,0.,self.reason
        if self.operator_at is None or not 0<=now-self.operator_at<=.25:
            self.stop("OPERATOR_WATCHDOG");return 0.,0.,self.reason
        dt=.05 if self.last_tick is None else now-self.last_tick
        self.last_tick=now
        if not 0<dt<=.25:
            self.stop("CONTROL_WATCHDOG");return 0.,0.,self.reason
        try:
            v,w,state=self.rpp.step(self.plan,*pose,dt)
            if (state not in RUN_STATES or not math.isfinite(v) or not math.isfinite(w)
                    or not 0<=v<=.25 or abs(w)>.5):
                self.stop(state);return 0.,0.,self.reason
            return v,w,state
        except (TypeError,ValueError,ArithmeticError,AttributeError):
            self.stop("RPP_ERROR");return 0.,0.,self.reason

def core_test(root=ROOT):
    C,B=load_rpp(root)
    t=100.
    p=((0.,0.),0.,0.,0.)
    def ready():
        c=UnifiedCore(C,B); c.route([(0.,0.),(4.,0.)]);return c
    def auth(c,action,s,n,t):
        return dict(action=action,session=s,seq=n,stamp_monotonic_s=t,instance=c.instance,route_id=c.route_id)
    s="a"*32; c=ready()
    assert c.step(t,"PREVIEW_READY",p)==(0.,0.,"MANUAL")
    assert not c.authorize(auth(c,"START",s,1,t),t,"HEADING_NOT_ALIGNED",p,True)
    assert not c.authorize(auth(c,"START",s,1,t),t,"PREVIEW_READY",p,False)
    # Candidate cannot be started by receipt of a route, or move before START.
    assert not c.rpp.started
    print("PASS route alone cannot start; no AUTO without heading/release")
    assert c.authorize(auth(c,"START",s,1,t),t,"PREVIEW_READY",p,True)
    x=y=yaw=v=w=0.; states=[]
    for k in range(2000):
        now=t+k*.05
        if k%2==0: assert c.authorize(auth(c,"HEARTBEAT",s,k+2,now),now,"PREVIEW_READY",p,True)
        p=((x,y),yaw,v,w)
        v,w,state=c.step(now,"PREVIEW_READY",p)
        states.append(state)
        if c.mode!="AUTO":break
        x+=v*math.cos(yaw+w*.025)*.05
        y+=v*math.sin(yaw+w*.025)*.05
        yaw=wrap(yaw+w*.05)
    assert c.reason=="ARRIVED" and v==w==0 and math.hypot(x-4.,y)<=1.1,(state,x,y)
    print(f"PASS explicit START -> RPP -> ARRIVED, simulated final error {math.hypot(x-4.,y):.3f} m")
    def armed():
        c=ready(); assert c.authorize(auth(c,"START",s,1,t),t,"PREVIEW_READY",((0.,0.),0.,0.,0.),True);return c
    for state in ("GPS_INVALID","IMU_INVALID","HEADING_NOT_ALIGNED","HEADING_GENERATION_MISMATCH","GLOBAL_ODOM_INVALID"):
        c=armed()
        assert c.step(t,state,p)[:2]==(0.,0.) and c.mode=="MANUAL_WAIT"
        assert c.step(t+.01,"PREVIEW_READY",p)[:2]==(0.,0.)
    print("PASS 5 sensor faults latch stopped; data recovery cannot restart")
    c=armed();assert c.step(t+.251,"PREVIEW_READY",p)[:2]==(0.,0.) and c.reason=="OPERATOR_WATCHDOG"
    c=armed();c.route([(0.,0.),(5.,0.)]);assert c.mode=="MANUAL_WAIT"
    c=armed();assert c.step(t,"PREVIEW_READY",p,manual_takeover=True)[:2]==(0.,0.)
    assert not c.manual_release(((0.,0.),0.,.1,0.),True,True)
    assert c.manual_release(((0.,0.),0.,0.,0.),True,True)
    assert not c.authorize(auth(c,"START",s,5,t),t,"PREVIEW_READY",((0.,0.),0.,0.,0.),True)
    assert c.step(t,"PREVIEW_READY",p,manual_cmd=(.2,0.))==(.2,0.,"MANUAL")
    c.stop("GLOBAL_STOP",True);assert c.step(t,"PREVIEW_READY",p,manual_cmd=(.2,0.))[:2]==(0.,0.)
    assert not c.manual_release(((0.,0.),0.,0.,0.),True,True)
    print("PASS route replacement, heartbeat loss, manual takeover, replay rejection, global STOP")
    # Actual S2 press/session code, not a different manual gate.
    g=ManualGate(); ns=10**9
    def m(seq,press,d,rel,stamp):
        return dict(session=s,seq=seq,press=press,dir=d,released=rel,stamp_ns=stamp,speed=30,turn=40)
    g.accept(m(1,0,"STOP",True,ns),ns)
    g.accept(m(2,1,"FORWARD",False,ns),ns)
    assert g.output(ns)==(.3,0.)
    assert g.output(ns+250_000_000)==(0.,0.)
    print("PASS original S2 ManualGate and 250-ms request timeout")
    print("UNIFIED CONTROLLER CORE: PASS")

def make_node_class():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String,Float64MultiArray
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry

    class UnifiedNode(Node):
        """Candidate only. All topics namespaced to the isolated test."""
        def __init__(self,prefix,origin,root=ROOT):
            if not re.fullmatch(r"/gpsrobot_dry_[0-9a-f]{16}",prefix):
                raise ValueError("Isolated test namespace required")
            super().__init__("gpsrobot_unified_s2_v2_dry")
            self.prefix=prefix
            C,B=load_rpp(root)
            self.core=UnifiedCore(C,B)
            self.gate=ManualGate()
            self.origin=origin
            self.data={};self.pose=None;self.odom_at=0.
            self.local_pose=None;self.local_at=0.
            self.imu=None;self.imu_rx=0.
            self.heading_ref=None;self.heading_key=None;self.heading_generation=None
            self.heading_kp=.6;self.heading_kd=.20;self.heading_wmax=.10
            self.heading_vmax=.30;self.imu_timeout=.25
            self.release_at=None
            self.pub=self.create_publisher(TwistStamped,prefix+OUT,1)
            self.status_pub=self.create_publisher(String,prefix+STATUS,10)
            for typ,topic,cb,q in (
                (String,"/gpsrobot/control/manual_speed_request_v1",self.on_manual,10),
                (String,"/gpsrobot/control/stop_request",self.on_stop,10),
                (String,AUTH,self.on_auth,10),
                (Float64MultiArray,"/gpsrobot/nav/waypoints",self.on_route,10),
                (Odometry,"/gpsrobot/localization/odometry_global_v3",self.on_odom,10),
                (Odometry,"/gpsrobot/localization/odometry_v3_integrated",self.on_local,10),
                (String,"/gpsrobot/real/imu_status",self.on_imu,10),
                (String,"/gpsrobot/real/gps_status_v3",lambda m:self.on_status("gps",m),10),
                (String,"/gpsrobot/real/heading_enu_status_v4",lambda m:self.on_status("heading",m),10)):
                self.create_subscription(typ,prefix+topic,cb,q)
            self.create_timer(.05,self.tick)

        @property
        def plan(self):
            return self.core.plan

        def on_local(self,msg):
            self.local_pose=None
            age=(self.get_clock().now().nanoseconds-(msg.header.stamp.sec*10**9+msg.header.stamp.nanosec))/1e9
            vx=msg.twist.twist.linear.x; vy=msg.twist.twist.linear.y; wz=msg.twist.twist.angular.z
            if (msg.header.frame_id!="odom" or msg.child_frame_id!="base_link"
                    or not -.1<=age<=.5 or not all(map(math.isfinite,(vx,vy,wz)))):
                return
            self.local_pose=((0.,0.),0.,math.hypot(vx,vy),wz)
            self.local_at=time.monotonic()

        def local_stationary(self):
            return (0<=time.monotonic()-self.local_at<=.5 and self.core.stationary(self.local_pose))

        def on_route(self,msg):
            was_auto=self.core.mode=="AUTO"
            try:
                nums=list(msg.data)
                if not 4<=len(nums)<=2000 or len(nums)%2: raise ValueError("route size")
                coords=list(zip(nums[::2],nums[1::2]))
                if any(not (-90<=a<=90 and -180<=b<=180) for a,b in coords):
                    raise ValueError("invalid route")
                points=[enu(a,b,self.origin["lat"],self.origin["lon"]) for a,b in coords]
            except (ValueError,TypeError,ArithmeticError,KeyError):
                points=[]
            self.core.route(points)
            if was_auto: self.gate.stop();self.release_at=None

        def on_imu(self,msg):
            self.on_status("imu",msg)
            try:
                d=json.loads(msg.data); now=time.monotonic()
                if d.get("valid") is not True or d.get("hold") is not False: raise ValueError("IMU invalid")
                yaw=float(d["yaw_relative_rad"]);rate=float(d["yaw_rate_rad_s"])
                stamp=float(d["sample_monotonic_s"]);generation=d["generation"]
                if not all(map(math.isfinite,(yaw,rate,stamp))) or not 0<=now-stamp<=.25:
                    raise ValueError("IMU stale")
                if self.heading_ref is not None and (generation!=self.heading_generation or
                    self.imu is None or now-self.imu_rx>.25 or stamp<=self.imu[2]):
                    raise ValueError("IMU discontinuity")
                self.imu=(yaw,rate,stamp,generation);self.imu_rx=now
            except (ValueError,TypeError,KeyError,AttributeError,OverflowError):
                self.imu=None
                if self.heading_ref is not None:self.gate.stop(reason="IMU invalid")

        def on_manual(self,msg):
            try:d=json.loads(msg.data) if len(msg.data)<=512 else None
            except (ValueError,TypeError):d=None
            # A fresh validated release can permit manual rearm after measured stop.
            if self.core.mode=="AUTO" and (not isinstance(d,dict) or
                    d.get("dir")!="STOP" or d.get("released") is not True):
                self.core.stop("MANUAL_TAKEOVER")
                self.gate.stop();self.release_at=None
                self.tick()
                return
            prior_session,prior_seq=self.gate.session,self.gate.seq
            self.gate.accept(d,time.monotonic_ns())
            if self.gate.locked:
                self.core.stop("MANUAL_GATE_LOCKED",True)
            # Only a newly accepted, fresh STOP release (not a replay) is recorded.
            if (isinstance(d,dict) and d.get("dir")=="STOP" and d.get("released") is True
                    and not self.gate.needs_release and not self.gate.locked
                    and d.get("session")==self.gate.session and d.get("seq")==self.gate.seq
                    and (self.gate.session!=prior_session or self.gate.seq>prior_seq)
                    and type(d.get("stamp_ns")) is int and
                    0<=time.monotonic_ns()-d["stamp_ns"]<=200_000_000):
                self.release_at=time.monotonic()
                if self.core.mode=="MANUAL_WAIT" and self.local_stationary():
                    self.core.manual_release(self.local_pose,True,True)
            if self.core.mode=="MANUAL_WAIT" and self.gate.command!=(0.,0.):
                self.gate.stop();self.release_at=None
            self.tick()

        def on_stop(self,msg):
            self.gate.stop(True,"global stop")
            self.core.stop("GLOBAL_STOP",True)
            self.tick()

        def on_auth(self,msg):
            try:d=json.loads(msg.data)
            except (ValueError,TypeError):return
            now=time.monotonic()
            idle=(not self.gate.locked and not self.gate.needs_release
                  and self.gate.output(time.monotonic_ns())==(0.,0.)
                  and self.release_at is not None and 0<=now-self.release_at<=.5
                  and self.local_stationary())
            prior=self.core.mode
            self.core.authorize(d,now,self.guard(),self.pose,idle)
            if prior=="AUTO" and self.core.mode!="AUTO":
                self.gate.stop();self.release_at=None
            # Do not call step repeatedly from heartbeat callbacks.

        def tick(self):
            v=w=0.
            prior=self.core.mode
            manual=(0.,0.)
            if prior=="MANUAL":
                manual=self.heading_control(*self.gate.output(time.monotonic_ns()))
            if self.gate.locked:self.core.stop("MANUAL_GATE_LOCKED",True)
            v,w,state=self.core.step(time.monotonic(),self.guard(),self.pose,manual)
            if prior=="AUTO" and self.core.mode!="AUTO":
                self.gate.stop();self.release_at=None
            out=TwistStamped();out.header.stamp=self.get_clock().now().to_msg()
            out.header.frame_id="base_link";out.twist.linear.x=v;out.twist.angular.z=w
            self.pub.publish(out)
            m=String();m.data=json.dumps(dict(mode=self.core.mode,state=state,
                producer_id=self.core.instance,route_id=self.core.route_id,
                route_ready=self.plan is not None,guard=self.guard(),motor_enabled=False,
                v=v,w=w),allow_nan=False)
            self.status_pub.publish(m)
        def heading_control(self, v, w):
            if v == 0.0 or w != 0.0:
                self.heading_ref = None
                self.heading_key = None
                self.heading_generation = None
                return v, w
    
            now = time.monotonic()
    
            if (self.imu is None
                    or now-self.imu_rx > self.imu_timeout
                    or not 0.0 <= now-self.imu[2] <= self.imu_timeout):
                self.gate.stop(reason='IMU unavailable')
                self.heading_ref = None
                self.heading_key = None
                self.heading_generation = None
                return 0.0, 0.0
    
            yaw, rate, stamp, generation = self.imu
    
            key = (
                self.gate.session,
                self.gate.press,
                1 if v > 0 else -1
            )
    
            if self.heading_ref is None or key != self.heading_key:
                self.heading_ref = yaw
                self.heading_key = key
                self.heading_generation = generation
                self.get_logger().info(
                    f'PD REF = {math.degrees(yaw):.3f} deg'
                )
    
            error = math.atan2(
                math.sin(self.heading_ref-yaw),
                math.cos(self.heading_ref-yaw)
            )
    
            correction = (
                self.heading_kp * error
                - self.heading_kd * rate
            )
    
            correction = max(
                -self.heading_wmax,
                min(self.heading_wmax, correction)
            )
    
            v = math.copysign(
                min(abs(v), self.heading_vmax), v
            )
    
            self.get_logger().info(
                f'PD | error={math.degrees(error):+.3f} deg '
                f'v={v:+.3f} w={correction:+.4f}',
                throttle_duration_sec=1.0
            )
    
            return v, correction
    
        def on_status(self, key, msg):
            try:
                d = json.loads(msg.data)
                if not isinstance(d, dict):
                    raise ValueError()
                self.data[key] = (time.monotonic(), d)
            except (ValueError, TypeError):
                self.data.pop(key, None)
    
        def fresh(self, key, timeout):
            row = self.data.get(key)
            if row is None:
                return None
            if not 0 <= time.monotonic()-row[0] <= timeout:
                return None
            return row[1]
    
        def on_odom(self, msg):
            self.pose = None
    
            if msg.header.frame_id != "map":
                return
            if msg.child_frame_id != "base_link":
                return
    
            stamp = (
                msg.header.stamp.sec*10**9
                + msg.header.stamp.nanosec
            )
    
            age = (
                self.get_clock().now().nanoseconds-stamp
            )/1e9
    
            if not -.1 <= age <= .5:
                return
    
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            vx = msg.twist.twist.linear.x
            vy = msg.twist.twist.linear.y
            wz = msg.twist.twist.angular.z
    
            if not all(map(math.isfinite, (
                p.x,p.y,q.x,q.y,q.z,q.w,vx,vy,wz
            ))):
                return
    
            norm = math.hypot(q.x,q.y,q.z,q.w)
            if not .99 <= norm <= 1.01:
                return
    
            yaw = math.atan2(
                2*(q.w*q.z+q.x*q.y),
                1-2*(q.y*q.y+q.z*q.z)
            )
    
            self.pose = ((p.x,p.y),yaw,math.hypot(vx,vy),wz)
            self.odom_at = time.monotonic()
    
        def guard(self):
            gps = self.fresh("gps", .5)
            imu = self.fresh("imu", .25)
            heading = self.fresh("heading", .35)
    
            if not gps or gps.get("valid") is not True:
                return "GPS_INVALID"
    
            if not imu or imu.get("valid") is not True:
                return "IMU_INVALID"
    
            if imu.get("hold") is not False:
                return "IMU_HOLD"
    
            if not heading or heading.get("aligned") is not True:
                return "HEADING_NOT_ALIGNED"
    
            if heading.get("valid") is not True:
                return "HEADING_INVALID"
    
            if heading.get("independently_verified") is not True:
                return "HEADING_NOT_INDEPENDENTLY_VERIFIED"
    
            if heading.get("generation") != imu.get("generation"):
                return "HEADING_GENERATION_MISMATCH"
    
            now = time.monotonic()
    
            try:
                for data, limit in (
                    (gps,.5), (imu,.25), (heading,.25)
                ):
                    if not 0 <= now-float(
                        data["sample_monotonic_s"]
                    ) <= limit:
                        return "SENSOR_STALE"
    
                if self.pose is None or now-self.odom_at > .5:
                    return "GLOBAL_ODOM_INVALID"
    
                err = wrap(
                    self.pose[1]-float(heading["yaw_enu_rad"])
                )
    
                if not math.isfinite(err):
                    return "HEADING_INVALID"
    
                if abs(err) > math.radians(15):
                    return "GLOBAL_HEADING_MISMATCH"
    
            except (ValueError, TypeError, KeyError):
                return "INVALID_SENSOR_DATA"
    
            if self.plan is None:
                return "WAIT_ROUTE"
    
            return "PREVIEW_READY"
    return UnifiedNode

def ros_smoke(root=ROOT):
    """Actual DDS smoke test, unique topics in a separate ROS domain, no real source or device."""
    if os.environ.get("ROS_DOMAIN_ID")!="78":
        raise SystemExit("ROS smoke requires domain 78; installer sets it for child only")
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String,Float64MultiArray
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    prefix="/gpsrobot_dry_"+uuid.uuid4().hex[:16]
    rclpy.init()
    ctrl=driver=ex=None
    try:
        N=make_node_class();ctrl=N(prefix,{"lat":0.,"lon":0.},root)
        driver=Node("gpsrobot_unified_s2_test_driver")
        ex=SingleThreadedExecutor();ex.add_node(ctrl);ex.add_node(driver)
        latest={};command={}
        def status(m):latest.update(json.loads(m.data))
        def twist(m):command.update(v=m.twist.linear.x,w=m.twist.angular.z)
        driver.create_subscription(String,prefix+STATUS,status,10)
        driver.create_subscription(TwistStamped,prefix+OUT,twist,10)
        topics={
            "route":(Float64MultiArray,"/gpsrobot/nav/waypoints"),
            "manual":(String,"/gpsrobot/control/manual_speed_request_v1"),
            "stop":(String,"/gpsrobot/control/stop_request"),
            "auth":(String,AUTH),
            "gps":(String,"/gpsrobot/real/gps_status_v3"),
            "imu":(String,"/gpsrobot/real/imu_status"),
            "heading":(String,"/gpsrobot/real/heading_enu_status_v4"),
            "odom":(Odometry,"/gpsrobot/localization/odometry_global_v3"),
            "local":(Odometry,"/gpsrobot/localization/odometry_v3_integrated")}
        pubs={k:driver.create_publisher(typ,prefix+topic,10) for k,(typ,topic) in topics.items()}
        def send(k,d):
            m=String();m.data=json.dumps(d);pubs[k].publish(m)
        def sensors(ok=True):
            t=time.monotonic()
            send("gps",dict(valid=ok,sample_monotonic_s=t))
            send("imu",dict(valid=True,hold=False,generation=1,sample_monotonic_s=t,yaw_relative_rad=0.,yaw_rate_rad_s=0.))
            send("heading",dict(valid=True,aligned=True,independently_verified=True,generation=1,sample_monotonic_s=t,yaw_enu_rad=0.))
            for k,frame in (("odom","map"),("local","odom")):
                o=Odometry();o.header.stamp=driver.get_clock().now().to_msg();o.header.frame_id=frame;o.child_frame_id="base_link";o.pose.pose.orientation.w=1.;pubs[k].publish(o)
        def pump(duration,ok=True,heartbeat=None):
            until=time.monotonic()+duration;next_send=0.
            while time.monotonic()<until:
                now=time.monotonic()
                if now>=next_send:
                    sensors(ok)
                    if heartbeat:heartbeat()
                    next_send=now+.05
                ex.spin_once(timeout_sec=.01)
        deadline=time.monotonic()+5.
        while time.monotonic()<deadline and (not all(p.get_subscription_count()>0 for p in pubs.values()) or not latest):
            ex.spin_once(timeout_sec=.02)
        assert all(p.get_subscription_count()>0 for p in pubs.values()),"DDS discovery incomplete"
        route=Float64MultiArray();route.data=[0.,0.,0.,.000036];pubs["route"].publish(route)
        pump(.4)
        assert latest.get("route_ready") and latest.get("mode")=="MANUAL" and command.get("v")==0.
        print("ROS PASS route transport; no movement without START")
        session="a"*32
        send("manual",dict(session=session,seq=1,press=0,dir="STOP",released=True,stamp_ns=time.monotonic_ns(),speed=30,turn=40))
        pump(.1)
        ident=latest["producer_id"];rid=latest["route_id"]
        seq=1
        def authorization(action):
            nonlocal seq
            send("auth",dict(action=action,session=session,seq=seq,stamp_monotonic_s=time.monotonic(),instance=ident,route_id=rid))
            seq+=1
        authorization("START")
        pump(1.1,heartbeat=lambda:authorization("HEARTBEAT"))
        assert latest.get("mode")=="AUTO" and command.get("v",0)>0,(latest,command)
        print("ROS PASS explicit START -> nonzero diagnostic RPP candidate")
        pump(.4,ok=False,heartbeat=lambda:authorization("HEARTBEAT"))
        assert latest.get("mode")=="MANUAL_WAIT" and command==dict(v=0.,w=0.),(latest,command)
        pump(.3,ok=True)
        assert latest.get("mode")=="MANUAL_WAIT" and command==dict(v=0.,w=0.)
        print("ROS PASS loss of GNSS -> latched zero; recovery does not restart")
        send("stop",{});pump(.2)
        assert latest.get("mode")=="LOCKED" and command==dict(v=0.,w=0.)
        print("ROS PASS global STOP priority")
        print("ROS ISOLATED INTEGRATION: PASS (synthetic sensor input; no devices)")
    finally:
        if ex:
            if ctrl:ex.remove_node(ctrl)
            if driver:ex.remove_node(driver)
            ex.shutdown()
        if ctrl:ctrl.destroy_node()
        if driver:driver.destroy_node()
        if rclpy.ok():rclpy.shutdown()

# Provisional low-speed calibration quality: keep original worst-case
# Doppler SD/speed ratio (0.05/0.50 = 0.10), do not pretend a heading is verified.
def low_speed_quality(speed,sd,vx):
    return (all(map(math.isfinite,(speed,sd,vx))) and speed>=.20
            and vx>=.18 and 0<sd<=min(.05,.10*speed)
            and abs(vx-speed)<=max(.05,.20*speed))

def make_heading_trial(root=ROOT):
    import hashlib
    src=root/"sensors/gpsrobot_heading_enu_v4.py"
    if not src.is_file():
        raise ValueError("Missing heading V4")
    old=src.read_bytes()
    expected="09713790c8a8e1a436a2bc8549ecef2d40953f7c64e1cf5bd5300247fbe6f5ae"
    if hashlib.sha256(old).hexdigest()!=expected:
        raise ValueError("Heading V4 differs from uploaded source; no patch")
    text=old.decode()
    def sub(a,b):
        nonlocal text
        if text.count(a)!=1:raise ValueError("Heading V4 source mismatch: "+a)
        text=text.replace(a,b,1)
    import inspect
    sub("class HeadingENU(Node):",inspect.getsource(low_speed_quality)+"\nclass HeadingENU(Node):")
    sub('super().__init__("gpsrobot_heading_enu_v4")','super().__init__("gpsrobot_heading_enu_v5_trial")')
    sub('"localization/heading_enu_v4.json"','"localization/heading_enu_v5_trial.json"')
    sub("WAITING: drive straight forward at 0.5-0.7 m/s","TRIAL: supervised forward 0.25-0.30 m/s, outdoor validation pending")
    sub("                and vx >= 0.35\n                and speed >= 0.50\n                and 0 < sd <= 0.05","                and low_speed_quality(speed,sd,vx)")
    sub("                and abs(vx-speed) <= 0.20\n","")
    sub("""    def on_odom(self, msg):
        self.odom = (
            time.monotonic(),
            msg.twist.twist.linear.x
        )""","""    def on_odom(self, msg):
        age=(self.get_clock().now().nanoseconds
             -(msg.header.stamp.sec*10**9+msg.header.stamp.nanosec))/1e9
        vx=msg.twist.twist.linear.x
        if (msg.header.frame_id != "odom" or msg.child_frame_id != "base_link"
                or not math.isfinite(vx) or not -.1<=age<=.5):
            self.odom=None
            self.rows.clear()
            self.last_epoch=None
            return
        self.odom=(time.monotonic(),vx)""")
    ast.parse(text)
    assert low_speed_quality(.28,.02,.27)
    assert not low_speed_quality(.28,.035,.27)
    assert not low_speed_quality(.05,.004,.05)
    assert not low_speed_quality(.28,.02,.1)
    assert 'independently_verified": False' in text
    print("HEADING V5 TRIAL: 4 quality cases PASS; .28 m/s trial eligible only if Doppler passes")
    return text

def install():
    if not (ROOT/"navigation/real/rpp_core_v4.py").is_file():
        raise SystemExit("Missing installed RPP V4")
    core_test()
    heading_trial=make_heading_trial()
    p=ROOT/"navigation/real/gpsrobot_unified_s2_v2_dry.py"
    src=Path(__file__).resolve()
    env=dict(os.environ,ROS_DOMAIN_ID="78",ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
    env.pop("ROS_LOCALHOST_ONLY",None)
    env.pop("ROS_STATIC_PEERS",None)
    # No real names or motor publisher. New child only; the caller domain stays untouched.
    subprocess.run([sys.executable,str(src),"--ros-smoke"],env=env,timeout=35,check=True)
    if p.exists() and p.read_bytes()!=src.read_bytes():
        backup=ROOT/"backups"/("UNIFIED_S2_"+time.strftime("%Y%m%d_%H%M%S"))
        backup.mkdir(parents=True,exist_ok=False);shutil.copy2(p,backup/p.name)
    if p.resolve()!=src:
        tmp=p.with_suffix(".tmp");shutil.copy2(src,tmp);tmp.replace(p)
    h=ROOT/"sensors/gpsrobot_heading_enu_v5_trial.py"
    if h.exists() and h.read_text()!=heading_trial:
        raise SystemExit("Heading V5 trial already differs; not overwriting")
    if not h.exists():
        tmp=h.with_suffix(".tmp");tmp.write_text(heading_trial);tmp.replace(h)
    print("HEADING V5 TRIAL CREATED, NOT STARTED:",h)
    print("UNIFIED S2 V2 DRY INSTALLED:",p)
    print("NO NEW BACKGROUND NODE OR MOTOR PUBLISHER. Existing GROUND4 unchanged.")
    print("LIVE AUTO REMAINS DISABLED: real heading/position validation and app START authorization pending.")

if __name__=="__main__":
    p=argparse.ArgumentParser()
    g=p.add_mutually_exclusive_group(required=True)
    g.add_argument("--self-test",action="store_true")
    g.add_argument("--ros-smoke",action="store_true")
    g.add_argument("--install",action="store_true")
    a=p.parse_args()
    if a.self_test:core_test()
    elif a.ros_smoke:ros_smoke()
    else:install()
