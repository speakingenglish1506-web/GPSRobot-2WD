#!/usr/bin/env python3
"""GPSRobot mode arbiter prototype and read-only ROS2 audit.

No hardware command publisher. No ROS start/arm interface.
A future single-output integration must be separately reviewed.
"""
import argparse
import ast
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
from dataclasses import dataclass

ROOT = Path.home() / "GPSRobot_Project"
MANUAL = "/gpsrobot/control/manual_stand_cmd"
RPP = "/gpsrobot/diagnostics/rpp_real_status_v4"
STATUS = "/gpsrobot/diagnostics/mode_supervisor_v1"
RUN_STATES = frozenset(("ALIGN", "ALIGN_WAIT_STOP", "TRACK",
                        "BRAKE_CORNER", "TURN_CORNER", "BRAKE_GOAL", "WAIT_STOP"))
MAX_V, MAX_W = .25, .5
MAX_AGE = .25

def finite(x):
    try: return type(x) in (int, float) and math.isfinite(x)
    except (OverflowError, TypeError): return False

def fresh(now, stamp, limit=MAX_AGE):
    return finite(now) and finite(stamp) and 0 <= now-stamp <= limit

def pair_ok(v, w, vmax=MAX_V, wmax=MAX_W):
    return finite(v) and finite(w) and 0 <= v <= vmax and abs(w) <= wmax

@dataclass(frozen=True)
class AutoSample:
    route_id: str
    producer_id: str
    at: float
    state: str
    v: float
    w: float
    sensor_ok: bool
    route_ready: bool
    rearm: bool
    verified_heading: bool
    producer_armed: bool
    operator_at: float

    def valid(self, now):
        return (isinstance(self.route_id, str) and bool(self.route_id)
                and isinstance(self.producer_id, str) and bool(self.producer_id)
                and fresh(now, self.at) and fresh(now, self.operator_at)
                and isinstance(self.state,str) and self.state in RUN_STATES
                and self.sensor_ok is True and self.route_ready is True
                and self.rearm is False and self.verified_heading is True
                and self.producer_armed is True and pair_ok(self.v,self.w))

class ModeArbiter:
    """Pure logic for later single-output use; no hardware dependencies."""
    def __init__(self):
        self.mode = "MANUAL"
        self.binding = None
        self.reason = "STARTUP"
    def stop(self, reason):
        self.mode = "STOP"
        self.binding = None
        self.reason = str(reason)
    def return_manual(self, *, released, stationary):
        if (self.mode == "STOP" and self.reason != "GLOBAL_STOP"
                and released is True and stationary is True):
            self.mode = "MANUAL"
            self.reason = "MANUAL_REARM"
            return True
        return self.mode == "MANUAL"
    def arm_auto(self, sample, now, *, explicit_start, released, stationary):
        if (self.mode != "MANUAL" or explicit_start is not True
                or released is not True or stationary is not True
                or not isinstance(sample, AutoSample) or not sample.valid(now)):
            return False
        self.mode = "AUTO"
        self.binding = (sample.route_id, sample.producer_id)
        self.reason = "AUTO_ARMED"
        return True
    def decide(self, sample, now, *, manual_pressed=False, manual=None,
               manual_at=None, global_stop=False):
        # STOP dominates all requests, including a manual press.
        if global_stop:
            self.stop("GLOBAL_STOP")
        if self.mode == "STOP":
            return 0.,0.,self.reason
        if self.mode == "AUTO":
            if manual_pressed:
                self.stop("MANUAL_TAKEOVER_STOP")
                return 0.,0.,self.reason
            if not isinstance(sample, AutoSample):
                self.stop("AUTO_DATA_LOST")
            elif (sample.route_id, sample.producer_id) != self.binding:
                self.stop("ROUTE_OR_PRODUCER_CHANGED")
            elif sample.state == "ARRIVED" and fresh(now,sample.at) and sample.v == 0 and sample.w == 0:
                self.stop("ARRIVED")
            elif not sample.valid(now):
                self.stop("AUTO_NOT_READY")
            else:
                return sample.v,sample.w,"AUTO"
            return 0.,0.,self.reason
        # MANUAL must still be accepted by existing ManualGate and heading PD.
        # Limits here are S2 Stage 4 upper bounds, not a substitute for that gate.
        if (manual_pressed and isinstance(manual,(tuple,list)) and len(manual)==2
                and fresh(now,manual_at) and all(map(finite,manual))
                and abs(manual[0])<=1. and abs(manual[1])<=1.2):
            return float(manual[0]),float(manual[1]),"MANUAL"
        return 0.,0.,"MANUAL_IDLE"

def self_test():
    from dataclasses import replace
    t=20.
    s=AutoSample("route1","rpp1",t,"TRACK",.2,.1,True,True,False,True,True,t)
    def armed():
        a=ModeArbiter()
        assert a.arm_auto(s,t,explicit_start=True,released=True,stationary=True)
        assert a.decide(s,t)==(.2,.1,"AUTO")
        return a
    a=ModeArbiter()
    assert a.decide(s,t)==(0.,0.,"MANUAL_IDLE")
    assert not a.arm_auto(s,t,explicit_start=False,released=True,stationary=True)
    assert not a.arm_auto(s,t,explicit_start=True,released=False,stationary=True)
    assert not a.arm_auto(s,t,explicit_start=True,released=True,stationary=False)
    print("PASS explicit START and stationary/released interlocks")
    bad=[replace(s,sensor_ok=False),replace(s,route_ready=False),
         replace(s,rearm=True),replace(s,verified_heading=False),
         replace(s,producer_armed=False),replace(s,v=float("nan")),
         replace(s,v=.251),replace(s,v=-.01),replace(s,w=.501),
         replace(s,at=t-.251),replace(s,operator_at=t-.251),
         replace(s,at=t+.001),replace(s,state="GPS_INVALID"),
         replace(s,state="HEADING_NOT_ALIGNED"),replace(s,state=[]),
         replace(s,v=10**1000)]
    for b in bad:
        a=ModeArbiter()
        assert not a.arm_auto(b,t,explicit_start=True,released=True,stationary=True)
        a=armed()
        assert a.decide(b,t)[:2]==(0.,0.) and a.mode=="STOP"
        assert a.decide(s,t)[:2]==(0.,0.) # no resume
    print(f"PASS {len(bad)} invalid, stale, over-limit and sensor-fault cases")
    for b in [replace(s,route_id="route2"),replace(s,producer_id="rpp2")]:
        a=armed()
        assert a.decide(b,t)==(0.,0.,"ROUTE_OR_PRODUCER_CHANGED")
        assert a.decide(s,t)[:2]==(0.,0.)
    print("PASS route change and RPP restart cancel AUTO")
    a=armed()
    assert a.decide(s,t,manual_pressed=True,manual=(.1,0.),manual_at=t)==(0.,0.,"MANUAL_TAKEOVER_STOP")
    assert not a.return_manual(released=False,stationary=True)
    assert not a.return_manual(released=True,stationary=False)
    assert a.return_manual(released=True,stationary=True)
    assert a.decide(s,t,manual_pressed=True,manual=(.1,0.),manual_at=t)==(.1,0.,"MANUAL")
    assert a.decide(s,t+.3,manual_pressed=True,manual=(.1,0.),manual_at=t)[:2]==(0.,0.)
    print("PASS manual takeover: stop, release, stationary, new accepted press")
    a=armed()
    assert a.decide(s,t,manual_pressed=True,global_stop=True)==(0.,0.,"GLOBAL_STOP")
    assert a.decide(s,t)[:2]==(0.,0.)
    assert not a.return_manual(released=True,stationary=True)
    a=armed()
    assert a.decide(replace(s,state="ARRIVED",v=0.,w=0.),t)==(0.,0.,"ARRIVED")
    print("PASS latched global STOP and ARRIVED")
    print("MODE ARBITER CORE: PASS")

def run_audit():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    from geometry_msgs.msg import TwistStamped

    class Audit(Node):
        def __init__(self):
            super().__init__("gpsrobot_mode_supervisor_v1")
            self.inbox={}
            self.manual=None
            self.stop_seen=False
            self.pub=self.create_publisher(String,STATUS,10)
            for key,topic in (
                ("rpp",RPP),("gps","/gpsrobot/real/gps_status_v3"),
                ("imu","/gpsrobot/real/imu_status"),
                ("heading","/gpsrobot/real/heading_enu_status_v4")):
                self.create_subscription(String,topic,
                    lambda msg,k=key:self.receive(k,msg),10)
            self.create_subscription(TwistStamped,MANUAL,self.on_manual,10)
            self.create_subscription(String,"/gpsrobot/control/stop_request",self.on_stop,10)
            self.create_timer(.2,self.tick)
            self.last_text=None
            self.last_log=0.
        def receive(self,key,msg):
            try:
                d=json.loads(msg.data)
                if not isinstance(d,dict): raise ValueError("not object")
                self.inbox[key]=(time.monotonic(),d)
            except (TypeError,ValueError):
                self.inbox.pop(key,None)
        def on_manual(self,msg):
            v,w=msg.twist.linear.x,msg.twist.angular.z
            stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            age=(self.get_clock().now().nanoseconds-stamp)/1e9
            self.manual=(time.monotonic(),v,w) if (msg.header.frame_id=="base_link" and
                all(map(finite,(v,w))) and -.1<=age<=.25) else None
        def on_stop(self,msg):
            self.stop_seen=True
        def get(self,k,limit):
            item=self.inbox.get(k)
            return item[1] if item and fresh(time.monotonic(),item[0],limit) else {}
        def tick(self):
            n=time.monotonic()
            r=self.get("rpp",.35)
            g=self.get("gps",.5)
            i=self.get("imu",.25)
            h=self.get("heading",.35)
            issues=[]
            if self.stop_seen: issues.append("GLOBAL_STOP_OBSERVED")
            if not r: issues.append("RPP_STALE")
            if r.get("route_ready") is not True: issues.append("ROUTE_NOT_READY")
            if not isinstance(r.get("state"),str) or r["state"] not in RUN_STATES:
                issues.append("RPP_"+str(r.get("state","NO_STATUS")))
            if r.get("rearm_required") is not False: issues.append("RPP_REARM_OR_UNKNOWN")
            if not pair_ok(r.get("preview_v"),r.get("preview_w")): issues.append("RPP_COMMAND_INVALID")
            if not (g.get("valid") is True and fresh(n,g.get("sample_monotonic_s"),.5)):
                issues.append("GNSS_INVALID_OR_STALE")
            if not (i.get("valid") is True and i.get("hold") is False and fresh(n,i.get("sample_monotonic_s"),.25)):
                issues.append("IMU_INVALID_OR_STALE")
            if not (h.get("aligned") is True and h.get("valid") is True and fresh(n,h.get("sample_monotonic_s"),.25)):
                issues.append("HEADING_NOT_ALIGNED_OR_STALE")
            if h.get("generation")!=i.get("generation"): issues.append("HEADING_GENERATION_MISMATCH")
            if h.get("independently_verified") is not True: issues.append("HEADING_NOT_INDEPENDENTLY_VERIFIED")
            if self.count_publishers(MANUAL)!=1: issues.append("MANUAL_PUBLISHER_COUNT_NOT_ONE")
            if self.count_publishers(RPP)!=1: issues.append("RPP_PUBLISHER_COUNT_NOT_ONE")
            manual=self.manual
            manual_ok=bool(manual and fresh(n,manual[0]))
            if not manual_ok: issues.append("MANUAL_OUTPUT_STALE")
            # V4 status has no route/producer identity, producer arm or operator heartbeat.
            # No inference of authorization from preview velocity or a route alone.
            out=dict(mode="SHADOW_ONLY",motor_enabled=False,auto_arm_available=False,
                route_ready=r.get("route_ready") is True,rpp_state=r.get("state","NO_STATUS"),
                manual_observed=manual_ok,manual_moving=bool(manual_ok and
                    (abs(manual[1])>.001 or abs(manual[2])>.001)),
                manual_publisher_count=self.count_publishers(MANUAL),
                rpp_publisher_count=self.count_publishers(RPP),
                blockers=issues+["LIVE_INTERFACE_NOT_APPROVED","AUTO_AUTH_PROTOCOL_NOT_CONNECTED"],
                auto_v=0.,auto_w=0.)
            m=String(); m.data=json.dumps(out,allow_nan=False)
            self.pub.publish(m)
            if m.data!=self.last_text and n-self.last_log>=.5:
                self.get_logger().info(m.data)
                self.last_text=m.data; self.last_log=n
    rclpy.init()
    node=Audit()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

def verify_source():
    tree=ast.parse(Path(__file__).read_text())
    pubs=[n for n in ast.walk(tree) if isinstance(n,ast.Call) and
          isinstance(n.func,ast.Attribute) and n.func.attr=="create_publisher"]
    assert len(pubs)==1 and isinstance(pubs[0].args[1],ast.Name) and pubs[0].args[1].id=="STATUS"
    assert STATUS.startswith("/gpsrobot/diagnostics/")
    print("PUBLISHER AUDIT: diagnostic String only; no motor commands")

def bridge_report():
    p=Path.home()/"GPSRobot_ESP32/ros2_bridge/gpsrobot_serial_bridge_speed_s2.py"
    if not p.is_file():
        print("SERIAL BRIDGE: source not found:",p)
        return
    src=p.read_text()
    tree=ast.parse(src)
    print("SERIAL BRIDGE:",p)
    print("SHA256:",hashlib.sha256(src.encode()).hexdigest())
    lines=src.splitlines()
    chosen=set()
    # Report only interface, limits and watchdog; not credentials or config dumps.
    for idx,line in enumerate(lines):
        lower=line.lower()
        if any(k in lower for k in ("create_subscription(","declare_parameter(",
                  "manual_stand_cmd","cmd_vel","watchdog","enable_motors",
                  "create_timer(",".write(","stop_command","stale","timeout")):
            chosen.update(range(max(0,idx-1),min(len(lines),idx+3)))
    for idx in sorted(chosen):
        line=lines[idx]
        if not any(k in line.lower() for k in ("password","secret","private_key","token","credential")):
            print(f"{idx+1:4}: {line}")
    print("SERIAL INTERFACE REPORT END (source only, hardware not exercised)")

def install():
    self_test(); verify_source()
    if os.environ.get("ROS_DOMAIN_ID")!="77":
        raise SystemExit("Set ROS_DOMAIN_ID=77 first")
    if not ROOT.is_dir(): raise SystemExit(f"Missing project: {ROOT}")
    dest=ROOT/"navigation/real/gpsrobot_mode_supervisor_v1.py"
    if not dest.parent.is_dir(): raise SystemExit(f"Missing {dest.parent}")
    logs=ROOT/"logs"; logs.mkdir(exist_ok=True)
    nodes=subprocess.run(["ros2","node","list"],capture_output=True,text=True,timeout=12,check=True).stdout.splitlines()
    if "/gpsrobot_mode_supervisor_v1" in nodes:
        print("SUPERVISOR already running; no duplicate started")
    else:
        if dest.exists() and dest.read_bytes()!=Path(__file__).read_bytes():
            backup=ROOT/"backups"/("MODE_SUPERVISOR_"+time.strftime("%Y%m%d_%H%M%S"))
            backup.mkdir(parents=True,exist_ok=False)
            shutil.copy2(dest,backup/dest.name)
        if dest.resolve()!=Path(__file__).resolve():
            tmp=dest.with_suffix(".tmp")
            shutil.copy2(__file__,tmp); tmp.replace(dest)
        with (logs/"mode_supervisor_v1.log").open("ab") as log:
            p=subprocess.Popen([sys.executable,"-u",str(dest),"--audit"],
                stdout=log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,
                start_new_session=True)
        time.sleep(2)
        if p.poll() is not None: raise SystemExit(f"Supervisor exited; see {logs/'mode_supervisor_v1.log'}")
        print("SUPERVISOR SHADOW STARTED:",p.pid)
    try:
        result=subprocess.run(["ros2","topic","echo",STATUS,"--once","--full-length"],
                              text=True,capture_output=True,timeout=12,check=True)
        print(result.stdout)
    except (subprocess.TimeoutExpired,subprocess.CalledProcessError):
        print("No status received. Check:",logs/"mode_supervisor_v1.log")
    print("EXISTING MANUAL, RPP, ESP32 AND FIREBASE UNCHANGED")
    bridge_report()

if __name__=="__main__":
    p=argparse.ArgumentParser()
    g=p.add_mutually_exclusive_group(required=True)
    for x in ("self-test","audit","install","bridge-report"):
        g.add_argument("--"+x,action="store_true")
    a=p.parse_args()
    if a.self_test: self_test(); verify_source()
    elif a.audit: run_audit()
    elif a.install: install()
    else: bridge_report()
