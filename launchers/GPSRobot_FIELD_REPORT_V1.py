#!/usr/bin/env python3
"""One-session diagnostic capture for GPSRobot. Read-only: no ROS publishers,
serial access, device changes, process restarts, motor or route commands."""
import argparse
from collections import defaultdict,deque
from datetime import datetime
import hashlib
import json
import math
import os
import shutil
from pathlib import Path
import re
import statistics
import subprocess
import sys
import time

ROOT=Path.home()/"GPSRobot_Project"
STRINGS={
 "gps":"/gpsrobot/real/gps_status_v3",
 "imu":"/gpsrobot/real/imu_status",
 "heading":"/gpsrobot/real/heading_enu_status_v4",
 "esp":"/gpsrobot/real/esp32_status",
 "rpp":"/gpsrobot/diagnostics/rpp_real_status_v4",
 "supervisor":"/gpsrobot/diagnostics/mode_supervisor_v1",
}
ODOMS={
 "wheel":"/gpsrobot/real/wheel_odom_v3",
 "local":"/gpsrobot/localization/odometry_v3_integrated",
 "global":"/gpsrobot/localization/odometry_global_v3",
}
# Read-only commissioning screen, not a GNSS accuracy certificate.
STATIONARY_SECONDS=25.
MIN_BASELINE=8.
POSITION_SCREEN_ANGLE=8.
MAX_STATIONARY_SCATTER=1.0
MAX_ODOM_SPEED=.04

def finite(*xs):
    try:return all(type(x) in (int,float) and math.isfinite(x) for x in xs)
    except OverflowError:return False

def percentile(values,p):
    v=sorted(values)
    if not v:return None
    k=(len(v)-1)*p
    lo=math.floor(k);hi=math.ceil(k)
    return v[lo]+(v[hi]-v[lo])*(k-lo)

def angle_wrap(a):return math.atan2(math.sin(a),math.cos(a))

def safe_value(d,k):
    x=d.get(k)
    return float(x) if finite(x) else None

def clean(x):
    if isinstance(x,float) and not math.isfinite(x):return None
    if isinstance(x,dict):return {str(k):clean(v) for k,v in x.items()}
    if isinstance(x,(list,tuple)):return [clean(v) for v in x]
    return x

def valid_gps(d):
    return (d.get("valid") is True and
            finite(*(d.get(k) for k in ("x","y","sigma_e","sigma_n","speed","gnss_epoch_s","sample_monotonic_s")))
            and d["sigma_e"]>0 and d["sigma_n"]>0 and d["speed"]>=0)

def station_summary(rows):
    """Each row is a synchronized fresh observation. Deduplicate GNSS epochs."""
    unique={}
    for r in rows:
        g=r.get("gps",{})
        if valid_gps(g):unique[g["gnss_epoch_s"]]=r
    obs=list(unique.values()); n=len(obs)
    if not n:return dict(state="NO_VALID_GNSS",allowed=False,samples=0)
    xs=[r["gps"]["x"] for r in obs];ys=[r["gps"]["y"] for r in obs]
    cx=statistics.median(xs);cy=statistics.median(ys)
    dd=[math.hypot(x-cx,y-cy) for x,y in zip(xs,ys)]
    radial=[math.hypot(r["gps"]["sigma_e"],r["gps"]["sigma_n"]) for r in obs]
    sigma95=percentile(radial,.95)
    p95=percentile(dd,.95)
    speeds=[r["gps"]["speed"] for r in obs]
    sample_span=max(unique)-min(unique)
    # V6 uses twice the sum of endpoint radial sigmas. Assuming both endpoints
    # have present p95 sigma, this estimates baseline needed for an 8-deg screen.
    planned=max(MIN_BASELINE,4*sigma95/math.sin(math.radians(POSITION_SCREEN_ANGLE)))
    wheel_speeds=[];wz=[];imu_gen=set();stopped=[]
    for r in obs:
        w=r.get("wheel",{});i=r.get("imu",{});e=r.get("esp",{})
        if finite(w.get("vx"),w.get("wz")):wheel_speeds.append(abs(w["vx"]));wz.append(abs(w["wz"]))
        if i.get("valid") is True and i.get("hold") is False:imu_gen.add(str(i.get("generation")))
        stopped.append(e.get("pwm1")==0 and e.get("pwm2")==0 and
                        finite(e.get("rpm1"),e.get("rpm2")) and abs(e["rpm1"])<1. and abs(e["rpm2"])<1.)
    blockers=[]
    if n<30 or sample_span<18.:blockers.append("INSUFFICIENT_GNSS_SPAN")
    if p95>MAX_STATIONARY_SCATTER:blockers.append("STATIONARY_SCATTER_HIGH")
    if percentile(speeds,.95)>.08:blockers.append("DOPPLER_NOT_STATIONARY")
    if len(wheel_speeds)!=n or max(wheel_speeds,default=100.)>MAX_ODOM_SPEED or max(wz,default=100.)>.10:
        blockers.append("WHEEL_NOT_STATIONARY_OR_STALE")
    if len(imu_gen)!=1 or any(r.get("imu",{}).get("valid") is not True or r.get("imu",{}).get("hold") is not False for r in obs):
        blockers.append("IMU_NOT_STABLE")
    if not all(stopped):blockers.append("ESP32_NOT_CONFIRMED_STOPPED")
    return dict(state="STATIONARY_SCREEN_PASS" if not blockers else "STATIONARY_SCREEN_BLOCKED",
        allowed=not blockers,samples=n,span_s=round(sample_span,2),radial_scatter_p95_m=round(p95,3),
        radial_scatter_max_m=round(max(dd),3),reported_radial_sigma_p95_m=round(sigma95,3),
        doppler_speed_p95_mps=round(percentile(speeds,.95),4),
        predicted_min_baseline_m=round(planned,2),blockers=blockers,
        note="Scatter around median and receiver-reported sigma only; absolute position accuracy unverified.")

def find_position(rows,key):
    out=[]
    for r in rows:
        q=r.get(key,{})
        if key=="gps" and not valid_gps(q):continue
        if finite(q.get("x"),q.get("y")):out.append((q["x"],q["y"]))
    if not out:return None
    n=max(1,min(6,len(out)//4))
    a=out[:n];b=out[-n:]
    x0=statistics.median(z[0] for z in a);y0=statistics.median(z[1] for z in a)
    x1=statistics.median(z[0] for z in b);y1=statistics.median(z[1] for z in b)
    return math.hypot(x1-x0,y1-y0)

def movement_summary(rows):
    gs=[r for r in rows if valid_gps(r.get("gps",{}))]
    h=[r["heading"] for r in rows if r.get("heading",{}).get("position_crosschecked") is True]
    axes={k:find_position(rows,k) for k in ("gps","wheel","local","global")}
    integration=0.;segments=0
    for a,b in zip(rows,rows[1:]):
        dt=b["t"]-a["t"];v0=a.get("wheel",{}).get("vx");v1=b.get("wheel",{}).get("vx")
        if finite(dt,v0,v1) and 0<dt<=.5:
            integration+=.5*(abs(v0)+abs(v1))*dt;segments+=1
    last=rows[-1].get("heading",{}) if rows else {}
    return dict(samples=len(rows),valid_gnss_rows=len(gs),position_displacement_m=axes,
        wheel_integrated_distance_m=round(integration,3) if segments else None,
        ever_position_crosschecked=bool(h),last_heading=last,
        independently_verified=last.get("independently_verified") is True,
        note="Displacements are consistency checks, not ground-truth distance. No commands sent.")

def session_dir(tag):
    p=ROOT/"logs"/(tag+"_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    p.mkdir(parents=True,exist_ok=False);return p

def ros_command(args):
    try:return subprocess.check_output(["ros2",*args],text=True,stderr=subprocess.STDOUT,timeout=12)
    except (subprocess.CalledProcessError,subprocess.TimeoutExpired) as e:return "ERROR: "+str(e)

def known_script_paths():
    # Keep only recognized absolute source paths. No process command line or env dump,
    # no raw credentials, no database configuration, no route or position history.
    out=set()
    roots=[ROOT,Path.home()/"GPSRobot_ESP32",Path.home()/"AndroidStudioProjects/GPSRobot"]
    for proc in Path("/proc").iterdir():
        if not proc.name.isdigit():continue
        try:
            if proc.stat().st_uid!=os.getuid():continue
            cwd=(proc/"cwd").resolve()
            for a in (proc/"cmdline").read_bytes().split(b"\0"):
                if not a or a.startswith(b"-"):continue
                p=Path(os.fsdecode(a))
                if p.suffix not in (".py",".sh",".yaml"):continue
                p=(p if p.is_absolute() else cwd/p).resolve()
                if p.is_file() and (any(p.is_relative_to(root) for root in roots)
                    or ("GPSRobot_Android_Navigation_V3" in p.parts and p.suffix==".py")):
                    out.add(str(p))
        except (OSError,ValueError,RuntimeError):pass
    return sorted(out)

def checkpoint():
    p=session_dir("CHECKPOINT_REAL_V6")
    scripts=known_script_paths()
    versions={}
    for s in scripts:
        try:versions[s]=hashlib.sha256(Path(s).read_bytes()).hexdigest()
        except OSError:pass
    out=dict(ros_domain_id=os.environ.get("ROS_DOMAIN_ID"),nodes=ros_command(["node","list"]).splitlines(),
        topics=ros_command(["topic","list","-t"]).splitlines(),active_script_sha256=versions,
        scope="Read-only checkpoint; not a restart launcher and not a safety authorization.")
    (p/"checkpoint.json").write_text(json.dumps(out,indent=2,ensure_ascii=False))
    print("CHECKPOINT:",p/"checkpoint.json")
    for node in out["nodes"]:print(node)
    print("CHECKPOINT SAVED | NO PROCESS OR FILE CONFIGURATION CHANGED")
    return p

def collect(max_distance):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from nav_msgs.msg import Odometry
    class Recorder(Node):
        def __init__(self):
            super().__init__("gpsrobot_field_report_v1_readonly")
            self.latest={}
            for k,t in STRINGS.items():
                self.create_subscription(String,t,lambda m,k=k:self.string(k,m),qos_profile_sensor_data)
            for k,t in ODOMS.items():
                self.create_subscription(Odometry,t,lambda m,k=k:self.odom(k,m),qos_profile_sensor_data)
        def string(self,k,msg):
            try:
                if k=="esp":
                    if not msg.data.startswith("STATE,"):return
                    a=dict(p.split("=",1) for p in msg.data.split(",")[1:] if "=" in p)
                    d={key:float(a[key]) for key in ("mode","count1","count2","rpm1","rpm2","pwm1","pwm2")}
                else:
                    d=json.loads(msg.data)
                    if not isinstance(d,dict):return
                self.latest[k]=(time.monotonic(),clean(d))
            except (ValueError,TypeError,KeyError,OverflowError):pass
        def odom(self,k,msg):
            q=msg.pose.pose.orientation;p=msg.pose.pose.position
            v=msg.twist.twist.linear;w=msg.twist.twist.angular
            age=(self.get_clock().now().nanoseconds-(msg.header.stamp.sec*10**9+msg.header.stamp.nanosec))/1e9
            if not (finite(p.x,p.y,q.x,q.y,q.z,q.w,v.x,v.y,w.z,age) and -.1<=age<=.5):
                self.latest.pop(k,None);return
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            self.latest[k]=(time.monotonic(),dict(x=p.x,y=p.y,vx=v.x,vy=v.y,wz=w.z,yaw_rad=yaw,frame=msg.header.frame_id,
                 child_frame=msg.child_frame_id))
        def snapshot(self,phase):
            n=time.monotonic();r=dict(t=n,phase=phase)
            limits={"gps":.5,"imu":.25,"heading":.35,"esp":2.,"rpp":.5,"supervisor":.8,"wheel":.5,"local":.5,"global":.5}
            for k,(ts,d) in self.latest.items():
                if not 0<=n-ts<=limits.get(k,.5):continue
                if k in ("gps","imu") and (not finite(d.get("sample_monotonic_s")) or
                    not 0<=n-d["sample_monotonic_s"]<=limits[k]):continue
                if k=="heading" and d.get("valid") is True and (not finite(d.get("sample_monotonic_s")) or
                    not 0<=n-d["sample_monotonic_s"]<=.25):continue
                r[k]=d
            return r
    p=session_dir("FIELD_V6");rows=[];pre=[];move=[];post=[];phase="warmup";summary={}
    rclpy.init();node=Recorder()
    try:
        with (p/"samples.jsonl").open("w") as out:
            def sample_for(seconds,stage):
                end=time.monotonic()+seconds;next_sample=0.;result=[];last_print=0.
                while time.monotonic()<end and rclpy.ok():
                    rclpy.spin_once(node,timeout_sec=.03)
                    n=time.monotonic()
                    if n<next_sample:continue
                    next_sample=n+.10
                    r=node.snapshot(stage)
                    out.write(json.dumps(clean(r),ensure_ascii=False,allow_nan=False)+"\n");out.flush()
                    rows.append(r);result.append(r)
                    if n-last_print>=5.:
                        h=r.get("heading",{});g=r.get("gps",{})
                        print(f"{stage}: GPS={g.get('valid')} speed={g.get('speed')} heading={h.get('reason','NO_STATUS')} baseline={h.get('baseline_m','-')} m",flush=True)
                        last_print=n
                    if stage=="movement" and r.get("heading",{}).get("position_crosschecked") is True:
                        print("POSITION CROSS-CHECK REACHED; operator must stop the robot safely now.",flush=True);break
                    if stage=="movement":
                        # Recorder cannot command a STOP. These are prompts only.
                        dd=find_position(result,"wheel")
                        if dd is not None and dd>=max_distance*.90:
                            print("Approaching selected manual test distance. STOP manually now.",flush=True);break
                return result
            sample_for(2.,"warmup")
            input("OUTDOORS ONLY. Keep robot stopped, local cutoff available. ENTER to record stationary 25 s: ")
            pre=sample_for(STATIONARY_SECONDS,"stationary")
            s=station_summary(pre);summary["stationary"]=s
            print(json.dumps(s,ensure_ascii=False,indent=2),flush=True)
            if pre and pre[-1].get("heading",{}).get("position_crosschecked") is True:
                summary["decision"]="POSITION_ALREADY_CROSSCHECKED_NO_ADDITIONAL_RUN"
                summary["heading"]=pre[-1]["heading"]
                print("Cross-check already reached; no additional run requested.")
                return
            if not s["allowed"] or s["predicted_min_baseline_m"]>.80*max_distance:
                summary["decision"]="DO_NOT_DRIVE_QUALITY_OR_DISTANCE"
                print("No manual movement requested. Improve reception or use a suitable bounded test site.")
                return
            # User controls original MANUAL only; no command is published here.
            print("Estimated minimum baseline",s["predicted_min_baseline_m"],"m; not guaranteed.")
            input("If the whole selected straight corridor is clear and supervised, ENTER then drive MANUAL slowly (~0.25–0.30 m/s). Never press AUTO START. ")
            duration=min(180.,max(40.,max_distance/.20+15.))
            phase="movement"
            move=sample_for(duration,"movement")
            print("STOP manually; verify physical standstill. Recorder cannot stop motors.",flush=True)
            input("Once wheels have stopped, press ENTER: ")
            phase="stopped"
            post=sample_for(8.,"stopped")
            summary["movement"]=movement_summary(move+post)
            summary["decision"]="FIELD_DATA_RECORDED_AUTO_NOT_AUTHORIZED"
    except KeyboardInterrupt:
        print("\nRecording interrupted. Stop the robot manually if moving.",flush=True)
        summary["decision"]="RECORDING_INTERRUPTED"
    finally:
        if "stationary" not in summary:summary["stationary"]=station_summary([r for r in rows if r.get("phase")=="stationary"])
        motion_rows=[r for r in rows if r.get("phase") in ("movement","stopped")]
        if motion_rows and "movement" not in summary:summary["movement"]=movement_summary(motion_rows)
        summary["records"]=len(rows)
        summary["motor_commands_sent"]=False
        (p/"report.json").write_text(json.dumps(clean(summary),indent=2,ensure_ascii=False,allow_nan=False))
        print("\nREPORT:",p/"report.json",flush=True)
        print(json.dumps(clean(summary),indent=2,ensure_ascii=False,allow_nan=False))
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

def self_test():
    rows=[]
    for i in range(250):
        t=i*.1
        rows.append(dict(t=t,gps=dict(valid=True,x=math.sin(t)*.07,y=math.cos(t)*.09,sigma_e=.2,sigma_n=.2,
            speed=.003,gnss_epoch_s=t,sample_monotonic_s=t),imu=dict(valid=True,hold=False,generation=1),
            wheel=dict(x=0.,y=0.,vx=0.,wz=0.),esp=dict(pwm1=0,pwm2=0,rpm1=0.,rpm2=0.)))
    r=station_summary(rows);assert r["allowed"] and r["radial_scatter_p95_m"]<.2
    noisy=[dict(x,gps=dict(x["gps"],x=x["gps"]["x"]+3*math.sin(2*x["t"]))) for x in rows]
    assert not station_summary(noisy)["allowed"]
    missing=[dict(x,wheel={}) for x in rows];assert not station_summary(missing)["allowed"]
    bad=[dict(x,esp=dict(x["esp"],pwm1=10)) for x in rows];assert not station_summary(bad)["allowed"]
    assert not station_summary(rows[:10])["allowed"]
    assert not station_summary([])["allowed"]
    print("FIELD REPORT CORE: PASS stable synthetic data, jitter, missing wheel, motor active, insufficient samples")
    print("Example baseline screen only:",r["predicted_min_baseline_m"],"m")

def check_env():
    if os.environ.get("ROS_DOMAIN_ID")!="77" or not shutil.which("ros2"):
        raise SystemExit("Source ROS Jazzy and export ROS_DOMAIN_ID=77")
if __name__=="__main__":
    p=argparse.ArgumentParser()
    g=p.add_mutually_exclusive_group(required=True)
    g.add_argument("--self-test",action="store_true");g.add_argument("--checkpoint",action="store_true");g.add_argument("--field",action="store_true")
    p.add_argument("--max-distance",type=float,default=None,help="Available supervised straight test length in meters")
    a=p.parse_args()
    if a.self_test:self_test()
    elif a.checkpoint:check_env();self_test();checkpoint()
    else:
        check_env()
        if a.max_distance is None or not finite(a.max_distance) or not 8<=a.max_distance<=40:
            p.error("Supply --max-distance after choosing a clear supervised straight test area (8..40 m).")
        collect(a.max_distance)
