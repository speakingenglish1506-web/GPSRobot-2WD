#!/usr/bin/env python3
"""Install native-interval GNSS/IMU/wheel synchronization on Heading V6.
Read-only calibration/diagnostic path; no motor publisher; AUTO remains locked.
Do not run any GPSRobot processes during installation.
"""
import argparse
import ast
import copy
import datetime
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import types

ROOT=Path.home()/"GPSRobot_Project"
SOURCE=ROOT/"sensors/gpsrobot_heading_enu_v6_verify.py"
MANIFEST=ROOT/"launch/one_launch_v6_manifest.json"
LAUNCH=ROOT/"launch/gpsrobot_one_launch_v6.py"
BASE_SHA="02097d4b841f54f66eb8391e16cd719e08e49537fec285ad364671dc7b0c5042"
LAUNCH_SHA="a795d95613093b4c620cd1cd6cd2855aef4ab54bb4db6854a33dfc44146c4007"
MARKER="NATIVE_INTERVAL_SYNC_V7"

HELPER=r'''
# NATIVE_INTERVAL_SYNC_V7
# Native wheel twist is a preceding-interval observation. Pair *historical*
# GNSS epochs with a completed wheel interval; never hold a previous wheel
# speed as if it were a fresh motor-control measurement. All output is still
# HeadingCheck's diagnostic candidate, and independent verification is unchanged.
class NativeIntervalSync:
    MAX_WHEEL_INTERVAL=1.6
    CLOSE_HOLDBACK=.18
    MAX_CLOSE_AGE=.65
    MAX_IMU_SKEW=.12

    def __init__(self, check):
        self.check=check
        self.imu=deque(maxlen=240)
        self.gps=deque(maxlen=150)
        self.intervals=deque(maxlen=40)
        self.generation=None
        self.wheel=None
        self.wheel_stamp=None
        self.last_gps_epoch=None
        self.last_gps_rx=None
        self.last_wheel_rx=None
        self.last_interval=None
        self.last_delay=None
        self.last_imu_skew=None
        self.last_matched_epoch=None
        self.reason="WAIT_NATIVE_INPUTS"
        self.counts={}
        self.rejects={}

    def count(self,k):
        self.counts[k]=self.counts.get(k,0)+1

    def reject(self,k):
        self.rejects[k]=self.rejects.get(k,0)+1

    def clear_buffers(self):
        self.imu.clear();self.gps.clear();self.intervals.clear()
        self.wheel=None;self.wheel_stamp=None
        self.last_gps_rx=None;self.last_gps_epoch=None;self.last_wheel_rx=None
        self.last_interval=None;self.last_delay=None;self.last_imu_skew=None
        self.last_matched_epoch=None

    def imu_fault(self,reason):
        self.clear_buffers();self.check.reset(reason);self.reason=reason
        self.reject(reason)

    def add_imu(self,g,t,yaw,wz,now):
        if (type(g) is not int or not finite(t,yaw,wz,now)
                or not 0<=now-t<=.25):
            self.imu_fault("IMU_INVALID")
            return False
        if g!=self.generation:
            self.clear_buffers()
            self.check.generation_changed(g);self.generation=g
        if self.imu and t<=self.imu[-1][0]:
            if t==self.imu[-1][0]:return True
            self.imu_fault("IMU_TIME_REVERSED")
            return False
        self.imu.append((t,yaw,wz))
        while self.imu and now-self.imu[0][0]>3.:
            self.imu.popleft()
        return True

    def gps_fault(self,reason):
        self.gps.clear()
        self.last_gps_rx=None;self.last_gps_epoch=None
        self.check.break_straight(reason);self.reason=reason
        self.reject(reason)

    def add_gps(self,d,now):
        if (d.get("valid") is not True or d.get("doppler_valid") is not True
                or d.get("transport_version")!="GNSS_FRESHNESS_V1"
                or d.get("epoch_ready") is not True):
            self.gps_fault("GNSS_TRANSPORT_OR_DOPPLER_INVALID");return
        keys=("sample_monotonic_s","gnss_epoch_s","speed","doppler_sd",
              "course_enu_rad","x","y","sigma_e","sigma_n","epoch_lag_growth_s")
        if not all(k in d for k in keys) or not finite(*(d[k] for k in keys),now):
            self.gps_fault("GNSS_DATA_INVALID");return
        t=d["sample_monotonic_s"];epoch=d["gnss_epoch_s"]
        if not 0<=now-t<=.30 or not 0<=d["epoch_lag_growth_s"]<=.35:
            self.gps_fault("GNSS_STALE_OR_BACKLOG");return
        if not self.imu or not 0<=now-self.imu[-1][0]<=.25:
            self.gps_fault("WAIT_FRESH_IMU");return
        if self.last_gps_epoch is not None:
            if epoch==self.last_gps_epoch:
                self.count("duplicate_gnss");return
            if epoch<self.last_gps_epoch or (self.gps and t<=self.gps[-1]["sample_monotonic_s"]):
                self.gps_fault("GNSS_TIME_REVERSED")
                self.check.reset("GNSS_TIME_REVERSED");return
        self.last_gps_epoch=epoch;self.last_gps_rx=now
        if len(self.gps)>=self.gps.maxlen:
            self.gps_fault("GNSS_QUEUE_OVERFLOW");return
        self.gps.append(dict(d))
        self.count("gps_fresh_epochs")

    def wheel_fault(self,reason):
        self.gps.clear();self.intervals.clear()
        self.wheel=None;self.wheel_stamp=None;self.last_wheel_rx=None
        self.last_interval=None
        self.check.break_straight(reason);self.reason=reason
        self.reject(reason)

    def add_wheel(self,stamp_key,t,vx,now):
        if not finite(t,vx,now) or not 0<=now-t<=.5:
            self.wheel_fault("WHEEL_BAD_STAMP");return
        if self.wheel_stamp is not None:
            if stamp_key==self.wheel_stamp:
                self.count("duplicate_wheel");return
            if stamp_key<self.wheel_stamp:
                self.wheel_fault("WHEEL_TIME_REVERSED");return
        prior=self.wheel;self.wheel=t;self.wheel_stamp=stamp_key
        self.last_wheel_rx=now
        if prior is None:
            self.reason="WAIT_SECOND_NATIVE_WHEEL"
            return
        dt=t-prior
        if not .04<=dt<=self.MAX_WHEEL_INTERVAL:
            self.wheel_fault("WHEEL_INTERVAL_GAP");return
        if len(self.intervals)>=self.intervals.maxlen:
            self.wheel_fault("WHEEL_QUEUE_OVERFLOW");return
        self.intervals.append((prior,t,vx))
        self.last_interval=dt;self.count("closed_wheel_intervals")

    @staticmethod
    def quality_reason(s):
        # Exact existing V6 quality bounds, separated for troubleshooting.
        if s.speed<.20:return "GNSS_SPEED_LOW"
        if s.vx<.18:return "WHEEL_SPEED_LOW"
        if not 0<s.sd<=min(.05,.10*s.speed):return "DOPPLER_SIGMA_HIGH"
        if abs(s.vx-s.speed)>max(.05,.20*s.speed):return "GNSS_WHEEL_SPEED_MISMATCH"
        if abs(s.wz)>.05:return "TURNING"
        if not (s.sigma_e>0 and s.sigma_n>0):return "GNSS_POSITION_SIGMA_INVALID"
        if not s.quality():return "OTHER_V6_QUALITY"
        return None

    def drain(self,now):
        if not self.imu or not 0<=now-self.imu[-1][0]<=.25:
            self.imu_fault("IMU_STALE_OR_INVALID");return
        if self.last_wheel_rx is not None and now-self.last_wheel_rx>self.MAX_WHEEL_INTERVAL:
            self.wheel_fault("WHEEL_STREAM_GAP")
        if self.last_gps_rx is not None and now-self.last_gps_rx>.5:
            self.gps_fault("GNSS_STREAM_GAP")
        while self.gps and now-self.gps[0]["sample_monotonic_s"]>2.5:
            self.gps.popleft();self.reject("UNMATCHED_GNSS_EXPIRED")
            self.check.break_straight("UNMATCHED_GNSS_EXPIRED")
        while self.intervals and now>=self.intervals[0][1]+self.CLOSE_HOLDBACK:
            a,b,vx=self.intervals.popleft()
            if now-b>self.MAX_CLOSE_AGE:
                self.wheel_fault("WHEEL_INTERVAL_PROCESSING_LATE");return
            matched=0
            while self.gps and self.gps[0]["sample_monotonic_s"]<=b:
                d=self.gps.popleft();t=d["sample_monotonic_s"]
                if t<=a:
                    self.reject("GNSS_OUTSIDE_COMPLETED_WHEEL_INTERVAL")
                    continue
                # Real historical IMU time association, not latest IMU at processing.
                if not self.imu:
                    self.reject("NO_HISTORICAL_IMU");self.check.break_straight("NO_HISTORICAL_IMU");continue
                q=min(self.imu,key=lambda x:abs(x[0]-t));skew=abs(q[0]-t)
                if skew>self.MAX_IMU_SKEW:
                    self.reject("IMU_GNSS_TIME_SKEW");self.check.break_straight("IMU_GNSS_TIME_SKEW");continue
                s=Sample(d["gnss_epoch_s"],t,q[1],q[2],d["speed"],d["doppler_sd"],
                    d["course_enu_rad"],vx,d["x"],d["y"],d["sigma_e"],d["sigma_n"])
                self.count("matched_epochs");matched+=1
                self.last_delay=now-t;self.last_imu_skew=skew
                self.last_matched_epoch=s.epoch
                why=self.quality_reason(s)
                if why:self.reject(why);self.reason=why
                else:self.count("qualified_epochs");self.reason="MATCHED_VALID_EPOCH"
                self.check.observe(s)
            if not matched and b-a>=.35:
                self.reject("EMPTY_NATIVE_INTERVAL")
                self.check.break_straight("EMPTY_NATIVE_INTERVAL");self.reason="EMPTY_NATIVE_INTERVAL"

    def summary(self):
        return dict(version="NATIVE_INTERVAL_SYNC_V7",
                    mode="RETROSPECTIVE_DIAGNOSTIC_NOT_LIVE_COMMAND",
                    reason=self.reason,native_wheel_interval_s=self.last_interval,
                    historical_processing_delay_s=self.last_delay,imu_gnss_skew_s=self.last_imu_skew,
                    last_matched_gnss_epoch=self.last_matched_epoch,
                    counts=dict(self.counts),rejects=dict(self.rejects))
'''

CALLBACKS='''        def on_imu(self,msg):
            try:
                d=json.loads(msg.data)
                if d.get("valid") is not True or d.get("hold") is not False:raise ValueError()
                g=d["generation"];t=d["sample_monotonic_s"];yaw=d["yaw_relative_rad"];wz=d["yaw_rate_rad_s"]
                if not self.sync.add_imu(g,t,yaw,wz,time.monotonic()):raise ValueError()
                self.imu=(t,yaw,wz)
            except (ValueError,TypeError,KeyError,AttributeError):
                self.imu=None;self.sync.imu_fault("IMU_INVALID")
        def on_odom(self,msg):
            now=time.monotonic()
            key=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            age=(self.get_clock().now().nanoseconds-key)/1e9
            vx=msg.twist.twist.linear.x
            if (msg.header.frame_id!="odom" or msg.child_frame_id!="base_link"
                    or not finite(vx,age) or not -.1<=age<=.5):
                self.sync.wheel_fault("WHEEL_INVALID");return
            self.sync.add_wheel(key,now-max(0.,age),vx,now)
        def on_gps(self,msg):
            try:
                d=json.loads(msg.data)
                if not isinstance(d,dict):raise ValueError()
                self.sync.add_gps(d,time.monotonic())
            except (ValueError,TypeError,KeyError,AttributeError,OverflowError):
                self.sync.gps_fault("GNSS_DATA_INVALID")
'''

def fail(s):raise RuntimeError(s)
def digest(b):return hashlib.sha256(b).hexdigest()
def sha(p):return digest(p.read_bytes())

def patch(s):
    if digest(s.encode("utf-8"))!=BASE_SHA:fail("Heading V6 differs from verified source; no patch")
    def replace(old,new):
        nonlocal s
        if s.count(old)!=1:fail("Source mismatch: "+old[:80])
        s=s.replace(old,new,1)
    replace("def run_node(reference):",HELPER+"\n\ndef run_node(reference):")
    replace("            self.imu=None;self.odom=None",
            "            self.imu=None;self.sync=NativeIntervalSync(self.check)")
    a=s.index("        def on_imu(self,msg):");b=s.index("        def tick(self):",a)
    s=s[:a]+CALLBACKS+s[b:]
    replace('                self.check.reset("IMU_STALE_OR_INVALID");self.imu=None',
            '                self.sync.imu_fault("IMU_STALE_OR_INVALID");self.imu=None\n'
            '            else:self.sync.drain(now)')
    replace('            r["heading_sent_to_global_ekf"]=self.heading_sent',
            '            r["heading_sent_to_global_ekf"]=self.heading_sent\n'
            '            if not r["valid"] and self.sync.reason not in ("MATCHED_VALID_EPOCH","WAIT_NATIVE_INPUTS"):\n'
            '                r["sync_blocker"]=self.sync.reason\n'
            '            r["sync"]=self.sync.summary()')
    replace("V6 READ-ONLY HEADING | NO MOTOR COMMANDS | physical verification pending",
            "V7 NATIVE INTERVAL HEADING | NO MOTOR COMMANDS | physical verification pending")
    ast.parse(s);return s

def load_text(s,name):
    m=types.ModuleType(name);sys.modules[name]=m
    exec(compile(s,name,"exec"),m.__dict__)
    return m

def tests(original):
    old=load_text(original,"heading_v6_original")
    old.self_test()
    mod=load_text(patch(original),"heading_v7_sync")
    mod.self_test()  # original conditions, reference and expiry must stay identical
    def simulate(speed=.28,sd=.015,missing_wheel=False,bad_transport=False,turn=False,ref=None,duration=50):
        c=mod.HeadingCheck(ref);sync=mod.NativeIntervalSync(c)
        for i in range(int(duration/.05)+1):
            t=100.+i*.05
            sync.add_imu(1,t,-.4,.12 if turn else 0.,t)
            if i%2==0:
                d=dict(valid=True,doppler_valid=True,transport_version="GNSS_FRESHNESS_V1",
                    epoch_ready=not bad_transport,epoch_lag_growth_s=.02,
                    sample_monotonic_s=t,gnss_epoch_s=1482486136+i*.05,
                    speed=speed,doppler_sd=sd,course_enu_rad=0.,
                    x=speed*i*.05,y=0.,sigma_e=.05,sigma_n=.05)
                sync.add_gps(d,t)
            if i%22==0 and not (missing_wheel and 200<i<400):
                sync.add_wheel(round(t*1e9),t,speed,t)
            sync.drain(t)
        return c,sync,t
    c,s,t=simulate()
    assert c.position_crosschecked and not c.independently_verified,(c.reason,c.details,s.summary())
    assert s.counts["qualified_epochs"]>400
    assert 1.09<s.last_interval<1.11
    assert s.last_delay>=.18
    print("PASS 10-Hz GNSS + 20-Hz IMU + 0.91-Hz native wheel: matched retrospective epochs and cross-check")
    assert not c.report(t,-.4,0.,t)["independently_verified"]
    c,s,t=simulate(ref=mod.Reference(90.,1.,"synthetic independent source"))
    assert c.independently_verified
    s.add_imu(2,t+.05,-.4,0.,t+.05)
    assert c.offset is None and not c.independently_verified and not s.gps and not s.intervals
    print("PASS verification logic unchanged; IMU generation change clears all pending intervals")
    for kwargs,reason in ((dict(speed=.0),"GNSS_SPEED_LOW"),
                          (dict(sd=.06),"DOPPLER_SIGMA_HIGH"),
                          (dict(turn=True),"TURNING"),
                          (dict(bad_transport=True),"GNSS_TRANSPORT_OR_DOPPLER_INVALID")):
        c,s,t=simulate(duration=10,**kwargs)
        assert c.offset is None and s.rejects.get(reason,0)>0,(reason,s.summary())
    c,s,t=simulate(missing_wheel=True,duration=19)
    assert c.offset is None and s.rejects.get("WHEEL_STREAM_GAP",0)>0
    print("PASS no standstill calibration; high Doppler uncertainty, turns, stale transport and native-wheel gaps rejected")
    # GPS events at interval boundary and duplicate wheel samples must not create duplicate observations.
    c,s,t=simulate(duration=4.5)
    n=s.counts["closed_wheel_intervals"]
    s.add_wheel(s.wheel_stamp,s.wheel,.28,t)
    assert s.counts["closed_wheel_intervals"]==n and s.counts.get("duplicate_wheel")==1
    s.drain(t+1.)
    assert c.offset is None and not s.gps and not s.intervals
    print("PASS duplicate wheel and IMU timeout; no stale calibration")
    print("HEADING V7 SYNCHRONIZATION TESTS: PASS")

def launcher():
    if not LAUNCH.is_file() or sha(LAUNCH)!=LAUNCH_SHA:fail("ONE_LAUNCH source differs")
    spec=importlib.util.spec_from_file_location("gpsrobot_verified_launch",LAUNCH)
    m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);m.environment()
    return m

def stopped(l,p):
    if any(n.startswith("/gpsrobot") for n in l.ros_nodes()):
        fail("Old GPSRobot nodes running; stop launcher, motor power OFF")
    paths={Path(e["file"]).resolve() for e in p["entries"]}|{LAUNCH.resolve()}
    for q in l.proc_inventory():
        if any(l.resolve_arg(a,q["cwd"]) in paths for a in q["argv"][1:]):
            fail("GPSRobot process still running: "+str(q["pid"]))

def atomic(path,data):
    fd,tmp=tempfile.mkstemp(prefix="."+path.name+".",dir=path.parent)
    try:
        mode=path.stat().st_mode&0o777
        with os.fdopen(fd,"wb") as f:
            f.write(data);f.flush();os.fsync(f.fileno())
        os.chmod(tmp,mode);os.replace(tmp,path)
    finally:
        if os.path.exists(tmp):os.unlink(tmp)

def install(l,p):
    if not SOURCE.is_file() or SOURCE.is_symlink() or MANIFEST.is_symlink():fail("Source or manifest missing/symlink")
    entry=next(e for e in p["entries"] if e["key"]=="heading")
    gps=next(e for e in p["entries"] if e["key"]=="gnss")
    if "GNSS_FRESHNESS_V1" not in Path(gps["file"]).read_text():
        fail("GNSS freshness patch required first")
    if Path(entry["file"])!=SOURCE or entry["sha256"]!=sha(SOURCE):fail("Heading manifest mismatch")
    old=SOURCE.read_bytes();oldman=MANIFEST.read_bytes()
    if MARKER.encode() in old:
        print("HEADING SYNC V7 already installed | manifest PASS");return
    if digest(old)!=BASE_SHA:fail("Heading V6 source fingerprint differs; no file changed")
    tests(old.decode("utf-8"))
    new=patch(old.decode("utf-8")).encode("utf-8")
    newplan=copy.deepcopy(p)
    next(e for e in newplan["entries"] if e["key"]=="heading")["sha256"]=digest(new)
    backup=ROOT/"backups"/("HEADING_SYNC_V7_"+datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    backup.mkdir(parents=True)
    shutil.copy2(SOURCE,backup/SOURCE.name);shutil.copy2(MANIFEST,backup/MANIFEST.name)
    stopped(l,p)
    l.validate_plan(p)
    if SOURCE.read_bytes()!=old or MANIFEST.read_bytes()!=oldman:fail("Files changed during preparation")
    try:
        atomic(SOURCE,new);atomic(MANIFEST,(json.dumps(newplan,ensure_ascii=False,indent=2)+"\n").encode("utf-8"))
        l.validate_plan(json.loads(MANIFEST.read_bytes()))
        assert sha(SOURCE)==digest(new)
    except BaseException:
        try:atomic(SOURCE,old);atomic(MANIFEST,oldman)
        except BaseException:print("ROLLBACK FAILED",backup,file=sys.stderr);raise
        print("ROLLBACK restored original source and manifest",file=sys.stderr);raise
    print("HEADING SYNC V7 INSTALLED | ONE_LAUNCH MANIFEST PASS")
    print("BACKUP:",backup)
    print("NO MOTOR COMMANDS | NO QUALITY THRESHOLD LOOSENED | AUTO LOCKED")
    print("Next: existing FIELD_VALIDATION_V4, MANUAL test on a marked flat straight line; physical heading verification pending")

def main():
    a=argparse.ArgumentParser(description=__doc__)
    g=a.add_mutually_exclusive_group(required=True)
    g.add_argument("--self-test",action="store_true");g.add_argument("--install",action="store_true")
    a.add_argument("--source",type=Path)
    o=a.parse_args()
    if not __debug__:fail("Do not use -O")
    if o.self_test:
        path=o.source or SOURCE;tests(path.read_text());return
    if o.source:fail("--source only with --self-test")
    if os.environ.get("ROS_DOMAIN_ID")!="77" or not shutil.which("ros2"):
        if os.environ.get("GPSROBOT_HEADING_SYNC_REEXEC")=="1":fail("ROS Jazzy unavailable")
        env=dict(os.environ,GPSROBOT_HEADING_SYNC_REEXEC="1")
        os.execvpe("bash",["bash","-c",'source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=77 && exec python3 "$@"',"gpsrobot",str(Path(__file__).resolve()),"--install"],env)
    l=launcher();p=l.validate_plan(json.loads(MANIFEST.read_bytes()));stopped(l,p);install(l,p)

if __name__=="__main__":
    try:main()
    except KeyboardInterrupt:print("Cancelled; no motors started",file=sys.stderr);sys.exit(130)
    except Exception as e:print("HEADING SYNC BLOCKED:",type(e).__name__,str(e),file=sys.stderr);sys.exit(1)
