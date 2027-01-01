#!/usr/bin/env python3
"""GPSRobot GNSS serial freshness patch and stationary read-only probe.
No motor publisher. No changes to firmware, IMU, EKF, App, route or heading.
Requires the verified ONE_LAUNCH V6 manifest and all previous processes stopped.
"""
import argparse
import ast
from collections import Counter, deque
import copy
import datetime
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import shutil
import signal
import statistics
import subprocess
import sys
import tempfile
import time

ROOT = Path.home() / "GPSRobot_Project"
MANIFEST = ROOT / "launch/one_launch_v6_manifest.json"
LAUNCH = ROOT / "launch/gpsrobot_one_launch_v6.py"
LAUNCH_SHA = "a795d95613093b4c620cd1cd6cd2855aef4ab54bb4db6854a33dfc44146c4007"
MARKER = "GNSS_FRESHNESS_V1"
SOURCE = ROOT / "sensors/gpsrobot_gnss_ros_v3.py"

# Embedded, tested helper goes into the existing GNSS source; no new runtime dependency.
HELPER = r'''
# GNSS_FRESHNESS_V1 -- bounded drain of serial input + relative epoch-phase gate.
# Host receipt timestamp is NOT a verified absolute GNSS time. The gate detects
# accumulating relative backlog, not a constant unknown receiver-internal latency.
class _GPSRobotEpochGate:
    def __init__(self):
        self.best = None
        self.last_epoch = None
        self.last_rx = None
        self.warm = []
        self.ready = False
        self.lag = None

    def interrupt(self):
        self.warm.clear()
        self.ready = False

    def observe(self, epoch, rx):
        if not all(isinstance(x,(int,float)) and math.isfinite(x) for x in (epoch,rx)):
            self.interrupt()
            return False, "GNSS_BAD_EPOCH"
        if self.last_epoch is not None and epoch <= self.last_epoch:
            if epoch == self.last_epoch:
                return False, "GNSS_DUPLICATE_EPOCH"
            self.interrupt()
            return False, "GNSS_EPOCH_REVERSED"
        phase = rx-epoch
        if self.best is None:
            self.best = phase
        elif phase < self.best:
            if self.best-phase > .20:
                self.interrupt()
            self.best = phase
        self.lag = max(0.,phase-self.best)
        gap = self.last_epoch is not None and (
            epoch-self.last_epoch > .350001 or not 0 < rx-self.last_rx <= .45)
        self.last_epoch, self.last_rx = epoch,rx
        if self.lag > .35:
            self.interrupt()
            return False, "GNSS_EPOCH_BACKLOG"
        if gap:
            self.interrupt()
        if not self.ready:
            self.warm.append((epoch,rx,phase))
            # 3 seconds of near-real-time epochs required before publishing fixes.
            if len(self.warm)>100:
                self.warm=self.warm[-100:]
            if self.warm[-1][1]-self.warm[0][1] >= 3. and len(self.warm)>=20:
                ep = self.warm[-1][0]-self.warm[0][0]
                wall = self.warm[-1][1]-self.warm[0][1]
                spread=max(a[2] for a in self.warm)-min(a[2] for a in self.warm)
                if abs(ep-wall)<=.15 and spread<=.25:
                    self.ready=True
                    self.warm.clear()
                else:
                    self.interrupt()
            if not self.ready:
                return False, "GNSS_EPOCH_WARMUP"
        return True, "GNSS_EPOCH_FRESH_RELATIVE"

def _gpsrobot_frames(buffer, chunk):
    # Preserve partial lines, drop unrelated NMEA, select only the newest BESTNAVA.
    buf=buffer+chunk
    parts=buf.split(b'\n')
    remainder=parts.pop()
    if len(remainder)>4096:
        raise ValueError("GNSS_PARTIAL_FRAME_OVERFLOW")
    frames=[x.strip() for x in parts if x.startswith(b'#BESTNAVA,')]
    if any(len(x)>4096 for x in frames):
        raise ValueError("GNSS_FRAME_OVERFLOW")
    return remainder,frames
'''

# One bounded nonblocking read per timer invocation; never stamp accumulated
# historical lines as if they were individual new samples.
NEW_READ = '''    def read_gps(self):
        now = time.monotonic()
        try:
            waiting = self.ser.in_waiting
            if waiting > 65536:
                self.ser.reset_input_buffer()
                self._rx_partial = b""
                self._epoch_gate.interrupt()
                self.samples.clear()
                self.last_valid = None
                self.report(False, "GNSS_SERIAL_OVERFLOW")
                return
            chunk = self.ser.read(waiting) if waiting else b""
            now = time.monotonic()
            self._rx_partial, frames = _gpsrobot_frames(self._rx_partial, chunk)
        except (serial.SerialException, OSError, ValueError) as exc:
            self._rx_partial = b""
            self._epoch_gate.interrupt()
            self.samples.clear()
            self.last_valid = None
            self.report(False, "GNSS_SERIAL_ERROR", transport_error=str(exc))
            return
        self._rx_bytes += len(chunk)
        self._rx_frames += len(frames)
        if not frames:
            if self.last_valid is None or now-self.last_valid > .35:
                self.samples.clear()
                if self._epoch_gate.ready:
                    self._epoch_gate.interrupt()
                if now-self._last_wait_report >= .2:
                    self._last_wait_report = now
                    self.report(False, "WAITING_OR_STALE")
            return
        self._rx_discarded += len(frames)-1
        line = frames[-1].decode("ascii", errors="replace")
'''

GATE_READ = '''        epoch_ok, epoch_reason = self._epoch_gate.observe(t, now)
        if not epoch_ok:
            if epoch_reason == "GNSS_DUPLICATE_EPOCH":
                if self.last_valid is None or now-self.last_valid > .35:
                    self._epoch_gate.interrupt()
                    self.samples.clear()
                    self.report(False, "GNSS_DUPLICATE_STALE")
                return
            self.samples.clear()
            self.last_valid = None
            self.report(False, epoch_reason, rejected_gnss_epoch_s=t)
            return

'''

REPORT_FIELDS = '''        extra.setdefault("transport_version", "GNSS_FRESHNESS_V1")
        extra.setdefault("epoch_ready", self._epoch_gate.ready)
        extra.setdefault("epoch_lag_growth_s", self._epoch_gate.lag)
        extra.setdefault("rx_bytes_total", self._rx_bytes)
        extra.setdefault("rx_bestnav_frames_total", self._rx_frames)
        extra.setdefault("rx_discarded_old_frames_total", self._rx_discarded)
'''

def fail(msg):
    raise RuntimeError(msg)

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def patch(source):
    tree=ast.parse(source)
    classes=[n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=="GNSS"]
    if len(classes)!=1:fail("GNSS class source mismatch")
    cls=classes[0]
    methods={n.name:n for n in cls.body if isinstance(n,ast.FunctionDef)}
    if not {"__init__","report","read_gps"}<=methods.keys():fail("GNSS source mismatch")
    init=methods["__init__"];rd=methods["read_gps"];rp=methods["report"]
    # Verify known existing user structure, not arbitrary source rewriting.
    lines=source.splitlines(keepends=True)
    init_text="".join(lines[init.lineno-1:init.end_lineno])
    rd_text="".join(lines[rd.lineno-1:rd.end_lineno])
    if "self.ser.readline()" not in rd_text or 'v4.parse(line)' not in rd_text or 'self.last_epoch' not in rd_text:
        fail("Unexpected GNSS reader, no patch applied")
    for key in ("gnss_epoch_s","sample_monotonic_s","doppler_valid","course_enu_rad"):
        if key not in rd_text:fail("GNSS Doppler interface missing: "+key)
    if init_text.count("timeout=0.12")!=1 or 'self.ser.reset_input_buffer()' not in init_text or 'BESTNAVA 0.1' not in init_text:
        fail("Unexpected current serial setup")
    data_nodes=[n for n in rd.body if isinstance(n,ast.Assign) and
                any(isinstance(k,ast.Name) and k.id=="data" for k in n.targets)]
    unpack_nodes=[n for n in rd.body if isinstance(n,ast.Assign) and
                  isinstance(n.value,ast.Name) and n.value.id=="data" and
                  any(isinstance(k,ast.Tuple) and len(k.elts)==8 and isinstance(k.elts[0],ast.Name) and k.elts[0].id=="t" for k in n.targets)]
    if len(data_nodes)!=1 or len(unpack_nodes)!=1:fail("GNSS parse/unpack anchors differ")
    parse=data_nodes[0];unpack=unpack_nodes[0]
    timers=[n for n in init.body if isinstance(n,ast.Assign) and any(
        isinstance(k,ast.Attribute) and k.attr=="timer" for k in n.targets)]
    if len(timers)!=1:fail("GNSS timer anchor differs")
    if not isinstance(rp.body[0],ast.Assign):fail("GNSS report anchor differs")
    if rp.args.kwarg is None or rp.args.kwarg.arg!="extra":fail("GNSS report interface differs")
    changes=[
        (rd.lineno-1,parse.lineno-1,NEW_READ),
        (unpack.end_lineno,unpack.end_lineno,"\n"+GATE_READ),
        (rp.body[0].lineno-1,rp.body[0].lineno-1,REPORT_FIELDS),
        (timers[0].lineno-1,timers[0].lineno-1,
         '        self._rx_partial = b""\n        self._epoch_gate = _GPSRobotEpochGate()\n'
         '        self._rx_bytes = self._rx_frames = self._rx_discarded = 0\n'
         '        self._last_wait_report = 0.0\n'),
        (cls.lineno-1,cls.lineno-1,HELPER+"\n"),
    ]
    for a,b,s in sorted(changes,key=lambda z:z[0],reverse=True):
        lines[a:b]=[s]
    new="".join(lines)
    if new.count("timeout=0.12")!=1:fail("Serial timeout source mismatch")
    new=new.replace("timeout=0.12","timeout=0",1)
    # A malformed BESTNAVA interrupts the warm interval, as well as old anchor samples.
    old='''        if data is None:
            self.bad += 1
            self.samples.clear()'''
    if new.count(old)!=1:fail("GNSS invalid-data handling differs")
    new=new.replace(old,old+"\n            self._epoch_gate.interrupt()\n            self.last_valid = None",1)
    ast.parse(new)
    # No config, coordinate transform, covariance or existing Doppler fields modified.
    return new

def get_helpers():
    ns={"math":math}
    exec(compile(HELPER,"gnss_freshness_helpers","exec"),ns)
    return ns["_GPSRobotEpochGate"],ns["_gpsrobot_frames"]

def tests(replay=None):
    Gate,frames=get_helpers()
    b,f=frames(b"",b"$GPGGA,abc\r\n#BESTNAVA,1\r\n#BESTNA")
    assert b==b"#BESTNA" and f==[b"#BESTNAVA,1"]
    b,f=frames(b,b"VA,2\r\n#BESTNAVA,3\r\n$GNRMC,ignored\n")
    assert b==b"" and f[-1]==b"#BESTNAVA,3" and len(f)==2
    try:frames(b"",b"x"*4097)
    except ValueError:pass
    else:raise AssertionError("partial overflow not caught")
    print("PASS split frames, mixed NMEA, latest frame and bounded buffer")
    g=Gate();out=[]
    for i in range(101):
        out.append(g.observe(1482485380+i*.1,1000+i*.1))
    assert out[-1][0] and not out[0][0] and sum(x[0] for x in out)>60
    assert not g.observe(1482485390,1010.01)[0] # duplicate
    assert not g.observe(1482485389.9,1010.02)[0] # reversed
    g=Gate();reasons=Counter()
    for i in range(200):
        ok,reason=g.observe(1482485380+i*.1,1000+i*.13);reasons[reason]+=1
    assert reasons["GNSS_EPOCH_BACKLOG"]>150 and not reasons["GNSS_EPOCH_FRESH_RELATIVE"]
    print("PASS 10-Hz relative epoch warmup; slow backlog, duplicate and reversal rejected")
    g=Gate()
    for i in range(80):g.observe(1482485380+i*.1,1000+i*.1)
    assert g.ready
    assert not g.observe(1482485390,1010)[0] and not g.ready
    assert not g.observe(1482485390.1,1010.1)[0]
    print("PASS gap revokes readiness; no stale position is authorized")
    if replay:
        x={}
        for line in replay.read_text().splitlines():
            d=json.loads(line).get("gps",{})
            if d.get("valid") and "sample_monotonic_s" in d:x[d["sample_monotonic_s"]]=d["gnss_epoch_s"]
        g=Gate();counts=Counter()
        for rx,epoch in sorted(x.items()):
            ok,reason=g.observe(epoch,rx);counts[reason]+=1
        assert counts["GNSS_EPOCH_BACKLOG"]>0 and counts["GNSS_EPOCH_FRESH_RELATIVE"]==0
        print("PASS recorded faulty GNSS epochs rejected:",dict(counts))
    print("GNSS FRESHNESS CORE: PASS")

def load_launcher():
    if not LAUNCH.is_file() or sha(LAUNCH)!=LAUNCH_SHA:
        fail("ONE_LAUNCH source differs; do not change manifest")
    spec=importlib.util.spec_from_file_location("gpsrobot_verified_launch",LAUNCH)
    mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
    mod.environment()
    return mod

def check_stopped(launch,plan):
    if any(n.startswith("/gpsrobot") for n in launch.ros_nodes()):
        fail("GPSRobot still running; stop old launcher, motor power OFF")
    paths={Path(e["file"]).resolve() for e in plan["entries"]}
    paths.add(LAUNCH.resolve())
    for proc in launch.proc_inventory():
        if any(launch.resolve_arg(a,proc["cwd"]) in paths for a in proc["argv"][1:]):
            fail("GPSRobot project process still running: "+str(proc["pid"]))

def atomic(path,data):
    fd,tmp=tempfile.mkstemp(prefix="."+path.name+".",dir=path.parent)
    try:
        mode=path.stat().st_mode & 0o777
        with os.fdopen(fd,"wb") as out:
            out.write(data);out.flush();os.fsync(out.fileno())
        os.chmod(tmp,mode);os.replace(tmp,path)
    finally:
        if os.path.exists(tmp):os.unlink(tmp)

def install(launch,plan):
    if not SOURCE.is_file() or SOURCE.is_symlink() or MANIFEST.is_symlink():
        fail("GNSS source/manifest missing or symlink")
    original=SOURCE.read_bytes();old_manifest=MANIFEST.read_bytes()
    entry=next(e for e in plan["entries"] if e["key"]=="gnss")
    if Path(entry["file"])!=SOURCE or entry["sha256"]!=sha(SOURCE):fail("Source fingerprint mismatch")
    if MARKER.encode() in original:
        print("GNSS FRESHNESS FIX already installed and manifest validated")
        return plan
    updated=patch(original.decode("utf-8"))
    compile(updated,str(SOURCE),"exec")
    new_plan=copy.deepcopy(plan)
    new_entry=next(e for e in new_plan["entries"] if e["key"]=="gnss")
    new_data=updated.encode("utf-8")
    new_entry["sha256"]=hashlib.sha256(new_data).hexdigest()
    backup=ROOT/"backups"/("GNSS_FRESHNESS_"+datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    backup.mkdir(parents=True)
    shutil.copy2(SOURCE,backup/SOURCE.name);shutil.copy2(MANIFEST,backup/MANIFEST.name)
    check_stopped(launch,plan)
    if SOURCE.read_bytes()!=original or MANIFEST.read_bytes()!=old_manifest:fail("File changed during preparation")
    try:
        atomic(SOURCE,new_data)
        atomic(MANIFEST,(json.dumps(new_plan,ensure_ascii=False,indent=2)+"\n").encode("utf-8"))
        launch.validate_plan(json.loads(MANIFEST.read_bytes()))
        assert sha(SOURCE)==new_entry["sha256"]
    except BaseException:
        try:
            atomic(SOURCE,original);atomic(MANIFEST,old_manifest)
        except BaseException:
            print("ROLLBACK FAILED: backup",backup,file=sys.stderr);raise
        print("ROLLBACK originals restored",file=sys.stderr)
        raise
    print("GNSS FRESHNESS INSTALLED | MANIFEST PASS | backup:",backup)
    return new_plan

def probe(launch,plan):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    check_stopped(launch,plan)
    entry=next(e for e in plan["entries"] if e["key"]=="gnss")
    env=dict(os.environ,GNSS_V4=entry["gnss_v4"])
    folder=ROOT/"logs"/("GNSS_FRESHNESS_PROBE_"+datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    folder.mkdir(parents=True)
    status=[]
    rclpy.init();node=Node("gpsrobot_gnss_freshness_probe_readonly")
    def callback(msg):
        try:
            d=json.loads(msg.data)
            if isinstance(d,dict):status.append((time.monotonic(),d))
        except (ValueError,TypeError):pass
    node.create_subscription(String,"/gpsrobot/real/gps_status_v3",callback,qos_profile_sensor_data)
    child=None;completed=False
    try:
        with (folder/"gnss.log").open("wb") as f:
            child=subprocess.Popen(entry["cmd"],cwd=entry["cwd"],env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
            start=time.monotonic();last_print=start-5
            print("GNSS ONLY PROBE 30s | MOTOR OFF | KEEP ROBOT STATIONARY",flush=True)
            while time.monotonic()-start<30:
                if child.poll() is not None:break
                rclpy.spin_once(node,timeout_sec=.1)
                now=time.monotonic()
                if now-last_print>=5:
                    d=status[-1][1] if status else {}
                    print(f"{now-start:.0f}s | {d.get('reason','WAITING')} | lag={d.get('epoch_lag_growth_s')} | frames={d.get('rx_bestnav_frames_total')}",flush=True)
                    last_print=now
            completed=(time.monotonic()-start>=30 and child.poll() is None)
    finally:
        if child is not None and child.poll() is None:
            os.killpg(child.pid,signal.SIGINT)
            try:child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid,signal.SIGTERM);child.wait(timeout=5)
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    good={}
    reasons=Counter(d.get("reason","UNKNOWN") for _,d in status)
    for rx,d in status:
        if d.get("valid") is True and d.get("epoch_ready") is True:
            t=d.get("sample_monotonic_s");e=d.get("gnss_epoch_s")
            if isinstance(t,(float,int)) and isinstance(e,(float,int)) and math.isfinite(t) and math.isfinite(e):
                good[e]=(t,d)
    ordered=sorted(good.items());n=len(ordered)
    epochs=(ordered[-1][0]-ordered[0][0]) if n>1 else 0.
    span=(ordered[-1][1][0]-ordered[0][1][0]) if n>1 else 0.
    consecutive=[b[0]-a[0] for a,b in zip(ordered,ordered[1:])]
    max_gap=max(consecutive,default=None)
    lags=[d["epoch_lag_growth_s"] for _,(t,d) in ordered if isinstance(d.get("epoch_lag_growth_s"),(int,float))]
    max_lag=max(lags,default=None)
    # Require measured sustained fresh samples, not merely process started.
    end_valid=bool(status and status[-1][1].get("valid") and status[-1][1].get("epoch_ready"))
    passed=(n>=120 and span>=15 and abs(span-epochs)<=.35 and max_gap is not None
            and max_gap<=.350001 and max_lag is not None and max_lag<=.35 and end_valid
            and completed)
    report={"status":"PASS_RELATIVE_EPOCH_CADENCE" if passed else "BLOCKED_OR_INCONCLUSIVE",
            "sample_count":n,"valid_receive_span_s":span,"gnss_epoch_span_s":epochs,
            "relative_phase_change_s":span-epochs,"max_epoch_gap_s":max_gap,"max_relative_lag_s":max_lag,
            "last_status_valid":end_valid,"reasons":dict(reasons),"last":status[-1][1] if status else None,
            "note":"Stationary relative epoch cadence only. Absolute timestamp/position/heading and dynamic response are not verified.",
            "motor_commands_sent":False,"auto_authorized":False,"completed_30s":completed,"log":str(folder/"gnss.log")}
    if not passed:
        report["gnss_log_tail"]=(folder/"gnss.log").read_text(errors="replace").splitlines()[-15:]
    (folder/"status.jsonl").write_text("".join(json.dumps({"rx":rx,"status":d},allow_nan=False)+"\n" for rx,d in status))
    (folder/"report.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    download=Path(subprocess.check_output(["xdg-user-dir","DOWNLOAD"],text=True).strip())
    dest=download/"GPSRobot_GNSS_FRESHNESS_RESULT_V1.json"
    dest.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print(json.dumps(report,indent=2,allow_nan=False))
    print("RESULT:",dest)
    if not passed:print("GNSS CHUA DAT | KHONG CHAY AUTO HOAC LAP LAI FIELD TEST")
    else:print("GNSS NHIP EPOCH DA DAT | CAN KIEM TRA DONG BO HEADING TRUOC FIELD TEST")

def main():
    p=argparse.ArgumentParser(description=__doc__)
    g=p.add_mutually_exclusive_group(required=True)
    g.add_argument("--install",action="store_true",help="Install + stationary GNSS-only probe")
    g.add_argument("--probe",action="store_true")
    g.add_argument("--self-test",action="store_true")
    p.add_argument("--replay",type=Path)
    p.add_argument("--source",type=Path,help="Optional source validation for offline tests only")
    a=p.parse_args()
    if not __debug__:fail("Do not use Python -O")
    if a.self_test:
        tests(a.replay)
        if a.source:compile(patch(a.source.read_text()),str(a.source),"exec");print("SOURCE PATCH SYNTAX PASS")
        return
    if a.source or a.replay:fail("--source/--replay for self-test only")
    if os.environ.get("ROS_DOMAIN_ID")!="77" or not shutil.which("ros2"):
        if os.environ.get("GPSROBOT_GNSS_FRESH_REEXEC")=="1":fail("ROS Jazzy environment unavailable")
        env=dict(os.environ,GPSROBOT_GNSS_FRESH_REEXEC="1")
        os.execvpe("bash",["bash","-c",'source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=77 && exec python3 "$@"',"gpsrobot",str(Path(__file__).resolve()),"--install" if a.install else "--probe"],env)
    tests()
    launch=load_launcher();plan=launch.validate_plan(json.loads(MANIFEST.read_bytes()))
    check_stopped(launch,plan)
    if a.install:plan=install(launch,plan)
    elif MARKER not in SOURCE.read_text():fail("Install freshness patch before probe")
    probe(launch,plan)

if __name__=="__main__":
    try:main()
    except KeyboardInterrupt:print("CANCELLED | no motor commands",file=sys.stderr);sys.exit(130)
    except Exception as exc:print("GNSS FRESHNESS BLOCKED:",type(exc).__name__,str(exc),file=sys.stderr);sys.exit(1)
