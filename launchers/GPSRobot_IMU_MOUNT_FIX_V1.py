#!/usr/bin/env python3
"""GPSRobot IMU mounting-reference fix: read-only calibration, exact-source patch.
Never starts ROS nodes, changes ESP32 firmware, or publishes motor commands.
Run with all GPSRobot processes stopped and physical motor power OFF.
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
import socket
import statistics
import subprocess
import sys
import tempfile
import time

ORIGINAL_SHA = "0f19779c2bd8a4cd07ccd5d2f18dc96a2582633f29fa23a6726dba1fb07c5476"
LAUNCH_SHA = "a795d95613093b4c620cd1cd6cd2855aef4ab54bb4db6854a33dfc44146c4007"
ROOT = Path.home() / "GPSRobot_Project"
MANIFEST = ROOT / "launch/one_launch_v6_manifest.json"
LAUNCH = ROOT / "launch/gpsrobot_one_launch_v6.py"
PORT = "/dev/gpsrobot_imu"
VERSION = "MOUNT_REFERENCE_V1"
TILT_LIMIT_DEG = 10.0
CAL_SECONDS = 8.0

def fail(msg):
    raise RuntimeError(msg)

def digest(data):
    return hashlib.sha256(data).hexdigest()

def sha(path):
    return digest(path.read_bytes())

def source_path():
    download = subprocess.check_output(["xdg-user-dir", "DOWNLOAD"], text=True, timeout=5).strip()
    if not download:
        fail("Khong tim thay thu muc Downloads")
    return Path(download) / "GPSRobot_Android_Navigation_V3/gpsrobot_imu_heading_v2.py"

def up(r, p):
    r, p = map(math.radians, (r, p))
    return (-math.sin(p), math.sin(r)*math.cos(p), math.cos(r)*math.cos(p))

def unit(v):
    n = math.sqrt(sum(x*x for x in v))
    if not math.isfinite(n) or n <= 0:
        fail("Invalid mounting vector")
    return tuple(x/n for x in v)

def angle(a, b):
    return math.degrees(math.acos(max(-1., min(1., sum(x*y for x,y in zip(a,b))))))

def wrap(x):
    return (x + 180.) % 360. - 180.

def checked_ref(rows):
    # rows: (monotonic_receive_time, raw gyro xyz deg/s, roll/pitch/yaw deg)
    if len(rows) < 140 or rows[-1][0]-rows[0][0] < CAL_SECONDS:
        fail("Khong du 8 giay mau lien tuc; chua sua file")
    if not all(0 < b[0]-a[0] <= .25 for a,b in zip(rows,rows[1:])):
        fail("IMU bi gian doan luc hieu chuan")
    if not all(math.isfinite(x) for t,g,a in rows for x in (t,*g,*a)):
        fail("Mau hieu chuan khong hop le")
    vectors = [up(*a[:2]) for _,_,a in rows]
    ref = unit(tuple(statistics.median(v[i] for v in vectors) for i in range(3)))
    mount = angle(ref,(0.,0.,1.))
    if mount > TILT_LIMIT_DEG:
        fail(f"IMU lech {mount:.2f} do ngay tren mat ngang: can lap lai IMU, khong noi rong nguong")
    deviations = [angle(v,ref) for v in vectors]
    if max(deviations) > .75:
        fail(f"Tu the chua on dinh (bien thien {max(deviations):.2f} do)")
    ys = [a[2] for _,_,a in rows]
    center = ys[0]
    if max(abs(wrap(y-center)) for y in ys) > 2.:
        fail("Yaw thay doi luc xe phai dung yen")
    for i in range(3):
        magnitudes = sorted(abs(g[i]) for _,g,_ in rows)
        p95 = magnitudes[math.ceil(.95*len(magnitudes))-1]
        if statistics.median(magnitudes)>1.5 or p95>2. or max(magnitudes)>5.:
            fail("IMU co chuyen dong/rung manh; chua xac lap moc")
    return ref, {
        "version": VERSION,
        "samples": len(rows),
        "duration_s": rows[-1][0]-rows[0][0],
        "median_roll_deg": statistics.median(a[0] for _,_,a in rows),
        "median_pitch_deg": statistics.median(a[1] for _,_,a in rows),
        "mount_offset_deg": mount,
        "max_tilt_variation_deg": max(deviations),
        "mount_up_sensor": ref,
        "body_tilt_limit_deg": TILT_LIMIT_DEG,
        "reference": "OPERATOR_CONFIRMED_LEVEL_GROUND_MOTOR_POWER_OFF",
        "absolute_heading_verified": False,
        "motor_commands_sent": False,
    }

def patch(original, ref):
    if digest(original.encode("utf-8")) != ORIGINAL_SHA:
        fail("Source IMU khac ban da doc; dung de tranh sua nham")
    ref = unit(ref)
    if angle(ref,(0.,0.,1.)) > TILT_LIMIT_DEG:
        fail("Mount reference beyond allowed range")
    s = original
    def replace(old, new):
        nonlocal s
        if s.count(old)!=1:
            fail("IMU patch source mismatch: "+old[:80])
        s = s.replace(old,new,1)
    helper = f"""# {VERSION}: independently confirmed flat-ground chassis reference.
# Fixed across reset/recovery; never re-zero while moving or after a fault.
# Reference is the nominal world-up direction expressed in the IMU frame.
MOUNT_UP = {ref!r}
BODY_TILT_LIMIT_DEG = {TILT_LIMIT_DEG!r}

def body_tilt_deg(r,p):
    r,p=map(math.radians,(r,p))
    u=(-math.sin(p),math.sin(r)*math.cos(p),math.cos(r)*math.cos(p))
    dot=sum(x*y for x,y in zip(u,MOUNT_UP))
    return math.degrees(math.acos(max(-1.,min(1.,dot))))

MOUNT_OFFSET_DEG = math.degrees(math.acos(max(-1.,min(1.,MOUNT_UP[2]))))

"""
    replace("class Tracker:\n", helper+"class Tracker:\n")
    replace("        r,p,y=a; level=max(abs(r),abs(p))<=10", 
            "        r,p,y=a; tilt=body_tilt_deg(r,p); level=tilt<=BODY_TILT_LIMIT_DEG")
    replace("            self.reason = (\n                f'IMU FAULT: dt={dt:.4f}s, '\n                f'roll={r:.2f}deg, pitch={p:.2f}deg'\n            )",
            """            cause='SAMPLE_GAP' if not 0<dt<=.25 else 'BODY_TILT'
            self.reason = (
                f'IMU FAULT: cause={cause}, dt={dt:.4f}s, '
                f'roll={r:.2f}deg, pitch={p:.2f}deg, '
                f'body_tilt={tilt:.2f}deg, limit={BODY_TILT_LIMIT_DEG:.1f}deg'
            )""")
    replace("level=max(abs(r),abs(p))<=10)",
            "level=body_tilt_deg(r,p)<=BODY_TILT_LIMIT_DEG,\n"
            "                 body_tilt_deg=body_tilt_deg(r,p), mount_offset_deg=MOUNT_OFFSET_DEG,\n"
            "                 body_tilt_limit_deg=BODY_TILT_LIMIT_DEG, mount_reference_version='MOUNT_REFERENCE_V1')")
    # Fix diagnostic wording only; no new interface or control changes.
    replace("Giữ IMU nằm ngang, đứng yên 5 giây",
            "Giữ xe trên nền ngang, đứng yên 5 giây")
    ast.parse(s)
    return s

def module_from_text(s, name):
    import types
    mod=types.ModuleType(name)
    exec(compile(s, name, "exec"), mod.__dict__)
    return mod

def mock_frame(r=4.86, p=-4.10, y=179., gx=0., gy=0., gz=0.):
    g = [round(x*32768/2000) for x in (gx,gy,gz)]
    a = [round(wrap(x)*32768/180) for x in (r,p,y)]
    return tuple(g+[1000,2000,2000]+a)

def ready_tracker(mod,r=4.86,p=-4.10):
    tr=mod.Tracker()
    for i in range(110):
        t=1.+.05*i
        tr.ingest(t,mock_frame(r,p))
    assert tr.state(t).get("ready") is True
    return tr,t

def expect_error(fn):
    try: fn()
    except RuntimeError: return
    raise AssertionError("Expected fail-closed")

def self_test(original):
    old=module_from_text(original,"imu_old")
    rows=[(i*.05,(.1,-.1,.1),(4.86+.025*math.sin(i),-4.10,179.)) for i in range(162)]
    ref,report=checked_ref(rows)
    new=module_from_text(patch(original,ref),"imu_new")
    # Reproduce reported failure exactly; baseline here is historical example, not live calibration.
    old_tr,t=ready_tracker(old)
    new_tr,t=ready_tracker(new)
    fault=mock_frame(7.07,-10.29)
    old_tr.ingest(t+.05,fault)
    assert old_tr.broken and not old_tr.state(t+.05)["ready"]
    new_tr.ingest(t+.05,fault)
    st=new_tr.state(t+.05)
    assert st["ready"] and st["level"] and 6.4<st["body_tilt_deg"]<6.8
    assert st["pitch"]<-10 and st["absolute_verified"] is False
    print("PASS historical tilt-fault replay: old LOCKED; corrected flat-reference READY")
    # Real relative inclination beyond 10 degrees still trips on the first sample.
    new_tr.ingest(t+.10,mock_frame(4.86,-15.))
    assert new_tr.broken and not new_tr.state(t+.10)["ready"]
    assert "BODY_TILT" in new_tr.reason
    for i in range(150):
        new_tr.ingest(t+.15+.05*i,mock_frame())
    assert not new_tr.state(t+.15+.05*149)["ready"]
    mount_before=new.MOUNT_UP
    gen=new_tr.generation
    new_tr.reset()
    assert new.MOUNT_UP==mount_before and new_tr.generation==gen+1
    # Reset on tilted robot cannot redefine mount or pass warmup.
    for i in range(150):
        new_tr.ingest(100.+.05*i,mock_frame(4.86,-15.))
    assert not new_tr.state(107.45)["ready"]
    print("PASS 10-degree chassis-tilt latch, reset cannot redefine mounting reference")
    # Also catch combined roll+pitch and either sign.
    identity=module_from_text(patch(original,(0.,0.,1.)),"identity")
    assert identity.body_tilt_deg(8.,8.)>10.
    for r,p in [(11.,0.),(-11.,0.),(0.,11.),(0.,-11.)]:
        assert identity.body_tilt_deg(r,p)>10.
    tr,t=ready_tracker(new)
    tr.ingest(t+.251,mock_frame())
    assert tr.broken and "SAMPLE_GAP" in tr.reason
    tr,t=ready_tracker(new)
    assert not tr.state(t+.351)["valid"] and tr.broken
    print("PASS sample-gap and stale-data lock unchanged")
    # Existing yaw algorithm and public HTTP data contracts remain intact.
    tr1,t=ready_tracker(old);tr2,t=ready_tracker(new)
    for i in range(1,81):
        stamp=t+i*.05
        frame=mock_frame(4.86,-4.10,179.,gz=12.)
        tr1.ingest(stamp,frame);tr2.ingest(stamp,frame)
    a,b=tr1.state(stamp),tr2.state(stamp)
    assert a["ready"] and b["ready"]
    assert all(a[k]==b[k] for k in ("turn","yaw_rate_rad_s","yaw_relative_rad","estimate","enu_rad","hold","absolute_verified","generation"))
    assert set(a).issubset(b)
    json.dumps(b,allow_nan=False)
    print("PASS gyro yaw/rate/sign and HTTP compatibility; no absolute heading asserted")
    expect_error(lambda: checked_ref(rows[:25]))
    moving=list(rows);moving[80]=(moving[80][0],(0.,0.,25.),moving[80][2])
    expect_error(lambda: checked_ref(moving))
    tilted=[(t,g,(0.,12.,a[2])) for t,g,a in rows]
    expect_error(lambda: checked_ref(tilted))
    unstable=list(rows);unstable[80]=(unstable[80][0],unstable[80][1],(4.86,0.,179.))
    expect_error(lambda: checked_ref(unstable))
    expect_error(lambda: checked_ref(rows[:70]+rows[80:]))
    print("PASS short, moving, unstable, excessive mount and gapped calibration rejected")
    assert report["absolute_heading_verified"] is False
    print("IMU MOUNT FIX: SYNTHETIC TESTS PASS")

def check_stopped(launch,plan):
    nodes=launch.ros_nodes()
    if any(n.startswith("/gpsrobot") for n in nodes):
        fail("GPSRobot van chay. Ctrl+C launcher cu, tat nguon dong co, roi chay lai lenh")
    with socket.socket() as s:
        s.settimeout(.3)
        if s.connect_ex(("127.0.0.1",8771))==0:
            fail("HTTP IMU 8771 van chay; dung launcher cu truoc")
    paths={Path(e["file"]).resolve() for e in plan["entries"]}
    paths.add(LAUNCH.resolve())
    for proc in launch.proc_inventory():
        if any(launch.resolve_arg(a,proc["cwd"]) in paths for a in proc["argv"][1:]):
            fail("Tien trinh GPSRobot con chay: PID "+str(proc["pid"]))

def read_calibration(orig):
    import serial
    if not Path(PORT).exists():
        fail("Khong thay /dev/gpsrobot_imu; kiem tra USB IMU")
    rows=[]
    bad=0
    with serial.Serial(PORT,230400,timeout=.04,write_timeout=.2,exclusive=True) as ser:
        def read(reg,n):
            ser.reset_input_buffer()
            ser.write(orig.request(reg,n))
            return orig.decode(ser.read(5+2*n),n)
        if read(0x24,1)!=(0,):
            fail("IMU khong o che do 9 truc; khong thay cau hinh")
        print("DANG DO MOC 8 GIAY | GIU XE DUNG YEN",flush=True)
        start=time.monotonic()
        while time.monotonic()-start<CAL_SECONDS+.35:
            tick=time.monotonic()
            try:
                values=read(0x37,9)
                sample=time.monotonic()
                g,a,_=orig.unpack(values)
                rows.append((sample,g,a))
            except ValueError:
                bad+=1
            time.sleep(max(0.,.05-(time.monotonic()-tick)))
    if bad>5:
        fail(f"Qua nhieu khung Modbus loi: {bad}")
    ref,report=checked_ref(rows)
    report["bad_frames"]=bad
    return ref,report

def load_launcher():
    if not LAUNCH.is_file() or sha(LAUNCH)!=LAUNCH_SHA:
        fail("ONE_LAUNCH V6 khac fingerprint da xac minh; chua sua file")
    spec=importlib.util.spec_from_file_location("gpsrobot_verified_launch",LAUNCH)
    launch=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    launch.environment()
    return launch

def atomic_write(path,data):
    mode=path.stat().st_mode & 0o777
    fd,tmp=tempfile.mkstemp(prefix="."+path.name+".",dir=path.parent)
    try:
        with os.fdopen(fd,"wb") as f:
            f.write(data);f.flush();os.fsync(f.fileno())
        os.chmod(tmp,mode)
        os.replace(tmp,path)
    finally:
        if os.path.exists(tmp):os.unlink(tmp)

def install():
    launch=load_launcher()
    src=source_path()
    if not src.is_file() or src.is_symlink() or not MANIFEST.is_file() or MANIFEST.is_symlink():
        fail("Thieu source IMU / manifest hoac symlink khong duoc ho tro")
    old_bytes=src.read_bytes()
    old_manifest=MANIFEST.read_bytes()
    plan=json.loads(old_manifest)
    launch.validate_plan(plan)
    matches=[e for e in plan["entries"] if e["key"]=="imu_http"]
    if len(matches)!=1 or Path(matches[0]["file"])!=src:
        fail("Manifest IMU khong trung source")
    if digest(old_bytes)!=ORIGINAL_SHA:
        if VERSION.encode() in old_bytes and matches[0]["sha256"]==sha(src):
            print("IMU MOUNT FIX DA DUOC CAI | manifest hop le. Khong hieu chuan lai tu dong.")
            return
        fail("Source IMU khac ban da doc; khong sua")
    original=old_bytes.decode("utf-8")
    self_test(original)
    check_stopped(launch,plan)
    print("\nDat XE tren nen cung ngang (kiem tra THAN XE bang thuoc thuy neu co), dung yen.")
    print("Tat NGUON DONG CO, giu nguon USB IMU; khong doi vi tri lap IMU sau hieu chuan.")
    if input("Nhap LEVEL khi da xac nhan nen ngang va nguon dong co OFF: ").strip()!="LEVEL":
        fail("Da huy; khong thay doi file")
    ref,report=read_calibration(module_from_text(original,"imu_calibration"))
    print(f"MOC THAT: roll={report['median_roll_deg']:+.3f} pitch={report['median_pitch_deg']:+.3f} | offset={report['mount_offset_deg']:.3f} deg")
    new=patch(original,ref)
    candidate=module_from_text(new,"imu_candidate")
    assert angle(candidate.MOUNT_UP,ref)<1e-5
    assert candidate.BODY_TILT_LIMIT_DEG==10.
    # Confirm the generated reference yields readiness using raw measured median angles.
    tr,t=ready_tracker(candidate,report["median_roll_deg"],report["median_pitch_deg"])
    assert tr.state(t)["body_tilt_deg"] < .1
    altered=copy.deepcopy(plan)
    entry=next(e for e in altered["entries"] if e["key"]=="imu_http")
    entry["sha256"]=digest(new.encode("utf-8"))
    # Only the one IMU fingerprint changes. All other dependencies unchanged.
    compare=copy.deepcopy(altered)
    next(e for e in compare["entries"] if e["key"]=="imu_http")["sha256"]=matches[0]["sha256"]
    assert compare==plan
    check_stopped(launch,plan)
    if src.read_bytes()!=old_bytes or MANIFEST.read_bytes()!=old_manifest:
        fail("Source/manifest da thay doi trong khi do; huy cap nhat")
    launch.validate_plan(plan)
    backup=ROOT/"backups"/("IMU_MOUNT_FIX_"+datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    backup.mkdir(parents=True,exist_ok=False)
    shutil.copy2(src,backup/src.name)
    shutil.copy2(MANIFEST,backup/MANIFEST.name)
    report.update(old_sha256=digest(old_bytes),new_sha256=entry["sha256"],
                  source=str(src),backup=str(backup),scope="IMU mounting reference only",
                  calibration_evidence="physical stationary reference, no moving validation")
    (backup/"calibration.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    try:
        atomic_write(src,new.encode("utf-8"))
        atomic_write(MANIFEST,(json.dumps(altered,ensure_ascii=False,indent=2)+"\n").encode("utf-8"))
        launch.validate_plan(json.loads(MANIFEST.read_bytes()))
        ast.parse(src.read_text())
        assert sha(src)==entry["sha256"]
    except BaseException:
        # Both originals restored; do not start anything if restore fails.
        try:
            atomic_write(src,old_bytes)
            atomic_write(MANIFEST,old_manifest)
        except BaseException:
            print("ROLLBACK FAILED | BACKUP:",backup,file=sys.stderr)
            raise
        print("ROLLBACK: original source and manifest restored",file=sys.stderr)
        raise
    print("IMU MOUNT FIX INSTALLED | ONE_LAUNCH MANIFEST: PASS")
    print("BACKUP:",backup)
    print("10-DEG RELATIVE TILT LATCH ACTIVE | SAMPLE WATCHDOG UNCHANGED")
    print("NO MOTOR COMMANDS | ESP32, APP, GROUND4, EKF, IMU YAW UNCHANGED")
    print("Can kiem chung khi di chuyen; AUTO van khoa.")

def main():
    p=argparse.ArgumentParser(description=__doc__)
    g=p.add_mutually_exclusive_group(required=True)
    g.add_argument("--install",action="store_true")
    g.add_argument("--self-test",action="store_true")
    p.add_argument("--source",type=Path,help="Source for offline self-test only")
    a=p.parse_args()
    if not __debug__:
        fail("Do not use Python -O")
    if a.self_test:
        data=(a.source or source_path()).read_bytes()
        if digest(data)!=ORIGINAL_SHA:fail("Wrong source for this patch")
        self_test(data.decode("utf-8"))
        return
    if a.source:p.error("--source only for offline --self-test")
    if os.environ.get("ROS_DOMAIN_ID")!="77" or not shutil.which("ros2"):
        if os.environ.get("GPSROBOT_IMU_FIX_REEXEC")=="1":
            fail("ROS Jazzy environment unavailable")
        env=dict(os.environ,GPSROBOT_IMU_FIX_REEXEC="1")
        os.execvpe("bash",["bash","-c",'source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=77 && exec python3 "$@"',"gpsrobot",str(Path(__file__).resolve()),"--install"],env)
    install()

if __name__=="__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("CANCELLED; no motors started",file=sys.stderr)
        sys.exit(130)
    except Exception as exc:
        print("IMU MOUNT FIX BLOCKED:",type(exc).__name__,str(exc),file=sys.stderr)
        sys.exit(1)
