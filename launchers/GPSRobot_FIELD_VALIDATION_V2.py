#!/usr/bin/env python3
"""GPSRobot restart launcher from the verified running stack.

--prepare: read current argv/graph, record only allowlisted non-secret commands.
--start: cold start in one terminal; default DRY, no AUTO motor path.
No broad kill, no new motor command publisher, no authentication secrets stored.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import signal
import subprocess
import sys
import time
import urllib.request
from datetime import datetime

HOME=Path.home()
ROOT=HOME/"GPSRobot_Project"
MANIFEST=ROOT/"launch/one_launch_v6_manifest.json"
CHILDREN=[]
STOP=False
GENERIC_TOPICS={"/rosout","/parameter_events","/diagnostics"}
# Exact script paths verified in the user's checkpoint; only motor launch is special.
SPECS=[
 ("imu_http",None,"download:gpsrobot_imu_heading_v2.py"),
 ("imu_bridge","/gpsrobot_imu_ros_bridge","sensors/gpsrobot_imu_ros_bridge.py"),
 ("ground",None,"launch/gpsrobot_manual_speed_s2.sh"),
 ("wheel_legacy","/gpsrobot_wheel_odom_real","sensors/gpsrobot_wheel_odom_real.py"),
 ("wheel_v3","/gpsrobot_wheel_odom_v3","sensors/gpsrobot_wheel_odom_v3.py"),
 ("bias","/gpsrobot_imu_bias_v3","sensors/gpsrobot_imu_bias_v4.py"),
 ("recovery","/gpsrobot_imu_recovery_v4","sensors/gpsrobot_imu_recovery_v4.py"),
 ("gnss","/gpsrobot_gnss_ros_v3","sensors/gpsrobot_gnss_ros_v3.py"),
 ("local_legacy","/gpsrobot_ekf_local","ekf:localization/ekf_local_v2.yaml"),
 ("local_trial","/gpsrobot_ekf_local_v3","ekf:localization/ekf_local_v3_trial.yaml"),
 ("local_integrated","/gpsrobot_ekf_local_v3_integrated","ekf:localization/ekf_local_v3_integrated.yaml"),
 ("heading","/gpsrobot_heading_enu_v6_verify","sensors/gpsrobot_heading_enu_v6_verify.py"),
 ("global","/gpsrobot_ekf_global_v3","ekf:localization/ekf_global_v3.yaml"),
 ("rpp","/gpsrobot_rpp_real_v4","navigation/real/gpsrobot_rpp_real_v4.py"),
 ("supervisor","/gpsrobot_mode_supervisor_v1","navigation/real/gpsrobot_mode_supervisor_v1.py"),
 ("live_firebase","/gpsrobot_live_bridge_v4","firebase/gpsrobot_live_bridge_v4.py"),
 ("command_firebase","/gpsrobot_firebase_real_preview_v4","firebase/firebase_ros_real_preview_v5.py"),
]
GROUND_NODES={"/gpsrobot_camera_node","/gpsrobot_manual_mode_manager","/gpsrobot_serial_bridge","/gpsrobot_webrtc_server"}
REQUIRED=set(n for _,n,_ in SPECS if n not in (None,"/gpsrobot_wheel_odom_real","/gpsrobot_ekf_local","/gpsrobot_ekf_local_v3"))|GROUND_NODES
LEGACY={"/gpsrobot_ekf_local_v3","/gpsrobot_ekf_local","/gpsrobot_wheel_odom_real"}
INTERACTIVE={"live_firebase","command_firebase"}
DEPENDENCIES=(
    "launch/gpsrobot_manual_speed_s2.launch.py",
    "vision/gpsrobot_camera_node.py",
    "vision/gpsrobot_manual_mode_manager_speed_s2.py",
    "vision/gpsrobot_webrtc_server_speed_s2.py",
    "navigation/real/rpp_core_v4.py",
    "navigation/gpsrobot_system_rpp_v2/path_geometry.py",
    "navigation/gpsrobot_system_rpp_v2/speed_plan.py",
)
def dependency_paths():
    return [ROOT/p for p in DEPENDENCIES]+[HOME/"GPSRobot_ESP32/ros2_bridge/gpsrobot_serial_bridge_speed_s2.py"]

EKF_EXE=Path("/opt/ros/jazzy/lib/robot_localization/ekf_node")

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def fail(s):raise RuntimeError(s)
def ros_nodes():
    return [n.strip() for n in subprocess.check_output(["ros2","node","list"],text=True,timeout=15).splitlines() if n.strip()]
def get_download():
    return Path(subprocess.check_output(["xdg-user-dir","DOWNLOAD"],text=True).strip())/"GPSRobot_Android_Navigation_V3"
def path_for(spec,download):
    if spec.startswith("download:"):return download/spec.split(":",1)[1]
    if spec.startswith("ekf:"):return ROOT/spec[4:]
    return ROOT/spec

def environment():
    if os.environ.get("ROS_DOMAIN_ID")!="77" or not shutil.which("ros2"):
        fail("source /opt/ros/jazzy/setup.bash and export ROS_DOMAIN_ID=77 first")

def proc_inventory():
    out=[]
    for p in Path("/proc").iterdir():
        if not p.name.isdigit() or int(p.name)==os.getpid():continue
        try:
            if p.stat().st_uid!=os.getuid():continue
            argv=[os.fsdecode(x) for x in (p/"cmdline").read_bytes().split(b"\0") if x]
            if not argv:continue
            cwd=(p/"cwd").resolve();exe=(p/"exe").resolve()
            out.append(dict(pid=int(p.name),argv=argv,cwd=cwd,exe=exe))
        except (OSError,ValueError,RuntimeError):pass
    return out

def resolve_arg(a,cwd):
    try:
        p=Path(a)
        return (p if p.is_absolute() else cwd/p).resolve()
    except (ValueError,OSError,RuntimeError):return None

def locate_script(procs,path):
    matches=[]
    for p in procs:
        # A Python child with the script as argv; not ros2 launch parent or shell grep.
        if "python" not in Path(p["argv"][0]).name.lower():continue
        for i,a in enumerate(p["argv"][1:],1):
            if resolve_arg(a,p["cwd"])==path.resolve():
                matches.append((p,i));break
    if len(matches)!=1:fail(f"Expected exactly one process for {path.name}; found {len(matches)}")
    return matches[0]

def locate_ekf(procs,yaml):
    matches=[]
    for p in procs:
        if p["exe"]!=EKF_EXE.resolve():continue
        if any(resolve_arg(a,p["cwd"])==yaml.resolve() for a in p["argv"][1:]):
            matches.append(p)
    if len(matches)!=1:fail(f"Expected exactly one EKF for {yaml.name}; found {len(matches)}")
    return matches[0]

def approved_ros_args(args,cwd):
    """Allowlist ROS remap/parameter syntax. Never save arbitrary arguments."""
    if not args:return []
    if args[0]!="--ros-args":fail("Unexpected non-ROS arguments; not captured")
    result=["--ros-args"];i=1
    while i<len(args):
        flag=args[i]
        if flag=="--":result.append(flag);i+=1;continue
        if flag not in ("-r","--remap","--params-file","-p","--param","--log-level") or i+1>=len(args):
            fail(f"Unexpected ROS flag {flag!r}; not captured")
        v=args[i+1]
        if flag=="--params-file":
            p=resolve_arg(v,cwd)
            if p is None or not p.is_file() or not p.is_relative_to(ROOT/"localization") or p.suffix!=".yaml":
                fail("ROS parameter file outside approved localization folder")
            v=str(p)
        elif flag in ("-r","--remap"):
            if not re.fullmatch(r"[A-Za-z0-9_/~]+:=[A-Za-z0-9_/~]+",v):fail("Unapproved remapping")
        elif flag in ("-p","--param"):
            if not re.fullmatch(r"[A-Za-z0-9_./]+:=(?:true|false|[-+0-9.eE]+)",v):fail("Unapproved parameter argument")
        elif not re.fullmatch(r"(?:[A-Za-z0-9_]+:=)?(?:DEBUG|INFO|WARN|ERROR|FATAL|debug|info|warn|error|fatal)",v):
            fail("Unapproved log level")
        result.extend([flag,v]);i+=2
    return result

def python_interpreter(proc):
    a=proc["argv"][0]
    if Path(a).is_absolute():p=Path(a)
    elif "/" in a:p=proc["cwd"]/a
    else:
        found=shutil.which(a)
        if not found:fail("Python interpreter not on PATH")
        p=Path(found)
    if not p.is_file() or "python" not in p.name.lower():fail("Unknown Python interpreter")
    # Do not resolve virtualenv symlinks: preserve the interpreter path.
    if not (p.is_relative_to(HOME) or p.is_relative_to("/usr/bin") or p.is_relative_to("/usr/local/bin")):
        fail("Interpreter outside expected location")
    return str(p)

def script_args(key,args,cwd):
    if key=="supervisor":
        if args!=["--audit"]:fail("Supervisor must run in diagnostic audit mode")
        return args
    if key=="heading":
        if args!=["--run"]:fail("Heading has specific external-reference settings; review before recapturing.")
        return args
    if key=="imu_http":
        if not args:return []
        # Only the exact recognized serial port option.
        if len(args)==2 and args[0]=="--imu-port" and args[1] in ("/dev/gpsrobot_imu","/dev/ttyUSB0"):
            return args
        fail("IMU HTTP options differ; not captured")
    if key in INTERACTIVE:
        if args:fail(f"Firebase {key} has private or unexpected startup options; not captured")
        return []
    return approved_ros_args(args,cwd)

def graph_snapshot():
    import rclpy
    from rclpy.node import Node
    rclpy.init();n=Node("gpsrobot_one_launch_inventory")
    try:
        end=time.monotonic()+1.5
        while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
        graph={}
        for name,ns in n.get_node_names_and_namespaces():
            full=(ns.rstrip("/")+"/"+name)
            if full=="/gpsrobot_one_launch_inventory":continue
            try:
                pub=[t for t,_ in n.get_publisher_names_and_types_by_node(name,ns)]
                sub=[t for t,_ in n.get_subscriber_names_and_types_by_node(name,ns)]
                graph[full]=dict(pub=pub,sub=sub)
            except Exception:pass
        return graph
    finally:
        n.destroy_node()
        if rclpy.ok():rclpy.shutdown()

def choose_legacy(graph):
    # Removing an ordinary sensor/filter is allowed only if its output has no
    # retained subscribers or TF output. Unknown graph => retain, never guess.
    retain=set(graph);exclude=[]
    for old in ("/gpsrobot_ekf_local_v3","/gpsrobot_ekf_local","/gpsrobot_wheel_odom_real"):
        if old not in graph:continue
        pubs=set(graph[old]["pub"])-GENERIC_TOPICS
        subs={n for n in retain if n!=old and pubs.intersection(graph[n]["sub"])}
        if not pubs or pubs & {"/tf","/tf_static"} or subs:continue
        exclude.append(old);retain.discard(old)
    return exclude

def make_plan(procs,graph,download):
    entries=[]
    exclude=choose_legacy(graph)
    for key,node,spec in SPECS:
        if node in exclude or (node in LEGACY and node not in graph):continue
        path=path_for(spec,download)
        if not path.is_file():fail("Missing file: "+str(path))
        if key=="ground":
            entries.append(dict(key=key,node=None,kind="ground",file=str(path),sha256=sha(path)))
            continue
        if spec.startswith("ekf:"):
            proc=locate_ekf(procs,path)
            args=approved_ros_args(proc["argv"][1:],proc["cwd"])
            if not any(a=="__node:="+node.strip("/") for a in args):fail("EKF node remap mismatch: "+node)
            cmd=[str(EKF_EXE),*args]
            kind="ekf"
        else:
            proc,i=locate_script(procs,path)
            args=script_args(key,proc["argv"][i+1:],proc["cwd"])
            cmd=[python_interpreter(proc),"-u",str(path),*args]
            kind="python"
        cwd=proc["cwd"]
        if not cwd.is_dir() or not cwd.is_relative_to(HOME):fail("Unapproved process working directory: "+key)
        entry=dict(key=key,node=node,kind=kind,file=str(path),sha256=sha(path),cmd=cmd,cwd=str(cwd))
        if key=="gnss":
            # Only authorized module path, no other process environment saved.
            v4=download/"gpsrobot_gnss_v4_live_map.py"
            if not v4.is_file():fail("Missing GNSS V4 module")
            entry["gnss_v4"]=str(v4);entry["gnss_sha256"]=sha(v4)
        entries.append(entry)
    dependencies=dependency_paths()
    for e in entries:
        args=e.get("cmd",[])
        for i,a in enumerate(args[:-1]):
            if a=="--params-file":dependencies.append(Path(args[i+1]))
    hashes={}
    for p in dependencies:
        if not p.is_file():fail("Missing dependency: "+str(p))
        hashes[str(p)]=sha(p)
    return dict(format="GPSROBOT_ONE_LAUNCH_V6",domain=77,entries=entries,dependencies=hashes,
        excluded_legacy=exclude,notes="No credentials or motor authorization captured. Cold start defaults to dry.")

def prepare():
    environment()
    current=ros_nodes()
    if len(current)!=len(set(current)):fail("Duplicate ROS node names currently visible; no manifest created")
    missing=REQUIRED-set(current)
    if missing:fail("Missing required current ROS nodes: "+", ".join(sorted(missing)))
    graph=graph_snapshot()
    if REQUIRED-set(graph):fail("Graph discovery incomplete; try again without stopping nodes")
    # Legacy nodes that are present in ros_nodes but absent from graph cannot be considered removable.
    if (LEGACY&set(current))-set(graph):fail("Legacy graph incomplete; no manifest created")
    plan=make_plan(proc_inventory(),graph,get_download())
    validate_plan(plan)
    dest=ROOT/"launch/gpsrobot_one_launch_v6.py"
    if dest.exists() and dest.read_bytes()!=Path(__file__).read_bytes():
        backup=ROOT/"backups"/("ONE_LAUNCH_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        backup.mkdir(parents=True);shutil.copy2(dest,backup/dest.name)
    if dest.resolve()!=Path(__file__).resolve():
        tmp=dest.with_suffix(".tmp");shutil.copy2(__file__,tmp);tmp.replace(dest)
    # Atomic write, mode 0600. Contents are allowlisted commands only.
    tmp=MANIFEST.with_suffix(".tmp")
    tmp.write_text(json.dumps(plan,indent=2,ensure_ascii=False));tmp.chmod(0o600);tmp.replace(MANIFEST)
    wrapper=ROOT/"launch/gpsrobot_one_launch_v6.sh"
    shell='#!/usr/bin/env bash\nset -eo pipefail\nsource /opt/ros/jazzy/setup.bash\nexport ROS_DOMAIN_ID=77\nexec python3 "$HOME/GPSRobot_Project/launch/gpsrobot_one_launch_v6.py" --start "$@"\n'
    if wrapper.exists() and wrapper.read_text()!=shell:
        backup=ROOT/"backups"/("ONE_LAUNCH_WRAPPER_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        backup.mkdir(parents=True);shutil.copy2(wrapper,backup/wrapper.name)
    tmp=wrapper.with_suffix(".tmp")
    tmp.write_text(shell);tmp.chmod(0o755);tmp.replace(wrapper)
    print("ONE_LAUNCH MANIFEST READY:",MANIFEST)
    print("Startup order:")
    for i,e in enumerate(plan["entries"],1):print(f" {i:02d} {e['key']} | {e.get('node') or '-'}")
    print("Legacy excluded on NEXT cold start:",plan["excluded_legacy"] or "none; dependencies retained")
    print("Current processes unchanged. No motors enabled by preparation. Launcher:",wrapper)

def validate_plan(plan):
    if plan.get("format")!="GPSROBOT_ONE_LAUNCH_V6" or plan.get("domain")!=77:fail("Unknown manifest")
    keys=[e["key"] for e in plan["entries"]]
    if len(keys)!=len(set(keys)) or keys!=[k for k,_,_ in SPECS if k in keys]:
        fail("Invalid sequence")
    if set(k for k,n,_ in SPECS if n not in LEGACY)-set(keys):fail("Manifest misses required entries")
    download=get_download()
    required_deps={str(p) for p in dependency_paths()}
    for e in plan["entries"]:
        args=e.get("cmd",[])
        required_deps.update(args[i+1] for i,a in enumerate(args[:-1]) if a=="--params-file")
    if set(plan.get("dependencies",{}))!=required_deps:fail("Incomplete dependency hashes")
    for path,digest in plan["dependencies"].items():
        p=Path(path)
        if not p.is_file() or sha(p)!=digest:fail("Dependency changed: "+path)
    for e in plan["entries"]:
        key,node,spec=next(x for x in SPECS if x[0]==e["key"])
        p=path_for(spec,download)
        if e.get("node")!=node or Path(e["file"])!=p or not p.is_file() or sha(p)!=e["sha256"]:
            fail("File changed since preparation: "+str(p))
        if key=="ground":continue
        cmd=e["cmd"]
        cwd=Path(e["cwd"])
        if not cwd.is_dir() or not cwd.is_relative_to(HOME):fail("Invalid process working directory")
        if spec.startswith("ekf:"):
            if cmd[0]!=str(EKF_EXE):fail("Unexpected EKF executable")
            approved_ros_args(cmd[1:],ROOT)
            if "__node:="+node.strip("/") not in cmd:fail("EKF node remap changed")
        else:
            if len(cmd)<3 or cmd[1:3]!=["-u",str(p)] or not Path(cmd[0]).is_file() or "python" not in Path(cmd[0]).name.lower() or not (Path(cmd[0]).is_relative_to(HOME) or Path(cmd[0]).is_relative_to("/usr/bin") or Path(cmd[0]).is_relative_to("/usr/local/bin")):
                fail("Unexpected Python executable")
            script_args(key,cmd[3:],ROOT)
        if key=="gnss":
            v=download/"gpsrobot_gnss_v4_live_map.py"
            if e.get("gnss_v4")!=str(v) or sha(v)!=e.get("gnss_sha256"):
                fail("GNSS V4 dependency changed")
    return plan

def wait_nodes(expected,proc=None,timeout=25):
    end=time.monotonic()+timeout
    while time.monotonic()<end and not STOP:
        if proc is not None and proc.poll() is not None:fail("Child exited before ROS discovery: "+str(proc.args[0]))
        if expected.issubset(set(ros_nodes())):return
        time.sleep(.3)
    fail("ROS discovery timed out: "+", ".join(sorted(expected)))

def wait_imu(proc,live):
    end=time.monotonic()+60
    while time.monotonic()<end and not STOP:
        if proc.poll() is not None:fail("IMU HTTP process exited")
        try:
            with urllib.request.urlopen("http://127.0.0.1:8771/state",timeout=.5) as f:d=json.load(f)
            if isinstance(d,dict) and d.get("valid") is True and (not live or
                    (d.get("ready") is True and d.get("hold") is False)):return
        except (OSError,ValueError):pass
        time.sleep(.5)
    fail("IMU HTTP readiness not reached")

def shutdown(signum=None,frame=None):
    global STOP
    STOP=True

def terminate_children():
    # Stop motor-facing launch first, then other children in reverse order.
    # No signals sent to anything outside children started by this launcher.
    ordered=sorted(reversed(CHILDREN),key=lambda item: item[0]!="ground")
    for key,p,grouped in ordered:
        if p.poll() is None:
            try:
                if grouped:os.killpg(p.pid,signal.SIGINT)
                else:p.send_signal(signal.SIGINT)
            except ProcessLookupError:pass
    end=time.monotonic()+8
    while time.monotonic()<end and any(p.poll() is None for _,p,_ in CHILDREN):time.sleep(.1)
    for key,p,grouped in reversed(CHILDREN):
        if p.poll() is None:
            try:
                if grouped:os.killpg(p.pid,signal.SIGTERM)
                else:p.terminate()
            except ProcessLookupError:pass
    for _,p,_ in CHILDREN:
        try:p.wait(timeout=3)
        except subprocess.TimeoutExpired:print("Child still running; inspect PID",p.pid)

def start(live, field_length=None, reference=None):
    environment()
    plan=validate_plan(json.loads(MANIFEST.read_text()))
    # Only cold start; never silently stop current working sessions.
    old=[n for n in ros_nodes() if n.startswith("/gpsrobot")]
    if old:fail("Existing GPSRobot nodes detected; no duplicate started. Use after clean shutdown/reboot.")
    # Also catch HTTP/non-ROS children that own devices.
    download=get_download()
    recognized={path_for(spec,download).resolve() for _,_,spec in SPECS if not spec.startswith("ekf:")}
    recognized.update(p.resolve() for p in dependency_paths() if p.suffix==".py")
    for proc in proc_inventory():
        if proc["exe"]==EKF_EXE.resolve() or any(resolve_arg(a,proc["cwd"]) in recognized for a in proc["argv"]):
            fail("Existing project process detected; no duplicate started")
    if live:
        print("MANUAL LIVE only. AUTO remains disabled. Closed flat area, supervised, motor power OFF initially, physical cutoff available.")
        if input("Type MANUAL LIVE to acknowledge the conditions: ").strip()!="MANUAL LIVE":fail("Cancelled")
    logs=ROOT/"logs"/("ONE_LAUNCH_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"));logs.mkdir(parents=True)
    print("Mode:","MANUAL LIVE" if live else "DRY (motor commands disabled)","| logs:",logs,flush=True)
    signal.signal(signal.SIGINT,shutdown);signal.signal(signal.SIGTERM,shutdown)
    try:
        for e in plan["entries"]:
            if STOP:break
            key=e["key"];env=dict(os.environ)
            env.pop("GPSROBOT_V4_CALIBRATION_SESSION",None)
            env["ROS_DOMAIN_ID"]="77"
            if key=="gnss":env["GNSS_V4"]=e["gnss_v4"]
            if key=="ground":
                cmd=["bash",e["file"],"live" if live else "dry","GROUND","4"]
            else:cmd=list(e["cmd"])
            if key=="heading" and reference is not None:
                # The original manifest and all file hashes have already been validated.
                cmd += ["--reference-bearing",str(reference[0]),"--reference-uncertainty",str(reference[1]),"--reference-source",reference[2]]
            interactive=key in INTERACTIVE
            print("START",key,"| existing login prompts may appear" if interactive else "",flush=True)
            if interactive:
                # Same foreground terminal and existing login flow. No secrets captured.
                p=subprocess.Popen(cmd,cwd=e.get("cwd",str(HOME)),env=env)
            else:
                with (logs/(key+".log")).open("ab") as log:
                    p=subprocess.Popen(cmd,cwd=e.get("cwd",str(HOME)),env=env,stdin=subprocess.DEVNULL,
                        stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            CHILDREN.append((key,p,not interactive))
            if key=="imu_http":wait_imu(p,live)
            elif key=="ground":wait_nodes(GROUND_NODES,p,40)
            elif e["node"]:wait_nodes({e["node"]},p,120 if interactive else 30)
            for prev,q,_ in CHILDREN:
                if q.poll() is not None:fail("Child exited: "+prev)
        if not STOP:
            actual=ros_nodes()
            if len(actual)!=len(set(actual)):fail("Duplicate ROS node names detected after startup")
            expected={e["node"] for e in plan["entries"] if e["node"]}|GROUND_NODES
            if not expected.issubset(actual):fail("Incomplete graph")
            print("ONE_LAUNCH READY |",len(expected),"expected nodes | AUTO remains disabled",flush=True)
            print("Ctrl+C stops only this launcher's processes. Logs:",logs,flush=True)
            if field_length is not None:
                field_session(field_length,reference)
                return
            while not STOP:
                for key,p,_ in CHILDREN:
                    if p.poll() is not None:fail("Child exited: "+key)
                time.sleep(.5)
    finally:
        terminate_children()
        print("ONE_LAUNCH stopped. Keep physical motor power OFF when not supervising.",flush=True)

def self_test():
    g={
        "/gpsrobot_ekf_local_v3":dict(pub=["/gpsrobot/localization/odometry_v3","/diagnostics"],sub=["/gpsrobot/real/wheel_odom"]),
        "/gpsrobot_ekf_local":dict(pub=["/tf","/gpsrobot/localization/odometry"],sub=["/gpsrobot/real/wheel_odom"]),
        "/gpsrobot_wheel_odom_real":dict(pub=["/gpsrobot/real/wheel_odom"],sub=[]),
        "/gpsrobot_ekf_local_v3_integrated":dict(pub=["/gpsrobot/localization/odometry_v3_integrated"],sub=["/gpsrobot/real/wheel_odom_v3"]),
        "/gpsrobot_ekf_global_v3":dict(pub=["/gpsrobot/localization/odometry_global_v3"],sub=["/gpsrobot/localization/odometry_v3_integrated"]),
    }
    assert choose_legacy(g)==["/gpsrobot_ekf_local_v3"]
    g["/test_consumer"]=dict(pub=[],sub=["/gpsrobot/localization/odometry_v3"])
    assert choose_legacy(g)==[]
    assert approved_ros_args(["--ros-args","-r","__node:=gpsrobot_example"],ROOT)==["--ros-args","-r","__node:=gpsrobot_example"]
    for a in (["--password","secret"],["--ros-args","-p","password:=secret"],["--ros-args","--params-file","/tmp/unknown.yaml"]):
        try:approved_ros_args(a,ROOT);raise AssertionError("unsafe args accepted")
        except RuntimeError:pass
    assert SPECS[0][0]=="imu_http" and SPECS[1][0]=="imu_bridge" and SPECS[2][0]=="ground"
    assert SPECS[-2][0]=="live_firebase" and SPECS[-1][0]=="command_firebase"
    print("ONE_LAUNCH LOGIC: PASS dependency retention, legacy trial exclusion, argument allowlist, startup order")
# ===== Read-only field validation extension =====
# No motor, route, recovery, pose or calibration request publisher.
import math
import statistics
import select
from collections import Counter

BASE_LAUNCH_SHA="a795d95613093b4c620cd1cd6cd2855aef4ab54bb4db6854a33dfc44146c4007"
FIELD_STRINGS={
 "gps":"/gpsrobot/real/gps_status_v3",
 "imu":"/gpsrobot/real/imu_status",
 "heading":"/gpsrobot/real/heading_enu_status_v4",
 "esp":"/gpsrobot/real/esp32_status",
 "guard":"/gpsrobot/control/manual_guard",
 "rpp":"/gpsrobot/diagnostics/rpp_real_status_v4",
}
FIELD_ODOMS={
 "wheel":"/gpsrobot/real/wheel_odom_v3",
 "local":"/gpsrobot/localization/odometry_v3_integrated",
 "global":"/gpsrobot/localization/odometry_global_v3",
}
FIELD_OTHER={"corrected":"/gpsrobot/real/imu_corrected_v3","cmd":"/gpsrobot/control/manual_stand_cmd"}
AGES={"gps":.5,"imu":.25,"heading":.35,"esp":2.5,"guard":1.5,"rpp":.6,
      "wheel":.5,"local":.5,"global":.5,"corrected":.35,"cmd":.25}

def finite(*xs):
    return all(type(x) in (int,float) and math.isfinite(x) for x in xs)
def wrap(x):return math.atan2(math.sin(x),math.cos(x))
def med(xs):return statistics.median(xs) if xs else None
def cmean(xs):return math.atan2(sum(map(math.sin,xs)),sum(map(math.cos,xs)))
def pct(xs,p):
    if not xs:return None
    a=sorted(xs);k=(len(a)-1)*p;i=int(k);return a[i]+(a[min(i+1,len(a)-1)]-a[i])*(k-i)
def clean(x):
    if isinstance(x,float) and not math.isfinite(x):return None
    if isinstance(x,dict):return {k:clean(v) for k,v in x.items()}
    if isinstance(x,(list,tuple)):return [clean(v) for v in x]
    return x
def valid_gps(d):
    return d.get("valid") is True and finite(*(d.get(k) for k in ("x","y","sigma_e","sigma_n","speed","gnss_epoch_s"))) and min(d["sigma_e"],d["sigma_n"])>0 and d["speed"]>=0
def valid_imu(d):
    return d.get("valid") is True and d.get("hold") is False and d.get("generation") is not None and finite(d.get("yaw_relative_rad"),d.get("yaw_rate_rad_s"))
def stopped(r):
    e=r.get("esp",{});w=r.get("wheel",{});c=r.get("cmd",{})
    return (e.get("mode")==0 and e.get("pwm1")==0 and e.get("pwm2")==0
        and finite(e.get("rpm1"),e.get("rpm2"),w.get("vx"),w.get("wz"),c.get("vx"),c.get("wz"))
        and max(abs(e["rpm1"]),abs(e["rpm2"]))<1.
        and abs(w["vx"])<.04 and abs(w["wz"])<.10
        and max(abs(c["vx"]),abs(c["wz"]))<.001)
def stationary(rows):
    if len(rows)<30 or rows[-1]["t"]-rows[0]["t"]<4.:
        return False
    if not all(stopped(r) and valid_imu(r.get("imu",{})) and finite(r.get("corrected",{}).get("wz")) and "local" in r for r in rows):return False
    if len({r["imu"]["generation"] for r in rows})!=1:return False
    for k in ("count1","count2"):
        vals=[r["esp"].get(k) for r in rows]
        if not all(finite(v) for v in vals) or max(vals)-min(vals)>3:return False
    return True
def unique_gps(rows):
    g={}
    for r in rows:
        d=r.get("gps",{})
        if valid_gps(d):g[d["gnss_epoch_s"]]=d
    return list(g.values())
def gnss_screen(rows,length):
    a=unique_gps(rows)
    if len(a)<30 or a[-1]["gnss_epoch_s"]-a[0]["gnss_epoch_s"]<18:
        return dict(eligible=False,reason="INSUFFICIENT_VALID_GNSS")
    x,y=med([d["x"] for d in a]),med([d["y"] for d in a])
    scatter=pct([math.hypot(d["x"]-x,d["y"]-y) for d in a],.95)
    sigma=pct([math.hypot(d["sigma_e"],d["sigma_n"]) for d in a],.95)
    # V6 held-out baseline follows straight calibration and needs margin.
    baseline=max(8.,4*sigma/math.sin(math.radians(8.)))
    required=baseline+3.
    ok=scatter<=1. and pct([d["speed"] for d in a],.95)<=.08 and required<=length
    return dict(eligible=ok,reason="SCREEN_PASS" if ok else "QUALITY_OR_TEST_LENGTH",
                epochs=len(a),scatter_p95_m=scatter,reported_radial_sigma_p95_m=sigma,
                estimated_held_out_baseline_m=baseline,estimated_total_straight_m=required,
                note="Heuristic only; no absolute GNSS accuracy certificate.")
def coverage(rows,key,valid=lambda d:bool(d)):
    good=[r["t"] for r in rows if valid(r.get(key,{}))]
    longest=max([b-a for a,b in zip(good,good[1:])]+([good[0]-rows[0]["t"],rows[-1]["t"]-good[-1]] if good else [1e9]))
    return dict(fraction=len(good)/len(rows) if rows else 0.,longest_gap_s=longest)
def supported(c):return c["fraction"]>=.95 and c["longest_gap_s"]<=.5
def pose_endpoint(rows,key):
    if key=="gps":
        a=unique_gps(rows)
        if len(a)<8:return None
    else:
        a=[r[key] for r in rows if key in r and finite(r[key].get("x"),r[key].get("y"),r[key].get("yaw_rad"))]
        if len(a)<30 or len(a)<.95*len(rows):return None
        if len({(d.get("frame"),d.get("child_frame")) for d in a})!=1:return None
    if not a:return None
    out={"x":med([d["x"] for d in a]),"y":med([d["y"] for d in a])}
    out["scatter_p95_m"]=pct([math.hypot(d["x"]-out["x"],d["y"]-out["y"]) for d in a],.95)
    if key!="gps":out.update(yaw_rad=cmean([d["yaw_rad"] for d in a]),frame=a[0].get("frame"),child_frame=a[0].get("child_frame"))
    return out
def delta_in_frame(dx,dy,yaw):
    return math.cos(yaw)*dx+math.sin(yaw)*dy,-math.sin(yaw)*dx+math.cos(yaw)*dy
def angle_delta(pre,post,key,field):
    a=[r[key][field] for r in pre if key in r and finite(r[key].get(field))]
    b=[r[key][field] for r in post if key in r and finite(r[key].get(field))]
    if len(a)<.95*len(pre) or len(b)<.95*len(post) or not a or not b:return None
    return math.degrees(wrap(cmean(b)-cmean(a)))
def gyro_integral(rows,key,field):
    if not supported(coverage(rows,key,lambda d:finite(d.get(field)))):return None
    valid=[(r["t"],r[key][field]) for r in rows if key in r and finite(r[key].get(field))]
    if len(valid)<2:return None
    return sum(.5*(a[1]+b[1])*(b[0]-a[0]) for a,b in zip(valid,valid[1:]))
def classify_motion(rows):
    # Observational hints, not automatic fault attribution or stop conditions.
    a=[r for r in rows if all(k in r for k in ("cmd","wheel","corrected")) and abs(r["cmd"]["vx"])>.08]
    b=[r for r in rows if all(k in r for k in ("wheel","corrected")) and
       (abs(r["wheel"]["vx"])>.08 or abs(r["wheel"]["wz"])>.08)]
    c=[r for r in a if valid_gps(r.get("gps",{})) and r["gps"].get("doppler_valid") is True and
       finite(r["gps"].get("doppler_sd"),r["gps"].get("course_enu_rad")) and r["gps"]["speed"]>=.2
       and 0<r["gps"]["doppler_sd"]<=min(.05,.1*r["gps"]["speed"]) and abs(r["corrected"]["wz"])<=.05]
    d=[r for r in c if r["gps"]["speed"]>=.2 and r["cmd"]["vx"]>0 and
       r.get("heading",{}).get("valid") is True and finite(r["heading"].get("yaw_enu_rad"))]
    vals={
        "heading_doppler_abs_error_p95_deg":pct([abs(math.degrees(wrap(r["gps"]["course_enu_rad"]-r["heading"]["yaw_enu_rad"]))) for r in d],.95) if len(d)>=20 else None,
        "command_gyro_rate_abs_error_p95_rad_s":pct([abs(r["cmd"]["wz"]-r["corrected"]["wz"]) for r in b if "cmd" in r],.95) if sum("cmd" in r for r in b)>=20 else None,
        "command_wheel_speed_abs_error_p95_mps":pct([abs(r["cmd"]["vx"]-r["wheel"]["vx"]) for r in a],.95) if len(a)>=20 else None,
        "wheel_gyro_yaw_rate_abs_error_p95_rad_s":pct([abs(r["wheel"]["wz"]-r["corrected"]["wz"]) for r in b],.95) if len(b)>=20 else None,
        "wheel_gnss_speed_abs_error_p95_mps":pct([abs(abs(r["wheel"]["vx"])-r["gps"]["speed"]) for r in c],.95) if len(c)>=20 else None,
        "samples_cmd_wheel":len(a),"samples_wheel_gyro":len(b),"samples_doppler_qualified":len(c),
    }
    hints=[]
    if vals["command_wheel_speed_abs_error_p95_mps"] is not None and vals["command_wheel_speed_abs_error_p95_mps"]>.10:
        hints.append("SPEED_TRACKING_DISAGREEMENT_CHECK_MOTOR_PI_BATTERY_ENCODER")
    if vals["wheel_gyro_yaw_rate_abs_error_p95_rad_s"] is not None and vals["wheel_gyro_yaw_rate_abs_error_p95_rad_s"]>.10:
        hints.append("WHEEL_GYRO_DISAGREEMENT_CHECK_SLIP_TRACK_SIGN_BIAS")
    if vals["wheel_gnss_speed_abs_error_p95_mps"] is not None and vals["wheel_gnss_speed_abs_error_p95_mps"]>.10:
        hints.append("WHEEL_GNSS_SPEED_DISAGREEMENT_CHECK_SCALE_SLIP_GNSS")
    if vals["heading_doppler_abs_error_p95_deg"] is not None and vals["heading_doppler_abs_error_p95_deg"]>10.:
        hints.append("HEADING_DOPPLER_DISAGREEMENT_CHECK_ALIGNMENT_GNSS_SLIP")
    vals["diagnostic_hints"]=hints
    vals["note"]="Provisional screening thresholds; transients and sample age can also cause discrepancies. No STOP decision."
    return vals
def trial_metrics(pre,motion,post,truth,kind):
    rows=pre+motion+post
    result={"kind":kind,"truth":truth,"stationary_before":stationary(pre),"stationary_after":stationary(post),
            "coverage":{},"position":{},"orientation":{},"raw_encoder":{},
            "motion_diagnostics":classify_motion(motion)}
    if not rows:return result
    for k in AGES:
        validator=valid_gps if k=="gps" else valid_imu if k=="imu" else lambda d:bool(d)
        result["coverage"][k]=coverage(rows,k,validator)
    if not result["stationary_before"] or not result["stationary_after"]:
        result["status"]="INCONCLUSIVE_STANDSTILL";return result
    # Both endpoints in the physical start frame. The angle convention is CCW positive.
    ref=truth.get("start_bearing_deg")
    refyaw=None if ref is None else math.radians(90-ref)
    for k in ("wheel","local","global","gps"):
        a,b=pose_endpoint(pre,k),pose_endpoint(post,k)
        o={"before":a,"after":b};result["position"][k]=o
        if not a or not b or not supported(result["coverage"][k]):
            o["status"]="INCONCLUSIVE_DATA_GAPS";continue
        if k!="gps" and ((a["frame"],a["child_frame"])!=(b["frame"],b["child_frame"]) or
           any((r[k].get("frame"),r[k].get("child_frame"))!=(a["frame"],a["child_frame"]) for r in rows if k in r)):
            o["status"]="INCONCLUSIVE_FRAME_CHANGE";continue
        if k in ("wheel","local"):
            points=[(r["t"],r[k]) for r in rows if k in r]
            if any(math.hypot(v["x"]-u["x"],v["y"]-u["y"])>max(.5,2*(tb-ta))
                   or abs(wrap(v["yaw_rad"]-u["yaw_rad"]))>max(math.radians(25),2*(tb-ta))
                   for (ta,u),(tb,v) in zip(points,points[1:])):
                o["status"]="INCONCLUSIVE_ODOM_DISCONTINUITY";continue
        dx,dy=b["x"]-a["x"],b["y"]-a["y"]
        o.update(delta_native_xy_m=[dx,dy],displacement_m=math.hypot(dx,dy))
        y0=a.get("yaw_rad") if k in ("wheel","local") else refyaw
        if y0 is not None:
            f,l=delta_in_frame(dx,dy,y0)
            err=math.hypot(f-truth["forward_m"],l-truth["left_m"])
            o.update(delta_start_axes_m=[f,l],endpoint_error_m=err,
                     target_endpoint_m=.30 if kind=="straight" and 9.5<=truth["forward_m"]<=10.5 and k in ("wheel","local") else None)
            if o["target_endpoint_m"] is not None:
                o["target_result"]="PASS" if err+truth["position_uncertainty_m"]<=.30 else "OUTSIDE_TARGET_OR_UNCERTAIN"
        else:o["note"]="No independent initial geographic bearing; map displacement magnitude only."
        if k!="gps":
            d=math.degrees(wrap(b["yaw_rad"]-a["yaw_rad"]))
            o["yaw_change_deg"]=d
            result["orientation"][k]={"delta_deg":d,"error_deg":abs(math.degrees(wrap(math.radians(d-truth["turn_deg"]))))}
            if kind.startswith("turn"):
                error=result["orientation"][k]["error_deg"];limit=3. if "90" in kind else 5.
                result["orientation"][k]["target_result"]="PASS" if error+truth["angle_uncertainty_deg"]<=limit else "OUTSIDE_TARGET_OR_UNCERTAIN"
    gens={r["imu"]["generation"] for r in rows if valid_imu(r.get("imu",{}))}
    if len(gens)==1 and supported(result["coverage"]["imu"]):
        d=angle_delta(pre,post,"imu","yaw_relative_rad")
        if d is not None:
            error=abs(math.degrees(wrap(math.radians(d-truth["turn_deg"]))))
            result["orientation"]["imu"]={"delta_deg":d,"error_deg":error}
            if kind.startswith("turn"):
                result["orientation"]["imu"]["target_result"]="PASS" if error+truth["angle_uncertainty_deg"]<=(3. if "90" in kind else 5.) else "OUTSIDE_TARGET_OR_UNCERTAIN"
    else:result["orientation"]["imu"]={"status":"INCONCLUSIVE_GENERATION_OR_GAP"}
    g=gyro_integral(rows,"corrected","wz")
    if g is not None and len(gens)==1 and supported(result["coverage"]["imu"]):
        result["orientation"]["corrected_gyro_integral"]={"delta_deg_unwrapped":math.degrees(g),"error_deg":abs(math.degrees(wrap(g-math.radians(truth["turn_deg"]))))}
    for k in ("count1","count2"):
        a=med([r["esp"][k] for r in pre]);b=med([r["esp"][k] for r in post])
        result["raw_encoder"][k]={"before":a,"after":b,"signed_delta":b-a}
    # Actual driven path length, not endpoint chord. Only accept an independently measured length.
    length=truth.get("driven_length_m")
    travel=gyro_integral(rows,"wheel","vx")  # integral of signed forward speed
    if travel is not None:
        result["wheel_signed_travel_m"]=travel
        if kind=="straight" and length is not None and length>0:
            err=abs(travel-length)
            result["straight_distance"]={"measured_m":length,"estimated_m":travel,"error_m":err,
                "error_percent":100*err/length,"target_percent":2.,
                "target_result":"PASS" if 100*(err+truth["position_uncertainty_m"])/length<=2. else "OUTSIDE_TARGET_OR_UNCERTAIN"}
    heads=[r["heading"] for r in rows if r.get("heading",{}).get("valid") is True]
    verified=[h for h in heads if h.get("independently_verified") is True]
    result["heading_v6"]={"any_aligned":bool(heads),"any_position_crosschecked":any(h.get("position_crosschecked") is True for h in heads),
        "any_independently_verified":bool(verified),"last":post[-1].get("heading",{}),
        "verification_events": [verified[0],verified[-1]] if verified else [],
        "note":"Historical V6 verification is not current authorization. Requires independent true bearing; trial expires."}
    # Independent absolute heading comparison at the end when the source is valid.
    if ref is not None:
        v=[h["yaw_enu_rad"] for h in (r.get("heading",{}) for r in post) if h.get("valid") is True and finite(h.get("yaw_enu_rad"))]
        if len(v)>=.95*len(post):
            yaw_true=refyaw+math.radians(truth["turn_deg"])
            e=abs(math.degrees(wrap(cmean(v)-yaw_true)))
            u=truth["bearing_uncertainty_deg"]+truth["angle_uncertainty_deg"]
            result["heading_v6"]["endpoint_absolute_error_deg"]=e
            result["heading_v6"]["endpoint_reference_screen"]="PASS" if e+u<=5. else "OUTSIDE_TARGET_OR_UNCERTAIN"
    result["status"]="MEASUREMENTS_RECORDED_NOT_AUTO_AUTHORIZATION"
    return result

def field_check_children():
    if STOP:raise KeyboardInterrupt()
    for key,p,_ in CHILDREN:
        if p.poll() is not None:fail("Child exited during field test: "+key)

def surveyed_enu(lat,lon,lat0,lon0):
    # Same WGS84 zero-height ECEF -> ENU convention as gpsrobot_gnss_ros_v3.py.
    def ecef(a,b):
        a,b=map(math.radians,(a,b));c=6378137./math.sqrt(1-.00669437999014*math.sin(a)**2)
        return c*math.cos(a)*math.cos(b),c*math.cos(a)*math.sin(b),c*(1-.00669437999014)*math.sin(a)
    a,b=map(math.radians,(lat0,lon0))
    x,y,z=(u-v for u,v in zip(ecef(lat,lon),ecef(lat0,lon0)))
    return -math.sin(b)*x+math.cos(b)*y,-math.sin(a)*math.cos(b)*x-math.sin(a)*math.sin(b)*y+math.cos(a)*z

def parse_truth_line(s):
    # Whitespace-separated fields; accept 3m, 90°, and decimal commas.
    parts=s.split()
    if len(parts) not in (5,6):raise ValueError("Need 5 values, or 6 including independent path length")
    v=[float(x.replace(",",".").removesuffix("m").removesuffix("°")) for x in parts]
    if not finite(*v) or not (-1000<=v[0]<=1000 and -1000<=v[1]<=1000 and -1440<=v[2]<=1440 and .001<=v[3]<=100 and .01<=v[4]<=180):
        raise ValueError("Invalid measurement")
    if len(v)==6 and not .001<=v[5]<=2000:raise ValueError("Invalid length")
    return dict(forward_m=v[0],left_m=v[1],turn_deg=v[2],position_uncertainty_m=v[3],angle_uncertainty_deg=v[4],driven_length_m=v[5] if len(v)==6 else None)

def field_session(length,reference):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from geometry_msgs.msg import TwistStamped
    from sensor_msgs.msg import Imu
    from nav_msgs.msg import Odometry
    class Observer(Node):
        def __init__(self):
            super().__init__("gpsrobot_field_validation_v2_readonly")
            self.latest={}
            for k,t in FIELD_STRINGS.items():
                self.create_subscription(String,t,lambda m,k=k:self.on_string(k,m),qos_profile_sensor_data)
            for k,t in FIELD_ODOMS.items():
                self.create_subscription(Odometry,t,lambda m,k=k:self.on_odom(k,m),qos_profile_sensor_data)
            self.create_subscription(TwistStamped,FIELD_OTHER["cmd"],self.on_cmd,qos_profile_sensor_data)
            self.create_subscription(Imu,FIELD_OTHER["corrected"],self.on_corrected,qos_profile_sensor_data)
        def update(self,k,d):self.latest[k]=(time.monotonic(),clean(d))
        def on_string(self,k,m):
            try:
                if k=="esp":
                    if not m.data.startswith("STATE,"):return
                    a=dict(p.split("=",1) for p in m.data.split(",")[1:] if "=" in p)
                    d={i:float(a[i]) for i in ("mode","count1","count2","rpm1","rpm2","pwm1","pwm2")}
                    if not all(finite(v) for v in d.values()):return
                elif k=="guard":
                    try:d=json.loads(m.data)
                    except ValueError:d={"text":m.data[:500]}
                else:d=json.loads(m.data)
                if isinstance(d,dict):self.update(k,d)
            except (ValueError,TypeError,KeyError,OverflowError):self.latest.pop(k,None)
        def stamp_ok(self,m,limit):
            s=m.header.stamp
            age=(self.get_clock().now().nanoseconds-(s.sec*10**9+s.nanosec))/1e9
            return -.10<=age<=limit
        def on_odom(self,k,m):
            p,q=m.pose.pose.position,m.pose.pose.orientation
            v,w=m.twist.twist.linear,m.twist.twist.angular
            if not self.stamp_ok(m,AGES[k]) or not finite(p.x,p.y,q.x,q.y,q.z,q.w,v.x,v.y,w.z) or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>.05:
                self.latest.pop(k,None);return
            self.update(k,dict(x=p.x,y=p.y,yaw_rad=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),vx=v.x,vy=v.y,wz=w.z,frame=m.header.frame_id,child_frame=m.child_frame_id))
        def on_cmd(self,m):
            v,w=m.twist.linear.x,m.twist.angular.z
            if self.stamp_ok(m,AGES["cmd"]) and finite(v,w) and m.header.frame_id=="base_link":self.update("cmd",dict(vx=v,wz=w))
            else:self.latest.pop("cmd",None)
        def on_corrected(self,m):
            w=m.angular_velocity.z
            if self.stamp_ok(m,AGES["corrected"]) and finite(w):self.update("corrected",dict(wz=w))
            else:self.latest.pop("corrected",None)
        def snapshot(self,phase):
            n=time.monotonic();r={"t":n,"phase":phase}
            for k,(ts,d) in self.latest.items():
                if not 0<=n-ts<=AGES[k]:continue
                if k in ("gps","imu","heading") and d.get("valid") is True:
                    stamp=d.get("sample_monotonic_s")
                    if not finite(stamp) or not 0<=n-stamp<=min(.5,AGES[k]):continue
                r[k]=d
            return r

    out=ROOT/"logs"/("FIELD_VALIDATION_V2_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    out.mkdir(parents=True,exist_ok=False)
    report={"motor_commands_sent":False,"auto_authorized":False,"reference":reference,"trials":[],"status":"STARTED",
        "scope":"Manual ground-truth relative tests. Absolute position needs independently surveyed coordinates. Angle differences are endpoint orientation modulo 360 degrees, not a full turn-count test.",
        "provisional_encoder_config":{}}
    try:
        import yaml
        cfg=yaml.safe_load((ROOT/"localization/wheel_odom_v3_trial.yaml").read_text())
        report["provisional_encoder_config"]=cfg.get("/**",{}).get("ros__parameters",{})
    except Exception as ex:report["encoder_config_read_error"]=str(ex)
    try:
        origin=json.loads((ROOT/"localization/enu_origin_v3_trial.json").read_text())
        if finite(origin.get("lat"),origin.get("lon")) and -90<=origin["lat"]<=90 and -180<=origin["lon"]<=180:
            report["enu_origin"]={"lat":origin["lat"],"lon":origin["lon"]}
    except (OSError,ValueError,AttributeError):pass
    def save():
        tmp=out/"report.tmp"
        tmp.write_text(json.dumps(clean(report),indent=2,ensure_ascii=False,allow_nan=False))
        tmp.replace(out/"report.json")
    rclpy.init();node=Observer()
    print("\nFIELD REPORT:",out,flush=True)
    try:
        with (out/"samples.jsonl").open("w",buffering=1) as raw:
            last=[0.]
            def cycle(phase,rows):
                field_check_children()
                if not rclpy.ok():fail("ROS stopped")
                rclpy.spin_once(node,timeout_sec=.03)
                now=time.monotonic()
                if now-last[0]>=.10:
                    last[0]=now;r=node.snapshot(phase)
                    raw.write(json.dumps(r,ensure_ascii=False,allow_nan=False)+"\n")
                    if rows is not None:rows.append(r)
            def timed(seconds,phase):
                rows=[];end=time.monotonic()+seconds
                while time.monotonic()<end:cycle(phase,rows)
                return rows
            def ask(prompt,phase="input",rows=None,timeout=None):
                print(prompt,flush=True);start_time=time.monotonic()
                while True:
                    cycle(phase,rows)
                    if select.select([sys.stdin],[],[],0)[0]:
                        s=sys.stdin.readline()
                        if not s:raise KeyboardInterrupt()
                        return s.strip()
                    if timeout is not None and time.monotonic()-start_time>timeout:
                        print("Het thoi gian ghi. STOP tren App va ngat nguon dong co khi can. Khong co lenh STOP tu script.",flush=True)
                        raise RuntimeError("Manual trial timeout; operator must stop")
            def number(prompt,lo,hi,optional=False):
                while True:
                    s=ask(prompt)
                    if optional and not s:return None
                    try:v=float(s.replace(",",".").removesuffix("m").removesuffix("°").strip())
                    except ValueError:v=float("nan")
                    if finite(v) and lo<=v<=hi:return v
                    print("Nhap so trong khoang",lo,hi,"(bo trong neu cho phep).")
            timed(5.,"discovery")
            pubs={k:node.count_publishers(t) for k,t in {**FIELD_STRINGS,**FIELD_ODOMS,**FIELD_OTHER}.items()}
            report["publisher_counts"]=pubs;save()
            required=("esp","wheel","local","imu","corrected","cmd","gps","global","heading")
            if any(pubs.get(k)!=1 for k in required):
                fail("Expected exactly one publisher per required stream: "+str(pubs))
            print("Giu xe dung yen. MANUAL, khong bam AUTO START. Co nguoi giam sat va ngat nguon tai cho.",flush=True)
            first=ask("Dat xe tai vach dau do, theo truc duong chuan. Nhan ENTER khi xe dung yen; Q de thoat.")
            if first.lower()=="q":return
            pre=timed(25.,"straight:pre")
            if not stationary(pre[-55:]):fail("Stationary gate failed: fresh ESP32/IMU/wheel/manual-zero required; see raw log")
            screen=gnss_screen(pre,length);report["gnss_stationary_screen"]=screen;save()
            print("GNSS SCREEN:",json.dumps(screen,ensure_ascii=False),flush=True)
            if not screen["eligible"]:
                s=ask("GNSS chua du dieu kien Heading V6. ENTER de ket thuc; go ENCODER ONLY neu muon thu rieng odom/IMU trong khu vuc kin.")
                if s!="ENCODER ONLY":report["status"]="GNSS_SCREEN_BLOCKED";return
            trials=[("straight",f"Tien thang cham toi vach {length:g} m, khoang 0.25-0.30 m/s neu dieu kien cho phep."),
                    ("turn90","Quay trai 90 do theo vach goc da do."),
                    ("turn180","Quay 180 do theo vach goc da do."),
                    ("loop","Chay duong cong kin trong khu vuc da gioi han, ve moc dau.")]
            for index,(kind,instruction) in enumerate(trials):
                if index:
                    s=ask(f"BAI {index+1}/4: {kind}. Dat xe tai moc bat dau, dung yen. ENTER; S bo qua; Q ket thuc.")
                    if s.lower()=="q":break
                    if s.lower()=="s":continue
                    pre=timed(8.,kind+":pre")
                else:pre=timed(8.,kind+":pre_fresh")
                if not stationary(pre):fail("Stationary gate failed before "+kind)
                print(f"BAI {index+1}/4: {instruction}",flush=True)
                print("Thu chi trong hanh lang/truong thu da chon. STOP tren App khi den moc. Khong thu AUTO.",flush=True)
                motion=[]
                # Begins recording BEFORE movement prompt; never causes movement itself.
                s=ask("Lai MANUAL bay gio; khi da STOP va xe dung han, nhan ENTER. Q de huy.",kind+":motion",motion,180.)
                if s.lower()=="q":break
                post=timed(8.,kind+":post")
                if not stationary(post):
                    report["trials"].append({"kind":kind,"status":"INCONCLUSIVE_POST_STANDSTILL","motion_records":len(motion)})
                    save();fail("Post-trial standstill not confirmed; stop manually and inspect report")
                print("Nhap SO DO THUC TE, khong lay tu GPS/Encoder. Don vi m va do; trai/CCW duong.",flush=True)
                while True:
                    try:
                        value=ask("Nhap 5 so cach nhau bang dau cach: doc(m) ngang(m) goc(do) bat_dinh_vi_tri(m) bat_dinh_goc(do). So thu 6 tuy chon: quang duong THUC DI (m). Co the nhap 3m/90°; khong do thi khong tu dien so. Q de ket thuc.")
                        if value.lower()=="q":
                            report["trials"].append({"kind":kind,"status":"RAW_RECORDED_TRUTH_PENDING"});save();return
                        truth=parse_truth_line(value)
                        break
                    except ValueError as ex:print("Du lieu chua hop le:",ex,flush=True)
                if index==0 and reference:
                    truth.update(start_bearing_deg=reference[0],bearing_uncertainty_deg=reference[1],reference_source=reference[2])
                else:
                    b=number("Phuong vi Bac thuc DOC THAN XE luc bat dau (0..359.999 do), do doc lap; bo trong neu khong co:",0,359.999999,True)
                    truth["start_bearing_deg"]=b
                    if b is not None:
                        truth["bearing_uncertainty_deg"]=number("Do bat dinh phuong vi (do, >0):",.01,180.)
                        truth["reference_source"]=ask("Nguon tham chieu doc lap:")
                result=trial_metrics(pre,motion,post,truth,kind)
                if index==0 and report.get("enu_origin"):
                    sv=ask("Tuy chon: neu co toa do TRAC DIA DOC LAP 2 moc, nhap lat0 lon0 lat1 lon1 (do). Bo trong neu khong co.")
                    if sv:
                        try:
                            coords=[float(x.replace(",",".")) for x in sv.split()]
                            if len(coords)!=4 or not finite(*coords) or not all(-90<=coords[i]<=90 for i in (0,2)) or not all(-180<=coords[i]<=180 for i in (1,3)):raise ValueError("Invalid coordinates")
                            origin=report["enu_origin"]
                            actual=[surveyed_enu(*coords[i:i+2],origin["lat"],origin["lon"]) for i in (0,2)]
                            result["independent_absolute_position"]={"survey_points":coords,"reference_uncertainty_m":number("Do bat dinh toa do trac dia (m, >0):",.001,1000.),"errors":{}}
                            for k in ("gps","global"):
                                q=result["position"].get(k,{})
                                if q.get("before") and q.get("after") and "displacement_m" in q:
                                    if k=="global" and q["before"].get("frame")!="map":continue
                                    result["independent_absolute_position"]["errors"][k]={
                                        label:math.hypot(q[label]["x"]-a[0],q[label]["y"]-a[1])
                                        for label,a in zip(("before","after"),actual)}
                        except ValueError:
                            result["independent_absolute_position"]={"status":"INCONCLUSIVE_INVALID_SURVEY_INPUT"}
                report["trials"].append(result);save()
                print("KET QUA",kind,":",result["status"],flush=True)
                for k,v in result.get("position",{}).items():
                    print(f"  {k}: displacement={v.get('displacement_m','--')} m | endpoint_error={v.get('endpoint_error_m','--')} m | {v.get('status',v.get('target_result','MEASURED_ONLY'))}",flush=True)
                for k,v in result.get("orientation",{}).items():
                    print(f"  {k}: angle_error={v.get('error_deg','--')} deg | {v.get('target_result',v.get('status','MEASURED_ONLY'))}",flush=True)
                h=result.get("heading_v6",{})
                print("  HEADING V6: aligned=",h.get("any_aligned"),"crosscheck=",h.get("any_position_crosschecked"),"verified_during_trial=",h.get("any_independently_verified"),flush=True)
                print("  DIAGNOSTIC HINTS:",result.get("motion_diagnostics",{}).get("diagnostic_hints",[]),flush=True)
                print("Da luu:",out/"report.json",flush=True)
            if report["trials"]:report["status"]="FIELD_RECORDED_NO_AUTO_AUTHORIZATION"
            else:report["status"]="NO_TRIAL_COMPLETED"
    except KeyboardInterrupt:
        report["status"]="INTERRUPTED_STOP_MANUALLY"
        print("\nDung xe MANUAL va ngat nguon dong co neu can.",flush=True)
    except (RuntimeError,OSError,ValueError) as ex:
        report["status"]="STOPPED_WITH_ERROR";report["error"]=str(ex);raise
    finally:
        if report["status"]=="STARTED":report["status"]="CANCELLED"
        save()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        print("FINAL REPORT:",out/"report.json",flush=True)
        print("TAT NGUON DONG CO. AUTO KHONG DUOC MO KHOA.",flush=True)

def field_self_test():
    def data(t,x,y,yaw=0.,moving=False):
        return dict(t=t,esp=dict(mode=1 if moving else 0,count1=-round(x*1674),count2=-round(x*1678),rpm1=12. if moving else 0.,rpm2=12. if moving else 0.,pwm1=20 if moving else 0,pwm2=20 if moving else 0),
            imu=dict(valid=True,hold=False,generation=1,yaw_relative_rad=yaw,yaw_rate_rad_s=0.),
            corrected=dict(wz=0.),cmd=dict(vx=.25 if moving else 0.,wz=0.),
            **{k:dict(x=x,y=y,yaw_rad=yaw,vx=.25 if moving else 0.,vy=0.,wz=0.,frame="odom" if k!="global" else "map",child_frame="base_link") for k in ("wheel","local","global")},
            gps=dict(valid=True,x=x,y=y,sigma_e=.15,sigma_n=.15,speed=.25 if moving else .002,gnss_epoch_s=t,doppler_valid=True,doppler_sd=.015,course_enu_rad=0.))
    pre=[data(i*.1,0.,0.) for i in range(70)]
    motion=[data(7+i*.1,.025*(i+1),0.,moving=True) for i in range(400)]
    post=[data(47+i*.1,10.,0.) for i in range(80)]
    truth=dict(forward_m=10.,left_m=0.,turn_deg=0.,position_uncertainty_m=.01,angle_uncertainty_deg=.5,driven_length_m=10.,start_bearing_deg=90.,bearing_uncertainty_deg=1.)
    r=trial_metrics(pre,motion,post,truth,"straight")
    assert r["position"]["wheel"]["endpoint_error_m"]<1e-9 and r["straight_distance"]["target_result"]=="PASS"
    assert r["raw_encoder"]["count1"]["signed_delta"]==-16740
    assert r["heading_v6"]["any_independently_verified"] is False
    print("PASS straight / independent endpoint / raw counts / no fake heading verification")
    err=trial_metrics(pre,motion,post,dict(truth,left_m=.5),"straight")
    assert err["position"]["wheel"]["target_result"]!="PASS"
    print("PASS physical position error is not hidden by matching sensors")
    for angle in (90.,-90.,180.,-180.):
        p=[data(47+i*.1,0.,0.,math.radians(angle)) for i in range(80)]
        m=[data(7+i*.1,0.,0.,math.radians(angle*i/399),moving=True) for i in range(400)]
        x=trial_metrics(pre,m,p,dict(truth,forward_m=0.,turn_deg=angle,driven_length_m=None),"turn90" if abs(angle)==90 else "turn180")
        assert x["orientation"]["imu"]["error_deg"]<1e-6 and x["orientation"]["wheel"]["error_deg"]<1e-6
    print("PASS signed rotations / +/-180 wrapping")
    m=[dict(z) for z in motion];m[100]=dict(m[100],imu=dict(m[100]["imu"],generation=2))
    assert trial_metrics(pre,m,post,truth,"straight")["orientation"]["imu"]["status"].startswith("INCONCLUSIVE")
    m=[dict(z) for z in motion]
    for z in m[50:100]:z.pop("wheel")
    assert trial_metrics(pre,m,post,truth,"straight")["position"]["wheel"]["status"]=="INCONCLUSIVE_DATA_GAPS"
    bad=[dict(z,esp=dict(z["esp"],pwm1=2)) for z in post]
    assert trial_metrics(pre,motion,bad,truth,"straight")["status"]=="INCONCLUSIVE_STANDSTILL"
    print("PASS generation reset / missing wheel / moving endpoint rejected")
    stat=[data(i*.1,0.,0.) for i in range(250)]
    assert gnss_screen(stat,20)["eligible"]
    noisy=[dict(z,gps=dict(z["gps"],sigma_e=3.,sigma_n=3.)) for z in stat]
    assert not gnss_screen(noisy,20)["eligible"]
    print("PASS GNSS quality / available baseline screen")
    tt=dict(truth,forward_m=0.,left_m=0.,turn_deg=360.,driven_length_m=None,start_bearing_deg=None)
    loop_motion=[data(7+i*.1,math.sin(2*math.pi*(i+1)/400),1-math.cos(2*math.pi*(i+1)/400),2*math.pi*(i+1)/400,moving=True) for i in range(400)]
    loop=trial_metrics(pre,loop_motion,[data(47+i*.1,0.,0.) for i in range(80)],tt,"loop")
    assert loop["position"]["wheel"]["endpoint_error_m"]==0. and "endpoint_error_m" not in loop["position"]["gps"]
    print("PASS loop closure / missing geographic reference not invented")
    assert parse_truth_line("3m 0,1 90° 0,01 1 3m")["driven_length_m"]==3.
    assert parse_truth_line("3 0 0 .01 1")["driven_length_m"] is None
    for bad in ("3m 0", "3 0 nan .01 1", "3 0 0 0 1"):
        try:parse_truth_line(bad);raise AssertionError("Accepted erroneous truth")
        except ValueError:pass
    assert math.hypot(*surveyed_enu(18.,105.,18.,105.))<1e-8
    assert 10<surveyed_enu(18.,105.0001,18.,105.)[0]<11
    jump=[dict(z) for z in motion];jump[70]=dict(jump[70],wheel=dict(jump[70]["wheel"],x=500.))
    assert trial_metrics(pre,jump,post,truth,"straight")["position"]["wheel"]["status"]=="INCONCLUSIVE_ODOM_DISCONTINUITY"
    print("PASS input units / invalid truth / surveyed ENU / odom discontinuity")
    print("FIELD VALIDATION V2 LOGIC PASS (synthetic only)")

def main_field():
    ap=argparse.ArgumentParser(description="GPSRobot integrated field validator; read-only recorder + unchanged manual launcher")
    g=ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--self-test",action="store_true")
    g.add_argument("--outdoor",action="store_true",help="Explicit MANUAL LIVE, supervised closed site only")
    ap.add_argument("--length",type=float,default=20.)
    ap.add_argument("--reference-bearing",type=float)
    ap.add_argument("--reference-uncertainty",type=float)
    ap.add_argument("--reference-source")
    args=ap.parse_args()
    self_test();field_self_test()
    if args.self_test:return
    if not finite(args.length) or not 10<=args.length<=40:ap.error("Choose actual clear marked test length 10..40 m")
    if os.environ.get("ROS_DOMAIN_ID")!="77" or not shutil.which("ros2"):
        # Source the installed ROS environment in the same terminal, never start a second terminal.
        if os.environ.get("GPSROBOT_FIELD_REEXEC")=="1":ap.error("ROS Jazzy environment unavailable")
        env=dict(os.environ,GPSROBOT_FIELD_REEXEC="1")
        os.execvpe("bash",["bash","-c",'source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=77 && exec python3 "$@"',"gpsrobot",str(Path(__file__).resolve()),*sys.argv[1:]],env)
    original=ROOT/"launch/gpsrobot_one_launch_v6.py"
    if not original.is_file() or sha(original)!=BASE_LAUNCH_SHA:fail("Installed ONE_LAUNCH V6 source differs; no devices started. Send launcher hash.")
    ref=(args.reference_bearing,args.reference_uncertainty,args.reference_source)
    if any(v is not None for v in ref):
        if not all(v is not None for v in ref) or not finite(ref[0],ref[1]) or not 0<=ref[0]<360 or not 0<ref[1]<5 or len(ref[2].strip())<4:ap.error("Use independent true-North reference, uncertainty >0 and <5 deg, and source")
    else:
        print("Co moc phuong vi BAC THUC doc lap cua duong thang? Khong dung so GPS/IMU cua chinh xe.")
        b=input("Nhap phuong vi 0..359.999 do; bo trong neu chua co: ").strip()
        if b:
            try:ref=(float(b),float(input("Do bat dinh tham chieu (do, >0 va <5): ")),input("Nguon tham chieu doc lap: ").strip())
            except ValueError:ap.error("Invalid external reference")
            if not finite(ref[0],ref[1]) or not 0<=ref[0]<360 or not 0<ref[1]<5 or len(ref[2])<4:ap.error("Invalid independent reference")
        else:
            ref=None
            print("Chua co moc doc lap: Heading V6 chi co the cross-check, khong xac nhan tuyet doi.")
    print("Khong thay firmware/App/camera hay file launcher goc. Khong chay AUTO.")
    start(True,args.length,ref)
if __name__=="__main__":
    try:main_field()
    except KeyboardInterrupt:print("Cancelled. Stop manually if necessary.",file=sys.stderr);sys.exit(130)
    except (RuntimeError,OSError,ValueError,subprocess.SubprocessError) as e:
        print("FIELD VALIDATION BLOCKED:",e,file=sys.stderr);sys.exit(1)
