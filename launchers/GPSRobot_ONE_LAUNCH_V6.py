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

def start(live):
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
            else:cmd=e["cmd"]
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
if __name__=="__main__":
    ap=argparse.ArgumentParser()
    g=ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--self-test",action="store_true");g.add_argument("--prepare",action="store_true");g.add_argument("--start",action="store_true")
    ap.add_argument("--manual-live",action="store_true")
    args=ap.parse_args()
    try:
        if args.self_test:self_test()
        elif args.prepare:self_test();prepare()
        else:start(args.manual_live)
    except (RuntimeError,OSError,ValueError,subprocess.CalledProcessError,subprocess.TimeoutExpired) as e:
        print("ONE_LAUNCH BLOCKED:",e,file=sys.stderr);sys.exit(1)
