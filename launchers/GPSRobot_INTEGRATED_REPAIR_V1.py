#!/usr/bin/env python3
"""GPSRobot integrated repair and field recorder from the verified running stack.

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
        periodic_usb_guard()
        for previous,child,_ in CHILDREN:
            if child.poll() is not None:fail("Child exited: "+previous)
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
        if live:
            dry_usb_probe(plan,logs)
            REPAIR_REPORT["firebase_cleanup"]=repair_preview_cleanup(plan)
            REPAIR_REPORT["preserved"]=["ESP32 S2 bridge and firmware","GROUND4 limits and manual interlocks","GNSS freshness V1","heading sync V7","encoder provisional parameters","EKF and RPP parameters"]
        for e in plan["entries"]:
            if STOP:break
            periodic_usb_guard(force=True)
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
                field_session(field_length,reference,logs)
                return
            while not STOP:
                for key,p,_ in CHILDREN:
                    if p.poll() is not None:fail("Child exited: "+key)
                time.sleep(.5)
    except (RuntimeError,OSError,ValueError,subprocess.SubprocessError,KeyboardInterrupt) as ex:
        if field_length is not None and not FIELD_SESSION_ENTERED:
            dest=report_destination()
            report={"status":"STARTUP_BLOCKED","error":str(ex),"trials":[],"launch_logs":str(logs),"failure_logs":read_failure_logs(logs),"auto_authorized":False}
            report.update(usb_preflight=USB_REPORT,repair=REPAIR_REPORT,
                classification=classify_failure(str(ex)+" "+report["failure_logs"].get("ground","")+" "+USB_REPORT.get("log_tail","")),
                usb_evidence=usb_kernel_evidence())
            write_report_file(logs/"field_startup_failure.json",report)
            if dest:write_report_file(dest,report)
            print("STARTUP FAILURE REPORT:",dest or logs/"field_startup_failure.json",flush=True)
        raise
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

FIELD_SESSION_ENTERED=False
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
    periodic_usb_guard()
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

# Automatic recorder: sensor observations only. Ground truth is supplied separately.
from collections import deque

# The ESP reports STATE at about 1.0–1.1 s, not 10 Hz. Recorder freshness is
# distinct from all control/watchdog thresholds. Retained values are NOT new samples.
OBS_NATIVE_MAX=2.5
AGES["wheel"]=OBS_NATIVE_MAX

def native_events(rows,k):
    out={}
    for r in rows:
        d=r.get(k,{})
        if not isinstance(d,dict):continue
        t=d.get("_rx_mono_s")
        if not finite(t) or not 0<=r["t"]-t<=AGES.get(k,OBS_NATIVE_MAX):continue
        out[t]=d
    return sorted(out.items())

def native_stream(rows,k,max_gap=OBS_NATIVE_MAX):
    a=native_events(rows,k)
    if not rows or not a:return dict(ok=False,native_samples=len(a),max_native_gap_s=None)
    gap=max([max(0.,a[0][0]-rows[0]["t"]),max(0.,rows[-1]["t"]-a[-1][0])]+[b[0]-x[0] for x,b in zip(a,a[1:])])
    return dict(ok=len(a)>=2 and gap<=max_gap,native_samples=len(a),max_native_gap_s=gap,
                median_native_interval_s=med([b[0]-x[0] for x,b in zip(a,a[1:])]))

def manual_active(r):
    c=r.get("cmd",{})
    return finite(c.get("vx"),c.get("wz")) and (abs(c["vx"])>.01 or abs(c["wz"])>.02)

def stopped_native(r):
    e=r.get("esp",{});c=r.get("cmd",{});w=r.get("wheel",{})
    ok=(e.get("mode")==0 and e.get("pwm1")==0 and e.get("pwm2")==0
        and finite(e.get("rpm1"),e.get("rpm2"),c.get("vx"),c.get("wz"),e.get("_rx_mono_s"))
        and max(abs(e["rpm1"]),abs(e["rpm2"]))<1. and max(abs(c["vx"]),abs(c["wz"]))<.001
        and 0<=r["t"]-e["_rx_mono_s"]<=OBS_NATIVE_MAX)
    # An absent wheel snapshot is not evidence of movement. Native wheel
    # continuity is checked independently for pose output.
    if w and finite(w.get("vx"),w.get("wz")) and (abs(w["vx"])>.04 or abs(w["wz"])>.10):return False
    return ok

def physically_still(rows,min_span=7.5):
    if len(rows)<30 or rows[-1]["t"]-rows[0]["t"]<min_span or not all(stopped_native(r) for r in rows):return False
    if max((b["t"]-a["t"] for a,b in zip(rows,rows[1:])),default=99)>.5:return False
    e=native_events(rows,"esp")
    if len(e)<4 or not native_stream(rows,"esp")["ok"]:return False
    # Six counts correspond to ~3.6 mm with the provisional scales.
    # This is a measurement-noise screen only, never a motion safety interlock.
    return all(all(finite(d.get(k)) for _,d in e) and max(d[k] for _,d in e)-min(d[k] for _,d in e)<=6 for k in ("count1","count2"))

def stationary_native(rows):
    if not physically_still(rows):return False
    if not all(valid_imu(r.get("imu",{})) and finite(r.get("corrected",{}).get("wz")) and "local" in r for r in rows):return False
    if len({r["imu"]["generation"] for r in rows})!=1:return False
    return native_stream(rows,"wheel")["ok"] and len(native_events(rows,"wheel"))>=4

def wheel_endpoint_native(rows):
    a=[d for _,d in native_events(rows,"wheel") if finite(d.get("x"),d.get("y"),d.get("yaw_rad"))]
    if len(a)<4 or not native_stream(rows,"wheel")["ok"]:return None
    if len({(d.get("frame"),d.get("child_frame")) for d in a})!=1:return None
    x,y=med([d["x"] for d in a]),med([d["y"] for d in a])
    return dict(x=x,y=y,yaw_rad=cmean([d["yaw_rad"] for d in a]),frame=a[0]["frame"],child_frame=a[0]["child_frame"],
                scatter_p95_m=pct([math.hypot(d["x"]-x,d["y"]-y) for d in a],.95),native_samples=len(a))

def count_endpoint(rows,k):
    return med([d[k] for _,d in native_events(rows,"esp") if finite(d.get(k))])

def encoder_native_path(rows,pre,post,config):
    if not physically_still(pre) or not physically_still(post) or not native_stream(rows,"esp")["ok"]:
        return {"status":"INCONCLUSIVE_ENDPOINT_OR_NATIVE_GAP"}
    n1=config.get("counts_per_rev_left");n2=config.get("counts_per_rev_right")
    if not finite(n1,n2) or min(n1,n2)<=0:return {"status":"INCONCLUSIVE_SCALE"}
    # D=0.20 m and forward decreasing counts in the prior 3 m trial.
    # Channel 1/2 are assigned provisional left/right scale as in that trial.
    s1,s2=-math.pi*.20/n1,-math.pi*.20/n2
    a=native_events(rows,"esp")
    if len(a)<4:return {"status":"INCONCLUSIVE_TOO_FEW_SAMPLES"}
    steps=[]
    for (ta,u),(tb,v) in zip(a,a[1:]):
        dt=tb-ta
        if not 0<dt<=OBS_NATIVE_MAX:return {"status":"INCONCLUSIVE_NATIVE_GAP"}
        d1=(v["count1"]-u["count1"])*s1;d2=(v["count2"]-u["count2"])*s2
        if max(abs(d1),abs(d2))>2.0*dt+.15:return {"status":"INCONCLUSIVE_COUNTER_JUMP_OR_RESET"}
        steps.append((d1,d2))
    c1a,c1b=count_endpoint(pre,"count1"),count_endpoint(post,"count1")
    c2a,c2b=count_endpoint(pre,"count2"),count_endpoint(post,"count2")
    d1=(c1b-c1a)*s1;d2=(c2b-c2a)*s2
    return {"status":"ESTIMATE_FROM_PROVISIONAL_SCALE","channel1_signed_m":d1,"channel2_signed_m":d2,
            "center_signed_m":(d1+d2)/2,"center_path_estimate_m":sum(abs((a+b)/2) for a,b in steps),
            "native_sample_count":len(a),"wheel_diameter_m":.20,"counts_per_rev_channel1":n1,"counts_per_rev_channel2":n2,
            "note":"Encoder increments at native cadence; no interpolation to 10 Hz. Path length approximate, especially for reversals/turns within one STATE interval. Separate from independent physical measurement."}

def capture_metrics(pre,motion,post,completion,was_ready,config):
    rows=pre+motion+post
    result={"ground_truth":None,"accuracy_verdict":"PENDING_INDEPENDENT_MEASUREMENT",
            "status":completion,"start_ready":was_ready,
            "stationary_before":bool(pre and physically_still(pre)),
            "stationary_after":bool(post and physically_still(post)),
            "coverage":{},"position":{},"orientation":{},"raw_encoder":{},
            "motion_diagnostics":classify_motion(motion)}
    if not rows:return result
    result["record_window_monotonic_s"]=[rows[0]["t"],rows[-1]["t"]]
    result["motion_samples"]=len(motion)
    for k in AGES:
        q=valid_gps if k=="gps" else valid_imu if k=="imu" else lambda x:bool(x)
        result["coverage"][k]=coverage(rows,k,q)
    result["native_streams"]={k:native_stream(rows,k) for k in ("esp","wheel")}
    result["motion_diagnostics"]["timing_limit"]="Asynchronous snapshots; native wheel speeds describe a preceding STATE interval. Disagreement hints are not measured transient control error. Confirm against native timing and independent measurement."
    valid_endpoints=result["stationary_before"] and result["stationary_after"]
    if completion=="RECORDED" and not valid_endpoints:result["status"]="RECORDED_ENDPOINT_INCONCLUSIVE"
    for k in ("wheel","local","global","gps"):
        if k=="wheel":a,b=wheel_endpoint_native(pre),wheel_endpoint_native(post)
        else:a,b=pose_endpoint(pre,k),pose_endpoint(post,k)
        v={"before":a,"after":b};result["position"][k]=v
        data_ok=result["native_streams"]["wheel"]["ok"] if k=="wheel" else supported(result["coverage"][k])
        if not valid_endpoints or not a or not b or not data_ok:
            v["status"]="INCONCLUSIVE_ENDPOINT_OR_GAP";continue
        if k!="gps" and any((r[k].get("frame"),r[k].get("child_frame"))!=(a.get("frame"),a.get("child_frame")) for r in rows if k in r):
            v["status"]="INCONCLUSIVE_FRAME_CHANGE";continue
        d=native_events(rows,k) if k=="wheel" else [(r["t"],r[k]) for r in rows if k in r]
        if k in ("wheel","local") and any(math.hypot(u["x"]-z["x"],u["y"]-z["y"])>max(.5,2*(tb-ta)) or abs(wrap(u["yaw_rad"]-z["yaw_rad"]))>max(math.radians(25),2*(tb-ta)) for (ta,u),(tb,z) in zip(d,d[1:])):
            v["status"]="INCONCLUSIVE_ODOM_DISCONTINUITY";continue
        dx,dy=b["x"]-a["x"],b["y"]-a["y"]
        v.update(status="ESTIMATE_ONLY",delta_native_xy_m=[dx,dy],displacement_m=math.hypot(dx,dy))
        if k in ("wheel","local"):
            v["delta_start_axes_m"]=list(delta_in_frame(dx,dy,a["yaw_rad"]))
        if k!="gps":
            v["yaw_change_deg"]=math.degrees(wrap(b["yaw_rad"]-a["yaw_rad"]))
            result["orientation"][k]={"delta_deg":v["yaw_change_deg"],
                "unwrapped_sample_change_deg":math.degrees(sum(wrap(z["yaw_rad"]-u["yaw_rad"]) for (_,u),(_,z) in zip(d,d[1:])))}
    for k in ("count1","count2"):
        a,b=count_endpoint(pre,k),count_endpoint(post,k)
        result["raw_encoder"][k]={"before":a,"after":b,"signed_delta":b-a if valid_endpoints and a is not None and b is not None else None}
    enc=encoder_native_path(rows,pre,post,config)
    result["native_encoder_distance"]=enc
    result["wheel_signed_travel_m"]=enc.get("center_signed_m")
    result["wheel_path_length_estimate_m"]=enc.get("center_path_estimate_m")
    gens={r["imu"]["generation"] for r in rows if valid_imu(r.get("imu",{}))}
    if valid_endpoints and len(gens)==1 and supported(result["coverage"]["imu"]):
        result["orientation"]["imu"]={"delta_deg":angle_delta(pre,post,"imu","yaw_relative_rad")}
        g=gyro_integral(rows,"corrected","wz")
        if g is not None:result["orientation"]["corrected_gyro_integral"]={"delta_deg_unwrapped":math.degrees(g)}
    else:result["orientation"]["imu"]={"status":"INCONCLUSIVE_GENERATION_OR_ENDPOINT_GAP"}
    heads=[r["heading"] for r in rows if r.get("heading",{}).get("valid") is True]
    verified=[h for h in heads if h.get("independently_verified") is True]
    result["heading_v6"]={"any_aligned":bool(heads),"any_position_crosschecked":any(h.get("position_crosschecked") is True for h in heads),
        "any_independently_verified":bool(verified),"last":rows[-1].get("heading",{}),
        "verification_events":[verified[0],verified[-1]] if verified else []}
    # Keep unique guard event evidence even when it subsequently disappears.
    events={}
    for r in rows:
        if "guard" in r:
            x=json.dumps(r["guard"],sort_keys=True,ensure_ascii=False)
            if x not in events:events[x]={"t":r["t"],"event":r["guard"]}
    result["guard_events"]=list(events.values())[:80]
    d=result["position"].get("wheel",{}).get("displacement_m")
    counts=[q["signed_delta"] for q in result["raw_encoder"].values()]
    result["movement_detected_by_sensors"]=(
        (finite(d) and d>.025) or any(finite(x) and abs(x)>20 for x in counts)
        or any(finite(r.get("wheel",{}).get("wz")) and abs(r["wheel"]["wz"])>.10 for r in motion))
    return result

class AutoCapture:
    def __init__(self,length,config):
        self.length=length;self.config=config;self.idle=deque();self.ready=False
        self.pre=[];self.motion=[];self.tail=[];self.active=False;self.was_ready=False;self.screen=None
        self.pending=[];self.pending_pre=[];self.pending_ready=False
    def feed(self,r):
        if not self.active:
            if manual_active(r):
                if self.pending and r["t"]-self.pending[-1]["t"]>.35:self.pending=[]
                if not self.pending:
                    self.pending_pre=list(self.idle)[-90:];self.pending_ready=self.ready
                self.pending.append(r)
                if len(self.pending)>=3 and r["t"]-self.pending[0]["t"]>=.18:
                    self.pre=self.pending_pre;self.motion=self.pending;self.pending=[];self.tail=[];self.active=True;self.was_ready=self.pending_ready
                    self.idle.clear();self.ready=False
                    return ("start",None)
                return (None,None)
            elif self.pending:
                # Discard only a short command transient; raw samples are still recorded.
                self.pending=[];self.idle.clear();self.ready=False
            if stopped_native(r):
                if self.idle and r["t"]-self.idle[-1]["t"]>.5:self.idle.clear();self.ready=False
                self.idle.append(r)
                while self.idle and r["t"]-self.idle[0]["t"]>27.:self.idle.popleft()
            else:
                self.idle.clear();self.ready=False
            recent=[x for x in self.idle if r["t"]-x["t"]<=8.3]
            ok=stationary_native(recent)
            if ok and not self.ready:
                self.ready=True;self.screen=gnss_screen(list(self.idle),self.length)
                return ("ready",self.screen)
            if not ok:self.ready=False
            if self.ready:self.screen=gnss_screen(list(self.idle),self.length)
            return (None,None)
        if stopped_native(r):
            if self.tail and r["t"]-self.tail[-1]["t"]>.5:self.motion.extend(self.tail);self.tail=[]
            self.tail.append(r)
            while self.tail and r["t"]-self.tail[0]["t"]>8.3:self.motion.append(self.tail.pop(0))
            if physically_still(self.tail):
                post=self.tail[:]
                result=capture_metrics(self.pre,self.motion,post,"RECORDED",self.was_ready,self.config)
                self.active=False;self.pre=[];self.motion=[];self.tail=[]
                self.idle=deque(post);self.ready=False
                return ("complete",result)
        else:
            if self.tail:self.motion.extend(self.tail);self.tail=[]
            self.motion.append(r)
        if r["t"]-(self.pre[0]["t"] if self.pre else (self.motion[0]["t"] if self.motion else r["t"]))>300.:
            return ("timeout",self.partial("INCOMPLETE_TIMEOUT"))
        return (None,None)
    def partial(self,reason):
        if not self.active:return None
        result=capture_metrics(self.pre,self.motion,self.tail,reason,self.was_ready,self.config)
        self.active=False
        return result

def auto_capture_self_test():
    # Real report's ESP cadence is 1.0–1.1 s. Model a 1.1s publisher and
    # a 10Hz observer; reuse native event timestamps for cached observations.
    cfg={"counts_per_rev_left":1052.0146599321022,"counts_per_rev_right":1054.527934054974,"wheel_track":.389}
    def row(t,x=0.,active=False,imu=True,move=None,native=None,jitter=0):
        moving=active if move is None else move
        nt=t if native is None else native
        w=dict(x=x,y=0.,yaw_rad=0.,vx=.25 if moving else 0.,wz=0.,frame="odom",child_frame="base_link",vy=0.,_rx_mono_s=nt)
        a=dict(t=t,esp=dict(mode=1 if active else 0,count1=-round(x*cfg["counts_per_rev_left"]/(math.pi*.20))+jitter,
            count2=-round(x*cfg["counts_per_rev_right"]/(math.pi*.20)),rpm1=12. if moving else 0.,rpm2=12. if moving else 0.,
            pwm1=20 if active else 0,pwm2=20 if active else 0,_rx_mono_s=nt),
            cmd=dict(vx=.25 if active else 0.,wz=0.,_rx_mono_s=t),wheel=w,local=dict(w,_rx_mono_s=t),**{"global":dict(w,frame="map",_rx_mono_s=t)},
            corrected=dict(wz=0.,_rx_mono_s=t),gps=dict(valid=True,x=x,y=0.,sigma_e=.15,sigma_n=.15,speed=.25 if moving else .002,gnss_epoch_s=t,doppler_valid=True,doppler_sd=.01,course_enu_rad=0.))
        if imu:a["imu"]=dict(valid=True,hold=False,generation=1,yaw_relative_rad=0.,yaw_rate_rad_s=0.)
        return a
    def scenario(cap,seq,drop_wheel=False):
        out=[];last=None;cache={}
        for i,(x,active,imu,move,jitter) in enumerate(seq):
            t=i*.106
            if last is None or t-last>=1.1:
                last=t;z=row(t,x,active,imu,move,native=t,jitter=jitter);cache={k:z[k] for k in ("esp","wheel")}
            z=row(t,x,active,imu,move,native=last,jitter=jitter)
            z.update(cache)
            if drop_wheel and t-last>.5:z.pop("wheel",None)
            out.append(cap.feed(z))
        return out
    idle=[(0.,False,True,None,0)]*115
    run=[(.025*(i+1),True,True,None,0) for i in range(200)]
    post=[(5.,False,True,None,0)]*130
    cap=AutoCapture(20,cfg)
    ev=scenario(cap,idle+run+post)
    assert any(k=="ready" for k,v in ev) and sum(k=="start" for k,v in ev)==1
    result=[v for k,v in ev if k=="complete"][0]
    assert result["start_ready"] and result["stationary_before"] and result["stationary_after"]
    assert abs(result["wheel_signed_travel_m"]-5)<.005
    assert result["native_streams"]["wheel"]["median_native_interval_s"]>1.
    assert result["position"]["wheel"]["displacement_m"]==5.
    assert result["ground_truth"] is None and not result["heading_v6"]["any_independently_verified"]
    print("PASS 1.1 s native STATE/wheel cadence + 5 m MANUAL, independent truth pending")
    cap=AutoCapture(20,cfg)
    ev=scenario(cap,[(0.,False,True,None,(i//11)%3) for i in range(340)],drop_wheel=True)
    assert any(k=="ready" for k,v in ev) and not any(k=="start" for k,v in ev)
    print("PASS intermittent wheel snapshots + 0..2 count jitter do not create false trials")
    cap=AutoCapture(20,cfg)
    ev=scenario(cap,idle+[(0.,True,True,False,0)]*30+[(0.,False,True,None,0)]*130)
    result=[v for k,v in ev if k=="complete"][0]
    assert not result["movement_detected_by_sensors"] and abs(result["wheel_signed_travel_m"])<1e-9
    print("PASS manual command but no movement gets a separate result")
    cap=AutoCapture(20,cfg)
    ev=scenario(cap,idle+run+[(5.,False,False,None,0)]*130)
    result=[v for k,v in ev if k=="complete"][0]
    assert result["stationary_after"] and result["orientation"]["imu"]["status"].startswith("INCONCLUSIVE")
    print("PASS stop captured even with invalid IMU; no invented heading")
    cap=AutoCapture(20,cfg)
    ev=scenario(cap,idle+run[:50])
    assert cap.partial("INCOMPLETE_CHILD_EXIT")["status"]=="INCOMPLETE_CHILD_EXIT"
    print("PASS partial capture on process failure")
    cap=AutoCapture(20,cfg)
    ev=scenario(cap,idle+[(0.,False,False,None,0)]*5)
    assert not cap.ready
    # Replayed cached values cannot manufacture 4 native samples.
    stuck=[row(i*.1,native=0.) for i in range(85)]
    assert not physically_still(stuck)
    print("PASS stale IMU and stale cached STATE cannot confer readiness")
    # Missing wheel messages must not imply motion; gap is invalid for pose.
    cap=AutoCapture(20,cfg)
    for i in range(150):
        z=row(i*.1,native=math.floor(i/11)*1.1);z.pop("wheel");assert cap.feed(z)[0]!="start"
    assert not cap.ready
    print("PASS genuine missing native wheel stays WAIT without false start")

def read_failure_logs(logs):
    out={}
    for key in ("ground","imu_http","imu_bridge","bias","recovery","wheel_v3","gnss","heading","local_integrated"):
        f=logs/(key+".log")
        try:
            with f.open("rb") as h:
                h.seek(max(0,f.stat().st_size-18000)); v=h.read().decode("utf-8",errors="replace")
            out[key]="\n".join(v.splitlines()[-40:])
        except OSError:pass
    return out

def report_destination():
    try:
        p=Path(subprocess.check_output(["xdg-user-dir","DOWNLOAD"],text=True,timeout=4).strip())
        if p.is_dir():return p/"GPSRobot_INTEGRATED_RESULT_V1.json"
    except (OSError,subprocess.SubprocessError):pass
    return None

def write_report_file(path,report):
    tmp=path.with_suffix(".tmp")
    tmp.write_text(json.dumps(clean(report),indent=2,ensure_ascii=False,allow_nan=False))
    tmp.replace(path)

def field_session(length,reference,launch_logs):
    global FIELD_SESSION_ENTERED
    FIELD_SESSION_ENTERED=True
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from geometry_msgs.msg import TwistStamped
    from sensor_msgs.msg import Imu
    from nav_msgs.msg import Odometry
    native_history=deque(maxlen=NATIVE_LIMIT)
    native_file=None
    class Observer(Node):
        def __init__(self):
            super().__init__("gpsrobot_field_validation_v4_readonly")
            self.latest={};self.last_wheel_stamp=None
            for k,t in FIELD_STRINGS.items():
                self.create_subscription(String,t,lambda m,k=k:self.on_string(k,m),qos_profile_sensor_data)
            for k,t in FIELD_ODOMS.items():
                self.create_subscription(Odometry,t,lambda m,k=k:self.on_odom(k,m),qos_profile_sensor_data)
            self.create_subscription(TwistStamped,FIELD_OTHER["cmd"],self.on_cmd,qos_profile_sensor_data)
            self.create_subscription(Imu,FIELD_OTHER["corrected"],self.on_corrected,qos_profile_sensor_data)
        def update(self,k,d):
            n=time.monotonic();data=clean(dict(d,_rx_mono_s=n))
            self.latest[k]=(n,data)
            if k in NATIVE_KEYS:
                native_history.append((k,data))
                if native_file is not None:
                    native_file.write(json.dumps({**data,"stream":k},ensure_ascii=False,allow_nan=False)+"\n")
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
            if k=="wheel":
                stamp=(m.header.stamp.sec,m.header.stamp.nanosec)
                if stamp==self.last_wheel_stamp:return
                self.last_wheel_stamp=stamp
            self.update(k,dict(_stamp_age_at_rx_s=(self.get_clock().now().nanoseconds-(m.header.stamp.sec*10**9+m.header.stamp.nanosec))/1e9,x=p.x,y=p.y,yaw_rad=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),vx=v.x,vy=v.y,wz=w.z,frame=m.header.frame_id,child_frame=m.child_frame_id))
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
                if k in FIELD_ODOMS and not 0<=n-ts+max(0.,d.get("_stamp_age_at_rx_s",0.))<=AGES[k]:continue
                if k in ("gps","imu","heading") and d.get("valid") is True:
                    stamp=d.get("sample_monotonic_s")
                    if not finite(stamp) or not 0<=n-stamp<=min(.5,AGES[k]):continue
                r[k]=d
            return r

    out=ROOT/"logs"/("INTEGRATED_FIELD_V1_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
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
    report.update(recorder_motor_commands_sent=False,manual_live=True,preflight_original_bridge_may_send_stop_ping_status=True,version=5,launch_logs=str(launch_logs),ground_truth="Not requested from terminal; independent measurement supplied later",usb_preflight=USB_REPORT,repair=REPAIR_REPORT)
    dest=report_destination()
    def save():
        write_report_file(out/"report.json",report)
        if dest:write_report_file(dest,report)
    cap=AutoCapture(length,report["provisional_encoder_config"])
    rclpy.init();node=Observer()
    print("\nINTEGRATED FIELD RECORDER V1:",out,flush=True)
    print("Giu xe dung yen den khi hien READY. Khong nhap so do. MANUAL only. AUTO khoa.",flush=True)
    report["status"]="WAIT_STATIONARY";save()
    def append_trial(r):
        r["trial_number"]=len(report["trials"])+1
        integrated_trial_summary(r,list(native_history),report["provisional_encoder_config"])
        r["gnss_pre_screen"]=cap.screen if r.get("start_ready") else None
        report["trials"].append(r);report["status"]="TRIAL_RECORDED";save()
        print(f"LUOT {r['trial_number']} DA LUU | {r['status']} | wheel_distance={r.get('wheel_path_length_estimate_m')} m",flush=True)
        print("File:",dest or out/"report.json",flush=True)
        print("Giu xe dung yen de chuan bi luot tiep theo. Ctrl+C khi da dung xe de ket thuc.",flush=True)
    try:
        with (out/"samples.jsonl").open("w",buffering=1) as raw, (out/"native_samples.jsonl").open("w",buffering=1) as native_file:
            last=0.;started=time.monotonic();notice=0.;pubs_checked=False
            while rclpy.ok():
                field_check_children()
                rclpy.spin_once(node,timeout_sec=.03)
                now=time.monotonic()
                if now-last<.10:continue
                last=now
                r=node.snapshot("motion" if cap.active else "idle")
                raw.write(json.dumps(r,ensure_ascii=False,allow_nan=False)+"\n")
                if not pubs_checked and now-started>=5.:
                    pubs={k:node.count_publishers(t) for k,t in {**FIELD_STRINGS,**FIELD_ODOMS,**FIELD_OTHER}.items()}
                    report["publisher_counts"]=pubs;save()
                    required=("esp","wheel","local","imu","corrected","cmd","gps","global","heading")
                    if any(pubs.get(k)!=1 for k in required):fail("Expected exactly one publisher per required stream: "+str(pubs))
                    pubs_checked=True
                event,data=cap.feed(r)
                if event=="ready":
                    report["status"]="READY_TO_RECORD_MANUAL";report["gnss_stationary_screen"]=data;save()
                    print("READY | MANUAL ghi tu dong | GNSS heading screen:",data["reason"],flush=True)
                    if not data["eligible"]:print("GNSS chua du dieu kien kiem chung huong; chi thu tuong doi Encoder/IMU. AUTO van khoa.",flush=True)
                    print("READY for RECORDING ONLY | If closed clear area, local cutoff available, enable motor power only under supervision. Lai MANUAL cham, dung yen it nhat 8 giay de tu luu. Khong nhap ENTER.",flush=True)
                elif event=="start":
                    print("BAT DAU GHI LUOT",len(report["trials"])+1,"| start_ready:",cap.was_ready,flush=True)
                    report["status"]="RECORDING";save()
                    if not cap.was_ready:print("CHUA READY luc bat dau; dung xe an toan. Luot nay co the khong du du lieu.",flush=True)
                elif event in ("complete","timeout"):
                    append_trial(data)
                    if event=="timeout":fail("Motion attempt exceeded recorder duration; stop manually and inspect report")
                if now-notice>=8.:
                    notice=now
                    if not cap.active and not cap.ready:
                        report["latest_preflight"]={"sample":r,"imu_valid":valid_imu(r.get("imu",{})),"physical_stop_evidence":stopped_native(r),"corrected_imu_available":finite(r.get("corrected",{}).get("wz")),"stationary_window_s":cap.idle[-1]["t"]-cap.idle[0]["t"] if cap.idle else 0.}
                        report["status"]="WAIT_STATIONARY";save()
                        print("WAIT_STATIONARY | IMU:",valid_imu(r.get("imu",{})),"| cmd/ESP stop:",stopped_native(r),flush=True)
                    if cap.active and not valid_imu(r.get("imu",{})):print("IMU INVALID | existing safety interlocks remain active; stop manually and verify.",flush=True)
            fail("ROS context ended")
    except (KeyboardInterrupt, ExternalShutdownException):
        x=cap.partial("INCOMPLETE_USER_STOP")
        if x:append_trial(x)
        report["status"]="USER_ENDED"
        report["failure_logs"]=read_failure_logs(launch_logs) if not report["trials"] else report.get("failure_logs",{})
    except Exception as ex:
        x=cap.partial("INCOMPLETE_ERROR")
        if x:append_trial(x)
        report["status"]="STOPPED_WITH_ERROR";report["error"]=type(ex).__name__+": "+str(ex)
        report["failure_logs"]=read_failure_logs(launch_logs)
        report["classification"]=classify_failure(str(ex)+" "+report["failure_logs"].get("ground",""))
        report["usb_evidence"]=usb_kernel_evidence()
        raise
    finally:
        save()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        print("FINAL REPORT:",dest or out/"report.json",flush=True)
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

# ===== Integrated repair: cold USB preflight, guarded cleanup, native evidence =====
import ast
import stat
import tempfile
import bisect
from collections import Counter

USB_NAME=Path("/dev/gpsrobot_esp32")
USB_BASE_SHA="cc5f6b441944a82ce99af89fd5abff3d123a27ac6da5839d9bb07fedcd2a1f12"
USB_EXPECTED=None
USB_LAST_CHECK=0.
USB_REPORT={}
REPAIR_REPORT={}
NATIVE_LIMIT=120000
NATIVE_KEYS={"gps","esp","wheel","imu","corrected","local","global","heading","cmd","guard","rpp"}

def device_identity(path):
    p=Path(path); s=p.stat()
    if not stat.S_ISCHR(s.st_mode) or not os.access(p,os.R_OK|os.W_OK):
        fail("Device not an accessible character device: "+str(p))
    real=p.resolve()
    # Include filesystem device/inode and character major/minor to notice most reconnects.
    return (str(real),s.st_dev,s.st_ino,s.st_rdev)

def shell_read(cmd,timeout=5):
    try:
        p=subprocess.run(cmd,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=timeout)
        return {"returncode":p.returncode,"text":p.stdout[-12000:]}
    except (OSError,subprocess.SubprocessError) as e:
        return {"error":str(e)}

def usb_kernel_evidence():
    x=shell_read(["journalctl","-k","-b","-n","300","--no-pager"])
    if "text" in x:
        x["text"]="\n".join(line for line in x["text"].splitlines() if re.search(
            r"usb|tty|disconnect|reset|ch34|cp210|input/output|permission|journal",line,re.I))[-9000:]
    return {"kernel":x,"usb_tree":shell_read(["lsusb","-t"])}

def check_usb(expected):
    try:actual=device_identity(USB_NAME)
    except (OSError,RuntimeError) as e:fail("ESP32_USB_MISSING_OR_INACCESSIBLE: "+str(e))
    if actual!=expected:fail("ESP32_USB_CHANGED: disconnect/re-enumeration; no automatic restart")
    return actual

def periodic_usb_guard(force=False):
    global USB_LAST_CHECK
    if USB_EXPECTED is None:return
    now=time.monotonic()
    if force or now-USB_LAST_CHECK>=.4:
        USB_LAST_CHECK=now
        check_usb(USB_EXPECTED)

def zero_state_line(line):
    # ESP32 firmware PONG and STATE are logged by the original verified bridge.
    if "ESP32: STATE," not in line:return None
    tail=line.split("ESP32: STATE,",1)[1].strip()
    try:
        v=dict(s.split("=",1) for s in tail.split(",") if "=" in s)
        a={k:float(v[k]) for k in ("mode","pwm1","pwm2","rpm1","rpm2")}
        return all(finite(x) for x in a.values()) and a["mode"]==0 and a["pwm1"]==0 and a["pwm2"]==0 and max(abs(a["rpm1"]),abs(a["rpm2"]))<1.
    except (ValueError,KeyError,TypeError):return False

def classify_failure(s):
    if re.search(r"Input/output error|ESP32_USB_|SerialException|device reports readiness|could not open port",s,re.I):
        return "ESP32_SERIAL_OR_USB_TRANSPORT"
    if "Exactly one IMU Bridge" in s:return "IMU_BRIDGE_COUNT"
    if "Tailscale IP" in s:return "TAILSCALE_ADDRESS"
    if "IMU FAULT" in s:return "IMU_FAULT"
    if "publisher's context is invalid" in s:return "ROS_SHUTDOWN_CONTEXT"
    if "Child exited" in s:return "CHILD_EXIT_UNKNOWN_READ_LOG"
    return "UNCLASSIFIED"

def dry_usb_probe(plan,logs):
    global USB_EXPECTED,USB_REPORT
    USB_REPORT={"status":"STARTED_MOTOR_POWER_OFF_REQUIRED","auto_authorized":False,
                "before":usb_kernel_evidence()}
    log=logs/"esp32_dry_probe.log"
    p=None
    try:
        identities={}
        for alias in (USB_NAME,Path("/dev/gpsrobot_imu"),Path("/dev/gpsrobot_gps"),Path("/dev/gpsrobot_camera")):
            identities[str(alias)]=device_identity(alias)
        if len({d[3] for d in identities.values()})!=len(identities):
            fail("Two device aliases refer to the same character device")
        USB_REPORT["devices"]={k:v[0] for k,v in identities.items()}
        identity=identities[str(USB_NAME)]
        bridge=HOME/"GPSRobot_ESP32/ros2_bridge/gpsrobot_serial_bridge_speed_s2.py"
        if sha(bridge)!=USB_BASE_SHA:
            fail("ESP32 bridge source differs from verified S2 SHA; no dry/live probe")
        if plan["dependencies"].get(str(bridge))!=USB_BASE_SHA:
            fail("ESP32 bridge is not the verified manifest dependency")
        # Original serial driver only, its existing dry parameters. It may send
        # its normal PING/STATUS/STOP, never a live motor command from this tool.
        cmd=[sys.executable,"-u",str(bridge),"--ros-args","-p","port:=/dev/gpsrobot_esp32",
             "-p","enable_motors:=false","-p","manual_stand:=false"]
        with log.open("wb") as out:
            p=subprocess.Popen(cmd,stdout=out,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True)
        print("USB PREFLIGHT 12s | MOTOR POWER OFF | original S2 bridge DRY",flush=True)
        t0=time.monotonic();last_n=0;first_state=None;last_state=None
        count=0; pong=False
        while time.monotonic()-t0<12.0:
            if STOP:raise KeyboardInterrupt
            check_usb(identity)
            if p.poll() is not None:fail("ESP32 dry bridge exited: "+str(p.returncode))
            s=log.read_text(errors="replace")
            if re.search(r"ESP32: (?:FAULT|WATCHDOG|ERR)|Traceback|Input/output error",s):
                fail("ESP32 dry probe reported error")
            # Only complete log lines. Count independent receptions, not cached STATE.
            lines=s.splitlines()
            if not s.endswith("\n"):lines=lines[:-1]
            for line in lines[last_n:]:
                if "PONG GPSROBOT_MANUAL_SPEED_S2" in line:pong=True
                z=zero_state_line(line)
                if z is False:fail("ESP32 dry STATE not stopped or invalid")
                if z is True:
                    now=time.monotonic()
                    if first_state is None:first_state=now
                    last_state=now;count+=1
            last_n=len(lines)
            time.sleep(.10)
        if not pong or count<5 or last_state is None or last_state-first_state<4 or time.monotonic()-last_state>2.5:
            fail("ESP32 dry probe insufficient fresh PONG/zero STATE evidence")
        USB_REPORT.update(status="PASS_DRY_SERIAL",zero_states=count,observed_span_s=last_state-first_state,
                          limitations="Motor power off; load-related USB dropout and hardware cause not verified")
        USB_EXPECTED=identity
        print("USB PREFLIGHT PASS |",count,"fresh stopped STATE lines | no automatic reconnect",flush=True)
    except BaseException as e:
        USB_REPORT.update(status="BLOCKED_DRY_SERIAL",error=type(e).__name__+": "+str(e))
        raise
    finally:
        if p is not None:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
                try:p.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    p.terminate()
                    try:p.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        p.kill();p.wait(timeout=3)
        USB_REPORT["log_tail"]=log.read_text(errors="replace")[-8000:] if log.is_file() else ""
        USB_REPORT["after"]=usb_kernel_evidence()
        write_report_file(logs/"usb_preflight.json",USB_REPORT)
    # Do not overlap the dry bridge and GROUND. DDS may need discovery expiry.
    end=time.monotonic()+15.
    while time.monotonic()<end:
        if STOP:raise KeyboardInterrupt
        if not any(n.startswith("/gpsrobot") for n in ros_nodes()):break
        time.sleep(.4)
    else:fail("Dry bridge ROS node still visible; no duplicate started")
    check_usb(identity)

# Repair the observed shutdown-only Firebase traceback. Neither manual STOP nor
# the actuator command path is involved. Validate the exact original finalizer
# and ensure the sole publisher is the preview waypoint topic.
FB_MARK="# INTEGRATED_REPAIR_V1_PREVIEW_SHUTDOWN"
FB_OLD="""    finally:
        if True:
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
"""
FB_NEW="""    finally:
        # INTEGRATED_REPAIR_V1_PREVIEW_SHUTDOWN
        try:
            if rclpy.ok():
                try:
                    node.stop()
                except Exception:
                    # Shutdown may race with the preview publication. Never
                    # suppress a publication failure while the context is live.
                    if rclpy.ok():
                        raise
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
"""

def preview_shutdown_patch(source):
    t=ast.parse(source)
    pubs=[n for n in ast.walk(t) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and n.func.attr=="create_publisher"]
    if len(pubs)!=1 or len(pubs[0].args)<2 or not isinstance(pubs[0].args[1],ast.Constant) or pubs[0].args[1].value!="/gpsrobot/nav/waypoints":
        fail("Firebase publisher audit failed; no source change")
    if "# LIVE_PREVIEW_ACK_V5" not in source:fail("Not recognized Firebase preview V5")
    if FB_MARK in source:
        if source.count(FB_NEW)!=1:fail("Firebase repair marker/source mismatch")
        return source
    if source.count(FB_OLD)!=1:fail("Firebase finalizer differs; no source change")
    out=source.replace(FB_OLD,FB_NEW,1)
    compile(out,"firebase_ros_real_preview_v5.py","exec")
    return out

def atomic_bytes(path,data):
    fd,tmp=tempfile.mkstemp(prefix="."+path.name+".",dir=path.parent)
    try:
        with os.fdopen(fd,"wb") as f:
            f.write(data);f.flush();os.fsync(f.fileno())
        os.chmod(tmp,stat.S_IMODE(path.stat().st_mode));os.replace(tmp,path)
    finally:
        if os.path.exists(tmp):os.unlink(tmp)

def repair_preview_cleanup(plan):
    e=next(e for e in plan["entries"] if e["key"]=="command_firebase")
    path=Path(e["file"]);before=path.read_bytes();old_manifest=MANIFEST.read_bytes()
    try:new=preview_shutdown_patch(before.decode("utf-8")).encode("utf-8")
    except (RuntimeError,ValueError,SyntaxError) as ex:
        # A secondary shutdown issue is not a reason to change unknown code.
        return {"status":"NOT_PATCHED_SOURCE_DIFFERS","reason":str(ex)}
    if new==before:return {"status":"ALREADY_PATCHED"}
    backup=ROOT/"backups"/("INTEGRATED_REPAIR_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    backup.mkdir(parents=True,exist_ok=False)
    shutil.copy2(path,backup/path.name);shutil.copy2(MANIFEST,backup/MANIFEST.name)
    candidate=json.loads(old_manifest);entry=next(x for x in candidate["entries"] if x["key"]=="command_firebase")
    entry["sha256"]=hashlib.sha256(new).hexdigest()
    try:
        atomic_bytes(path,new)
        atomic_bytes(MANIFEST,json.dumps(candidate,indent=2,ensure_ascii=False).encode())
        validate_plan(candidate)
    except BaseException:
        atomic_bytes(path,before);atomic_bytes(MANIFEST,old_manifest)
        raise
    plan.clear();plan.update(candidate)
    print("FIREBASE PREVIEW SHUTDOWN PATCH | verified manifest | backup:",backup,flush=True)
    return {"status":"PATCHED","backup":str(backup),"motor_interface_unchanged":True}

def native_timing(events,start,end):
    # A native event is captured in the ROS callback, not reconstructed from
    # repeated latest-value snapshots. GNSS relative epoch phase is not UTC latency.
    ev=[(k,d) for k,d in events if finite(d.get("_rx_mono_s")) and start<=d["_rx_mono_s"]<=end]
    gps=[];seen=set();bad=0
    for k,d in ev:
        if k!="gps":continue
        if not (valid_gps(d) and d.get("transport_version")=="GNSS_FRESHNESS_V1" and d.get("epoch_ready") is True
                and finite(d.get("sample_monotonic_s"),d.get("epoch_lag_growth_s"))):
            bad+=1;continue
        epoch=d["gnss_epoch_s"]
        if epoch in seen:continue
        seen.add(epoch);gps.append(d)
    timing={"native_unique_epochs":len(gps),"invalid_status_messages":bad,"absolute_latency_verified":False}
    if len(gps)>=2:
        epochs=[g["gnss_epoch_s"] for g in gps]; ts=[g["sample_monotonic_s"] for g in gps]
        phase=[(t-ts[0])-(e-epochs[0]) for t,e in zip(ts,epochs)]
        gaps=[b-a for a,b in zip(epochs,epochs[1:])]
        lag=max(g["epoch_lag_growth_s"] for g in gps)
        good=len(gps)>=25 and epochs[-1]-epochs[0]>=2.5 and min(gaps)>0 and max(gaps)<=.35 and max(phase)-min(phase)<=.35 and 0<=lag<=.35 and bad==0
        timing.update(epoch_span_s=epochs[-1]-epochs[0],receive_span_s=ts[-1]-ts[0],max_epoch_gap_s=max(gaps),
                      phase_change_s=phase[-1],phase_range_s=max(phase)-min(phase),max_reported_relative_lag_s=lag,
                      status="PASS_RELATIVE_EPOCH_TIMING" if good else "CHECK_GNSS_TIMING_OR_SAMPLE_GAP")
    else:timing["status"]="INSUFFICIENT_NATIVE_GNSS"
    # Wheel twist represents its preceding interval. Match GPS at the original
    # monotonic receive time to completed intervals. This is a diagnostic,
    # not proof of time of measurement or an independent position reference.
    wheel=[];imus=[]
    for k,d in ev:
        rx=d["_rx_mono_s"]
        if k=="wheel" and finite(d.get("vx"),d.get("wz"),d.get("_stamp_age_at_rx_s")):
            wheel.append((rx-max(0.,d["_stamp_age_at_rx_s"]),d))
        elif k=="imu" and valid_imu(d) and finite(d.get("sample_monotonic_s")):
            imus.append((d["sample_monotonic_s"],d))
    wheel.sort(key=lambda a:a[0]);imus.sort(key=lambda a:a[0]);it=[a[0] for a in imus]
    idx=0;errors=[];speeds=[];raw_pairs=[];reject=Counter();intervals=0
    ordered=sorted(gps,key=lambda d:d["sample_monotonic_s"])
    for (a,_),(b,w) in zip(wheel,wheel[1:]):
        if not .05<b-a<=2.5:continue
        intervals+=1
        while idx<len(ordered) and ordered[idx]["sample_monotonic_s"]<a:idx+=1
        while idx<len(ordered) and ordered[idx]["sample_monotonic_s"]<b:
            g=ordered[idx];idx+=1;t=g["sample_monotonic_s"]
            if w["vx"]<.18:reject["WHEEL_SPEED_LOW"]+=1;continue
            raw_pairs.append((w["vx"],g["speed"]))
            if g["speed"]<.20:reject["GNSS_SPEED_LOW"]+=1;continue
            if not (g.get("doppler_valid") is True and finite(g.get("doppler_sd")) and 0<g["doppler_sd"]<=min(.05,.1*g["speed"])):
                reject["DOPPLER_QUALITY"]+=1;continue
            j=bisect.bisect_left(it,t)
            near=min((i for i in (j-1,j) if 0<=i<len(it)),key=lambda i:abs(it[i]-t),default=None)
            if near is None or abs(it[near]-t)>.12 or abs(imus[near][1]["yaw_rate_rad_s"])>.05:
                reject["IMU_GAP_OR_TURN"]+=1;continue
            errors.append(abs(w["vx"]-g["speed"]));speeds.append(w["vx"])
    match={"matched_qualified_epochs":len(errors),"wheel_intervals":intervals,"rejects":dict(reject),
           "status":"RELATIVE_COMPARISON_ONLY" if len(errors)>=10 else "INSUFFICIENT_QUALIFIED_MOVING_DATA",
            "speed_difference_p95_mps":pct(errors,.95),"wheel_speed_median_mps":med(speeds),
           "forward_wheel_epoch_pairs":len(raw_pairs),
           "gps_speed_median_during_forward_mps":med([b for _,b in raw_pairs]),
           "wheel_speed_median_during_forward_mps":med([a for a,_ in raw_pairs]),
           "raw_forward_speed_difference_p95_mps":pct([abs(a-b) for a,b in raw_pairs],.95),
           "note":"Raw matched forward pairs include low quality and turning; diagnostic only, not a GPS accuracy or calibration verdict."}
    return {"gnss_native_timing":timing,"gnss_wheel_native_speed":match}

def integrated_trial_summary(r,events,config):
    bounds=r.get("record_window_monotonic_s")
    if not isinstance(bounds,list) or len(bounds)!=2:return
    r["native_timing_v1"]=native_timing(events,*bounds)
    p=r.get("position",{});o=r.get("orientation",{})
    gps=p.get("gps",{}).get("displacement_m");local=p.get("local",{}).get("displacement_m")
    global_d=p.get("global",{}).get("displacement_m")
    w=o.get("wheel",{}).get("delta_deg");imu=o.get("imu",{}).get("delta_deg")
    eq=r.get("native_encoder_distance",{})
    summary={"gps_displacement_m":gps,"local_displacement_m":local,"global_displacement_m":global_d,
             "wheel_vs_imu_yaw_difference_deg":abs(math.degrees(wrap(math.radians(w-imu)))) if finite(w,imu) else None,
             "gps_vs_local_displacement_difference_m":abs(gps-local) if finite(gps,local) else None,
             "heading_verified":r.get("heading_v6",{}).get("any_independently_verified") is True,
             "encoder_calibration":"PROVISIONAL_NOT_CHANGED","absolute_accuracy":"UNVERIFIED",
             "auto_authorized":False}
    # Suggest no unverified adjustment. An independent distance and actual turn
    # are needed to identify wheel scales vs track width vs slip.
    if finite(eq.get("channel1_signed_m"),eq.get("channel2_signed_m")):
        summary["encoder_channel_difference_m"]=eq["channel1_signed_m"]-eq["channel2_signed_m"]
    r["integrated_diagnosis"]=summary
    print("INTEGRATED RESULT | GPS/local/global m:",gps,local,global_d,"| wheel-IMU yaw deg:",summary["wheel_vs_imu_yaw_difference_deg"],flush=True)
    print("TIMING:",r["native_timing_v1"]["gnss_native_timing"]["status"],"| MOVING:",r["native_timing_v1"]["gnss_wheel_native_speed"]["status"],flush=True)

def integrated_self_test():
    assert zero_state_line("INFO ESP32: STATE,mode=0,count1=0,count2=0,rpm1=0,rpm2=-0.0,pwm1=0,pwm2=0")
    assert zero_state_line("INFO ESP32: STATE,mode=1,rpm1=0,rpm2=0,pwm1=0,pwm2=0") is False
    assert zero_state_line("PONG GPSROBOT_MANUAL_SPEED_S2") is None
    assert classify_failure("OSError: [Errno 5] Input/output error")=="ESP32_SERIAL_OR_USB_TRANSPORT"
    print("PASS dry STATE parsing and failure classification")
    f='''# LIVE_PREVIEW_ACK_V5
class Node:
    def __init__(self):
        self.route_pub=self.create_publisher(Float64MultiArray,"/gpsrobot/nav/waypoints",10)
def main():
    try:
        pass
'''+FB_OLD
    out=preview_shutdown_patch(f)
    assert preview_shutdown_patch(out)==out
    try:preview_shutdown_patch(f.replace("/gpsrobot/nav/waypoints","/cmd_vel"));raise AssertionError()
    except RuntimeError:pass
    # Execute only the isolated finalizer, with simulated live/shutdown states.
    code="def test_finalizer():\n    try:\n        pass\n"+FB_NEW
    class R:
        def __init__(self,ok):self.live=ok;self.shutdowns=0
        def ok(self):return self.live
        def shutdown(self):self.live=False;self.shutdowns+=1
    class N:
        def __init__(self,r,mode):self.r=r;self.mode=mode;self.calls=0;self.destroyed=False
        def stop(self):
            self.calls+=1
            if self.mode=="race":self.r.live=False;raise RuntimeError("context invalid")
            if self.mode=="unrelated":raise RuntimeError("other")
        def destroy_node(self):self.destroyed=True
    for live,mode,calls,raises in [(False,"normal",0,False),(True,"normal",1,False),(True,"race",1,False),(True,"unrelated",1,True)]:
        r=R(live);n=N(r,mode);scope={"rclpy":r,"node":n};exec(code,scope)
        caught=False
        try:scope["test_finalizer"]()
        except RuntimeError:caught=True
        assert n.calls==calls and n.destroyed and caught==raises and not r.live
    print("PASS Firebase finalizer, invalid context race, live error retained, no other publisher")
    events=[]
    for i in range(51):
        t=10+i*.1
        events.append(("gps",dict(_rx_mono_s=t,valid=True,transport_version="GNSS_FRESHNESS_V1",epoch_ready=True,
            epoch_lag_growth_s=.02,sample_monotonic_s=t,gnss_epoch_s=1000+i*.1,x=i*.03,y=0.,sigma_e=.5,sigma_n=.5,speed=.3,doppler_sd=.015,doppler_valid=True)))
        events.append(("imu",dict(_rx_mono_s=t,valid=True,hold=False,generation=1,sample_monotonic_s=t,yaw_relative_rad=0.,yaw_rate_rad_s=0.)))
        if i%10==0:events.append(("wheel",dict(_rx_mono_s=t,_stamp_age_at_rx_s=0.,vx=.3,wz=0.)))
    d=native_timing(events,10,15)
    assert d["gnss_native_timing"]["status"]=="PASS_RELATIVE_EPOCH_TIMING"
    assert d["gnss_wheel_native_speed"]["matched_qualified_epochs"]>=40
    assert d["gnss_wheel_native_speed"]["speed_difference_p95_mps"]<1e-9
    slow=[(k,dict(x,sample_monotonic_s=x["sample_monotonic_s"]+(.02*(i//2)))) if k=="gps" else (k,x) for i,(k,x) in enumerate(events)]
    assert native_timing(slow,10,15)["gnss_native_timing"]["status"]!="PASS_RELATIVE_EPOCH_TIMING"
    stationary=[(k,dict(x,speed=.0)) if k=="gps" else (k,x) for k,x in events]
    assert native_timing(stationary,10,15)["gnss_wheel_native_speed"]["matched_qualified_epochs"]==0
    print("PASS native timing, backlog rejection, retrospective speed alignment, stationary not qualified")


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
    self_test();field_self_test();auto_capture_self_test();integrated_self_test()
    if args.self_test:return
    if not finite(args.length) or not 3<=args.length<=40:ap.error("Choose actual clear marked test length 3..40 m")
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
        ref=None
        print("Chua cung cap moc doc lap: heading chi cross-check, khong xac nhan tuyet doi.")
    print("INTEGRATED REPAIR: DRY USB preflight, Firebase preview shutdown-only patch, native timing. Khong thay firmware/App/camera/encoder/EKF/RPP. AUTO khoa.")
    # Preserve evidence for errors occurring even before the normal launch log directory is created.
    dest=report_destination(); prior=dest.stat().st_mtime_ns if dest and dest.exists() else None
    try:
        start(True,args.length,ref)
    except (RuntimeError,OSError,ValueError,subprocess.SubprocessError,KeyboardInterrupt) as ex:
        if dest and (not dest.exists() or dest.stat().st_mtime_ns==prior):
            out=ROOT/"logs"/("INTEGRATED_EARLY_BLOCK_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"));out.mkdir(parents=True,exist_ok=False)
            report={"status":"EARLY_START_BLOCKED","error":type(ex).__name__+": "+str(ex),"classification":classify_failure(str(ex)),
                    "trials":[],"auto_authorized":False,"usb_preflight":USB_REPORT,"repair":REPAIR_REPORT,"usb_evidence":usb_kernel_evidence()}
            write_report_file(out/"report.json",report);write_report_file(dest,report)
            print("STARTUP FAILURE REPORT:",dest,flush=True)
        raise
if __name__=="__main__":
    try:main_field()
    except KeyboardInterrupt:print("Cancelled. Stop manually if necessary.",file=sys.stderr);sys.exit(130)
    except (RuntimeError,OSError,ValueError,subprocess.SubprocessError) as e:
        print("FIELD VALIDATION BLOCKED:",e,file=sys.stderr);sys.exit(1)
