#!/usr/bin/env bash
# GPSRobot one-command software preview; never authorizes motor movement.
set -e
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=77 GPSROBOT_SPEED_STAGE=1
export GPSROBOT_MANUAL_GROUND=0 GPSROBOT_MANUAL_GROUND_LIVE=0 GPSROBOT_MANUAL_INTEGRATION=0 GPSROBOT_MANUAL_STAND_TEST=0 GPSROBOT_BENCH_MOTORS=0 GPSROBOT_HEADING_STAND_TEST=0
exec /usr/bin/python3 -u - "$@" <<'PY'
import os, sys, subprocess as sp, time, signal, socket, fcntl, stat
from pathlib import Path
home=Path.home(); project=home/'GPSRobot_Project'; ai=home/'GPSRobot_AI'
download=Path(sp.check_output(['xdg-user-dir','DOWNLOAD'],text=True).strip())
full=download/'GPSRobot_FULL_INTEGRATION_V1'; addon=download/'GPSRobot_S2_Addon_V1'; old=download/'GPSRobot_Android_Navigation_V3'
logs=ai/'logs'/'one_launch_preview'; logs.mkdir(parents=True,exist_ok=True)
lock=open(Path(os.environ.get('XDG_RUNTIME_DIR') or '/tmp')/f'gpsrobot-one-preview-{os.getuid()}.lock','w')
try: fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
except BlockingIOError: sys.exit('ONE_LAUNCH is already running.')
children=[]
def run(args,timeout=8):
    return sp.check_output(args,text=True,timeout=timeout,stderr=sp.STDOUT)
def nodes(): return set(run(['ros2','node','list']).splitlines())
def alive():
    for label,p,_ in children:
        if p.poll() is not None:
            raise RuntimeError(f'{label} stopped ({p.returncode}); log: {logs/ (label+".log")}')
def wait_for(required,seconds=90):
    until=time.monotonic()+seconds
    while time.monotonic()<until:
        alive()
        try:
            if set(required)<=nodes(): return
        except (sp.SubprocessError,OSError): pass
        time.sleep(1)
    raise RuntimeError('Timeout waiting for '+', '.join(required))
def start(label,args,cwd,script=False,visible=False):
    print('START',label,flush=True)
    with open(logs/(label+'.log'),'w') as out:
        p=sp.Popen(args,cwd=cwd,stdin=sp.DEVNULL,stdout=None if visible else out,stderr=None if visible else sp.STDOUT,start_new_session=True)
    children.append((label,p,script))
    return p
def http_ports():
    result=[]
    for port in (8768,8771):
        with socket.socket() as s:
            s.settimeout(.3); result.append(s.connect_ex(('127.0.0.1',port))==0)
    return result
def cleanup():
    print('\nSTOP preview processes (motor power must remain OFF).',flush=True)
    for label,p,script in reversed(children):
        if p.poll() is None:
            try:
                if script: p.send_signal(signal.SIGTERM)
                else: os.killpg(p.pid,signal.SIGINT)
            except ProcessLookupError: pass
    deadline=time.monotonic()+25
    for label,p,script in reversed(children):
        try: p.wait(timeout=max(.1,deadline-time.monotonic()))
        except sp.TimeoutExpired:
            print('Process cleanup incomplete:',label,'PID',p.pid,flush=True)
            try: os.killpg(p.pid,signal.SIGTERM)
            except ProcessLookupError: pass
    print('Preview stopped. Existing external sensor launcher, if any, was not stopped.',flush=True)
def stop(signum,frame): raise KeyboardInterrupt
signal.signal(signal.SIGTERM,stop)
try:
    print('GPSRobot ONE_LAUNCH PREVIEW | NO MOTOR CONTROL | motor power OFF',flush=True)
    files=[full/'start_full.sh',addon/'start_s2_preview.sh',old/'run_preview_v3.py',project/'sensors/gpsrobot_wheel_odom_real.py',home/'GPSRobot_ESP32/ros2_bridge/gpsrobot_serial_bridge_speed_s2.py']
    for f in files:
        if not f.is_file(): raise RuntimeError(f'Missing: {f}')
    existing=[n for n in nodes() if n.startswith('/gpsrobot') or n=='/rviz']
    if existing: raise RuntimeError('Stop old ROS launchers first: '+', '.join(sorted(existing)))
    devs=[Path('/dev/gpsrobot_'+n) for n in ('gps','imu','esp32','camera')]
    for d in devs:
        if not d.exists() or not stat.S_ISCHR(d.stat().st_mode): raise RuntimeError('Device missing: '+str(d))
    if len({d.resolve() for d in devs})!=len(devs): raise RuntimeError('Device aliases overlap')
    ports=http_ports()
    if ports==[False,False]:
        # Keep the original sensor launcher separate so the full launcher reuses it.
        start('sensors',['/usr/bin/python3','-u',str(old/'run_preview_v3.py')],old)
        deadline=time.monotonic()+45
        while http_ports()!=[True,True]:
            alive()
            if time.monotonic()>deadline: raise RuntimeError('GPS/IMU HTTP startup timeout; see sensors.log')
            time.sleep(1)
    elif ports==[True,True]: print('Reusing existing GPS V4 + IMU V2 servers; not opening USB twice.',flush=True)
    else: raise RuntimeError('Only one sensor HTTP port is available; stop old sensor launcher first')
    start('full',['bash',str(full/'start_full.sh')],full,script=True)
    wait_for(['/gpsrobot_perception_preview','/gpsrobot_full_local_preview','/gpsrobot_ekf_global_preview','/gpsrobot_v4_v2_http_bridge'],120)
    start('wheel',['/usr/bin/python3','-u',str(project/'sensors/gpsrobot_wheel_odom_real.py')],project)
    start('serial',['/usr/bin/python3','-u',str(home/'GPSRobot_ESP32/ros2_bridge/gpsrobot_serial_bridge_speed_s2.py'),'--ros-args','-p','port:=/dev/gpsrobot_esp32','-p','enable_motors:=false','-p','manual_stand:=false'],project)
    start('ekf_local',['ros2','run','robot_localization','ekf_node','--ros-args','-r','__node:=gpsrobot_ekf_local','-p','frequency:=15.0','-p','sensor_timeout:=2.0','-p','two_d_mode:=true','-p','publish_tf:=true','-p','world_frame:=odom','-p','odom0:=/gpsrobot/real/wheel_odom','-p','odom0_config:=[false,false,false,false,false,false,true,false,false,false,false,true,false,false,false]','-r','/odometry/filtered:=/gpsrobot/localization/odometry'],project)
    wait_for(['/gpsrobot_serial_bridge','/gpsrobot_wheel_odom_real','/gpsrobot_ekf_local'])
    # ROS 2 CLI can print False rather than false. Require an exact Boolean
    # confirmation; retry only while the parameter service is starting.
    for param in ('enable_motors','manual_stand'):
        deadline=time.monotonic()+25
        result='No response'
        while True:
            alive()
            try:
                result=run(['ros2','param','get','/gpsrobot_serial_bridge',param],timeout=5).strip()
            except (sp.SubprocessError,OSError) as e:
                result=str(e)
            lines={line.strip().casefold() for line in result.splitlines()}
            if 'boolean value is: true' in lines:
                raise RuntimeError(f'Unsafe bridge parameter {param}=true; STOP')
            if 'boolean value is: false' in lines:
                print(f'SAFETY CONFIRMED: {param}=false',flush=True)
                break
            if time.monotonic()>=deadline:
                raise RuntimeError(f'Motor bridge is not confirmed disabled: {param}: {result!r}')
            time.sleep(1)
    # Addon prints the private WebRTC URL directly in this terminal.
    start('addon',['bash',str(addon/'start_s2_preview.sh')],addon,script=True,visible=True)
    wait_for(['/gpsrobot_s2_preview_addon','/gpsrobot_manual_mode_manager','/gpsrobot_webrtc_server'])
    print('ONE_LAUNCH: REQUIRED NODES DISCOVERED | PREVIEW ONLY | Ctrl+C to stop',flush=True)
    print('Logs:',logs,'and',ai/'logs/full_v1',flush=True)
    while True:
        alive();time.sleep(1)
except KeyboardInterrupt: pass
except Exception as e:
    print('ONE_LAUNCH ERROR:',e,flush=True); sys.exit(1)
finally:
    if children: cleanup()
PY
