#!/usr/bin/env bash
# Integrated MANUAL S2 live / AUTO diagnostic only.
set -e
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=77 GPSROBOT_SPEED_STAGE="${1:-4}"
case "$GPSROBOT_SPEED_STAGE" in 1|2|3|4) ;; *) echo "Stage must be 1..4"; exit 2;; esac
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GPSROBOT_MANUAL_GROUND=0 GPSROBOT_MANUAL_GROUND_LIVE=0 GPSROBOT_MANUAL_INTEGRATION=0 GPSROBOT_MANUAL_STAND_TEST=0 GPSROBOT_BENCH_MOTORS=0 GPSROBOT_HEADING_STAND_TEST=0
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export GPSROBOT_TRIAL_ATTESTED=0
if [[ "${2:-}" == --trial ]]; then
    echo 'AUTO TRIAL: confirm only AFTER checking actual conditions, not to bypass a blocker.'
    echo '1. Camera mounted firmly; forward direction matches vehicle. 2. Absolute heading independently checked.'
    echo '3. Physical motor power cutoff tested; supervisor next to robot. 4. Closed course, no people/traffic.'
    echo '5. Clear corridor wide enough for robot; pixel control does not measure width or distance.'
    read -r -p 'All five verified? Type VERIFIED_TRIAL (otherwise keep AUTO locked): ' trial
    [[ "$trial" == VERIFIED_TRIAL ]] || exit 1
    export GPSROBOT_TRIAL_ATTESTED=1
elif [[ -n "${2:-}" ]]; then echo 'Unknown option';exit 2;fi
echo "S2 INTEGRATED. Motor power OFF for startup; local physical cutoff. AUTO requires trial authorization."
read -r -p "Type MANUAL to start supervised integrated system: " answer
[[ "$answer" == MANUAL ]] || exit 1
exec /usr/bin/python3 -u - "$HERE" <<'PY'
import os, sys, subprocess as sp, time, signal, socket, fcntl, stat
from pathlib import Path
here=Path(sys.argv[1]); home=Path.home(); project=home/'GPSRobot_Project'; ai=home/'GPSRobot_AI'
download=Path(sp.check_output(['xdg-user-dir','DOWNLOAD'],text=True).strip())
full=download/'GPSRobot_FULL_INTEGRATION_V1'; addon=download/'GPSRobot_S2_Addon_V1'; old=download/'GPSRobot_Android_Navigation_V3'
logs=ai/'logs'/'one_launch_integrated_s2'; logs.mkdir(parents=True,exist_ok=True)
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
    print('\nSTOP all processes. Cut motor power.',flush=True)
    for label,p,script in sorted(children,key=lambda item: item[0]!='serial'):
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
    print('Stopped. Keep motor power OFF.',flush=True)
def stop(signum,frame): raise KeyboardInterrupt
signal.signal(signal.SIGTERM,stop)
try:
    print('GPSRobot ONE LAUNCH | MANUAL LIVE | AUTO INTERLOCKED | motor power OFF at startup',flush=True)
    files=[full/'start_full.sh',old/'run_preview_v3.py',here/'live_manager.py',here/'start_sensors.py',project/'vision/gpsrobot_webrtc_server_speed_s2.py',project/'.venv_webrtc/bin/python',project/'sensors/gpsrobot_wheel_odom_real.py',home/'GPSRobot_ESP32/ros2_bridge/gpsrobot_serial_bridge_speed_s2.py']
    for f in files:
        if not f.is_file(): raise RuntimeError(f'Missing: {f}')
    import hashlib
    if 'LOCAL_PIXEL_PREVIEW' not in (here/'auto_guard.py').read_text():raise RuntimeError('Install GPSRobot_Pixel_Trial_Patch.py first')
    for name,digest in {'GPSRobot_ESP32/ros2_bridge/gpsrobot_serial_bridge_speed_s2.py': 'c5672ac85f9935ce5b97422a04e923ed247dcd8df9fd1973db920e0b2022787c', 'GPSRobot_Project/vision/gpsrobot_webrtc_server_speed_s2.py': 'd523aaca254180052acf3dfac793d2fadc266afbdc2498399801a0c31640b8ec', 'GPSRobot_AI/perception_preview_v1.py': '65b98a74e7e4f5ef929ef6d8b144a16d99c6bfd9d1c27f5fd78886796fcfb86a'}.items():
        p=home/name
        if not p.is_file() or hashlib.sha256(p.read_bytes()).hexdigest()!=digest:
            raise RuntimeError('Unexpected source; do not run LIVE: '+str(p))
    existing=[n for n in nodes() if n.startswith('/gpsrobot') or n=='/rviz']
    if existing: raise RuntimeError('Stop old ROS launchers first: '+', '.join(sorted(existing)))
    devs=[Path('/dev/gpsrobot_'+n) for n in ('gps','imu','esp32','camera')]
    for d in devs:
        if not d.exists() or not stat.S_ISCHR(d.stat().st_mode): raise RuntimeError('Device missing: '+str(d))
    if len({d.resolve() for d in devs})!=len(devs): raise RuntimeError('Device aliases overlap')
    sp.run(['/usr/bin/python3',str(here/'test_logic.py')],check=True)
    sp.run(['/usr/bin/python3',str(here/'test_mode_lease.py')],check=True)
    ports=http_ports()
    if ports==[False,False]:
        # Keep the original sensor launcher separate so the full launcher reuses it.
        start('sensors',['/usr/bin/python3','-u',str(here/'start_sensors.py')],here)
        deadline=time.monotonic()+45
        while http_ports()!=[True,True]:
            alive()
            if time.monotonic()>deadline: raise RuntimeError('GPS/IMU HTTP startup timeout; see sensors.log')
            time.sleep(1)
    elif ports==[True,True]: raise RuntimeError('Stop existing sensor launcher first; LIVE requires own status publisher')
    else: raise RuntimeError('Only one sensor HTTP port is available; stop old sensor launcher first')
    start('full',['bash',str(here/'start_full_integrated.sh'),os.environ.get('GPSROBOT_ROUTE_MODE','normal-route')],here,script=True)
    wait_for(['/gpsrobot_perception_preview','/gpsrobot_full_local_preview','/gpsrobot_ekf_global_preview','/gpsrobot_v4_v2_http_bridge'],120)
    start('wheel',['/usr/bin/python3','-u',str(project/'sensors/gpsrobot_wheel_odom_real.py')],project)
    start('serial',['/usr/bin/python3','-u',str(here/'serial_bridge.py'),'--ros-args','-p','port:=/dev/gpsrobot_esp32','-p','enable_motors:=true','-p','manual_stand:=true'],project)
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
            if 'boolean value is: false' in lines:
                raise RuntimeError(f'Bridge parameter {param}=false; LIVE not ready')
            if 'boolean value is: true' in lines:
                print(f'GUARDED MANUAL BRIDGE: {param}=true',flush=True)
                break
            if time.monotonic()>=deadline:
                raise RuntimeError(f'Motor bridge is not confirmed guarded: {param}: {result!r}')
            time.sleep(1)
    deadline=time.monotonic()+10
    while time.monotonic()<deadline:
        alive()
        txt=(logs/'serial.log').read_text(errors='replace')
        if any(f in txt for f in ('PONG GPSROBOT_MANUAL_SPEED_S2','PONG GPSROBOT_S2_DUAL_V2')) and 'STATE,mode=0,' in txt:break
        time.sleep(.2)
    else:raise RuntimeError('S2 firmware or idle state not confirmed')
    # WebRTC prints the private URL directly in this terminal.
    start('manager',['/usr/bin/python3','-u',str(here/'live_manager_v3.py')],here,visible=True)
    wait_for(['/gpsrobot_manual_mode_manager'])
    start('video',['env','GPSROBOT_MANUAL_GROUND=1','GPSROBOT_MANUAL_GROUND_LIVE=1',str(project/'.venv_webrtc/bin/python'),'-u',str(here/'webrtc_integrated_v3.py')],project,visible=True)
    wait_for(['/gpsrobot_manual_mode_manager','/gpsrobot_webrtc_server'])
    print('ONE_LAUNCH: INTEGRATED V3 NODES DISCOVERED | AUTO/MANUAL via camera page | Ctrl+C to stop',flush=True)
    print('Logs:',logs,'and',ai/'logs/full_v1',flush=True)
    while True:
        alive();time.sleep(1)
except KeyboardInterrupt: pass
except Exception as e:
    print('ONE_LAUNCH ERROR:',e,flush=True); sys.exit(1)
finally:
    if children: cleanup()
PY
