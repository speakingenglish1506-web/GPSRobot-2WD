#!/usr/bin/env python3
"""Install isolated GPSRobot 2WD launch entry point in the 2WD COPY only.

No remote services are accessed and no ROS commands are published by this installer.
It does not modify ~/.bashrc, original ROS workspace, Android app or Firebase data.
"""

from pathlib import Path
import shutil
import os
import sys

HOME = Path.home()
ROOT = HOME / 'GPSRobot_Versions' / 'GPSRobot_SIM_2WD_PLANET'
WS = ROOT / 'ackermann_ws'
NAV = ROOT / 'GPSRobot_Project/navigation/gpsrobot_rpp_v2_debug'
FIREBASE = ROOT / 'GPSRobot_Project/firebase'
ORIGINAL_FB = HOME / 'GPSRobot_Project/firebase'

LAUNCHER = r'''#!/usr/bin/env bash
# GPSRobot 2WD Planet only. Never edits the old simulation or ~/.bashrc.
set -euo pipefail
ROOT="$HOME/GPSRobot_Versions/GPSRobot_SIM_2WD_PLANET"
WS="$ROOT/ackermann_ws"
NAV="$ROOT/GPSRobot_Project/navigation/gpsrobot_rpp_v2_debug"
FB="$ROOT/GPSRobot_Project/firebase"
MODE="${1:-help}"

if [[ ! -d "$ROOT" || ! -f "$NAV/gpsrobot_all_2wd_planet.launch.py" ]]; then
  echo '[LOI] Khong tim thay launch 2WD trong ban sao' >&2
  exit 2
fi
if [[ ! -f "$WS/install/setup.bash" ]]; then
  echo '[LOI] Workspace 2WD chua build, thieu install/setup.bash' >&2
  exit 2
fi
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo '[LOI] ROS 2 Jazzy chua duoc cai dat' >&2
  exit 2
fi

# Scoped domain; does not alter the user's shell configuration.
export ROS_DOMAIN_ID=42
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"

GUARD="${BASH_SOURCE[0]}"
# Safeguard: inspect processes; do not kill, restart or change old processes.
check_processes() {
python3 - "$MODE" <<'PYGUARD'
import os, sys
mode=sys.argv[1]
old_launch=('gpsrobot_all.launch.py','start_gpsrobot.sh','gazebo_diff_sensors_ekf.launch.py')
old_bridge=('firebase_bridge.py','firebase_ros_commands.py','firebase_ros_stop.py','firebase_command_monitor.py')
root=os.path.join(os.path.expanduser('~'),'GPSRobot_Versions','GPSRobot_SIM_2WD_PLANET')
conflicts=[]
for entry in os.scandir('/proc'):
    if not entry.name.isdigit() or int(entry.name)==os.getpid():
        continue
    try:
        raw=open(f'{entry.path}/cmdline','rb').read().replace(b'\0',b' ')
        c=raw.decode('utf-8','replace')
    except (PermissionError, FileNotFoundError, ProcessLookupError, OSError):
        continue
    if not c.strip():
        continue
    # Ignore command previews; accept only dedicated launch / process argv.
    if any(x in c for x in old_launch) and 'gpsrobot_all_2wd_planet.launch.py' not in c:
        conflicts.append((entry.name,c[:160])); continue
    if mode in ('core','telemetry','commands') and any(x in c for x in old_bridge):
        belongs_2wd = root in c
        # The two DIFFERENT 2WD bridges may run together. A duplicate of the
        # same bridge, any old-system bridge, and monitor/stop scripts are unsafe.
        if (mode=='core' or not belongs_2wd
                or ('firebase_ros_stop.py' in c or 'firebase_command_monitor.py' in c)
                or (mode=='telemetry' and 'firebase_bridge.py' in c)
                or (mode=='commands' and 'firebase_ros_commands.py' in c)):
            conflicts.append((entry.name,c[:160])); continue
    if mode=='core' and 'gpsrobot_all_2wd_planet.launch.py' in c:
        conflicts.append((entry.name,c[:160])); continue
if conflicts:
    print('[DUNG] Phat hien phien ROS/Firebase co the xung dot:')
    for pid,c in conflicts[:12]: print(' PID',pid,':',c)
    print('Hay dong phien SIM/bridge cu bang Ctrl+C trong terminal cua no; KHONG kill tu dong.')
    sys.exit(3)
PYGUARD
}

check_pkg() {
  local prefix
  prefix="$(ros2 pkg prefix vehicle_description 2>/dev/null || true)"
  if [[ "$prefix" != "$WS/install/vehicle_description" && "$prefix" != "$WS/install" ]]; then
    echo "[LOI] ROS khong lay package tu workspace 2WD: $prefix" >&2
    exit 3
  fi
}

check_topic() {
  local topic="$1" label="$2" expected="$3" output count
  output="$(timeout 7 ros2 topic info "$topic" 2>&1 || true)"
  count="$(echo "$output" | sed -n "s/^${label}: \([0-9][0-9]*\).*/\1/p" | head -1)"
  if [[ "$count" != "$expected" ]]; then
    echo "[LOI] $topic -> $label = ${count:-khong_ro}, yeu cau $expected" >&2
    echo "$output" >&2
    exit 4
  fi
}

case "$MODE" in
  core)
    check_pkg
    check_processes
    exec 8>"$ROOT/.gpsrobot_2wd_core.lock"
    if ! flock -n 8; then
      echo '[LOI] Core 2WD dang duoc khoi dong o terminal khac' >&2
      exit 3
    fi
    echo '[CORE] GPSRobot 2WD ROS_DOMAIN_ID=42, KHONG Firebase'
    echo '[CORE] De ket thuc: Ctrl+C. Khong mo ban SIM cu dong thoi.'
    exec ros2 launch "$NAV/gpsrobot_all_2wd_planet.launch.py" rviz:=true
    ;;
  telemetry)
    check_pkg
    check_processes
    if [[ ! -f "$FB/firebase_bridge.py" ]]; then
      echo '[LOI] Thieu firebase_bridge.py trong ban sao' >&2; exit 2
    fi
    # The reused telemetry bridge reads this topic, not /sensors/gps/fix.
    out="$(timeout 7 ros2 topic info /gpsrobot/sim/fix 2>&1 || true)"
    count="$(echo "$out" | sed -n 's/^Publisher count: \([0-9][0-9]*\).*/\1/p' | head -1)"
    if [[ -z "$count" || "$count" -lt 1 ]]; then
      echo '[LOI] Chua co publisher /gpsrobot/sim/fix; bridge cu khong the gui GPS len Android.' >&2
      echo '[GOI Y] Gui ket qua ros2 topic info /gpsrobot/sim/fix va /gpsrobot/sensors/gps/fix' >&2
      exit 4
    fi
    exec 8>"$ROOT/.gpsrobot_2wd_telemetry.lock"
    if ! flock -n 8; then echo '[LOI] Telemetry da chay' >&2; exit 3; fi
    echo '[TELEMETRY] ROS 2WD -> Firebase. Dang nhap tren terminal, khong gui mat khau vao chat.'
    exec python3 "$FB/firebase_bridge.py"
    ;;
  commands)
    check_pkg
    check_processes
    [[ -f "$FB/firebase_ros_commands.py" ]] || { echo '[LOI] Thieu firebase_ros_commands.py' >&2; exit 2; }
    [[ -f "$FB/firebase_command_monitor.py" ]] || { echo '[LOI] Thieu firebase_command_monitor.py' >&2; exit 2; }
    check_topic /gpsrobot/nav/start 'Subscription count' 1
    check_topic /gpsrobot/nav/waypoints 'Subscription count' 1
    check_topic /gpsrobot/nav/status 'Publisher count' 1
    exec 8>"$ROOT/.gpsrobot_2wd_commands.lock"
    if ! flock -n 8; then echo '[LOI] Firebase commands da chay' >&2; exit 3; fi
    echo '[COMMANDS] Android -> Firebase -> ROS 2WD. START cho phep sau WAYPOINTS hop le.'
    echo '[COMMANDS] Lenh ton tai tren cloud se duoc bo qua khi ket noi lan dau.'
    exec python3 "$FB/firebase_ros_commands.py" --enable-start
    ;;
  stop)
    echo '[STOP] Gui dung vao DOMAN ROS 42 (SIM 2WD).'
    timeout 7 ros2 topic pub --once /gpsrobot/nav/start std_msgs/msg/Bool '{data: false}' || true
    timeout 7 ros2 topic pub --once /diff_drive_controller/cmd_vel geometry_msgs/msg/TwistStamped \
      '{header: {stamp: {sec: 0, nanosec: 0}}, twist: {linear: {x: 0.0}, angular: {z: 0.0}}}' || true
    ;;
  status)
    echo "Workspace: $WS"
    echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
    echo "vehicle_description: $(ros2 pkg prefix vehicle_description 2>/dev/null || true)"
    for t in /gpsrobot/nav/status /gpsrobot/nav/start /gpsrobot/nav/waypoints /gpsrobot/sim/fix /diff_drive_controller/cmd_vel; do
      echo "--- $t"
      timeout 5 ros2 topic info "$t" 2>&1 || true
    done
    ;;
  *)
    echo 'GPSRobot 2WD Planet — chi su dung ban sao'
    echo 'Dung: gpsrobot_2wd {core|telemetry|commands|status|stop}'
    echo '1. core: Gazebo, EKF, RPP V2, RViz (terminal 1)'
    echo '2. telemetry: ROS -> Firebase (terminal 2)'
    echo '3. commands: Firebase -> ROS START/WAYPOINTS/STOP (terminal 3)'
    echo '4. stop: gui lenh STOP vao domain 2WD'
    ;;
esac
'''

README = '''GPSROBOT SIM 2WD PLANET — CHAY QUA ANDROID/FIREBASE
====================================================

Ban sao: ~/GPSRobot_Versions/GPSRobot_SIM_2WD_PLANET
Lenh rieng: ~/GPSRobot_Versions/GPSRobot_SIM_2WD_PLANET/scripts/gpsrobot_2wd

CHUAN BI: dung old SIM, other Firebase bridges, Gazebo launch by Ctrl+C.
Khong thay doi lenh gpsrobot cu; khong thay doi ~/.bashrc.
Moi terminal tu source ROS Jazzy va workspace 2WD.
Tat ca lenh dung ROS_DOMAIN_ID=42, chi trong subprocess.

Terminal 1:
  "$HOME/GPSRobot_Versions/GPSRobot_SIM_2WD_PLANET/scripts/gpsrobot_2wd" core

Sau khi Gazebo+RPP V2 san sang, Terminal 2:
  "$HOME/GPSRobot_Versions/GPSRobot_SIM_2WD_PLANET/scripts/gpsrobot_2wd" telemetry

Sau khi telemetry ghi FIREBASE OK, Terminal 3:
  "$HOME/GPSRobot_Versions/GPSRobot_SIM_2WD_PLANET/scripts/gpsrobot_2wd" commands

Cac script Firebase se hoi API key, email, mat khau neu ban dang dung
phien ban script nhap bang terminal. TUYET DOI khong gui credentials vao chat.
Mo app Android da co, chon dich gan tren ban do, gui tuyen, nhan START.
Xem terminal commands: ROUTE_PROCESSED_SIM va RUNNING_CONFIRMED_SIM.
Xem /gpsrobot/nav/status: RUNNING -> ARRIVED; Android telemetry duoc cap nhat.

Khi can dung khan trong SIM 2WD (khong thay the E-STOP vat ly):
  "$HOME/GPSRobot_Versions/GPSRobot_SIM_2WD_PLANET/scripts/gpsrobot_2wd" stop

Ghi chu:
- Bridge telemetry cu doc /gpsrobot/sim/fix, KHONG doc truc tiep /gpsrobot/sensors/gps/fix.
- If publisher /gpsrobot/sim/fix missing, telemetry stops before Firebase login;
  we must check whether android_position.py publishes it before adapting.
- Firebase backend chung voi SIM cu; khong chay 2 bridges va 2 robots cung luc.
- 'GPSRobot SIM 2WD' da test theo odometry, chua kiem chung GPS thuc.
'''


def main():
    print('===== CAI DAT LENH KHOI DONG GPSROBOT 2WD =====')
    must = [
        WS / 'src/vehicle_description/urdf/vehicle_2wd_planet.urdf.xacro',
        WS / 'src/vehicle_description/config/controllers_2wd_planet.yaml',
        WS / 'install/setup.bash',
        NAV / 'gpsrobot_all_2wd_planet.launch.py',
        NAV / 'ekf_tf.py',
        NAV / 'regulated_pp_v2.py',
        NAV / 'android_position.py',
    ]
    missing = [str(p) for p in must if not p.is_file()]
    if missing:
        print('[LOI] Thieu file da duoc can de tiep tuc:')
        for p in missing: print(' ',p)
        return 2

    launcher_text = (NAV / 'gpsrobot_all_2wd_planet.launch.py').read_text(encoding='utf-8')
    if 'gazebo_2wd_planet.launch.py' not in launcher_text:
        print('[LOI] Launch 2WD chua tro toi Gazebo model moi; khong tao lenh.')
        return 2

    # Validate all artifacts and required bridge sources BEFORE any writes.
    bridge_sources = []
    for name in ('firebase_bridge.py', 'firebase_ros_commands.py', 'firebase_command_monitor.py'):
        dst = FIREBASE / name
        if dst.is_file():
            print('[OK] Bridge da co trong ban sao:',name)
        else:
            src = ORIGINAL_FB / name
            if not src.is_file():
                print('[LOI] Thieu bridge ca o SIM 2WD va ban goc:', name)
                return 2
            bridge_sources.append((src, dst))

    scripts = ROOT / 'scripts'
    artifacts = [
        (scripts / 'gpsrobot_2wd', LAUNCHER),
        (scripts / 'HUONG_DAN_FIREBASE_2WD.txt', README),
    ]
    for dst, data in artifacts:
        if dst.exists() and dst.read_text(encoding='utf-8') != data:
            print('[DUNG] File trung ten nhung noi dung khac, KHONG GHI DE:',dst)
            return 3

    FIREBASE.mkdir(parents=True, exist_ok=True)
    for src, dst in bridge_sources:
        shutil.copy2(src, dst)
        print('[SAO CHEP CHI MA NGUON]',src,'->',dst)
    scripts.mkdir(parents=True, exist_ok=True)
    for dst, data in artifacts:
        if dst.exists():
            print('[OK] Da co noi dung dung:',dst)
        else:
            dst.write_text(data,encoding='utf-8')
            print('[TAO]',dst)
    os.chmod(scripts / 'gpsrobot_2wd', 0o755)
    print('\n[OK] TAO LENH THANH CONG, KHONG SUA BAN CU, KHONG TRUY CAP FIREBASE')
    print('[OK] Da co cac thanh phan khoi dong cho ban 2WD')
    return 0




ONE_CLICK = r"""#!/usr/bin/env python3
# One-command launcher. Launch each interactive process in its own GNOME tab.
# Does not alter the original SIM, Firebase database or bashrc.
import os
import subprocess
import shutil
import sys
from pathlib import Path

root = Path.home() / 'GPSRobot_Versions/GPSRobot_SIM_2WD_PLANET'
launcher = root / 'scripts/gpsrobot_2wd'
if not launcher.is_file():
    print('[LOI] Chua co bo khoi dong GPSRobot 2WD: ' + str(launcher))
    sys.exit(2)
if shutil.which('gnome-terminal') is None:
    print('[LOI] Khong tim thay gnome-terminal. Can mo bang terminal tren Ubuntu GNOME.')
    sys.exit(2)

# Don't start more than one simulation or any running legacy bridge.
conflicts = []
for entry in os.scandir('/proc'):
    if not entry.name.isdigit() or int(entry.name) == os.getpid():
        continue
    try:
        argv = Path(entry.path, 'cmdline').read_bytes().split(b'\x00')
        parts = [x.decode('utf-8','replace') for x in argv if x]
    except (OSError, PermissionError):
        continue
    if not parts:
        continue
    command = ' '.join(parts)
    exe = Path(parts[0]).name
    # Match *actual argv file names*, not text embedded in a parent shell
    # command (which may mention filenames in a pasted installer script).
    targets = {'gpsrobot_all.launch.py', 'start_gpsrobot.sh',
               'firebase_bridge.py', 'firebase_ros_commands.py',
               'firebase_command_monitor.py', 'gpsrobot_all_2wd_planet.launch.py'}
    if exe.startswith('python') or exe in ('ros2', 'bash', 'sh'):
        if any(Path(arg).name in targets for arg in parts[1:6]):
            conflicts.append(f'PID {entry.name}: {command[:130]}')
if conflicts:
    print('[DUNG] Co phien GPSRobot/Firebase dang chay, khong khoi dong chong len:')
    print('\n'.join(conflicts[:8]))
    print('Dung phien truoc bang Ctrl+C roi chay lai.')
    sys.exit(3)

# Each tab is interactive: Firebase login can safely use input/getpass.
# Opening one gnome-terminal window is one user command, NOT one ROS process.
quoted = '"' + str(launcher).replace('"', '\\"') + '"'
init = f'source /opt/ros/jazzy/setup.bash; source "{root}/ackermann_ws/install/setup.bash"; export ROS_DOMAIN_ID=42; '

def tab_script(mode):
    if mode == 'core':
        cmd = f'{quoted} core'
    elif mode == 'telemetry':
        cmd = (
            init + 'echo "[2WD] Cho topic /gpsrobot/sim/fix cua mo phong..."; '
            'ready=0; for i in $(seq 1 30); do '
            'if ros2 topic info /gpsrobot/sim/fix 2>/dev/null | grep -Eq "Publisher count: [1-9]"; then ready=1; break; fi; '
            'sleep 2; done; '
            'if [ "$ready" -eq 1 ]; then ' + quoted + ' telemetry; '
            'else echo "[CHUA SAN SANG] Khong co /gpsrobot/sim/fix; KHONG ket noi Firebase."; fi'
        )
    else:
        cmd = (
            init + 'echo "[2WD] Cho RPP V2 san sang..."; '
            'ready=0; for i in $(seq 1 30); do '
            'if ros2 topic info /gpsrobot/nav/start 2>/dev/null | grep -Eq "Subscription count: [1-9]" '
            '&& ros2 topic info /gpsrobot/nav/waypoints 2>/dev/null | grep -Eq "Subscription count: [1-9]"; then ready=1; break; fi; '
            'sleep 2; done; '
            'if [ "$ready" -eq 1 ]; then ' + quoted + ' commands; '
            'else echo "[CHUA SAN SANG] RPP V2 chua nhan START/WAYPOINTS."; fi'
        )
    # Keep pane open for inspection if it exits, with the error/status visible.
    return cmd + '; code=$?; echo; echo "[2WD] ' + mode + ' ket thuc; ma: $code"; exec bash'

windows = [('2WD Gazebo RPP', 'core'),
           ('2WD Firebase Telemetry', 'telemetry'),
           ('2WD Android Commands', 'commands')]
print('[2WD] Tu dong mo 3 terminal cho cac thanh phan; ban chi can go MOT lenh')
print('[2WD] Neu Firebase hoi dang nhap, nhap tai terminal. Khong gui mat khau vao chat.')
for title, mode in windows:
    try:
        subprocess.Popen(['gnome-terminal', f'--title={title}', '--', 'bash', '-lc', tab_script(mode)])
    except OSError as exc:
        print(f'[LOI] Khong mo duoc terminal {title}: {exc}')
        sys.exit(2)
print('[2WD] Da gui yeu cau mo terminal. Kiem tra tung terminal de xac nhan ket noi.')

"""


def one_click_main():
    # Install original isolated launcher; its already-existing files are not overwritten.
    code = main()
    if code:
        return code
    dst = ROOT / 'scripts/gpsrobot_2wd_auto'
    if dst.exists() and dst.read_text(encoding='utf-8') != ONE_CLICK:
        print('[DUNG] Da ton tai lenh 1-click khac noi dung, khong ghi de:', dst)
        return 3
    if not dst.exists():
        dst.write_text(ONE_CLICK, encoding='utf-8')
        print('[TAO] Lenh 1-click:', dst)
    os.chmod(dst, 0o755)
    print('\n[OK] Tu nay chi can go MỘT LENH:')
    print('  ' + str(dst))
    print('[LUU Y] 3 cua so tu mo, de dang nhap va giam sat rieng tung thanh phan.')
    import subprocess
    return subprocess.call([sys.executable, str(dst)])


# Expose a new bare `gpsrobot_2wd` command without editing the legacy `gpsrobot`.
import argparse
import subprocess

GLOBAL_WRAPPER = '''#!/usr/bin/env bash
set -euo pipefail
exec "$HOME/GPSRobot_Versions/GPSRobot_SIM_2WD_PLANET/scripts/gpsrobot_2wd_auto" "$@"
'''


def simple_main():
    parser = argparse.ArgumentParser(description='Install/start isolated GPSRobot 2WD with one command')
    parser.add_argument('--install-only', action='store_true', help='Create launchers without running Gazebo')
    args = parser.parse_args()

    code = main()
    if code:
        return code
    scripts = ROOT / 'scripts'
    auto = scripts / 'gpsrobot_2wd_auto'
    if auto.exists() and auto.read_text(encoding='utf-8') != ONE_CLICK:
        print('[DUNG] Script auto da co noi dung khac, khong ghi de:', auto)
        return 3
    if not auto.exists():
        auto.write_text(ONE_CLICK, encoding='utf-8')
        print('[TAO] Auto launcher:', auto)
    os.chmod(auto, 0o755)

    binary = HOME / '.local/bin/gpsrobot_2wd'
    if binary.exists() and binary.read_text(encoding='utf-8') != GLOBAL_WRAPPER:
        print('[DUNG] Lenh gpsrobot_2wd da co noi dung khac; khong ghi de:', binary)
        return 3
    binary.parent.mkdir(parents=True, exist_ok=True)
    if not binary.exists():
        binary.write_text(GLOBAL_WRAPPER, encoding='utf-8')
        print('[TAO] Lenh:', binary)
    os.chmod(binary, 0o755)

    # The default Ubuntu ~/.bashrc sources ~/.bash_aliases when present.
    aliases = HOME / '.bash_aliases'
    alias_line = "alias gpsrobot_2wd='" + str(binary) + "'"
    if aliases.is_file():
        body = aliases.read_text(encoding='utf-8')
        old = [line for line in body.splitlines()
               if line.strip().startswith(('alias gpsrobot_2wd=', 'gpsrobot_2wd()'))]
        if old and old != [alias_line]:
            print('[CANH BAO] Da co alias gpsrobot_2wd khac; khong ghi de.')
        elif alias_line not in body.splitlines():
            with aliases.open('a', encoding='utf-8') as stream:
                stream.write(('\n' if body and not body.endswith('\n') else '') + alias_line + '\n')
            print('[TAO] Alias gpsrobot_2wd trong ~/.bash_aliases')
    else:
        aliases.write_text(alias_line + '\n', encoding='utf-8')
        print('[TAO] ~/.bash_aliases')

    print('\n[OK] Da tao lenh doc lap. Tu TERMINAL MO MOI: gpsrobot_2wd')
    print('Truoc khi chay, dong SIM/Gazebo va bridge cu de tranh xung dot Firebase.')
    if args.install_only:
        return 0
    return subprocess.call([sys.executable, str(auto)])


if __name__ == '__main__':
    sys.exit(simple_main())
