#!/usr/bin/env bash
# Separate WGS84 simulation version; reuse the already-built sensor model.
set -e
MODE=${1:-}
case "$MODE" in ''|--rviz|--prepare-only) ;; *) echo 'Usage: bash gpsrobot_start_wgs84.sh [--rviz|--prepare-only]' >&2; exit 2;; esac
python3 - <<'PY'
from pathlib import Path
import ast, math
home=Path.home(); old=home/'gpsrobot_system'; new=home/'gpsrobot_system_wgs84'
names=['ekf_tf.py','pure_pursuit.py','android_position.py','actual_path.py','gpsrobot_all.launch.py']
files={n:(old/n).read_text() for n in names}
module='''"""Local 2-D WGS84 metric approximation for the existing ENU simulation origin.
First-order tangent-plane scales; not a global geodetic projection.
"""
import math
LAT0, LON0 = 18.758828, 105.693563
A = 6378137.0
F = 1 / 298.257223563
E2 = F * (2 - F)
PHI0 = math.radians(LAT0)
D = 1 - E2 * math.sin(PHI0)**2
EAST = A / math.sqrt(D) * math.cos(PHI0)
NORTH = A * (1 - E2) / D**1.5

def gps_xy(lat, lon):
    return math.radians(lon-LON0)*EAST, math.radians(lat-LAT0)*NORTH

def xy_to_gps(x, y):
    return LAT0 + math.degrees(y/NORTH), LON0 + math.degrees(x/EAST)
'''
def replace_func(src,name,body):
    tree=ast.parse(src); matches=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name==name]
    if len(matches)!=1: raise SystemExit(f'Unexpected function {name}; no files changed')
    n=matches[0]; lines=src.splitlines(keepends=True)
    return ''.join(lines[:n.lineno-1])+body+'\n'+''.join(lines[n.end_lineno:])
for name,fn in [('ekf_tf.py','gps_xy'),('pure_pursuit.py','gps_xy'),('android_position.py','xy_to_gps')]:
    args='lat, lon' if fn=='gps_xy' else 'x, y'
    files[name]=replace_func(files[name],fn,f'def {fn}({args}):\n    return wgs84_{fn}({args})')
    # Preserve module docstring and future imports (none in current version).
    if files[name].count('import math\n')!=1: raise SystemExit(f'Unexpected imports in {name}')
    files[name]=files[name].replace('import math\n',f'import math\nfrom gpsrobot_local_wgs84 import {fn} as wgs84_{fn}\n',1)
    if '18.758828' not in files[name] or '105.693563' not in files[name]: raise SystemExit(f'Origin differs in {name}')
if 'publish_tf: true' not in files['ekf_tf.py']: raise SystemExit('EKF TF configuration is not the expected version')
files['gpsrobot_local_wgs84.py']=module
# Keep the same ROS topics, model, control constants and launch logic.
for n,s in files.items(): ast.parse(s,filename=n)
ns={}; exec(compile(module,'local_wgs84','exec'),ns)
x,y=ns['gps_xy'](18.7597063184516,105.69388772007605)
assert math.hypot(x-34.2392,y-97.2204)<0.002
for X,Y in [(0,0),(100,100),(-234,987),(34.2392,97.2204)]:
    lat,lon=ns['xy_to_gps'](X,Y); xx,yy=ns['gps_xy'](lat,lon)
    assert math.hypot(xx-X,yy-Y)<1e-6
for n,s in files.items():
    p=new/n
    if p.exists() and p.read_text()!=s: raise SystemExit(f'Existing file differs: {p}; not overwriting')
new.mkdir(parents=True,exist_ok=True)
for n,s in files.items():
    p=new/n
    if not p.exists(): p.write_text(s)
print(f'WGS84 READY: {new}; old version unchanged. Sample x={x:.6f}, y={y:.6f}',flush=True)
PY
if [[ "$MODE" == --prepare-only ]]; then exit 0; fi
source /opt/ros/jazzy/setup.bash
source "$HOME/ackermann_ws/install/setup.bash"
export GZ_IP=127.0.0.1
RVIZ=false
if [[ "$MODE" == --rviz ]]; then RVIZ=true; fi
printf '\nGPSRobot WGS84: Ctrl+C to stop. RViz=%s\n' "$RVIZ"
exec ros2 launch "$HOME/gpsrobot_system_wgs84/gpsrobot_all.launch.py" rviz:="$RVIZ"
