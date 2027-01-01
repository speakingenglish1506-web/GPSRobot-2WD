"""Prepare separate adaptive simulation version from installed WGS84 baseline."""
from pathlib import Path
import ast, shutil
src=Path.home()/'gpsrobot_system_wgs84'; dst=Path.home()/'gpsrobot_system_adaptive'; here=Path(__file__).resolve().parent
names=['ekf_tf.py','pure_pursuit.py','android_position.py','actual_path.py','gpsrobot_all.launch.py','gpsrobot_local_wgs84.py']
files={n:(src/n).read_bytes() for n in names}
launch=files['gpsrobot_all.launch.py'].decode(); needle="script('pure_pursuit.py','screen')"
if launch.count(needle)!=1: raise SystemExit('Unexpected WGS84 launch layout; nothing modified')
files['gpsrobot_all.launch.py']=launch.replace(needle,"script('regulated_pp.py','screen')").encode()
files['baseline_pp.py']=files.pop('pure_pursuit.py')
for name in ['regulated_pp.py','path_geometry.py']:
    files[name]=(here/name).read_bytes()
for n,s in files.items():
    ast.parse(s,filename=n)
    if (dst/n).exists() and (dst/n).read_bytes()!=s: raise SystemExit(f'Conflicting file {dst/n}; not overwritten')
dst.mkdir(exist_ok=True)
for n,s in files.items():
    (dst/n).write_bytes(s)
print(f'ADAPTIVE READY: {dst}; baseline unchanged.')
