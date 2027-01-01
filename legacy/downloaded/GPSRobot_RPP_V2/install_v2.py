"""Copy the working WGS84 stack to a separate simulation-only V2 directory."""
import argparse, ast, json, math, subprocess
from pathlib import Path
import yaml

ap=argparse.ArgumentParser(); ap.add_argument('--speed',type=float,required=True); a=ap.parse_args()
here=Path(__file__).resolve().parent; src=Path.home()/'gpsrobot_system_wgs84'; dst=Path.home()/'gpsrobot_system_rpp_v2'
cfg=yaml.safe_load((here/'navigation_params.yaml').read_text())
keys='max_linear_velocity max_angular_velocity max_acceleration max_deceleration max_lateral_acceleration max_angular_acceleration max_wheel_velocity wheel_separation lookahead_min lookahead_max lookahead_time preview_distance brake_margin_factor goal_tolerance corner_tolerance stopped_linear stopped_angular settle_time'.split()
if not isinstance(cfg,dict) or set(cfg)!=set(keys) or any(type(cfg[k]) not in (int,float) or not math.isfinite(cfg[k]) or cfg[k]<=0 for k in keys): raise SystemExit('Invalid navigation_params.yaml; nothing changed.')
if not(0<a.speed<=cfg['max_linear_velocity']<=1.5 and cfg['lookahead_min']<=cfg['lookahead_max'] and cfg['max_wheel_velocity']>=a.speed and cfg['brake_margin_factor']<=1): raise SystemExit('Invalid requested speed or limits; no motion.')
# Do not launch a second stack while any known navigation controller/launch remains alive.
for line in subprocess.check_output(['ps','-eo','args'],text=True).splitlines():
    for word in line.split():
        if word.startswith(str(Path.home())+'/gpsrobot_system') and (word.endswith('/gpsrobot_all.launch.py') or word.endswith('/pure_pursuit.py') or word.endswith('/regulated_pp.py') or word.endswith('/regulated_pp_v2.py')):
            raise SystemExit(f'Existing stack is still running: {word}. Stop it with Ctrl+C before launching V2.')
files={n:(src/n).read_bytes() for n in ['ekf_tf.py','pure_pursuit.py','android_position.py','actual_path.py','gpsrobot_all.launch.py','gpsrobot_local_wgs84.py']}
launch=files['gpsrobot_all.launch.py'].decode(); needle="script('pure_pursuit.py','screen')"
if launch.count(needle)!=1: raise SystemExit('Unexpected WGS84 launch layout; not modified.')
files['gpsrobot_all.launch.py']=launch.replace(needle,"script('regulated_pp_v2.py','screen')").encode()
files['baseline_pp.py']=files.pop('pure_pursuit.py')
for n in ['regulated_pp_v2.py','path_geometry.py','speed_plan.py']: files[n]=(here/n).read_bytes()
for n,s in files.items():
    ast.parse(s,filename=n)
    if (dst/n).exists() and (dst/n).read_bytes()!=s: raise SystemExit(f'Conflicting source file {dst/n}; not overwritten.')
dst.mkdir(exist_ok=True)
for n,s in files.items(): (dst/n).write_bytes(s)
cfg['configured_max_linear_velocity']=cfg['max_linear_velocity']; cfg['max_linear_velocity']=a.speed
# Config only is intentionally replaceable when launching another test.
tmp=dst/'runtime_params.tmp'; tmp.write_text(json.dumps(cfg,indent=2)+'\n'); tmp.replace(dst/'runtime_params.json')
print(f'RPP V2 CONFIG READY: test cap={a.speed:.2f} m/s, configured ceiling={cfg["configured_max_linear_velocity"]:.2f} m/s; previous versions unchanged.',flush=True)
