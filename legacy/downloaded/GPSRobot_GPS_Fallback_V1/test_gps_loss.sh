#!/usr/bin/env bash
set -euo pipefail
# ROS setup scripts may use unset variables.
set +u
source /opt/ros/jazzy/setup.bash
set -u
export ROS_DOMAIN_ID=77
N=/gpsrobot_s2_preview_addon
for p in enable_motors manual_stand; do
  timeout 8s ros2 param get /gpsrobot_serial_bridge "$p" | grep -Eiq '^Boolean value is: false$' || { echo 'STOP: motor bridge not confirmed disabled'; exit 1; }
done
setparam(){ timeout 8s ros2 param set "$N" "$1" "$2" | grep -qi 'Set parameter successful'; }
cleanup(){ set +e; setparam mode STOP; setparam simulate_gps_loss false; }
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
status(){ /usr/bin/python3 - "$1" <<'PY'
import json,time,sys
from pathlib import Path
p=Path.home()/'GPSRobot_AI/gps_fallback_preview.json'
expected=sys.argv[1]; end=time.monotonic()+5
while time.monotonic()<end:
    try:
        d=json.loads(p.read_text())
        assert 0<=time.monotonic()-d['monotonic']<.8 and d['motor_enabled'] is False and d['preview_only'] is True
        if expected=='check':
            print('GPS:',d['gps_reason'],'stable:',d['gps_stable']);sys.exit(0 if d['gps_stable'] else 2)
        if expected=='AUTO': assert d['mode']=='AUTO' and d['gps_ok'] is True
        if expected=='FALLBACK': assert d['mode']=='MANUAL' and d['fallback_latched'] is True and d['preview_v']==d['preview_w']==0 and d['gps_reason']=='SIMULATED_GPS_LOSS'
        if expected=='LATCHED': assert d['mode']=='MANUAL' and d['fallback_latched'] is True
        print('PASS',expected,d['reason']);sys.exit(0)
    except (OSError,ValueError,TypeError,KeyError,AssertionError):time.sleep(.1)
sys.exit('FAIL: status '+expected)
PY
}
setparam mode STOP
setparam simulate_gps_loss false
sleep 3
if status check; then
  setparam mode AUTO
  status AUTO
else
  echo 'GPS not stable: testing refusal/fallback only, not active AUTO -> MANUAL.'
fi
setparam simulate_gps_loss true
setparam mode AUTO
status FALLBACK
setparam simulate_gps_loss false
sleep 3
status LATCHED
echo 'PASS no automatic AUTO restart. Test ends in STOP.'
