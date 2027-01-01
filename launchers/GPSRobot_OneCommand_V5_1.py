#!/usr/bin/env python3
"""Launch installed GPSRobot MAP START V5 at stage 4 without repeated prompts.
Default: MANUAL only. --verified-trial is an explicit operator attestation,
not a sensor check; all original runtime interlocks remain in effect.
"""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

OLD = '''export GPSROBOT_TRIAL_ATTESTED=0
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
'''
NEW = '''export GPSROBOT_TRIAL_ATTESTED=0
case "${2:-}" in
    --verified-trial)
        export GPSROBOT_TRIAL_ATTESTED=1
        echo 'Operator attested all five actual trial conditions. AUTO runtime interlocks remain active.';;
    '') echo 'MANUAL only: AUTO trial locked.';;
    *) echo 'Unknown option'; exit 2;;
esac
echo 'S2 INTEGRATED | stage 4 | motor power OFF at startup | supervised operation.'
'''

def transform(source):
    if '# MAP_START_V5: use dedicated route receiver exclusively.' not in source or "str(here/'start_full_integrated.sh'),'preview-route'" not in source:
        raise ValueError('MAP START V5 launcher not installed; original left unchanged.')
    if source.count(OLD) != 1:
        raise ValueError('Unexpected launcher version; original left unchanged.')
    return source.replace(OLD, NEW, 1)


# Only the synthetic test fixture is changed, not runtime route validation.
OLD_TEST = "assert validated(dict(mode='PREVIEW_ONLY',active=True,updated_at=100000,waypoints=[18,105,18.1,105.1]),100)\nassert not validated(dict(mode='PREVIEW_ONLY',active=True,updated_at=100000,waypoints=[18,105,18.1,105.1]),2000)\nprint('PASS preview route validity and expiry')"
NEW_TEST = "# MAP_START_V5_TEST_FIX: fixture matches V5 route receiver contract.\nroute_id = '0123456789abcdef0123456789abcdef'\nroute = dict(mode='PREVIEW_ONLY', active=True, updated_at=100000,\n             route_id=route_id, waypoints=[18,105,18.1,105.1])\nassert validated(route,100) == (route_id,[18.,105.,18.1,105.1])\nassert validated(route,219) is not None\nassert validated(route,221) is None\nassert validated(route,2000) is None\nassert validated(route,97) is None\nassert validated({k:v for k,v in route.items() if k!='route_id'},100) is None\nassert validated(dict(route,route_id='bad'),100) is None\nassert validated(dict(route,active=False),100) is None\nassert validated(dict(route,waypoints=[91,105,18.1,105.1]),100) is None\nassert validated(dict(route,waypoints=[18,105,18.1]),100) is None\nprint('PASS MAP START V5 route ID, coordinates, validity and expiry')"

def updated_test(source):
    if source.count(NEW_TEST)==1 and OLD_TEST not in source:
        return source
    if source.count(OLD_TEST)!=1 or 'MAP_START_V5_TEST_FIX' in source:
        raise ValueError('Unexpected test_core.py version; no change made.')
    return source.replace(OLD_TEST,NEW_TEST,1)

def repair_test(directory):
    import shutil, datetime
    full=directory.parent/'GPSRobot_FULL_INTEGRATION_V1'
    target=full/'test_core.py'
    receiver=(full/'preview_route.py').read_text()
    if 'from route_binding import valid_id # MAP_START_V5' not in receiver or "return (d['route_id'],[float(x) for x in a])" not in receiver or '-2<=now-ts/1000<=120' not in receiver:
        raise ValueError('Expected MAP START V5 route receiver not found; no change made.')
    if not (full/'route_binding.py').is_file():
        raise ValueError('Missing V5 route_binding.py; no change made.')
    source=target.read_text(); content=updated_test(source)
    compile(content,str(target),'exec')
    py=Path.home()/'GPSRobot_AI/.venv-road/bin/python'
    # Run real full self-test on the candidate fixture using installed modules.
    fd,temp=tempfile.mkstemp(prefix='.test_core_v5_',suffix='.py',dir=full)
    try:
        with os.fdopen(fd,'w') as f:f.write(content)
        subprocess.run([str(py),temp],cwd=full,check=True)
        if source!=content:
            backup=target.with_name('test_core.py.before_v5_fix_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
            shutil.copy2(target,backup)
            shutil.copymode(target,temp)
            os.replace(temp,target)
            print('Backup:',backup,flush=True)
        print('MAP START V5 SELF-TEST FIX OK',flush=True)
    finally:
        if os.path.exists(temp):os.unlink(temp)

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--verified-trial', action='store_true', help='Use ONLY after physically verifying all five trial conditions; otherwise omit.')
    args = parser.parse_args()
    directory = Path(subprocess.check_output(['xdg-user-dir','DOWNLOAD'],text=True).strip())/'GPSRobot_Integrated_S2_V2'
    original = directory/'start_integrated_live.sh'
    content = transform(original.read_text())
    repair_test(directory)
    # Keep original launcher intact. The derivative must be beside it for HERE resolution.
    target = directory/'start_one_command.sh'
    fd, temp = tempfile.mkstemp(prefix='.one_command_',suffix='.sh',dir=directory)
    try:
        with os.fdopen(fd,'w') as f: f.write(content)
        subprocess.run(['bash','-n',temp],check=True)
        os.replace(temp,target)
    finally:
        if os.path.exists(temp): os.unlink(temp)
    print('GPSRobot ONE COMMAND V5.1 | MANUAL stage 4',flush=True)
    cmd = ['bash',str(target),'4']
    if args.verified_trial: cmd.append('--verified-trial')
    os.execvp('bash',cmd)

if __name__ == '__main__':
    try: main()
    except (OSError,ValueError,subprocess.SubprocessError) as e:
        raise SystemExit('ONE COMMAND STOP: '+str(e))
