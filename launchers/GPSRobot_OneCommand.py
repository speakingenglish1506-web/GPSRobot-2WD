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

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--verified-trial', action='store_true', help='Use ONLY after physically verifying all five trial conditions; otherwise omit.')
    args = parser.parse_args()
    directory = Path(subprocess.check_output(['xdg-user-dir','DOWNLOAD'],text=True).strip())/'GPSRobot_Integrated_S2_V2'
    original = directory/'start_integrated_live.sh'
    content = transform(original.read_text())
    # Keep original launcher intact. The derivative must be beside it for HERE resolution.
    target = directory/'start_one_command.sh'
    fd, temp = tempfile.mkstemp(prefix='.one_command_',suffix='.sh',dir=directory)
    try:
        with os.fdopen(fd,'w') as f: f.write(content)
        subprocess.run(['bash','-n',temp],check=True)
        os.replace(temp,target)
    finally:
        if os.path.exists(temp): os.unlink(temp)
    print('GPSRobot ONE COMMAND | MAP START V5 | MANUAL stage 4',flush=True)
    cmd = ['bash',str(target),'4']
    if args.verified_trial: cmd.append('--verified-trial')
    os.execvp('bash',cmd)

if __name__ == '__main__':
    try: main()
    except (OSError,ValueError,subprocess.SubprocessError) as e:
        raise SystemExit('ONE COMMAND STOP: '+str(e))
