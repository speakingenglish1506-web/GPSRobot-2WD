#!/usr/bin/env python3
"""Adjust only the running network lease for the opt-in wheel stand test."""
from pathlib import Path
from datetime import datetime
import hashlib, shutil, os, tempfile

EXPECTED = '0d9bd39230d652f26bbea6c3b2cd365eb367fc6bc01f4bbbb95698a004f19757'
PATCHED = '797af50815301d3e259669452c671dd1de1d0add0c783c284b3c072cda04ef2d'
CHANGES = [('STAND_SECONDS = 60.0', 'STAND_SECONDS = 60.0\nFIREBASE_LEASE_SECONDS = 2.0 if LIVE else 1.0'), ('if now-lastRead > 1.0 and deadline:', 'if now-lastRead > FIREBASE_LEASE_SECONDS and deadline:'), ('elif networkFault.is_set() or now-lastRead>1.0 or plan is None: stop()', "elif networkFault.is_set() or plan is None:\n                    stop()\n                elif now-lastRead>FIREBASE_LEASE_SECONDS:\n                    stop(); node.get_logger().warning('BENCH STOP: Firebase lease expired')")]

def digest(s):
    return hashlib.sha256(s.rstrip('\n').encode()).hexdigest()

def install(root):
    path = root / 'firebase/gpsrobot_firebase_bench_dry.py'
    old = path.read_text()
    if digest(old) == PATCHED:
        print('ALREADY INSTALLED: stand lease 2.0s; dry 1.0s')
        return
    if digest(old) != EXPECTED:
        raise SystemExit('SOURCE MISMATCH; no changes made')
    new = old
    for before, after in CHANGES:
        if new.count(before) != 1:
            raise SystemExit('PATCH MISMATCH; no changes made')
        new = new.replace(before, after, 1)
    if digest(new) != PATCHED:
        raise SystemExit('RESULT MISMATCH; no changes made')
    compile(new, str(path), 'exec')
    backup = path.with_name(path.name + '.bak_lease_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    shutil.copy2(path, backup)
    fd, temp = tempfile.mkstemp(dir=path.parent, prefix='.lease_')
    try:
        with os.fdopen(fd, 'w') as stream:
            stream.write(new)
        shutil.copymode(path, temp)
        os.replace(temp, path)
    finally:
        if os.path.exists(temp):
            os.unlink(temp)
    print('STAND LEASE: 2.0s; DRY: 1.0s; START freshness and 60s cap unchanged')
    print('Backup:', backup)

if __name__ == '__main__':
    install(Path.home() / 'GPSRobot_Project')
