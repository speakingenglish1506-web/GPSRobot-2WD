#!/usr/bin/env python3
from pathlib import Path
import hashlib, json, shutil, datetime
here=Path(__file__).resolve().parent
root=Path.home()/'AndroidStudioProjects'/'GPSRobot'
target=root/'app/src/main/java/com/example/gpsrobot'
expected=json.loads((here/'expected.json').read_text())
for name,digest in expected.items():
    p=target/name
    if not p.is_file() or hashlib.sha256(p.read_bytes()).hexdigest()!=digest:
        raise SystemExit('DỪNG: mã nguồn đã khác ZIP đã gửi: '+str(p)+'; không ghi đè.')
if (target/'NavigationPreview.kt').exists(): raise SystemExit('DỪNG: NavigationPreview.kt đã tồn tại.')
backup=Path.home()/'GPSRobot_Backups'/('ANDROID_NAV_V3_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
backup.mkdir(parents=True)
for name in expected:shutil.copy2(target/name,backup/name)
try:
    for src in (here/'patch').glob('*.kt'):shutil.copy2(src,target/src.name)
except Exception:
    for name in expected:shutil.copy2(backup/name,target/name)
    (target/'NavigationPreview.kt').unlink(missing_ok=True)
    raise
print('Đã cập nhật 3 file Kotlin. Backup:',backup)
print('Build từ Android Studio hoặc ./gradlew assembleDebug tại',root)
