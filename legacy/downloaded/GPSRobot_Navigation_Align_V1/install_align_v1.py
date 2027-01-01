#!/usr/bin/env python3
from pathlib import Path
import hashlib,json,shutil,datetime
root=Path.home()/'AndroidStudioProjects/GPSRobot/app/src/main/java/com/example/gpsrobot'
here=Path(__file__).resolve().parent
names=['MainActivity.kt','NavigationAlign.kt']
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
expected=json.loads((here/'expected.json').read_text())
if not root.is_dir():raise SystemExit('Không thấy project: '+str(root))
for name in names:
    src=here/'patch'/name; dst=root/name
    if not src.is_file():raise SystemExit('Thiếu file patch: '+name)
    if dst.exists() and digest(dst)==digest(src):continue
    if name in expected:
        if not dst.is_file() or digest(dst)!=expected[name]:raise SystemExit('DỪNG: MainActivity.kt không trùng bản V4 gốc. Không ghi đè. Gửi file hiện tại để cập nhật đúng phiên bản.')
    elif dst.exists():raise SystemExit('DỪNG: Đã có file khác tên '+name)
if not (root/'NavigationPreview.kt').is_file():raise SystemExit('Thiếu NavigationPreview.kt của V4.')
backup=Path.home()/'GPSRobot_Backups'/('NAV_ALIGN_V1_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
backup.mkdir(parents=True)
for name in names:
    dst=root/name
    if dst.exists():shutil.copy2(dst,backup/name)
try:
    for name in names:shutil.copy2(here/'patch'/name,root/name)
except Exception:
    for name in names:
        old=backup/name; dst=root/name
        if old.exists():shutil.copy2(old,dst)
        elif dst.exists():dst.unlink()
    raise
print('Đã cập nhật NAVIGATION ALIGN V1. Backup:',backup)
print('Build: cd ~/AndroidStudioProjects/GPSRobot && ./gradlew assembleDebug')
