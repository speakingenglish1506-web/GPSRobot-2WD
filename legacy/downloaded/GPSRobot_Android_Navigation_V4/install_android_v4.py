from pathlib import Path
from datetime import datetime
import shutil

ROOT = Path.home() / 'AndroidStudioProjects' / 'GPSRobot'
PATCH = Path(__file__).resolve().parent / 'patch'
if not ROOT.exists():
    raise SystemExit(f'Không thấy project Android: {ROOT}')

backup = Path.home() / 'GPSRobot_Backups' / f'ANDROID_NAV_V4_{datetime.now().strftime("%Y%m%d_%H%M%S_%f")}'
backup.mkdir(parents=True, exist_ok=True)

files = {
    PATCH / 'MainActivity.kt': ROOT / 'app/src/main/java/com/example/gpsrobot/MainActivity.kt',
    PATCH / 'NavigationPreview.kt': ROOT / 'app/src/main/java/com/example/gpsrobot/NavigationPreview.kt',
    PATCH / 'AndroidManifest.xml': ROOT / 'app/src/main/AndroidManifest.xml',
}

for src, dst in files.items():
    dst.parent.mkdir(parents=True, exist_ok=True)
    if dst.exists():
        b = backup / dst.name
        shutil.copy2(dst, b)
    shutil.copy2(src, dst)
    print(f'Đã cập nhật: {dst}')

print(f'Backup: {backup}')
print(f'Build lại bằng: cd {ROOT} && ./gradlew assembleDebug')
