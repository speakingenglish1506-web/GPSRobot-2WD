from pathlib import Path
import hashlib, shutil, sys
root=Path.home()/'GPSRobot_Project/navigation/real'
src=Path(__file__).resolve().parent
original=root/'rpp_real_preview.py'
expected='f37c72d273c7ece7c9be25548eb158cb2aa27db8d34a2355d9d03084fdefff58'
if not original.is_file() or hashlib.sha256(original.read_bytes()).hexdigest()!=expected:
    sys.exit('RPP goc khong khop file da gui; dung, khong thay doi project.')
files=('align_core.py','rpp_align_preview.py','test_align.py')
for f in files:
    if (root/f).exists() and (root/f).read_bytes()!=(src/f).read_bytes():
        sys.exit(f'File da ton tai va khac noi dung: {f}; dung.')
for f in files:
    if not (root/f).exists(): shutil.copy2(src/f,root/f)
print('Installed diagnostic preview only; original RPP, launch and MANUAL unchanged.')
