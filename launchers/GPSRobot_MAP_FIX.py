from pathlib import Path
import argparse, shutil, datetime, math
p=argparse.ArgumentParser(); p.add_argument('--root',type=Path,default=Path.home()/'AndroidStudioProjects/GPSRobot'); p.add_argument('--apply',action='store_true'); a=p.parse_args()
f=a.root/'app/src/main/java/com/example/gpsrobot/MainActivity.kt'
s=f.read_text(); original=s

def replace(old,new):
 global s
 if s.count(old)!=1: raise SystemExit('Khong khop ma nguon; khong ghi file: '+old[:100])
 s=s.replace(old,new,1)
replace('FirebaseRobotManager.preview?.position ?: if (usePhoneLocationFallback)', 'FirebaseRobotManager.preview?.raw ?: if (usePhoneLocationFallback)')
replace('FirebaseRobotManager.preview?.position != null -> "GPS robot"','FirebaseRobotManager.preview?.raw != null -> "GPS robot (raw)"')
replace('val distance = route.getDouble("distance")','''val distance = route.getDouble("distance")
                // MAP_FIX_V1: report OSRM snapping without shifting coordinates.
                val snap = result.getJSONArray("waypoints")
                val snapStart = snap.getJSONObject(0).getDouble("distance")
                val snapEnd = snap.getJSONObject(snap.length() - 1).getDouble("distance")
                val mapDiagnostic = String.format(Locale.US,
                    "OSRM lệch đầu %.2f m · đích %.2f m", snapStart, snapEnd)''')
replace('robotStatus = "Đã gửi tuyến; đang chờ RPP xác nhận..."','robotStatus = "$mapDiagnostic · chờ RPP"')
replace('confirmedPoint = if (success) destination else null\n                                        robotStatus = message','confirmedPoint = if (success) destination else null\n                                        robotStatus = "$message · $mapDiagnostic"')
print('PASS: 5 thay doi khop duy nhat; khong sua START/STOP, Firebase payload hay waypoint.')
if a.apply:
 b=f.with_name(f.name+'.bak_mapfix_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')); shutil.copy2(f,b); f.write_text(s); assert f.read_text()==s; print('Backup:',b); print('Da ghi:',f)
else: print('CHECK ONLY: chua ghi file. Them --apply de sua.')
