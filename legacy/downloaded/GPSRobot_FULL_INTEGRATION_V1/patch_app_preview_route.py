#!/usr/bin/env python3
"""Optional surgical V4 patch; backs up the existing file, refuses unexpected source."""
from pathlib import Path
from datetime import datetime
import shutil
p=Path.home()/'AndroidStudioProjects/GPSRobot/app/src/main/java/com/example/gpsrobot/MainActivity.kt'
s=p.read_text()
old='''robotStatus = String.format(Locale.US, "XEM THỬ: tuyến %.0f m · %d điểm. Không gửi lệnh.", distance, newRoute.size)
                        return@post'''
new='''robotStatus = String.format(Locale.US, "XEM THỬ: tuyến %.0f m · %d điểm. Không START.", distance, newRoute.size)
                        val routePreviewRef = com.google.firebase.database.FirebaseDatabase.getInstance(
                            "https://gpsrobot-bccf2-default-rtdb.asia-southeast1.firebasedatabase.app"
                        ).getReference("robot/route_preview_v1")
                        val robotGps = FirebaseRobotManager.preview?.position
                        if (robotGps != null && previewRobotStart != null && newRoute.size in 2..1000) {
                            routePreviewRef.setValue(mapOf(
                                "mode" to "PREVIEW_ONLY", "active" to true,
                                "updated_at" to com.google.firebase.database.ServerValue.TIMESTAMP,
                                "waypoints" to newRoute.flatMap { listOf(it.latitude, it.longitude) }
                            )).addOnFailureListener { robotStatus = "XEM THỬ: không gửi được tuyến Firebase" }
                        } else {
                            routePreviewRef.removeValue()
                            robotStatus = "XEM THỬ: chưa có GPS robot hoặc tuyến quá dài"
                        }
                        return@post'''
# Clear dedicated route when the existing app clears the route (never touches robot/command).
marker='private fun clearPlannedRoute() {'
clear='''private fun clearPlannedRoute() {
        if (previewMode) com.google.firebase.database.FirebaseDatabase.getInstance(
            "https://gpsrobot-bccf2-default-rtdb.asia-southeast1.firebasedatabase.app"
        ).getReference("robot/route_preview_v1").removeValue()'''
if 'robot/route_preview_v1' in s:raise SystemExit('Already patched; no changes')
if s.count(old)!=1 or s.count(marker)!=1:raise SystemExit('Source differs from inspected V4; no changes made')
# Also clear when toggling preview off: setPreview assigns mode before clearPlannedRoute.
mode='''if (previewMode == enabled) return
        previewMode = enabled'''
mode_new='''if (previewMode == enabled) return
        if (previewMode && !enabled) com.google.firebase.database.FirebaseDatabase.getInstance(
            "https://gpsrobot-bccf2-default-rtdb.asia-southeast1.firebasedatabase.app"
        ).getReference("robot/route_preview_v1").removeValue()
        previewMode = enabled'''
start_marker='val previewRoute = previewMode'
if s.count(start_marker)!=1:raise SystemExit('Route start source differs; no changes made')
if s.count(mode)!=1:raise SystemExit('Mode source differs; no changes made')
b=Path.home()/'GPSRobot_Backups'/('PREVIEW_ROUTE_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));b.mkdir(parents=True);shutil.copy2(p,b/p.name)
p.write_text(s.replace(old,new).replace(marker,clear).replace(mode,mode_new).replace(start_marker,start_marker+'\n        val previewRobotStart = if (previewRoute) FirebaseRobotManager.preview?.position else null'));print('Backup:',b);print('Patched only preview route. Build APK separately.')
