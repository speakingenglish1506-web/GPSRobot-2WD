#!/usr/bin/env python3
"""Refresh route on explicit MAP START V5, preserving all runtime AUTO gates."""
import argparse, datetime, os, shutil, subprocess, tempfile
from pathlib import Path
MARK = 'MAP_START_REFRESH_V5'

def transform(s):
    if MARK in s:
        if s.count('requestOsrmRoute(destination, startAfterConfirmation = true)') != 1:
            raise ValueError('Incomplete START refresh patch')
        return s
    if '// MAP_START_V5' not in s:
        raise ValueError('Expected MAP START V5 source')
    def rep(a,b):
        nonlocal s
        if s.count(a)!=1: raise ValueError('Unexpected V5 source anchor: '+a[:90])
        s=s.replace(a,b,1)
    rep('    private var startRouteId by mutableStateOf<String?>(null)', '''    private var startRouteId by mutableStateOf<String?>(null) // MAP_START_REFRESH_V5
    private var pendingStartUntil = 0L
    private fun cancelPendingStart() {
        if (pendingStartUntil != 0L || startRouteId != null) {
            pendingStartUntil = 0L
            startRouteId = null
            routeRequestId++
            robotStatus = "Đã hủy yêu cầu START; xác nhận lại trước khi chạy"
        }
    }''')
    rep('    private fun clearPlannedRoute() {\n        startRouteId = null','    private fun clearPlannedRoute() {\n        pendingStartUntil = 0L\n        startRouteId = null')
    rep('private fun requestOsrmRoute(destination: LatLng) {','private fun requestOsrmRoute(destination: LatLng, startAfterConfirmation: Boolean = false) {')
    rep('        val requestId = routeRequestId\n\n        robotStatus = "Đang tìm tuyến đường OSRM..."','''        val requestId = routeRequestId
        if (startAfterConfirmation) pendingStartUntil = android.os.SystemClock.elapsedRealtime() + 20000L

        robotStatus = if (startAfterConfirmation) "START: đang tạo tuyến mới từ GPS robot..." else "Đang tìm tuyến đường OSRM..."''')
    rep('                                robotStatus = "Đã gửi tuyến. START sẽ chờ robot xác nhận đường mới."','''                                if (startAfterConfirmation && pendingStartUntil != 0L &&
                                    android.os.SystemClock.elapsedRealtime() <= pendingStartUntil &&
                                    previewMode && FirebaseRobotManager.preview?.raw != null &&
                                    FirebaseRobotManager.preview?.bearing != null) {
                                    pendingStartUntil = 0L
                                    startRouteId = id
                                    robotStatus = "START: đã gửi tuyến mới; chờ các điều kiện AUTO"
                                } else {
                                    pendingStartUntil = 0L
                                    robotStatus = if (startAfterConfirmation) "START hết hạn hoặc GPS–IMU chưa sẵn sàng; bấm START mới" else "Đã gửi tuyến. START sẽ tạo tuyến mới."
                                }''')
    rep('                            if (requestId == routeRequestId) robotStatus = "Không gửi được tuyến LIVE"','''                            if (requestId == routeRequestId) {
                                pendingStartUntil = 0L
                                robotStatus = "Không gửi được tuyến LIVE"
                            }''')
    rep('                        val id = liveRouteId\n                        if (!previewMode || id == null || confirmedPoint == null || plannedRoute.size < 2 ||','''                        val destination = confirmedPoint
                        if (!previewMode || liveRouteId == null || destination == null || destination != selectedPoint || plannedRoute.size < 2 ||''')
    rep('''                            startRouteId = id
                            robotStatus = "Đang yêu cầu AUTO LIVE; chờ điều kiện an toàn"
                            true''','''                            requestOsrmRoute(destination, startAfterConfirmation = true)
                            false // Camera opens only after the new Firebase write succeeds.''')
    rep('                    onStartConsumed = { startRouteId = null },','                    onStartConsumed = { startRouteId = null },\n                    onCancelPendingStart = { cancelPendingStart() },')
    for k in ('onPause','onStop'):
        rep(f'                    {k} = {{\n                        liveRouteRef().removeValue()',f'                    {k} = {{\n                        cancelPendingStart()\n                        liveRouteRef().removeValue()')
    rep('    override fun onPause() {\n        mapView.onPause()','    override fun onPause() {\n        cancelPendingStart()\n        mapView.onPause()')
    rep('    onStartConsumed: () -> Unit,\n    onStart: () -> Boolean,','    onStartConsumed: () -> Unit,\n    onCancelPendingStart: () -> Unit,\n    onStart: () -> Boolean,')
    rep('''    var selectedTab by rememberSaveable {
        mutableIntStateOf(0)
    }''','''    var selectedTab by rememberSaveable {
        mutableIntStateOf(0)
    }
    LaunchedEffect(liveStartRouteId) {
        if (liveStartRouteId != null) {
            if (selectedTab == 1) selectedTab = 5 else onCancelPendingStart()
        }
    }''')
    rep('''                        onClick = {
                            selectedTab = index
                        },''','''                        onClick = {
                            if (index != selectedTab) onCancelPendingStart()
                            selectedTab = index
                        },''')
    return s

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--build',action='store_true');a=p.parse_args()
    project=Path.home()/'AndroidStudioProjects/GPSRobot';target=project/'app/src/main/java/com/example/gpsrobot/MainActivity.kt'
    old=target.read_text();new=transform(old)
    if old!=new:
        backup=target.with_name(target.name+'.before_start_refresh_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
        shutil.copy2(target,backup)
        fd,tmp=tempfile.mkstemp(prefix='.start_refresh_',dir=target.parent)
        try:
            with os.fdopen(fd,'w') as f:f.write(new)
            shutil.copymode(target,tmp);os.replace(tmp,target)
        finally:
            if os.path.exists(tmp):os.unlink(tmp)
        print('Backup:',backup,flush=True)
    print('START ROUTE REFRESH PATCH OK | runtime interlocks unchanged',flush=True)
    if a.build:
        subprocess.run(['./gradlew','assembleDebug'],cwd=project,check=True)
        apk=project/'app/build/outputs/apk/debug/app-debug.apk'
        if not apk.is_file():raise ValueError('Expected APK missing')
        print('APK:',apk,flush=True)
        subprocess.run(['xdg-open',str(apk.parent)],check=False)
if __name__=='__main__':
    try:main()
    except (ValueError,OSError,subprocess.SubprocessError) as e:raise SystemExit('PATCH/BUILD STOP: '+str(e))
