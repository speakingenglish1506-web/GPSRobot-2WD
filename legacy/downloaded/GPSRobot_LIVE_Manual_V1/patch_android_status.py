#!/usr/bin/env python3
"""Update existing V4+GPS_FALLBACK_V1 Android mode status. No motor commands."""
from pathlib import Path
from datetime import datetime
import os, shutil, sys

def one(s,a,b):
    if s.count(a)!=1:raise RuntimeError("Unexpected Android source: "+a[:100])
    return s.replace(a,b,1)

def manager(s):
    if "LIVE_MANUAL_STATUS_V1" in s:return s
    s=one(s,"val fallbackCause: String? = null) // GPS_FALLBACK_V1",
          "val fallbackCause: String? = null, val liveManualProfile: Boolean = false) // LIVE_MANUAL_STATUS_V1")
    s=one(s,'val effectiveMode = if (safePreview) mode.child("mode").getValue(String::class.java) else null',
          'val liveManual = mode.child("preview_only").getValue(Boolean::class.java) == false && mode.child("manual_live").getValue(Boolean::class.java) == true && mode.child("auto_live").getValue(Boolean::class.java) == false\n        val effectiveMode = if (safePreview || liveManual) mode.child("mode").getValue(String::class.java) else null')
    return one(s,'if (lostEvent != null) mode.child("fallback_cause").getValue(String::class.java) else null)',
               'if (lostEvent != null) mode.child("fallback_cause").getValue(String::class.java) else null, liveManual)')

def activity(s):
    if "LIVE_MANUAL_STATUS_V1" in s:return s
    s=one(s,'    // GPS_FALLBACK_V1: display authoritative diagnostic mode, never arm motors.',
          '    // LIVE_MANUAL_STATUS_V1: mode display only; never arm motors.')
    return one(s,'Text(if (fallbackEvent != null) "MẤT GPS / GPS KHÔNG ĐẠT — MANUAL DRY. Nhả nút rồi nhấn lại; không tự chạy AUTO." else "${safety?.safetyMode} · PREVIEW, động cơ khóa",',
        'Text(if (safety?.liveManualProfile == true) { if (fallbackEvent != null) "MẤT GPS — MANUAL LIVE. Nhả nút rồi nhấn lại. AUTO khóa." else "${safety?.safetyMode} · MANUAL LIVE profile; AUTO khóa" } else if (fallbackEvent != null) "MẤT GPS / GPS KHÔNG ĐẠT — MANUAL DRY. Nhả nút rồi nhấn lại; không tự chạy AUTO." else "${safety?.safetyMode} · PREVIEW, động cơ khóa",')

def main():
    base=Path.home()/'AndroidStudioProjects/GPSRobot/app/src/main/java/com/example/gpsrobot'
    pending=[]
    for name,func in [('FirebaseRobotManager.kt',manager),('MainActivity.kt',activity)]:
        p=base/name;s=p.read_text();new=func(s)
        if new!=s:pending.append((p,new))
    if not pending:print("APP LIVE STATUS PATCH already installed");return
    backup=Path.home()/'GPSRobot_Backups'/('APP_LIVE_STATUS_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    backup.mkdir(parents=True,mode=0o700)
    for p,_ in pending:shutil.copy2(p,backup/p.name)
    try:
        for p,new in pending:
            tmp=p.with_suffix('.kt.live.tmp');tmp.write_text(new);shutil.copymode(p,tmp);os.replace(tmp,p)
    except Exception:
        for p,_ in pending:shutil.copy2(backup/p.name,p)
        raise
    print("APP LIVE STATUS PATCH OK; backup:",backup)
if __name__=='__main__':
    try:main()
    except (OSError,RuntimeError) as e:sys.exit("PATCH STOP: "+str(e))
