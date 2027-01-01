#!/usr/bin/env python3
"""Patch exact V1 markers, preserve originals, no motor enable. Run while ONE_LAUNCH stopped."""
import argparse, ast, datetime, os, shutil, subprocess, sys
from pathlib import Path
HERE=Path(__file__).resolve().parent

def change(s,old,new):
    if s.count(old)!=1: raise RuntimeError('Source marker missing or ambiguous: '+old[:100])
    return s.replace(old,new,1)

MARK='GPS_FALLBACK_V1'
def addon_patch(s):
    s=change(s,'import json, time','import json, time, os\nfrom pathlib import Path\nfrom fallback_core import Fallback, ManualRearm, gps_health')
    s=change(s,"self.mode='STOP'; self.manual=None; self.auto=None; self.last_log=0.",'''self.mode='STOP'; self.manual=None; self.auto=None; self.last_log=0.
        self.fallback=Fallback(); self.rearm=ManualRearm(); self.gps=None
        self.declare_parameter('simulate_gps_loss',False)
        self.create_subscription(String,'/gpsrobot/diagnostics/sensor_http',self.sensor,10)
        self.create_subscription(String,'/gpsrobot/control/manual_speed_request_v1',self.raw_manual,10)
        self.create_subscription(String,'/gpsrobot/control/stop_request',self.global_stop,10)
        self.statefile=Path.home()/'GPSRobot_AI/gps_fallback_preview.json'
        self.last_save=0. # GPS_FALLBACK_V1''')
    a=s.index('    def tick(self):'); b=s.index('\ndef main():',a)
    return s[:a]+'''    def sensor(self,m):
        try:
            d=json.loads(m.data); ns=d['stamp_sec']*10**9+d['stamp_nanosec']
            if not isinstance(d,dict) or not 0<=self.get_clock().now().nanoseconds-ns<800_000_000: raise ValueError()
            self.gps=(time.monotonic(),d)
        except (ValueError,TypeError,KeyError,AttributeError):self.gps=None
    def raw_manual(self,m):
        if self.mode!='MANUAL': return
        try:self.rearm.receive(json.loads(m.data),time.monotonic())
        except (ValueError,TypeError,AttributeError):self.rearm.reset(time.monotonic())
    def global_stop(self,m):
        from rclpy.parameter import Parameter
        self.set_parameters([Parameter('mode',value='STOP')]); self.manual=None;self.auto=None
        self.rearm.reset(time.monotonic());self.tick()
    def tick(self):
        now=time.monotonic(); requested=self.get_parameter('mode').value
        good,cause=gps_health(self.gps,now,self.get_parameter('simulate_gps_loss').value)
        changed,stable=self.fallback.update(requested,good,cause,now)
        self.mode=self.fallback.mode
        if changed:
            self.manual=None;self.auto=None;self.rearm.reset(now)
            self.get_logger().warning('MODE '+self.mode+' | '+(self.fallback.cause or cause)+' | NO MOTOR OUTPUT')
        reason,v,w=choose(self.mode,self.manual,self.auto,now)
        if self.mode=='MANUAL' and not self.rearm.allow(self.manual,now):
            reason='WAIT_MANUAL_RELEASE_NEW_PRESS';v=w=0.
        if changed or (self.mode=='AUTO' and not good):v=w=0.
        d={'mode':self.mode,'requested_mode':requested,'reason':reason,'preview_v':v,'preview_w':w,'motor_enabled':False,'manual_candidate':self.manual is not None and now-self.manual[0]<.25,'auto_candidate':self.auto is not None and now-self.auto[0]<.25,'gps_ok':good,'gps_reason':cause,'gps_stable':stable,'fallback_latched':self.fallback.latched,'fallback_event':self.fallback.event,'fallback_cause':self.fallback.cause,'preview_only':True}
        msg=String();msg.data=json.dumps(d,allow_nan=False);self.status.publish(msg)
        if changed or now-self.last_save>=.2:
            self.last_save=now
            try:
                temp=self.statefile.with_suffix('.tmp');temp.write_text(json.dumps(dict(d,monotonic=now)));os.chmod(temp,0o600);os.replace(temp,self.statefile)
            except OSError as e:self.get_logger().error('Mode status file: '+str(e),throttle_duration_sec=5.)
        if changed or now-self.last_log>2:
            self.last_log=now;self.get_logger().info(msg.data)
''' + s[b:]

def bridge_patch(s):
    return change(s,"d=validate(g,i)","d=validate(g,i); d['gps_sigma_m']=g.get('sigma') if num(g.get('sigma')) else None # GPS_FALLBACK_V1")

def publisher_patch(s):
    s=change(s,'def main():','''def mode_status(): # GPS_FALLBACK_V1
    try:
        d=json.loads((Path.home()/'GPSRobot_AI/gps_fallback_preview.json').read_text())
        if not 0<=time.monotonic()-d['monotonic']<1. or d.get('motor_enabled') is not False or d.get('preview_only') is not True:return None
        return {k:d[k] for k in ('mode','requested_mode','reason','gps_ok','gps_reason','gps_stable','fallback_latched','fallback_event','fallback_cause','preview_only','motor_enabled')}
    except (OSError,ValueError,TypeError,KeyError):return None

def main():''')
    return change(s,'fb.put(PATH,d)','d[\'mode_safety\']=mode_status()\n                fb.put(PATH,d)')

def manager_patch(s):
    s=change(s,'val enu: Double?, val warning: Boolean, val hold: Boolean)','val enu: Double?, val warning: Boolean, val hold: Boolean,\n                         val safetyMode: String? = null, val fallbackEvent: String? = null,\n                         val fallbackCause: String? = null) // GPS_FALLBACK_V1')
    s=change(s,'        preview = SensorPreview(relative ?: raw, h, raw,','''        val mode = s.child("mode_safety")
        val safePreview = mode.child("preview_only").getValue(Boolean::class.java) == true && mode.child("motor_enabled").getValue(Boolean::class.java) == false
        val effectiveMode = if (safePreview) mode.child("mode").getValue(String::class.java) else null
        val lostEvent = if (effectiveMode == "MANUAL" && mode.child("fallback_latched").getValue(Boolean::class.java) == true) mode.child("fallback_event").getValue(String::class.java)?.takeIf { it.isNotBlank() } else null
        preview = SensorPreview(relative ?: raw, h, raw,''')
    return change(s,'imu.child("hold").getValue(Boolean::class.java) == true)','imu.child("hold").getValue(Boolean::class.java) == true, effectiveMode, lostEvent, if (lostEvent != null) mode.child("fallback_cause").getValue(String::class.java) else null)')

def app_patch(s):
    s=change(s,'''    var selectedTab by rememberSaveable {
        mutableIntStateOf(0)
    }''','''    var selectedTab by rememberSaveable {
        mutableIntStateOf(0)
    }
    // GPS_FALLBACK_V1: display authoritative diagnostic mode, never arm motors.
    val safety = FirebaseRobotManager.preview
    val fallbackEvent = safety?.fallbackEvent
    var lastFallback by rememberSaveable { mutableStateOf("") }
    LaunchedEffect(fallbackEvent) {
        if (!fallbackEvent.isNullOrBlank() && fallbackEvent != lastFallback) {
            lastFallback = fallbackEvent
            onPreview(true)
            selectedTab = 5
        }
    }''')
    # add persistent banner above the existing screen without covering controls
    return change(s,'''        containerColor = Color.White,

        bottomBar = {''','''        containerColor = Color.White,
        topBar = {
            if (safety?.safetyMode != null) {
                Surface(color = if (fallbackEvent != null) Color(0xFFFFE0B2) else Color(0xFFE0FAF2)) {
                    Text(if (fallbackEvent != null) "MẤT GPS / GPS KHÔNG ĐẠT — MANUAL DRY. Nhả nút rồi nhấn lại; không tự chạy AUTO." else "${safety?.safetyMode} · PREVIEW, động cơ khóa", modifier = Modifier.fillMaxWidth().padding(12.dp), fontWeight = FontWeight.Bold)
                }
            } else {
                Text("Chưa nhận trạng thái điều khiển mới", modifier = Modifier.fillMaxWidth().padding(8.dp), fontSize = 12.sp)
            }
        },
        bottomBar = {''')

def plan(home,download,android=False):
    root=home/'AndroidStudioProjects/GPSRobot/app/src/main/java/com/example/gpsrobot'
    if android:return [(root/'FirebaseRobotManager.kt',manager_patch),(root/'MainActivity.kt',app_patch)]
    return [(download/'GPSRobot_S2_Addon_V1/preview_addon.py',addon_patch),(download/'GPSRobot_FULL_INTEGRATION_V1/sensor_bridge.py',bridge_patch),(download/'GPSRobot_Android_Navigation_V3/gpsrobot_sensor_preview_v3.py',publisher_patch)]

def install(home,download,android=False):
    changed={};backup=home/'GPSRobot_Backups'/('GPS_FALLBACK_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    for p,func in plan(home,download,android):
        s=p.read_text()
        if MARK in s:continue
        new=func(s)
        if p.suffix=='.py':ast.parse(new)
        changed[p]=new
    if not android:
        subprocess.run([sys.executable,str(HERE/'test_fallback.py')],check=True)
        p=download/'GPSRobot_S2_Addon_V1/fallback_core.py'
        new=(HERE/'fallback_core.py').read_text();ast.parse(new)
        if not p.exists() or p.read_text()!=new:changed[p]=new
    if not changed:print('Already installed');return
    backup.mkdir(parents=True,mode=0o700)
    for p in changed:
        if p.exists():shutil.copy2(p,backup/p.name)
    for p,s in changed.items():
        tmp=p.with_suffix(p.suffix+'.fallback.tmp');tmp.write_text(s)
        if p.exists():shutil.copymode(p,tmp)
        os.replace(tmp,p);print('UPDATED',p.name)
    print('BACKUP:',backup)
    print('GPS FALLBACK PATCH OK (PREVIEW ONLY)')

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--android',action='store_true');a=parser.parse_args()
    try:install(Path.home(),Path(subprocess.check_output(['xdg-user-dir','DOWNLOAD'],text=True).strip()),a.android)
    except (OSError,RuntimeError,SyntaxError,subprocess.SubprocessError) as e:sys.exit('PATCH STOP: '+str(e))
