#!/usr/bin/env python3
"""Install a guarded map START flow on the known V4/V3 sources. No firmware changes."""
import ast, datetime, os, re, shutil, subprocess, sys
from pathlib import Path
HERE=Path(__file__).resolve().parent
MARK='MAP_START_V5'

def replace(s,a,b):
    if s.count(a)!=1:raise ValueError('Unexpected source anchor: '+a[:100])
    return s.replace(a,b,1)

def main_activity(s):
    if MARK in s:return s
    # Remove older optional preview-route patch, if installed, before adding the new ID-based path.
    s=s.replace('        val previewRobotStart = if (previewRoute) FirebaseRobotManager.preview?.position else null\n','')
    s=re.sub(r'        if \(previewMode\) com\.google\.firebase\.database\.FirebaseDatabase\.getInstance\(\n            "[^"\n]+"\n        \)\.getReference\("robot/route_preview_v1"\)\.removeValue\(\)\n','',s)
    s=re.sub(r'        if \(previewMode && !enabled\) com\.google\.firebase\.database\.FirebaseDatabase\.getInstance\(\n            "[^"\n]+"\n        \)\.getReference\("robot/route_preview_v1"\)\.removeValue\(\)\n','',s)
    s=replace(s,'private var previewMode by mutableStateOf(false)','''private var previewMode by mutableStateOf(true) // MAP_START_V5
    private var liveRouteId by mutableStateOf<String?>(null)
    private var startRouteId by mutableStateOf<String?>(null)
    private fun liveRouteRef() = com.google.firebase.database.FirebaseDatabase.getInstance(
        "https://gpsrobot-bccf2-default-rtdb.asia-southeast1.firebasedatabase.app"
    ).getReference("robot/route_preview_v1")''')
    s=replace(s,'private fun clearPlannedRoute() {','''private fun clearPlannedRoute() {
        startRouteId = null
        liveRouteId = null
        if (com.google.firebase.auth.FirebaseAuth.getInstance().currentUser != null) liveRouteRef().removeValue()''')
    s=replace(s,'val start = if (previewRoute) displayPosition()','val start = if (previewRoute) FirebaseRobotManager.preview?.raw')
    s=replace(s,'val previewRoute = previewMode','val previewRoute = previewMode\n        if (!previewRoute) { robotStatus = \"Bật GPS–IMU LIVE để chọn tuyến thật\"; return }')
    a=s.index('                    if (previewRoute) {\n',s.index('plannedRoute = newRoute'));b=s.index('                    robotStatus = String.format(Locale.US, "Tuyến',a)
    s=s[:a]+'''                    if (previewRoute) {
                        if (FirebaseRobotManager.preview?.raw == null || newRoute.size !in 2..1000 ||
                            newRoute.any { !it.latitude.isFinite() || !it.longitude.isFinite() } ||
                            com.google.firebase.auth.FirebaseAuth.getInstance().currentUser == null) {
                            robotStatus = "Chưa có GPS robot/Firebase hoặc tuyến không hợp lệ"
                            return@post
                        }
                        val id = java.util.UUID.randomUUID().toString().replace("-", "")
                        robotStatus = "Đang gửi tuyến LIVE..."
                        liveRouteRef().setValue(mapOf(
                            "mode" to "PREVIEW_ONLY", "active" to true, "route_id" to id,
                            "updated_at" to com.google.firebase.database.ServerValue.TIMESTAMP,
                            "waypoints" to newRoute.flatMap { listOf(it.latitude, it.longitude) }
                        )).addOnSuccessListener {
                            if (!isFinishing && !isDestroyed && requestId == routeRequestId && selectedPoint == destination) {
                                liveRouteId = id
                                confirmedPoint = destination
                                robotStatus = "Đã gửi tuyến. START sẽ chờ robot xác nhận đường mới."
                            }
                        }.addOnFailureListener {
                            if (requestId == routeRequestId) robotStatus = "Không gửi được tuyến LIVE"
                        }
                        return@post
                    }
'''+s[b:]
    a=s.index('                    onStart = {\n');b=s.index('                    onClear = {',a)
    s=s[:a]+'''                    liveStartRouteId = startRouteId,
                    onStartConsumed = { startRouteId = null },
                    onStart = {
                        val id = liveRouteId
                        if (!previewMode || id == null || confirmedPoint == null || plannedRoute.size < 2 ||
                            FirebaseRobotManager.preview?.raw == null || FirebaseRobotManager.preview?.bearing == null) {
                            robotStatus = "LIVE: cần GPS–IMU và tuyến robot đã chọn; bật GPS–IMU ở tab Robot."
                            false
                        } else {
                            startRouteId = id
                            robotStatus = "Đang yêu cầu AUTO LIVE; chờ điều kiện an toàn"
                            true
                        }
                    },
                    onPause = {
                        liveRouteRef().removeValue()
                        startRouteId = null
                        liveRouteId = null
                        confirmedPoint = null
                        robotStatus = "Đã hủy tuyến LIVE; xác nhận lại trước START"
                    },
                    onStop = {
                        liveRouteRef().removeValue()
                        startRouteId = null
                        liveRouteId = null
                        confirmedPoint = null
                        robotStatus = "Đã hủy tuyến LIVE; xác nhận lại trước START"
                    },

'''+s[b:]
    a=s.index('fun RobotApp(');b=s.index('    onPause: () -> Unit,',a)
    x=s[a:b];x=replace(x,'    onStart: () -> Unit,','''    liveStartRouteId: String?,
    onStartConsumed: () -> Unit,
    onStart: () -> Boolean,''');s=s[:a]+x+s[b:]
    s=replace(s,'                    onStart = onStart,','                    onStart = { if (onStart()) selectedTab = 5 },')
    s=replace(s,'5 -> CameraPreviewScreen()','5 -> CameraPreviewScreen(liveStartRouteId, onStartConsumed)')
    s=s.replace('Không gửi START hoặc WAYPOINTS','LIVE: gửi tuyến riêng, START dùng camera an toàn')
    s=s.replace('XEM THỬ GPS–IMU','GPS–IMU LIVE').replace('GPS–IMU LIVE: không điều khiển động cơ','GPS–IMU LIVE: chọn và xác nhận tuyến trước START')
    return s

def camera(s):
    if MARK in s:return s
    s=replace(s,'fun CameraPreviewScreen() {','''fun CameraPreviewScreen(startRouteId: String? = null, onStartConsumed: () -> Unit = {}) { // MAP_START_V5''')
    s=replace(s,'    var activeUrl by remember { mutableStateOf<String?>(null) }','''    val launchRoute = remember { startRouteId?.takeIf { it.matches(Regex("[0-9a-f]{32}")) } }
    var activeUrl by remember { mutableStateOf<String?>(if (launchRoute != null && tokenPattern.matches(input)) robotBase + input else null) }
    LaunchedEffect(Unit) { if (launchRoute != null) onStartConsumed() }''')
    s=replace(s,'    var message by remember { mutableStateOf("Chưa mở camera") }','''    var message by remember { mutableStateOf(if (launchRoute != null && activeUrl == null) "Chưa có mã camera. Kết nối camera rồi quay lại bản đồ nhấn START mới." else "Chưa mở camera") }
    var mapStartUsed by remember { mutableStateOf(false) }''')
    s=replace(s,'''                                        view.evaluateJavascript("document.getElementById('start')?.click();", null)''','''                                        val id = launchRoute
                                        if (id != null && !mapStartUsed && tokenPattern.matches(input)) {
                                            mapStartUsed = true
                                            view.evaluateJavascript("document.getElementById('start')?.click(); if(typeof requestMapAuto==='function')requestMapAuto('$id');", null)
                                        } else {
                                            view.evaluateJavascript("document.getElementById('start')?.click();", null)
                                        }''')
    # If no saved token, never arm from subsequent manual camera opening.
    s=replace(s,'var mapStartUsed by remember { mutableStateOf(false) }','var mapStartUsed by remember { mutableStateOf(activeUrl == null) }')
    s=s.replace('                activeUrl = null\n                message = "Đã dừng camera khi rời ứng dụng"','                mapStartUsed = true\n                activeUrl = null\n                message = "Đã dừng camera khi rời ứng dụng"')
    s=s.replace('                activeUrl = null\n                message = "Đã đóng camera"','                mapStartUsed = true\n                activeUrl = null\n                message = "Đã đóng camera"')
    s=s.replace('C920 · WebRTC · DRY RUN','C920 · WebRTC · LIVE có liên động').replace('Rời tab sẽ dừng phiên xem. Chưa điều khiển động cơ.','Rời tab sẽ dừng phiên điều khiển; giữ camera mở khi AUTO.')
    return s

def manager(s):
    if MARK in s:return s
    s=replace(s,'        self.lease=ModeLease();self.auto_started=False','''        self.lease=ModeLease();self.auto_started=False # MAP_START_V5
        self.route_health=None; self.path_ns=None; self.path_end=None; self.origin=None; self.active_route_id=None; self.arm_route_id=None''')
    s=replace(s,"        self.create_timer(.05,self.tick)","        self.create_subscription(String,'/gpsrobot/diagnostics/route_preview_health',self.route_update,10)\n        self.create_timer(.05,self.tick)")
    s=replace(s,'    def mode_request(self,m):','''    def route_update(self,m):
        try:
            d=json.loads(m.data)
            from route_binding import health_ok
            origin=json.loads((Path.home()/'GPSRobot_Project/localization/enu_origin.json').read_text())
            self.origin=origin
            self.route_health=(time.monotonic(),d) if health_ok(d,self.get_clock().now().nanoseconds) else None
        except (OSError,ValueError,TypeError,KeyError):self.route_health=None;self.origin=None
    def bound_route(self,now):
        from route_binding import bound_id, endpoint_ok
        rid=bound_id(self.route_health,self.path_ns,now,self.get_clock().now().nanoseconds)
        return rid if rid and endpoint_ok(self.origin,self.route_health[1],self.path_end) else None
    def mode_request(self,m):''')
    s=replace(s,'        mode=self.lease.receive(d,time.monotonic_ns())','''        # Check route binding before touching the lease. No request may start an old route.
        if not isinstance(d,dict):return
        if d.get('mode')=='AUTO':
            rid=self.bound_route(time.monotonic())
            if rid is None or d.get('route_id')!=rid:return
        mode=self.lease.receive(d,time.monotonic_ns())''')
    s=replace(s,"        self.set_parameters([Parameter('mode',value=mode)])","        self.active_route_id=d.get('route_id') if mode=='AUTO' else None\n        self.set_parameters([Parameter('mode',value=mode)])")
    s=replace(s,"        if m.header.frame_id!='map' or not 0<=age<120 or len(m.poses)<2:self.route=None;return","        if m.header.frame_id!='map' or not 0<=age<120 or len(m.poses)<2:self.route=None;self.path_ns=None;self.path_end=None;return\n        self.path_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec\n        self.path_end=(m.poses[-1].pose.position.x,m.poses[-1].pose.position.y)")
    s=replace(s,"and self.route is not None and 0<=now-self.route[0]<120 and self.arm_route==self.route","and self.route is not None and 0<=now-self.route[0]<120 and self.arm_route==self.route\n                and self.arm_route_id is not None and self.arm_route_id==self.bound_route(now)")
    s=replace(s,"            self.arm_route=self.route if self.fallback.mode=='AUTO' else None","            self.arm_route=self.route if self.fallback.mode=='AUTO' else None\n            self.arm_route_id=self.active_route_id if self.fallback.mode=='AUTO' else None")
    s=replace(s,"        if self.route is None or now-self.route[0]>=120:blockers.append('NO_FRESH_ROUTE')","        if self.route is None or now-self.route[0]>=120 or self.bound_route(now) is None:blockers.append('NO_FRESH_ROUTE')")
    s=replace(s,"        if self.auto_candidate is None or self.auto_candidate[1] is None or now-self.auto_candidate[0]>=.45:blockers.append('NO_FRESH_LOCAL_PATH')","        if self.route is not None and self.route_health is not None and self.bound_route(now) is None:blockers.append('ROUTE_BINDING_OR_ENDPOINT_MISMATCH')\n        if self.auto_candidate is None or self.auto_candidate[1] is None or now-self.auto_candidate[0]>=.45:blockers.append('NO_FRESH_LOCAL_PATH')")
    s=replace(s,"preview_only=False,motor_enabled=bool(ok or auto_ok),","route_id=self.bound_route(now),preview_only=False,motor_enabled=bool(ok or auto_ok),")
    return s

def webrtc(s):
    if MARK in s:return s
    s=replace(s,'let autoLease=false;','''let autoLease=false; // MAP_START_V5
let currentModeStatus=null, currentModeAt=-Infinity, pendingMap=null;
function routeReady(id){return /^[0-9a-f]{32}$/.test(id||'') && currentModeStatus?.route_id===id && performance.now()-currentModeAt<750 && currentModeStatus.mode!=='AUTO' && !currentModeStatus.fallback_latched && currentModeStatus.reason!=='FAULT_LATCHED' && Array.isArray(currentModeStatus.auto_blockers) && currentModeStatus.auto_blockers.every(x=>x==='NO_AUTO_OPERATOR_LEASE');}
function requestMapAuto(id){if(!/^[0-9a-f]{32}$/.test(id)||document.hidden)return;pendingMap={id,until:performance.now()+15000};}
setInterval(()=>{if(!pendingMap)return;const p=pendingMap;if(document.hidden||performance.now()>p.until){pendingMap=null;document.getElementById('modeState').textContent='START chưa được phép; xem auto_blockers, chọn START mới.';return;}if(ready()&&routeReady(p.id)){pendingMap=null;selectMode('AUTO',p.id);}},100);''')
    s=replace(s,'function selectMode(mode){','function selectMode(mode,routeId=currentModeStatus?.route_id){\n    pendingMap=null;')
    s=replace(s,"if(mode==='AUTO'&&!ready())return;","if(mode==='AUTO'&&(!ready()||!routeReady(routeId)))return;")
    s=replace(s,'dc.send(JSON.stringify({mode:mode,seq:++seq}));','dc.send(JSON.stringify({mode:mode,seq:++seq,...(mode===\'AUTO\'?{route_id:routeId}:{})}));')
    s=replace(s,"window.addEventListener('blur',()=>{if(autoLease)selectMode('STOP');autoLease=false;});","window.addEventListener('blur',()=>{pendingMap=null;if(autoLease)selectMode('STOP');autoLease=false;});")
    s=replace(s,"window.addEventListener('pagehide',()=>{autoLease=false;});","window.addEventListener('pagehide',()=>{pendingMap=null;autoLease=false;});")
    s=replace(s,'const d=x.mode_status;document','const d=x.mode_status;currentModeStatus=d;currentModeAt=performance.now();document')
    s=replace(s,'const oldAttach=attachChannel;','const oldStop=stop; stop=function(){pendingMap=null;autoLease=false;currentModeStatus=null;currentModeAt=-Infinity;oldStop();};\nconst oldAttach=attachChannel;')
    s=replace(s,"const padStop=document.querySelector('[data-dir=STOP]');","const padStop=document.querySelector('[data-dir=STOP]');\nfor(const b of buttons)b.addEventListener('pointerdown',()=>{pendingMap=null;});\ndocument.getElementById('stop').addEventListener('click',()=>{pendingMap=null;});")
    s=replace(s,'def publish_mode(self,p,mode):','def publish_mode(self,p,mode,route_id=None):')
    s=replace(s,'stamp_ns=time.monotonic_ns(),mode=mode));','stamp_ns=time.monotonic_ns(),mode=mode,route_id=route_id));')
    s=replace(s,"self.stop('mode selected');self.mode_selected=mode;self.source.publish_mode(self,mode)","rid=x.get('route_id')\n                if mode=='AUTO' and (not isinstance(rid,str) or not re.fullmatch(r'[0-9a-f]{32}',rid)):return\n                self.stop('mode selected');self.mode_selected=mode;self.source.publish_mode(self,mode,rid)")
    return s

def route_receiver(s):
    if MARK in s:return s
    s=replace(s,'import json,math,time,sys','import json,math,time,sys\nfrom route_binding import valid_id # MAP_START_V5')
    s=replace(s,"if not isinstance(d,dict) or d.get('mode')!='PREVIEW_ONLY' or d.get('active') is not True:return None","if not isinstance(d,dict) or d.get('mode')!='PREVIEW_ONLY' or d.get('active') is not True or not valid_id(d.get('route_id')):return None")
    s=replace(s,'-2<=now-ts/1000<=1800','-2<=now-ts/1000<=120')
    s=replace(s,'return [float(x) for x in a]','return (d[\'route_id\'],[float(x) for x in a])')
    s=replace(s,'self.last=None; self.timer','self.last=None; self.published_ns=None; self.timer')
    s=replace(s,'self.last=a;m=Float64MultiArray();m.data=a or [];self.pub.publish(m)','''self.last=a
                self.published_ns=self.get_clock().now().nanoseconds if a else None
                m=Float64MultiArray();m.data=a[1] if a else [];self.pub.publish(m)''')
    s=replace(s,'dict(valid=a is not None,stamp_sec=st.sec,stamp_nanosec=st.nanosec)','dict(valid=a is not None,route_id=a[0] if a else None,published_ns=self.published_ns,goal=a[1][-2:] if a else None,stamp_sec=st.sec,stamp_nanosec=st.nanosec)')
    return s

def launcher(s):
    if MARK in s:return s
    return replace(s,"os.environ.get('GPSROBOT_ROUTE_MODE','normal-route')","'preview-route'").replace('# Integrated MANUAL S2 live / AUTO diagnostic only.','# MAP_START_V5: use dedicated route receiver exclusively.')

def install(home,download):
    app=home/'AndroidStudioProjects/GPSRobot/app/src/main/java/com/example/gpsrobot'
    live=download/'GPSRobot_Integrated_S2_V2'; full=download/'GPSRobot_FULL_INTEGRATION_V1'
    plan=[(app/'MainActivity.kt',main_activity),(app/'CameraPreviewScreen.kt',camera),(live/'live_manager_v3.py',manager),(live/'webrtc_integrated_v3.py',webrtc),(full/'preview_route.py',route_receiver),(live/'start_integrated_live.sh',launcher)]
    changes={}
    for p,fn in plan:
        original=p.read_text();new=fn(original)
        if p.suffix=='.py':ast.parse(new)
        if new!=original:changes[p]=new
    for d in (live,full):changes[d/'route_binding.py']=(HERE/'route_binding.py').read_text()
    backup=home/'GPSRobot_Backups'/('MAP_START_V5_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'));backup.mkdir(parents=True,mode=0o700)
    import json
    originals={}
    for idx,p in enumerate(changes):
        dest=backup/(str(idx)+'_'+p.name)
        if p.exists():shutil.copy2(p,dest);originals[p]=dest
        else:originals[p]=None
    (backup/'manifest.json').write_text(json.dumps({str(p):str(b) if b else None for p,b in originals.items()},indent=2))
    done=[]
    try:
        for p,new in changes.items():
            tmp=p.with_name(p.name+'.map_v5.tmp');tmp.write_text(new)
            if p.exists():shutil.copymode(p,tmp)
            os.replace(tmp,p);done.append(p);print('UPDATED',p.name)
    except Exception:
        for p in done:
            if originals[p]:shutil.copy2(originals[p],p)
            else:p.unlink(missing_ok=True)
        raise
    print('MAP START V5 PATCH OK | backup:',backup)

if __name__=='__main__':
    try:install(Path.home(),Path(subprocess.check_output(['xdg-user-dir','DOWNLOAD'],text=True).strip()))
    except (OSError,ValueError,SyntaxError,subprocess.SubprocessError) as e:sys.exit('PATCH STOP (check source): '+str(e))
