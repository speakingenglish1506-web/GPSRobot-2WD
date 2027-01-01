#!/usr/bin/env python3
"""Apply the GPSRobot LIVE preview request/ack upgrade. No AUTO motor path."""
import argparse,ast,hashlib,json,math,os,re,shutil,signal,struct,subprocess,sys,time,uuid
from datetime import datetime
from pathlib import Path

ROOT=Path.home()/"GPSRobot_Project"
ANDROID=Path.home()/"AndroidStudioProjects/GPSRobot"
RPP=ROOT/"navigation/real/gpsrobot_rpp_real_v4.py"
BRIDGE=ROOT/"firebase/firebase_ros_real_preview_v4.py"
BRIDGE5=ROOT/"firebase/firebase_ros_real_preview_v5.py"

def replace(s,old,new):
    if s.count(old)!=1: raise ValueError("Source mismatch: "+old[:160].replace("\n"," "))
    return s.replace(old,new,1)

def route_digest(points):
    if not isinstance(points,(list,tuple)) or not 4<=len(points)<=2000 or len(points)%2:
        raise ValueError("invalid route size")
    h=hashlib.sha256()
    for i,value in enumerate(points):
        if type(value) not in (int,float) or not math.isfinite(value) or abs(value)>(90 if i%2==0 else 180):
            raise ValueError("invalid waypoint")
        h.update(struct.pack("!d",float(value) if value else 0.0))
    return h.hexdigest()

def validate_preview(cmd,now):
    if not isinstance(cmd,dict):return "INVALID_OBJECT"
    try:
        if (cmd.get("mode")!="REAL_PREVIEW_V5" or
            cmd.get("action") not in ("PREVIEW_ROUTE_V5","PREVIEW_START_V5","PREVIEW_STOP_V5") or
            str(uuid.UUID(cmd["id"]))!=cmd["id"] or
            not isinstance(cmd.get("route_id"),str) or not re.fullmatch("[0-9a-f]{32}",cmd["route_id"])):
            return "INVALID_PREVIEW_REQUEST"
        stamp=cmd["created_at"]
        if type(stamp) not in (int,float) or not math.isfinite(stamp) or not -2<=now-stamp/1000<=12:
            return "EXPIRED_PREVIEW_REQUEST"
    except (KeyError,ValueError,TypeError,AttributeError,OverflowError):return "INVALID_PREVIEW_REQUEST"
    return "VALID"

def correlated_route(cmd,cloud):
    if not isinstance(cloud,dict) or cloud.get("mode")!="PREVIEW_ONLY" or cloud.get("active") is not True or cloud.get("route_id")!=cmd["route_id"]:
        raise ValueError("ROUTE_ID_MISMATCH")
    return route_digest(cloud.get("waypoints"))

def rpp_matches(rpp,digest,now):
    stamp=rpp.get("sample_monotonic_s")
    return (rpp.get("route_ready") is True and rpp.get("route_digest")==digest
            and type(stamp) in (int,float) and math.isfinite(stamp) and 0<=now-stamp<=.5)

def start_result(rpp,supervisor,digest,now):
    b=[]
    if not rpp_matches(rpp,digest,now):b.append("ROUTE_NOT_CONFIRMED")
    if not supervisor:b.append("SUPERVISOR_STALE")
    if rpp.get("state") not in ("ALIGN","ALIGN_WAIT_STOP","TRACK","BRAKE_CORNER","TURN_CORNER","BRAKE_GOAL","WAIT_STOP"):
        b.append(str(rpp.get("state","RPP_STALE")))
    if rpp.get("rearm_required") is not False:b.append("RPP_REARM_REQUIRED")
    if supervisor:
        listed=supervisor.get("blockers")
        if not isinstance(listed,list):b.append("SUPERVISOR_INVALID")
        else:
            for x in listed:
                if isinstance(x,str) and x not in ("LIVE_INTERFACE_NOT_APPROVED","AUTO_AUTH_PROTOCOL_NOT_CONNECTED"):
                    b.append(x)
        if supervisor.get("manual_moving") is not False:b.append("MANUAL_ACTIVE_OR_UNKNOWN")
    b=list(dict.fromkeys(b))
    return ("PREVIEW_START_BLOCKED" if b else "PREVIEW_START_READY_MOTOR_DISABLED",b)

def patch_rpp(s):
    if "# LIVE_PREVIEW_ACK_V5" in s:return s
    import inspect
    s=replace(s,"import math\n","import math\nimport hashlib\nimport struct\n\n# LIVE_PREVIEW_ACK_V5\n"+inspect.getsource(route_digest)+"\n")
    s=replace(s,"        self.plan = None\n        self.controller = Controller()","        self.plan = None\n        self.route_digest = None\n        self.controller = Controller()")
    s=replace(s,"        self.plan = None\n        self.controller.reset()","        self.plan = None\n        self.route_digest = None\n        self.controller.reset()")
    s=replace(s,"            self.plan = build_plan(pts)","            digest = route_digest(nums)\n            self.plan = build_plan(pts)\n            self.route_digest = digest")
    s=replace(s,'            "route_ready": self.plan is not None,','            "route_ready": self.plan is not None,\n            "route_digest": self.route_digest,\n            "sample_monotonic_s": time.monotonic(),')
    t=ast.parse(s)
    pubs=[n for n in ast.walk(t) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and n.func.attr=="create_publisher"]
    assert len(pubs)==2 and all(isinstance(n.args[1],ast.Constant) and n.args[1].value.startswith("/gpsrobot/diagnostics/") for n in pubs)
    return s

def patch_sender(s):
    if "// LIVE_PREVIEW_ACK_V5" in s:return s
    marker='    fun sendWaypoints(\n'
    addition=KO_SENDER
    return replace(s,marker,addition+"\n"+marker)

def patch_main(s):
    if "// LIVE_PREVIEW_ACK_V5" in s:return s
    s=replace(s,'    private var pendingStartUntil = 0L','    private var pendingStartUntil = 0L\n    private var previewRequestGeneration = 0 // LIVE_PREVIEW_ACK_V5')
    s=replace(s,'    private fun cancelPendingStart() {\n','    private fun cancelPendingStart() {\n        previewRequestGeneration++\n')
    s=replace(s,'    private fun clearPlannedRoute() {\n','    private fun clearPlannedRoute() {\n        previewRequestGeneration++\n')
    # Replace the entire LIVE route acknowledgement block, leaving OSRM and camera alone.
    start=s.index('                                liveRouteId = id\n')
    end=s.index('\n                            }\n                        }.addOnFailureListener',start)
    s=s[:start]+KO_ROUTE+s[end:]
    start=s.index('                    onStart = {\n                        val destination = confirmedPoint')
    end=s.index('\n\n                    onClear = {',start)
    s=s[:start]+KO_ACTIONS+s[end:]
    s=replace(s,'    private fun liveRouteRef() =',KO_STOP+'\n    private fun liveRouteRef() =')
    s=replace(s,'LIVE: gửi tuyến riêng, START dùng camera an toàn','LIVE: START kiểm tra AUTO; động cơ AUTO đang khóa')
    return s

def patch_bridge(s):
    if "# LIVE_PREVIEW_ACK_V5" in s:return s
    import inspect
    s=replace(s,'import argparse\n','import argparse\nimport hashlib\nimport json\nimport math\nimport re\nimport struct\nimport uuid\n\n# LIVE_PREVIEW_ACK_V5\n')
    marker='\n\nclass CommandNode(Node):'
    helpers="\n\n"+"\n".join(inspect.getsource(f) for f in (route_digest,validate_preview,correlated_route,rpp_matches,start_result))
    s=replace(s,marker,helpers+marker)
    s=replace(s,'        self.started_here = False\n','        self.started_here = False\n        self.preview_status = {}\n        self.create_subscription(String, "/gpsrobot/diagnostics/rpp_real_status_v4", lambda m:self.on_preview_status("rpp",m), 10)\n        self.create_subscription(String, "/gpsrobot/diagnostics/mode_supervisor_v1", lambda m:self.on_preview_status("supervisor",m), 10)\n')
    s=replace(s,'    def pump(self, seconds):\n',BRIDGE_METHODS+'\n    def pump(self, seconds):\n')
    old='''            check = validate(cmd)
            action = cmd.get('action')
            if check != 'VALID':
                outcome = 'REJECTED_' + check
            elif action == 'STOP':
                outcome = node.stop()
            elif action == 'WAYPOINTS':
                outcome = node.waypoints(cmd['waypoints'])
            elif action == 'START':
                outcome = 'REJECTED_REAL_MOTOR_DISABLED'
            else:
                outcome = 'REJECTED_ACTION' '''
    # Exact uploaded block has no trailing space.
    s=replace(s,old.rstrip(),'''            action = cmd.get('action')
            detail = {}
            if isinstance(action,str) and action in ("PREVIEW_ROUTE_V5","PREVIEW_START_V5","PREVIEW_STOP_V5"):
                check, outcome, detail = node.preview_request(cmd, fb)
            else:
                check = validate(cmd)
                if check != 'VALID':
                    outcome = 'REJECTED_' + check
                elif action == 'STOP':
                    outcome = node.stop()
                elif action == 'WAYPOINTS':
                    outcome = node.waypoints(cmd['waypoints'])
                elif action == 'START':
                    outcome = 'REJECTED_REAL_MOTOR_DISABLED'
                else:
                    outcome = 'REJECTED_ACTION' ''')
    s=replace(s,"                    'updated_at': {'.sv': 'timestamp'},\n","                    'updated_at': {'.sv': 'timestamp'},\n                    **detail,\n")
    s=replace(s,"print('GPSROBOT REAL PREVIEW | MOTOR DISABLED | START=' + ('ENABLED' if args.enable_start else 'DISABLED'))","print('GPSROBOT REAL PREVIEW V5 | START CHECK ONLY | MOTOR DISABLED')")
    return s

KO_SENDER = '    // LIVE_PREVIEW_ACK_V5: distinct actions, never sends the old START command.\n    fun sendAutoPreview(action: String, routeId: String, onResult: (Boolean, String) -> Unit) {\n        if (FirebaseAuth.getInstance().currentUser == null ||\n            action !in setOf("PREVIEW_ROUTE_V5", "PREVIEW_START_V5", "PREVIEW_STOP_V5") ||\n            !Regex("[0-9a-f]{32}").matches(routeId)) {\n            onResult(false, "Chưa đăng nhập hoặc yêu cầu LIVE không hợp lệ")\n            return\n        }\n        val ref = database.getReference("robot/real_preview_result_v4")\n        val id = UUID.randomUUID().toString()\n        var finished = false\n        lateinit var listener: ValueEventListener\n        lateinit var timeout: Runnable\n        fun complete(ok: Boolean, message: String) {\n            if (finished) return\n            finished = true\n            handler.removeCallbacks(timeout)\n            ref.removeEventListener(listener)\n            onResult(ok, message)\n        }\n        timeout = Runnable { complete(false, "ROS chưa phản hồi; AUTO vẫn khóa") }\n        listener = object : ValueEventListener {\n            override fun onDataChange(snapshot: DataSnapshot) {\n                if (snapshot.child("id").getValue(String::class.java) != id ||\n                    snapshot.child("action").getValue(String::class.java) != action ||\n                    snapshot.child("route_id").getValue(String::class.java) != routeId) return\n                val safe = snapshot.child("motor_enabled").getValue(Boolean::class.java) == false &&\n                    snapshot.child("executed").getValue(Boolean::class.java) == false\n                val valid = snapshot.child("validation").getValue(String::class.java) == "VALID"\n                val outcome = snapshot.child("outcome").getValue(String::class.java) ?: "UNKNOWN"\n                val message = snapshot.child("message").getValue(String::class.java) ?: outcome\n                val expected = when (action) {\n                    "PREVIEW_ROUTE_V5" -> outcome == "PREVIEW_ROUTE_CONFIRMED"\n                    "PREVIEW_START_V5" -> outcome == "PREVIEW_START_BLOCKED" || outcome == "PREVIEW_START_READY_MOTOR_DISABLED"\n                    "PREVIEW_STOP_V5" -> outcome == "PREVIEW_STOPPED"\n                    else -> false\n                }\n                complete(safe && valid && expected, if (safe) message else "Phản hồi không hợp lệ; AUTO vẫn khóa")\n            }\n            override fun onCancelled(error: DatabaseError) {\n                complete(false, "Không đọc được phản hồi ROS: ${error.message}")\n            }\n        }\n        ref.addValueEventListener(listener)\n        handler.postDelayed(timeout, 15000L)\n        commandRef.setValue(mapOf(\n            "id" to id, "action" to action, "mode" to "REAL_PREVIEW_V5",\n            "route_id" to routeId, "created_at" to ServerValue.TIMESTAMP\n        )).addOnFailureListener { error -> complete(false, "Không gửi được yêu cầu: ${error.localizedMessage}") }\n    }'

KO_ROUTE = '                                liveRouteId = id\n                                confirmedPoint = null\n                                pendingStartUntil = 0L\n                                startRouteId = null\n                                robotStatus = "Đã gửi tuyến; đang chờ RPP xác nhận..."\n                                val requestGeneration = ++previewRequestGeneration\n                                FirebaseCommandSender.sendAutoPreview("PREVIEW_ROUTE_V5", id) { success, message ->\n                                    if (!isFinishing && !isDestroyed && requestId == routeRequestId &&\n                                        requestGeneration == previewRequestGeneration &&\n                                        liveRouteId == id && selectedPoint == destination) {\n                                        confirmedPoint = if (success) destination else null\n                                        robotStatus = message\n                                    }\n                                }'

KO_ACTIONS = '                    onStart = {\n                        val id = liveRouteId\n                        val destination = confirmedPoint\n                        if (!previewMode || id == null || destination == null ||\n                            destination != selectedPoint || plannedRoute.size < 2) {\n                            robotStatus = "Cần tuyến LIVE đã được RPP xác nhận"\n                        } else {\n                            val generation = ++previewRequestGeneration\n                            robotStatus = "Đang kiểm tra điều kiện AUTO trên robot..."\n                            FirebaseCommandSender.sendAutoPreview("PREVIEW_START_V5", id) { _, message ->\n                                if (!isFinishing && !isDestroyed && generation == previewRequestGeneration && liveRouteId == id) {\n                                    robotStatus = message\n                                }\n                            }\n                        }\n                        false // diagnostic acknowledgement only; never arm or open camera automatically\n                    },\n                    onPause = { stopLivePreview() },\n                    onStop = { stopLivePreview() },'

KO_STOP = '    private fun stopLivePreview() {\n        val id = liveRouteId\n        cancelPendingStart()\n        liveRouteId = null\n        confirmedPoint = null\n        startRouteId = null\n        robotStatus = "Đã hủy yêu cầu AUTO; đang xóa tuyến LIVE..."\n        if (com.google.firebase.auth.FirebaseAuth.getInstance().currentUser != null) {\n            liveRouteRef().removeValue()\n        }\n        val generation = ++previewRequestGeneration\n        if (id != null) {\n            FirebaseCommandSender.sendAutoPreview("PREVIEW_STOP_V5", id) { _, message ->\n                if (!isFinishing && !isDestroyed && generation == previewRequestGeneration) robotStatus = message\n            }\n        } else {\n            robotStatus = "Không có tuyến LIVE; AUTO vẫn khóa"\n        }\n    }'

BRIDGE_METHODS = '    def on_preview_status(self,key,msg):\n        try:\n            d=json.loads(msg.data)\n            if not isinstance(d,dict) or d.get("motor_enabled") is not False: raise ValueError()\n            self.preview_status[key]=(time.monotonic(),d)\n        except (ValueError,TypeError):\n            self.preview_status.pop(key,None)\n\n    def current_preview(self,key,limit=.5):\n        item=self.preview_status.get(key)\n        return item[1] if item and 0<=time.monotonic()-item[0]<=limit else {}\n\n    def preview_request(self,cmd,fb):\n        check=validate_preview(cmd,time.time())\n        detail=dict(route_id=cmd.get("route_id"),motor_enabled=False)\n        def answer(code,message,blockers=None):\n            detail["message"]=message\n            detail["blockers"]=blockers or []\n            return check,code,detail\n        if check!="VALID":\n            return answer("REJECTED_"+check,"Yêu cầu LIVE không hợp lệ hoặc hết hạn; AUTO vẫn khóa")\n        action=cmd["action"]\n        if action=="PREVIEW_STOP_V5":\n            # Do not clear a newer route confirmed by a different request.\n            try:\n                current=fb.get("robot/route_preview_v1")\n                if (isinstance(current,dict) and current.get("active") is True\n                        and current.get("route_id")!=cmd["route_id"]):\n                    return answer("PREVIEW_STOP_ROUTE_CHANGED","Tuyến đã thay đổi; AUTO vẫn khóa")\n            except Exception:\n                pass # fail closed: clearing the preview is safe\n            sent=time.monotonic()\n            self.stop() # clears preview route only, never the live MANUAL STOP latch\n            end=sent+2.\n            while time.monotonic()<end:\n                self.pump(.1)\n                r=self.current_preview("rpp")\n                stamp=r.get("sample_monotonic_s")\n                if (type(stamp) in (int,float) and sent<=stamp<=time.monotonic()\n                        and r.get("route_ready") is False and r.get("route_digest") is None):\n                    return answer("PREVIEW_STOPPED","RPP đã xác nhận xóa tuyến LIVE; AUTO vẫn khóa")\n            return answer("PREVIEW_STOP_UNCONFIRMED","Đã gửi STOP xem thử; chưa nhận xác nhận RPP, AUTO vẫn khóa")\n        try:\n            cloud=fb.get("robot/route_preview_v1")\n            digest=correlated_route(cmd,cloud)\n        except (ValueError,TypeError,KeyError,OverflowError):\n            return answer("PREVIEW_ROUTE_REJECTED","Tuyến LIVE không khớp; xác nhận lại tuyến")\n        except Exception:\n            return answer("PREVIEW_ROUTE_READ_FAILED","Không đọc được tuyến Firebase; AUTO vẫn khóa")\n        if action=="PREVIEW_ROUTE_V5":\n            if not rpp_matches(self.current_preview("rpp"),digest,time.monotonic()):\n                if self.waypoints(cloud["waypoints"])!="ROUTE_SENT_REAL_PREVIEW":\n                    return answer("PREVIEW_ROUTE_REJECTED","Không có đúng một node nhận waypoint")\n                end=time.monotonic()+2.0\n                while time.monotonic()<end:\n                    self.pump(.1)\n                    if rpp_matches(self.current_preview("rpp"),digest,time.monotonic()):break\n            if not rpp_matches(self.current_preview("rpp"),digest,time.monotonic()):\n                return answer("PREVIEW_ROUTE_NOT_CONFIRMED","RPP chưa xác nhận đúng tuyến; AUTO vẫn khóa")\n            return answer("PREVIEW_ROUTE_CONFIRMED","RPP đã xác nhận tuyến LIVE. START chỉ kiểm tra AUTO.")\n        self.pump(.1)\n        rpp=self.current_preview("rpp")\n        supervisor=self.current_preview("supervisor",.8)\n        outcome,blockers=start_result(rpp,supervisor,digest,time.monotonic())\n        labels={"ROUTE_NOT_CONFIRMED":"RPP chưa xác nhận tuyến",\n                "GPS_INVALID":"GPS chưa hợp lệ","GNSS_INVALID_OR_STALE":"GPS mất hoặc dữ liệu cũ",\n                "HEADING_NOT_ALIGNED":"Hướng ENU chưa căn chỉnh",\n                "HEADING_NOT_ALIGNED_OR_STALE":"Hướng ENU chưa sẵn sàng",\n                "HEADING_NOT_INDEPENDENTLY_VERIFIED":"Hướng tuyệt đối chưa kiểm chứng",\n                "IMU_INVALID_OR_STALE":"IMU mất hoặc dữ liệu cũ",\n                "IMU_INVALID":"IMU chưa hợp lệ",\n                "SUPERVISOR_STALE":"Mất trạng thái bộ phân quyền",\n                "MANUAL_ACTIVE_OR_UNKNOWN":"MANUAL chưa dừng",\n                "RPP_REARM_REQUIRED":"Cần xác nhận tuyến mới"}\n        reasons=list(dict.fromkeys(labels.get(b,labels.get(b.removeprefix("RPP_"),b)) for b in blockers))\n        message=("AUTO chưa sẵn sàng: "+", ".join(reasons)) if blockers else "Kiểm tra AUTO đạt điều kiện xem thử"\n        return answer(outcome,message+". Động cơ AUTO vẫn khóa.",blockers)'

def self_test():
    now=1000.
    rid="a"*32
    cmd=dict(id=str(uuid.uuid4()),action="PREVIEW_START_V5",mode="REAL_PREVIEW_V5",route_id=rid,created_at=now*1000)
    cloud=dict(mode="PREVIEW_ONLY",active=True,route_id=rid,waypoints=[18.75,105.69,18.751,105.691])
    d=correlated_route(cmd,cloud)
    assert validate_preview(cmd,now)=="VALID"
    assert validate_preview(dict(cmd,created_at=(now-20)*1000),now)!="VALID"
    assert validate_preview(dict(cmd,action="START"),now)!="VALID"
    try:correlated_route(cmd,dict(cloud,route_id="b"*32));raise AssertionError()
    except ValueError:pass
    for points in ([0.,1.,float("nan"),2.], [0,1,2], [91.,0.,0.,0.]):
        try:route_digest(points);raise AssertionError()
        except ValueError:pass
    assert d==route_digest(cloud["waypoints"]) and d!=route_digest([18.75,105.69,18.751,105.692])
    r=dict(route_ready=True,route_digest=d,sample_monotonic_s=now,state="HEADING_NOT_ALIGNED",rearm_required=False)
    sup=dict(blockers=["HEADING_NOT_ALIGNED_OR_STALE","LIVE_INTERFACE_NOT_APPROVED","AUTO_AUTH_PROTOCOL_NOT_CONNECTED"],manual_moving=False)
    assert start_result(r,sup,d,now)[0]=="PREVIEW_START_BLOCKED"
    assert start_result(dict(r,state="TRACK"),dict(sup,blockers=[]),d,now)[0]=="PREVIEW_START_READY_MOTOR_DISABLED"
    assert start_result(dict(r,state="TRACK"),dict(sup,blockers=[]),"wrong",now)[0]=="PREVIEW_START_BLOCKED"
    assert start_result(dict(r,state="TRACK"),dict(sup,blockers=[]),d,now+.51)[0]=="PREVIEW_START_BLOCKED"
    assert start_result(dict(r,state="TRACK"),dict(sup,blockers=[],manual_moving=True),d,now)[0]=="PREVIEW_START_BLOCKED"
    print("APP PROTOCOL: PASS route identity, freshness, START disabled, heading block, manual block",flush=True)

def atomic(path,data):
    tmp=path.with_name("."+path.name+".install_tmp")
    tmp.write_text(data,encoding="utf-8");tmp.replace(path)

def pids_for(path):
    matches=[]
    for p in Path("/proc").iterdir():
        if not p.name.isdecimal():continue
        try:
            if p.stat().st_uid!=os.getuid():continue
            args=(p/"cmdline").read_bytes().split(b"\0")
            if not args or "python" not in Path(os.fsdecode(args[0])).name:continue
            cwd=(p/"cwd").resolve()
            for a in args[1:]:
                if a and not a.startswith(b"-"):
                    q=Path(os.fsdecode(a))
                    q=q if q.is_absolute() else cwd/q
                    if q.resolve()==path.resolve():
                        matches.append(int(p.name));break
        except (OSError,ValueError,RuntimeError):pass
    return matches

def nodes():
    return subprocess.check_output(["ros2","node","list"],text=True,timeout=15).splitlines()

def stop_node(paths,name,interrupt=False):
    pp=list(dict.fromkeys(pid for path in paths for pid in pids_for(path)))
    if len(pp)>1:raise RuntimeError("Multiple processes: "+name)
    if not pp and name in nodes():raise RuntimeError("Node process not identified: "+name)
    for pid in pp:
        try:os.kill(pid,signal.SIGINT if interrupt else signal.SIGTERM)
        except ProcessLookupError:pass
    deadline=time.monotonic()+15
    while time.monotonic()<deadline:
        if not any(pids_for(path) for path in paths) and name not in nodes():return
        time.sleep(.3)
    raise RuntimeError("Old process/node still present: "+name)

def adb_install(apk):
    candidates=[shutil.which("adb")]
    for env in ("ANDROID_HOME","ANDROID_SDK_ROOT"):
        if os.environ.get(env):candidates.append(str(Path(os.environ[env])/"platform-tools/adb"))
    candidates.append(str(Path.home()/"Android/Sdk/platform-tools/adb"))
    adb=next((p for p in candidates if p and Path(p).is_file()),None)
    if not adb:
        print("Phone install: ADB not found. APK ready for manual install.",flush=True);return
    try:
        rows=subprocess.check_output([adb,"devices"],text=True,timeout=10).splitlines()
        online=[line.split()[0] for line in rows[1:] if len(line.split())==2 and line.split()[1]=="device"]
        if len(online)!=1:
            print("Phone install: connect one authorized Android device, or install APK manually.",flush=True);return
        subprocess.run([adb,"-s",online[0],"install","-r",str(apk)],check=True,timeout=90)
        print("ANDROID APP UPDATE: PASS",flush=True)
    except (subprocess.CalledProcessError,subprocess.TimeoutExpired):
        print("Phone install not confirmed; APK remains available. No uninstall attempted.",flush=True)

def install():
    self_test()
    if os.environ.get("ROS_DOMAIN_ID")!="77" or not shutil.which("ros2"):
        raise SystemExit("Source ROS Jazzy and export ROS_DOMAIN_ID=77 first")
    app=ANDROID/"app/src/main/java/com/example/gpsrobot"
    main=app/"MainActivity.kt";sender=app/"FirebaseCommandSender.kt"
    gradle=ANDROID/"gradlew"
    for p in (main,sender,gradle,RPP,BRIDGE):
        if not p.is_file():raise SystemExit("Missing: "+str(p))
    originals={p:p.read_text(encoding="utf-8") for p in (main,sender,RPP,BRIDGE)}
    new_main=patch_main(originals[main]);new_sender=patch_sender(originals[sender])
    new_rpp=patch_rpp(originals[RPP]);new_bridge=patch_bridge(originals[BRIDGE])
    compile(new_rpp,str(RPP),"exec");compile(new_bridge,str(BRIDGE5),"exec")
    tree=ast.parse(new_bridge)
    pubs=[n for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and n.func.attr=="create_publisher"]
    assert len(pubs)==1 and isinstance(pubs[0].args[1],ast.Constant) and pubs[0].args[1].value=="/gpsrobot/nav/waypoints"
    if BRIDGE5.exists() and BRIDGE5.read_text()!=new_bridge:raise SystemExit("V5 bridge differs; not overwriting")
    nlist=nodes()
    for paths,node in (((RPP,),"/gpsrobot_rpp_real_v4"),((BRIDGE,BRIDGE5),"/gpsrobot_firebase_real_preview_v4")):
        pp=list(dict.fromkeys(pid for path in paths for pid in pids_for(path)))
        if len(pp)>1 or (node in nlist and not pp):
            raise SystemExit("Cannot uniquely identify "+node+"; no changes made.")
    backup=ROOT/"backups"/("APP_AUTO_PREVIEW_V5_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    backup.mkdir(parents=True)
    for p in originals:shutil.copy2(p,backup/p.name)
    print("BACKUP:",backup,flush=True)
    log=ROOT/"logs"/"app_auto_preview_v5_build.log";log.parent.mkdir(exist_ok=True)
    # Build before touching any running ROS process.
    try:
        atomic(main,new_main);atomic(sender,new_sender)
        print("Building Android debug APK (see "+str(log)+")...",flush=True)
        with log.open("w") as f:
            subprocess.run(["bash",str(gradle),":app:assembleDebug"],cwd=ANDROID,stdout=f,stderr=subprocess.STDOUT,check=True,timeout=900)
        apk=ANDROID/"app/build/outputs/apk/debug/app-debug.apk"
        if not apk.is_file():raise RuntimeError("Debug APK not found")
    except (OSError,subprocess.CalledProcessError,subprocess.TimeoutExpired,RuntimeError):
        for p in (main,sender):atomic(p,originals[p])
        print("ANDROID BUILD FAILED; original App source restored; ROS unchanged.")
        if log.is_file():print("\n".join(log.read_text(errors="replace").splitlines()[-50:]))
        raise SystemExit(1)
    download=Path(subprocess.check_output(["xdg-user-dir","DOWNLOAD"],text=True).strip())
    apk_out=download/"GPSRobot_AUTO_PREVIEW_V5.apk"
    shutil.copy2(apk,apk_out)
    print("ANDROID BUILD: PASS | APK:",apk_out,flush=True)
    # Stop the original command preview first; its shutdown clears prior route.
    stop_node((BRIDGE,BRIDGE5),"/gpsrobot_firebase_real_preview_v4",True)
    stop_node((RPP,),"/gpsrobot_rpp_real_v4")
    atomic(RPP,new_rpp);atomic(BRIDGE5,new_bridge)
    with (ROOT/"logs/rpp_real_v4.log").open("ab") as f:
        rp=subprocess.Popen([sys.executable,"-u",str(RPP)],stdout=f,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True)
    deadline=time.monotonic()+18
    while time.monotonic()<deadline:
        if rp.poll() is not None:raise SystemExit("RPP exited; inspect rpp_real_v4.log")
        if "/gpsrobot_rpp_real_v4" in nodes():break
        time.sleep(.4)
    else:raise SystemExit("RPP node discovery failed")
    print("RPP ROUTE ACK: INSTALLED | PID:",rp.pid,flush=True)
    adb_install(apk_out)
    print("FIREBASE V5: starting existing login flow. Reconfirm route on updated App.",flush=True)
    print("MANUAL, ESP32, GROUND4, C920 and EKF unchanged. No AUTO motor publisher.",flush=True)
    # Preserve original authentication code and keep password entry in user's terminal.
    os.execv(sys.executable,[sys.executable,"-u",str(BRIDGE5)])

if __name__=="__main__":
    p=argparse.ArgumentParser()
    g=p.add_mutually_exclusive_group(required=True)
    g.add_argument("--self-test",action="store_true")
    g.add_argument("--install",action="store_true")
    a=p.parse_args()
    if a.self_test:self_test()
    else:install()
