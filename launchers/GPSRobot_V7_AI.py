#!/usr/bin/env python3
"""GPSRobot V7 • thử có người giữ nút, ROS 2 Jazzy, domain 77.
Mặc định Enter = DRY. Dùng --self-test để thử thuật toán ngoại tuyến.
Thêm --straight-3m để tạo đích cách 3 m phía trước thay cho tuyến trên App.
Giữ nguồn ĐỘNG CƠ TẮT khi khởi động. Chỉ dùng sân kín, phẳng, trống,
có người giám sát tại chỗ và ngắt nguồn độc lập. Không chạy ngoài giao thông.
Tuyến App V5 và START xem trước không cấp quyền chạy. Chỉ giữ nút riêng
trong trang WebRTC của phiên LIVE mới yêu cầu AUTO. Nhả nút để dừng.
Đọc --guide trước khi sử dụng. Mã thử nghiệm chưa nghiệm thu trên xe.
"""
import argparse, collections, contextlib, fcntl, hashlib, importlib.util, json, math
import os, re, secrets, signal, stat, struct, subprocess, sys, time
from pathlib import Path

AI = True
HOME = Path.home()
ROOT = HOME / "GPSRobot_Project"
SELF = Path(__file__).resolve()
V6 = ROOT / "launch/gpsrobot_one_launch_v6.py"
BRIDGE = HOME / "GPSRobot_ESP32/ros2_bridge/gpsrobot_serial_bridge_speed_s2.py"
CORE = ROOT / "navigation/real/rpp_core_v4.py"
GPS = ROOT / "sensors/gpsrobot_gnss_ros_v3.py"
VISION = ROOT / "vision"
APP = ROOT / "firebase/firebase_ros_real_preview_v5.py"
AIROOT = HOME / "GPSRobot_AI"
AIPY = AIROOT / ".venv-road/bin/python"
WEBPY = ROOT / ".venv_webrtc/bin/python"
SYS = "/usr/bin/python3"
DEVICES = ["/dev/gpsrobot_"+s for s in ("esp32","imu","gps","camera")]
RAW = "/gpsrobot/camera/image_raw/compressed"
HUD = "/gpsrobot/diagnostics/auto_v7"
CLOUD = "/gpsrobot/control/route_grant_v7"
S2 = "/gpsrobot/diagnostics/serial_v7"
ROAD = "/gpsrobot/ai/status_v7"
OVERLAY = "/gpsrobot/ai/preview_v7/compressed"
MAN = "/gpsrobot/control/manual_speed_request_v1"
ZERO = (0.,0.)
RUN = {"ALIGN","ALIGN_WAIT_STOP","TRACK","BRAKE_CORNER","TURN_CORNER","BRAKE_GOAL","WAIT_STOP"}
MAX_V=.10
MAX_W=.30
MAX_LEN=8.
# Conservative trial screens. These are not GNSS accuracy guarantees.
MAX_SIGMA=1.0
MAX_START=.65
MAX_DEVIATION=.75
MAX_AUTO_SEC=110.
STRAIGHT=os.environ.get('V7_STRAIGHT')=='1' and sys.argv[1:2]==['--child-v7']
LOG_HEARTBEAT=.30
HOLD_TTL=.25
def clock(): return time.monotonic()
def ok(x, why):
    if not x: raise ValueError(why)
def finite(*xs):
    try: return all(type(x) in (float,int) and math.isfinite(x) for x in xs)
    except OverflowError: return False
def age(t, now, ttl): return finite(t,now) and 0 <= now-t <= ttl
def wrap(x): return math.atan2(math.sin(x),math.cos(x))
def sha(path):
    with open(path,"rb") as f:return hashlib.file_digest(f,"sha256").hexdigest()
def load(name,path):
    sys.path.insert(0,str(path.parent))
    spec=importlib.util.spec_from_file_location(name,path)
    mod=importlib.util.module_from_spec(spec)
    sys.modules[name]=mod
    spec.loader.exec_module(mod)
    return mod
def wire(obj):
    return json.dumps(obj,separators=(',',':'),allow_nan=False,ensure_ascii=False)
def obj(s):
    d=json.loads(s)
    ok(isinstance(d,dict),'FORMAT')
    return d
def wallstamp(m):
    return m.header.stamp.sec*10**9 + m.header.stamp.nanosec
def fresh_header(node,m,limit):
    k=wallstamp(m)
    ok(k>0 and 0 <= node.get_clock().now().nanoseconds-k <= int(limit*1e9),'STAMP')
    return k
def ident(p):
    x=os.stat(p)
    ok(stat.S_ISCHR(x.st_mode) and os.access(p,os.R_OK|os.W_OK),"Không truy cập được "+p)
    return (os.path.realpath(p),x.st_dev,x.st_ino,x.st_rdev)
def check_unique(node,topic,name):
    a=node.get_publishers_info_by_topic(topic)
    return len(a)==1 and a[0].node_name==name and a[0].node_namespace=='/'
def route_hash(points):
    ok(isinstance(points,(list,tuple)) and 4<=len(points)<=2000 and len(points)%2==0,'ROUTE_SIZE')
    h=hashlib.sha256()
    for i,v in enumerate(points):
        ok(finite(v) and abs(v)<=(90 if i%2==0 else 180),'COORDINATE')
        h.update(struct.pack('!d',float(v) if v else 0.0))
    return h.hexdigest()
def getcore():
    ok(sha(CORE)=='7e5bfc0970f99dd98dc3d7bad461651976e476cbf93a71de1cc6e218a579977f','RPP Core khác bản V4')
    for filename,expected in [('path_geometry.py','222b6443f7fb1588090f0471a59ed3c33eebd2f5bf5fdaf56e632b77f9fccdc7'),
                              ('speed_plan.py','609e8ac7449381d67b0e3672931e95b0d366e3777c95c430e0451a7de63cebb2')]:
        ok(sha(CORE.parents[1]/'gpsrobot_system_rpp_v2'/filename)==expected,'Khác bản '+filename)
    c=load("_v7core",CORE)
    c.CFG=dict(c.CFG,max_linear_velocity=MAX_V,max_angular_velocity=MAX_W,
               max_wheel_velocity=.16,max_lateral_acceleration=.08)
    class TrialPlan(c.SpeedPlan):
        def speed(self,s):
            # The +/-0.20 m curvature stencil straddles a mandatory, stationary
            # pivot. Use only the outbound envelope when leaving that pivot.
            # Controller.step still applies point curvature, accel and braking.
            v=super().speed(s)
            for corner,*_ in self.corners:
                if corner<s<corner+.20:
                    v=min(MAX_V,super().speed(corner+.20))
                    break
            for i,end in enumerate(self.stop_s):
                if s<end:
                    gap=end-s-(.20 if i<len(self.corners) else .80)
                    return min(v,.08 if gap<.25 else .09 if gap<.55 else MAX_V)
            return v
    c.SpeedPlan=TrialPlan
    return c

def guide():
    print(__doc__)
    print("""1. Tắt các phiên cũ bằng Ctrl+C. Kết nối các thiết bị như V6. Bật nguồn logic,
   để nguồn động cơ tắt. Chỉ chạy một file. Không sửa dự án, không nạp ESP32.
2. Enter chạy DRY. Để thử LIVE cần phương vị địa lý của một đường thẳng đã đo
   độc lập, chiều tiến, tính theo độ từ Bắc thật theo chiều kim đồng hồ.
   Nhập LIVE <phương_vị> <độ_bất_định> <nguồn_đo> khi được hỏi. Không đoán số.
   Xác nhận này cũng cho phép giảm GSV tạm thời khi nhận diện được chùm 1 Hz.
   Có thể dùng --keep-gsv để giữ nguyên. Không ghi SAVECONFIG.
3. Đăng nhập Firebase như V6. Khi hoàn tất khởi động, chờ xe đứng yên đến
   MANUAL_READY trên terminal (giữ yên ít nhất 20 giây để hiệu chỉnh IMU).
   Nếu báo GPS_SIGMA_HIGH hay GNSS_EPOCH_WARMUP kéo dài, chưa thử chạy.
   Kiểm tra STOP, người giám sát và ngắt nguồn.
   Chỉ bật nguồn động cơ khi đã sẵn sàng. Mở Camera trên App, START VIDEO.
4. Căn hướng như V6. Dùng MANUAL tiến thẳng dọc đường chuẩn ở 0,25 đến 0,30 m/s
   nếu đủ khoảng trống. Hiệu chuẩn riêng với tuyến AUTO, cần baseline tối thiểu
   8 m và có thể dài hơn nhiều theo độ bất định. Không cố chạy cho đủ số mét.
   Quan sát lý do, baseline và chờ EXTERNAL_REFERENCE_PASS.
   Khi hướng đã xác minh, nhả nút và chờ dừng hẳn. Mốc có hiệu lực tối đa 120 s.
   Nếu GPS, encoder hay địa hình không đạt, dừng và ngắt nguồn.
5. Với --straight-3m, giữ nguyên màn hình Camera và nhả hết nút. Chương trình
   tạo một đích 3 m phía trước sau xác minh, khi đã dừng. Dự kiến dừng sau
   khoảng 2,2 m trong mô phỏng lý tưởng, không phải bài đo quãng đường. Không gửi tuyến
   App trong chế độ này. Mọi lệnh bản đồ mới hủy lượt thử. Chỉ thử một lượt,
   muốn làm lại hãy khởi động phiên mới. Firebase vẫn phải kết nối.
   Không có --straight-3m thì gửi tuyến LIVE mới từ vị trí hiện tại trên App V5.
   Chọn đoạn thẳng 3 đến 5 m. START trên bản đồ chỉ xem trước. Vào Camera, START VIDEO,
   kiểm tra mã tuyến, khoảng cách, hướng, đường trống và trạng thái READY.
   GIỮ AUTO V7 để chạy. Nhả tay, bấm STOP hoặc mất kênh sẽ hủy AUTO.
   Sau dừng hãy nhả mọi nút, chờ đứng yên và gửi lại tuyến mới nếu dùng App. Muốn đổi
   sang MANUAL cần nhả, chờ đứng yên và bấm lại. Không tự tiếp tục.
6. Mất USB, lỗi S2 hoặc STOP toàn cục cần dừng phiên. Khi có bất thường, cắt
   nguồn động cơ trực tiếp. Tắt nguồn động cơ trước Ctrl+C. Đợi phiên cũ thoát
   trước khi chạy file kia. Nhật ký ở ~/GPSRobot_Project/logs/AUTO_V7_*/.
Giới hạn thử nghiệm: 2 đến 8 m, tối đa 0,10 m/s, 0,30 rad/s khi xoay,
0,15 rad/s khi tiến. Sai số đầu tuyến tối đa 0,65 m, lệch ngang 0,75 m,
sigma GPS mỗi trục tối đa 1 m. V4 bắt đầu dừng khi còn khoảng 0,8 m tới đích,
dung sai đích 1 m. Đây là ngưỡng chặn, không bảo đảm sai số thật.
GPS_SIGMA_HIGH: thử chỗ thoáng, kiểm tra anten, chưa đi hiệu chuẩn.
GNSS_EPOCH_WARMUP kéo dài: xem số mẫu, quãng ngắt trong terminal và gnss.log.
Parser V4 của dự án nhận BESTNAVA SINGLE/WGS84. Không suy ra trạng thái RTK.
WAIT_IMU_BIAS: để xe đứng yên. S2_WAIT_PONG_OR_STATE: đọc ground.log.
WAIT_NEW_ROUTE: gửi lại tuyến. WAIT_VIDEO_RELEASE: mở video, nhả hết nút.
Nếu READY biến mất hãy xem lý do trên terminal, không ép xe chạy.
Bản AI cần môi trường .venv-road và hai trọng số gốc trong ~/GPSRobot_AI/models.
Mặt đường, ổ gà và vật cản chỉ hỗ trợ quan sát và chặn AUTO. Không tự né,
không suy ra vạch làn hay khoảng cách mét. MANUAL vẫn cần người điều khiển.
Không được dùng các bộ lọc phần mềm thay cho nút cắt nguồn độc lập.""")

# Startup time from successful, strictly increasing epochs. Silence during warmup
# is measured from last unique epoch, never from a not-yet-published fix.
class EpochGate:
    def __init__(self):
        self.last_epoch=self.last_rx=self.best=self.lag=self.last_gap=None
        self.gaps=0
        self.ready=False
        self.warm=collections.deque(maxlen=96)
    def interrupt(self):
        self.warm.clear()
        self.ready=False
    def quiet(self,t):
        return self.last_rx is None or not age(self.last_rx,t,.35)
    def observe(self,epoch,rx):
        if not finite(epoch,rx):
            self.interrupt()
            return False,"GNSS_BAD_EPOCH"
        if self.last_epoch is not None:
            if epoch==self.last_epoch:
                if self.quiet(rx):self.interrupt()
                return False,"GNSS_DUPLICATE_EPOCH"
            if epoch<self.last_epoch or rx<=self.last_rx:
                self.interrupt()
                return False,"GNSS_EPOCH_REVERSED"
            if epoch-self.last_epoch>.350001 or self.quiet(rx):
                self.last_gap=rx-self.last_rx;self.gaps+=1
                self.interrupt()
        self.last_epoch,self.last_rx=epoch,rx
        phase=rx-epoch
        if self.best is not None and self.best-phase>.2:self.interrupt()
        self.best=phase if self.best is None else min(self.best,phase)
        self.lag=max(0.,phase-self.best)
        if self.lag>.35:
            self.interrupt()
            return False,"GNSS_EPOCH_BACKLOG"
        if not self.ready:
            self.warm.append((epoch,rx,phase))
            while len(self.warm)>1 and rx-self.warm[1][1]>=3.:self.warm.popleft()
            esp=epoch-self.warm[0][0]
            span=rx-self.warm[0][1]
            if (span>=3. and len(self.warm)>=20 and abs(esp-span)<=.15
                    and max(a[2] for a in self.warm)-min(a[2] for a in self.warm)<=.25):
                self.ready=True
                self.warm.clear()
            else:return False,"GNSS_EPOCH_WARMUP"
        return True,"GNSS_EPOCH_FRESH_RELATIVE"

def is_gsv(row):
    if not re.fullmatch(rb'\$[A-Z]{2}GSV,[^*$]+\*[0-9A-Fa-f]{2}',row):return False
    x=0
    for b in row[1:-3]:x^=b
    return x==int(row[-2:],16)
def gsv_burst(rows):
    groups=[]
    for t,row in rows:
        if not is_gsv(row):continue
        if not groups or t-groups[-1][1]>.42:groups.append([t,t,0])
        groups[-1][1]=t
        groups[-1][2]+=len(row)+2
    return (len(groups)>=4 and all(.85<b[0]-a[0]<1.15 for a,b in zip(groups,groups[1:]))
            and all(x[2]>=850 and x[1]-x[0]<=.40 for x in groups[1:-1]))
def run_gps():
    g=load('_v7gps',GPS)
    g._GPSRobotEpochGate=EpochGate
    class G(g.GNSS):
        def report(self,valid,reason,**kw):
            gate=self._epoch_gate
            if reason=="WAITING_OR_STALE" and not gate.quiet(clock()):return
            if valid and (not gate.ready or gate.quiet(clock()) or not finite(
                    kw.get('x'),kw.get('y'),kw.get('sigma_e'),kw.get('sigma_n'))):
                valid=False;reason="GNSS_NOT_READY"
            kw.update(warm_count=len(gate.warm),
                      warm_span_s=gate.warm[-1][1]-gate.warm[0][1] if gate.warm else 0.,
                      last_gap_s=gate.last_gap,gaps=gate.gaps,
                      gsv_suppression_requested=self.changed,transport_revision='V7')
            super().report(valid,reason,**kw)
        def read_gps(self):
            gate=self._epoch_gate
            if gate.ready and gate.quiet(clock()):
                gate.interrupt()
                self.last_valid=None
                self.report(False,'GNSS_GAP_350MS')
                self._last_wait_report=clock()
            super().read_gps()
        def probe(self):
            self.changed=False
            if os.environ.get('V7_GSV')!='yes':return
            deadline=clock()+5.1
            rows=[];partial=b''
            while clock()<deadline and g.rclpy.ok():
                buf=partial+self.ser.read(min(16384,self.ser.in_waiting))
                parts=buf.split(b'\n'); partial=parts.pop()[-4096:]
                rows.extend((clock(),s.strip()) for s in parts)
                time.sleep(.004)
            if gsv_burst(rows) and g.rclpy.ok():
                print("GSV burst 1 Hz detected. Requesting temporary UNLOG GPGSV only.",flush=True)
                self.changed=True
                self.ser.write(b'UNLOG GPGSV\r\n')
                self.ser.flush()
                time.sleep(.25)
            else:print("No confirmed GSV burst. No GSV change.",flush=True)
            self.ser.reset_input_buffer()
    g.rclpy.init(args=[])
    n=G()
    try:
        n.probe()
        g.rclpy.spin(n)
    finally:
        try:
            if getattr(n,'changed',False) and n.ser.is_open:
                n.ser.write(b'GPGSV 1\r\n');n.ser.flush()
                print("GPGSV 1 restore requested.",flush=True)
        finally:
            n.ser.close();n.destroy_node()
            if g.rclpy.ok():g.rclpy.shutdown()

# Validate the manual-stage S2 wire constraints including the firmware's grid.
def s2pair(v,w,state):
    ok(finite(v,w) and 0<=v<=MAX_V+1e-8 and abs(w)<=MAX_W+1e-8,"RPP_RANGE")
    ok(state in RUN,'RPP_STATE')
    if state in ('ALIGN','TURN_CORNER'):
        ok(v==0.,'PIVOT_WHILE_MOVING')
        if abs(w)<.001:return ZERO
        return 0.,math.copysign(min(30,max(20,round(100*abs(w))))/100.,w)
    if state!='TRACK' or v<.08-1e-8:return ZERO
    cm=min(10,math.floor(v*100+1e-7))
    # Reduce both components before clipping the steering command. Reject
    # a requested curve that the bridge cannot track at its minimum speed.
    k=w/v
    if abs(k)>.00001:cm=min(cm,math.floor(15/abs(k)+1e-7))
    ok(8<=cm<=10,'CURVE_OUTSIDE_S2')
    return cm/100.,round(max(-.15,min(.15,k*cm/100.)),4)

def validate_gps(d,t):
    return (d.get("valid") is True and d.get("epoch_ready") is True and
            d.get('reason')=='ENU_PREVIEW' and d.get('transport_revision')=='V7' and
            d.get('transport_version')=='GNSS_FRESHNESS_V1' and d.get('doppler_valid') is True and
            finite(*(d.get(k) for k in ('sigma_e','sigma_n','x','y','speed','doppler_sd','gnss_epoch_s','epoch_lag_growth_s'))) and
            0<d['sigma_e']<=MAX_SIGMA and 0<d['sigma_n']<=MAX_SIGMA and
            0<=d['speed']<=.5 and 0<d['doppler_sd']<=.1 and
            0<=d['epoch_lag_growth_s']<=.35 and age(d.get('sample_monotonic_s'),t,.35-d['epoch_lag_growth_s']))
def heading_ok(h,gen,now):
    return (type(gen) is int and h.get("generation")==gen and
            all(h.get(k) is True for k in ('valid','aligned','position_crosschecked','independently_verified','heading_sent_to_global_ekf'))
            and age(h.get("sample_monotonic_s"),now,.25) and finite(h.get("yaw_enu_rad"),
              h.get("reference_uncertainty_deg"),h.get("reference_error_deg")) and
            h['reason']=='EXTERNAL_REFERENCE_PASS' and 0<h['reference_uncertainty_deg']<5
            and 0<=h['reference_error_deg']<=5-h['reference_uncertainty_deg'])
def state_line(s):
    d=dict(e.split('=',1) for e in s.split(',')[1:])
    z=tuple(int(d[k]) for k in ('mode','count1','count2','pwm1','pwm2'))
    r=tuple(float(d[k]) for k in ('rpm1','rpm2'))
    ok(z[0] in (0,1,2) and all(abs(v)<=60 for v in z[3:]) and finite(*r),'BAD_ESP_STATE')
    return z[:3]+(z[0]==0 and z[3:]==(0,0) and max(map(abs,r))<.01,)
def parse_ref(s):
    fields=s.split(maxsplit=3)
    ok(len(fields)==4 and fields[0]=='LIVE' and len(fields[3].strip())>=4 and len(fields[3])<=100,'LIVE <độ> <độ bất định> <nguồn đo>')
    a,b=[float(x.replace(',','.')) for x in fields[1:3]]
    ok(finite(a,b) and 0<=a<360 and 0<b<5,'Phương vị [0,360), bất định (0,5) độ')
    return [str(a),str(b),fields[3].strip()]


def run_rpp():
    mod=load('_v7preview',ROOT/'navigation/real/gpsrobot_rpp_real_v4.py')
    core=getcore()
    origin=ROOT/'localization/enu_origin_v3_trial.json'
    initial=sha(origin)
    class Preview(mod.Preview):
        def __init__(self):
            super().__init__()
            self.permit={};self.ticket='';self.binding=None;self.control=core.Controller()
            self.create_subscription(mod.String,HUD,self.receive,1)
        def receive(self,m):
            try:self.permit=obj(m.data)
            except Exception:self.permit={}
        def on_route(self,m):
            self.ticket=secrets.token_hex(12)
            self.binding=None;self.control=core.Controller()
            self.last_tick=None;self.plan=None;self.route_digest=None
            try:
                raw=list(m.data)
                if not raw:return
                ident=route_hash(raw)
                ok(sha(origin)==initial,'ENU_ORIGIN_CHANGED')
                pts=[mod.enu(a,b,self.origin["lat"],self.origin["lon"]) for a,b in zip(raw[::2],raw[1::2])]
                total=sum(math.dist(a,b) for a,b in zip(pts,pts[1:]))
                ok(2<=total<=MAX_LEN and max(math.hypot(*p) for p in pts)<5000,'Chọn tuyến 2–8 m gần gốc ENU')
                plan=core.build_plan(pts)
                stops=[0.]+[z[0] for z in plan.corners]+[plan.s[-1]]
                ok(2<=plan.s[-1]<=MAX_LEN and min(b-a for a,b in zip(stops,stops[1:]))>=1.,'Đoạn cua quá ngắn')
                self.plan=plan;self.route_digest=ident
            except Exception as exc:self.get_logger().warning("ROUTE REJECTED "+str(exc))
        def tick(self):
            t=clock();state=self.guard();v=w=0.;d=self.permit
            token=d.get('run')
            enabled=(isinstance(token,str) and bool(re.fullmatch('[0-9a-f]{24}',token)) and
                     age(d.get('at'),t,.18) and d.get('ticket')==self.ticket and
                     d.get('digest')==self.route_digest and d.get('mode')=='AUTO')
            if self.binding and (not enabled or token!=self.binding):
                self.control.halt('REARM_NEW_ROUTE')
            if state=='PREVIEW_READY':
                if enabled:
                    if self.binding is None:self.binding=token
                    dt=.1 if self.last_tick is None else t-self.last_tick
                    try:
                        # V6 gives the global EKF a single verified heading update.
                        # Use the current verified ENU heading for steering, never
                        # repeat that update as an independent observation.
                        h=self.fresh('heading',.25);imu=self.fresh('imu',.25)
                        ok(heading_ok(h,imu['generation'],t),'HEADING_REVOKED')
                        xy,_,vm,wm=self.pose
                        v,w,state=self.control.step(self.plan,xy,h['yaw_enu_rad'],vm,wm,dt)
                        if self.control.deviation is not None and self.control.deviation>MAX_DEVIATION:
                            v,w,state=self.control.halt('DEVIATION')
                    except Exception:v,w,state=self.control.halt('RPP_ERROR')
                else:state='WAIT_STOP'
            elif self.binding:self.control.halt(state)
            self.last_tick=t if enabled else None
            if self.control.latched:v,w,state=0.,0.,self.control.latched
            dist=math.dist(self.pose[0],self.plan.p[0]) if self.pose and self.plan else None
            bearing=None
            if self.plan:
                a=self.plan.p[0]
                b=next((p for p in self.plan.p if math.dist(a,p)>.25),self.plan.p[-1])
                bearing=math.degrees(math.atan2(b[0]-a[0],b[1]-a[1]))%360.
            out=dict(mode="REAL_PREVIEW",motor_enabled=False,state=state,
                route_ready=self.plan is not None,route_digest=self.route_digest,
                route_bearing_deg=bearing,v7_authorized=bool(enabled),motion_status_topic=HUD,
                ticket=self.ticket,run=self.binding,controller="RPP_V2_STATEFUL_V4",
                length_m=self.plan.s[-1] if self.plan else None,start_distance=dist,
                sample_monotonic_s=t,preview_v=v,preview_w=w,
                rearm_required=self.control.latched is not None,
                corner_index=self.control.corner_index,corners_total=len(self.plan.corners) if self.plan else 0,
                remaining_m=self.control.remaining,deviation_m=self.control.deviation)
            cmd=mod.TwistStamped();cmd.header.stamp=self.get_clock().now().to_msg()
            cmd.header.frame_id='base_link';cmd.twist.linear.x=float(v);cmd.twist.angular.z=float(w)
            self.cmd.publish(cmd)
            msg=mod.String();msg.data=wire(out);self.status.publish(msg)
    spin_one(mod.rclpy,Preview)

def straight_points(enu,origin,pose):
    # Invert exactly the same WGS84 tangent-plane projection used by RPP.
    x,y,yaw=pose
    ok(finite(x,y,yaw) and math.hypot(x,y)<4995,'TRIAL_OUTSIDE_ENU')
    a,b=origin['lat'],origin['lon']
    scale=111320.*math.cos(math.radians(a))
    ok(scale>10000,'TRIAL_PROJECTION')
    points=[]
    for px,py in ((x,y),(x+3*math.cos(yaw),y+3*math.sin(yaw))):
        lat,lon=a,b
        for _ in range(5):
            ex,ey=enu(lat,lon,a,b)
            lat+=(py-ey)/111132.
            lon+=(px-ex)/scale
        ok(math.dist(enu(lat,lon,a,b),(px,py))<.002,'TRIAL_PROJECTION')
        points.extend((lat,lon))
    route_hash(points)
    return points

def run_firebase():
    # Use installed V5 login/credentials, route validation, Android ACK and STOP.
    # A preview START is never an actuator authorization.
    fb=load('_v7app',APP)
    ctx={'node':None,'req':None,'grant':None,'next':0.,'initial':None,'cancel':'','pending':None}
    if STRAIGHT:
        projection=load('_v7projection',ROOT/'navigation/real/gpsrobot_rpp_real_v4.py')
        origin=obj((ROOT/'localization/enu_origin_v3_trial.json').read_text())
    def fingerprint(command):
        return hashlib.sha256(json.dumps(command,sort_keys=True,allow_nan=False).encode()).digest()
    def publish(data):
        n=ctx['node']
        if n is not None and fb.rclpy.ok():
            m=fb.String();m.data=wire(data);n.lease.publish(m)
    def revoke(reason):
        ctx['grant']=None
        if STRAIGHT:ctx['cancel']=reason
        publish(dict(at=clock(),ok=False,reason=reason))
    class Cloud(fb.Firebase):
        def get(self,path,*a,**kw):
            before=clock()
            try:response=super().get(path,*a,**kw)
            except Exception:
                if path==fb.COMMAND_PATH and ctx['node'] is not None:revoke('FIREBASE_LOST')
                raise
            if STRAIGHT and path==fb.COMMAND_PATH:
                if ctx['node'] is None:ctx['initial']=fingerprint(response)
                elif fingerprint(response)!=ctx['initial']:revoke('APP_COMMAND_CANCELLED_TRIAL')
                elif not age(before,clock(),1.45):revoke('FIREBASE_SLOW')
                elif not ctx['cancel']:ctx['node'].trial(before)
                return response
            if path==fb.COMMAND_PATH and ctx['node'] is not None:
                cmd=response if isinstance(response,dict) else {}
                if cmd.get('id')!=ctx['req']:
                    ctx['req']=cmd.get('id')
                    revoke('APP_STOP_OR_NEW_COMMAND')
                grant=ctx['grant']
                if grant and clock()>=ctx['next']:
                    ctx['next']=clock()+.55
                    try:
                        ok(cmd.get('action')=='PREVIEW_ROUTE_V5' and cmd.get('mode')=='REAL_PREVIEW_V5'
                           and cmd.get('id')==grant['request'] and cmd.get('route_id')==grant['route_id'],'CLOUD_COMMAND')
                        cloud=super().get('robot/route_preview_v1')
                        ok(fb.correlated_route(cmd,cloud)==grant['digest'] and age(before,clock(),1.45),'CLOUD_CHANGED')
                        publish(dict(grant,at=before))
                    except Exception:revoke('CLOUD_UNCONFIRMED')
            return response
    class Commands(fb.CommandNode):
        def __init__(self):
            super().__init__()
            self.sent_at=-1e9;self.prior_ticket=None
            self.lease=self.create_publisher(fb.String,CLOUD,10)
            if STRAIGHT:
                self.hud={}
                self.create_subscription(fb.String,HUD,self.take_hud,1)
            ctx['node']=self
        def take_hud(self,m):
            try:self.hud=obj(m.data)
            except Exception:self.hud={}
        def trial(self,before):
            # Only one local route. Never write it to Firebase. Continue
            # checking the command feed, including STOP, throughout the run.
            now=clock()
            if ctx['grant']:
                publish(dict(ctx['grant'],at=before))
                return
            if not ctx['pending']:
                d=self.hud
                if (d.get('live') is not True or d.get('mode')!='IDLE' or
                    not d.get('trial_pose') or not age(d.get('at'),now,.24)):return
                points=straight_points(projection.enu,origin,d['trial_pose'])
                if super().waypoints(points)!='ROUTE_SENT_REAL_PREVIEW':
                    revoke('TRIAL_SUBSCRIBERS');return
                ctx['pending']=(now,route_hash(points))
                return
            sent,digest=ctx['pending']
            if not age(sent,now,3.):
                revoke('TRIAL_NO_ACK');return
            r=self.current_preview('rpp')
            if not fb.rpp_matches(r,digest,now) or r['sample_monotonic_s']<sent:return
            if (not re.fullmatch('[a-f0-9]{24}',r.get('ticket','')) or
                r.get('run') is not None or r.get('rearm_required') is not False):
                revoke('TRIAL_REJECTED');return
            import uuid
            ctx['grant']=dict(ok=True,straight=True,request=str(uuid.uuid4()),route_id=uuid.uuid4().hex,
                              digest=digest,ticket=r['ticket'])
            publish(dict(ctx['grant'],at=before))
        def waypoints(self,points):
            if STRAIGHT:
                revoke('APP_ROUTE_CANCELLED_TRIAL')
                return 'REJECTED_TRIAL_MODE'
            self.sent_at=clock()
            return super().waypoints(points)
        def on_preview_status(self,key,m):
            super().on_preview_status(key,m)
            if key=='rpp' and not STRAIGHT:
                r=self.current_preview('rpp')
                if (not finite(r.get('sample_monotonic_s')) or r['sample_monotonic_s']<self.sent_at
                        or (self.prior_ticket and r.get('ticket')==self.prior_ticket)):
                    self.preview_status.pop('rpp',None)
        def stop(self):
            revoke('APP_STOP')
            return super().stop()
        def preview_request(self,cmd,cloud):
            revoke('APP_REQUEST')
            if STRAIGHT and cmd.get('action')!='PREVIEW_STOP_V5':
                return ('TRIAL_CANCELLED','REJECTED_TRIAL_MODE',
                        dict(route_id=cmd.get('route_id'),motor_enabled=False,blockers=['TRIAL_MODE'],
                             message='Đã hủy lượt thử thẳng. Chạy lại không thêm --straight-3m để nạp tuyến App.'))
            if cmd.get("action")=='PREVIEW_ROUTE_V5':
                self.prior_ticket=self.current_preview('rpp').get('ticket')
                self.preview_status.pop('rpp',None)  # every new request must get a new ticket
            check,out,extra=super().preview_request(cmd,cloud)
            if cmd.get('action')=='PREVIEW_START_V5':
                extra['message']='START bản đồ chỉ kiểm tra. Gửi lại tuyến rồi vào Camera để GIỮ AUTO V7.'
            if cmd.get('action')=='PREVIEW_ROUTE_V5' and check=='VALID' and out=='PREVIEW_ROUTE_CONFIRMED':
                try:
                    digest=fb.correlated_route(cmd,cloud.get('robot/route_preview_v1'))
                    r=self.current_preview('rpp')
                    ok(fb.rpp_matches(r,digest,clock()) and re.fullmatch('[0-9a-f]{24}',r.get('ticket',''))
                       and r.get('run') is None and r.get('rearm_required') is False
                       and cmd['id']==ctx['req'],'ROUTE_ACK_MISMATCH')
                    ctx['grant']=dict(ok=True,request=cmd['id'],route_id=cmd['route_id'],digest=digest,ticket=r['ticket'])
                    ctx['next']=0.
                    extra['message']='Tuyến '+digest[:6]+' được nạp. Mở Camera → START VIDEO. Chỉ GIỮ AUTO V7 mới cấp lệnh.'
                except Exception:
                    revoke('ROUTE_ACK_TIMING')
                    out='PREVIEW_ROUTE_NOT_CONFIRMED'
                    extra['message']='Chưa có xác nhận mới từ RPP. Gửi lại tuyến.'
            return check,out,extra
    fb.Firebase=Cloud;fb.CommandNode=Commands
    sys.argv=[str(APP)]
    print("V7 | Thông báo PREVIEW V5 chỉ áp dụng cho bản đồ. Quyền giữ AUTO ở Camera.",flush=True)
    fb.main()

def spin_one(ros,ctor,args=None):
    ros.init(args=[] if args is None else args)
    n=None
    try:
        n=ctor()
        ros.spin(n)
    except KeyboardInterrupt:pass
    finally:
        if n is not None:
            try:
                if hasattr(n,'close'):n.close()
            finally:n.destroy_node()
        if ros.ok():ros.shutdown()

def run_bridge(args):
    b=load('_v7bridge',BRIDGE)
    live=os.environ['GPSROBOT_MANUAL_GROUND_LIVE']=='1'
    port=ident(DEVICES[0])
    class Link(b.GpsRobotSerialBridge):
        def __init__(self):
            super().__init__()
            ok(self.enable_motors==self.manual_stand==live,'S2_MODE')
            self.es=self.create_publisher(b.String,S2,5)
            self.lease=Path(os.environ['V7_WORK'])/'alive'
            self.born=self.ping_at=clock()
        def allowed(self,t):
            return (lease_good(self.lease,t) and age(self.last_state,t,.45) and
                    check_unique(self,self.command_topic,'gpsrobot_manual_mode_manager'))
        def on_velocity(self,m):
            if live and (m.twist.linear.x or m.twist.angular.z) and not self.allowed(clock()):
                self.stop_stand('V7 command source, lease or feedback lost')
                return
            super().on_velocity(m)
        def on_timer(self):
            try:
                now=clock()
                ok(ident(DEVICES[0])==port,'ESP32_USB_CHANGED')
                if live and (self.armed or self.command not in (None,ZERO)) and not self.allowed(now):
                    self.stop_stand('V7 watchdog')
                # Retain original PONG, source-count, stamp, zero, ARM, fault and watchdog logic.
                super().on_timer()
                if self.fault:raise RuntimeError('S2_FAULT')
                if not self.firmware_verified and not self.armed and clock()-self.ping_at>=1.:
                    ok(clock()-self.born<8.,'S2_NO_PONG')
                    self.send('STOP');self.send('PING');self.ping_at=clock()
                if self.firmware_verified and clock()-self.last_status_time>=.08:
                    self.send('STATUS')
                    self.last_status_time=clock()
                m=b.String()
                m.data=wire(dict(at=clock(),verified=self.firmware_verified,zero=self.seen_zero,
                                 armed=self.armed,fault=self.fault,live=self.enable_motors,
                                 state_at=self.last_state,stage=b.SPEED_STAGE))
                self.es.publish(m)
            except BaseException:
                self.fault=True
                with contextlib.suppress(Exception):self.send("STOP")
                raise
    spin_one(b.rclpy,Link,[str(SELF),*args])

class Hold:
    """Single-use route, operator session and press. Never arm on HEARTBEAT."""
    def __init__(self):
        self.run=None;self.blocked=set();self.last_press={}
        self.note='WAIT_ROUTE';self.token='';self.binding=None;self.key=None
        self.session=None;self.started=self.beat=-1e9
        self.guard_since=None;self.release=False;self.press=-1
    def drop(self,why):
        if self.run:
            self.blocked.add(self.binding[0])
            self.release=True
        self.note=why;self.run=None;self.token='';self.guard_since=None
        self.key=None
    def sync(self,now,binding,why):
        if self.run:
            if why:self.drop(why)
            elif self.binding!=binding:self.drop('ROUTE_OR_HEADING_CHANGED')
            elif not age(self.beat,now,HOLD_TTL):self.drop('HOLD_TIMEOUT')
            elif not age(self.started,now,MAX_AUTO_SEC):self.drop('TRIAL_TIMEOUT')
            return
        if why or not binding or self.release or binding[0] in self.blocked:
            self.token='';self.key=None;self.guard_since=None
            return
        if binding!=self.key:
            self.guard_since=now;self.key=binding;self.token=''
        if self.guard_since is not None and now-self.guard_since>=1. and not self.token:
            self.token=secrets.token_hex(12)
    def input(self,now,session,action,press,token,stamp,binding,why):
        self.sync(now,binding,why)
        valid=(type(press) is int and 0<press<2**53 and isinstance(session,str) and
               age(stamp,now,.2) and self.token and token==self.token and not why)
        if self.run:
            if not valid or session!=self.session or press!=self.press or action!='H':
                self.drop('RELEASE_OR_TAKEOVER')
            else:self.beat=stamp
        elif action=='S' and valid and press>self.last_press.get(session,0) and binding==self.key:
            self.last_press[session]=press
            self.press=press;self.session=session;self.binding=binding
            self.started=now;self.beat=stamp;self.run=secrets.token_hex(12);self.note='AUTO'

def check_route(r,c,t):
    if STRAIGHT:
        if c.get('ok') is False:return str(c.get('reason','TRIAL_CANCELLED'))[:55]
        if not c:return 'WAIT_3M'
        if c.get('straight') is not True or not finite(r.get('length_m')) or abs(r['length_m']-3.)>.01:return 'TRIAL_MISMATCH'
    if not c or c.get('ok') is not True or not age(c.get('at'),t,2.):return 'WAIT_NEW_ROUTE'
    if not age(r.get('sample_monotonic_s'),t,.22):return 'RPP_STALE'
    if r.get('controller')!='RPP_V2_STATEFUL_V4' or r.get('route_ready') is not True:return 'NO_RPP_ROUTE'
    if r.get('route_digest')!=c.get('digest') or r.get('ticket')!=c.get('ticket'):return 'ROUTE_CHANGED'
    if not all(isinstance(c.get(k),str) and re.fullmatch(pat,c[k]) for k,pat in (
        ('ticket','[a-f0-9]{24}'),('digest','[a-f0-9]{64}'),('request','[a-f0-9-]{36}'),('route_id','[a-f0-9]{32}'))):return 'BAD_ROUTE'
    if r.get('rearm_required') is not False or r.get('state') not in RUN:return str(r.get('state','RPP_HALT'))[:55]
    if not finite(r.get('length_m')) or not 2<=r['length_m']<=MAX_LEN:return 'ROUTE_LENGTH'
    return ''
def ai_ok(d,t):
    return (d.get('ok') is True and d.get('road') is True and d.get('hazard') is False
            and age(d.get('capture'),t,.50) and age(d.get('at'),t,.35))
def odometry(node,m,frame,limit):
    stamp=fresh_header(node,m,limit)
    ok(m.header.frame_id==frame and m.child_frame_id=='base_link','ODOM_FRAME')
    p=m.pose.pose.position;q=m.pose.pose.orientation
    v=m.twist.twist.linear;w=m.twist.twist.angular
    cov=m.pose.covariance
    ok(finite(p.x,p.y,q.w,q.x,q.y,q.z,v.x,v.y,w.z,cov[0],cov[7],cov[35]) and
       .99<=math.hypot(q.x,q.y,q.z,q.w)<=1.01 and min(cov[0],cov[7],cov[35])>=0,'ODOM_BAD')
    return dict(x=p.x,y=p.y,yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),
                v=v.x,vy=v.y,w=w.z,pvar=max(cov[0],cov[7]),hvar=cov[35],stamp=stamp)
def stale_odom(d,ns,sec):
    return not d or not 0<=ns-d['stamp']<=sec*1e9
def trip_pose(gps,head,glob,local):
    # Only x,y are taken from the global estimate. Log yaw covariance for
    # diagnosis and independently require actual agreement with verified ENU.
    if glob['pvar']>1.:return 'EKF_UNCERTAIN'
    if abs(wrap(glob['yaw']-head['yaw_enu_rad']))>math.radians(12):return 'EKF_HEADING_MISMATCH'
    if math.hypot(glob['x']-gps['x'],glob['y']-gps['y'])>.9:return 'GPS_EKF_DISAGREE'
    if abs(glob['v']-local['v'])>.14 or abs(glob['w']-local['w'])>.22:return 'EKF_SPEED_MISMATCH'
    if max(abs(glob['vy']),abs(local['vy']))>.08:return 'LATERAL_VELOCITY'
    return ''
def message(cls,d):
    x=cls();x.data=wire(d);return x


INBOX={
 'gps':('/gpsrobot/real/gps_status_v3','gpsrobot_gnss_ros_v3'),
 'head':('/gpsrobot/real/heading_enu_status_v4','gpsrobot_heading_enu_v6_verify'),
 'rpp':('/gpsrobot/diagnostics/rpp_real_status_v4','gpsrobot_rpp_real_v4'),
 'link':(S2,'gpsrobot_serial_bridge'),
 'cloud':(CLOUD,'gpsrobot_firebase_real_preview_v4')}
ODOM={
 'local':('/gpsrobot/localization/odometry_v3_integrated','gpsrobot_ekf_local_v3_integrated','odom'),
 'glob':('/gpsrobot/localization/odometry_global_v3','gpsrobot_ekf_global_v3','map'),
 'wheel':('/gpsrobot/real/wheel_odom_v3','gpsrobot_wheel_odom_v3','odom')}
IMU='/gpsrobot/real/imu_status'
BIAS='/gpsrobot/real/imu_corrected_v3'
ESP='/gpsrobot/real/esp32_status'
def lease_good(path,now):
    try:return age(float(path.read_text()),now,LOG_HEARTBEAT)
    except (OSError,ValueError):return False
def run_manager(work):
    b=load('_v7manual',VISION/'gpsrobot_manual_mode_manager_speed_s2.py')
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu,CompressedImage
    from rclpy.qos import qos_profile_sensor_data
    class Driver(b.ManualManager):
        def __init__(self):
            super().__init__()
            self.hold=Hold();self.box={};self.locked=''
            self.zero_since=None;self.counts=None;self.esp_at=-1e9;self.enc_still=False
            self.corr=None;self.corr_since=None;self.raw_ns=0;self.bias_ns=0
            self.last_ctrl=None;self.last_log=-1e9;self.logged=None;self.last_graph=-1e9
            self.graph='DISCOVERY';self.auto_graph='DISCOVERY';self.prev_gps=None
            self.prev_rpp=0.;self.motion_since=None;self.anchor=None
            self.last_beat=-1e9;self.cv_seq=0.;self.trial_prepared=False
            self.braking=False;self.last_nonzero=-1e9;self.still_after=-1e9
            self.report=self.create_publisher(b.String,HUD,5)
            self.incoming=dict(INBOX)
            if AI:self.incoming['ai']=(ROAD,'gpsrobot_vision_v7')
            for k,(topic,_) in self.incoming.items():
                self.create_subscription(b.String,topic,lambda m,key=k:self.receive(key,m),10)
            for k,(topic,_,frame) in ODOM.items():
                self.create_subscription(Odometry,topic,lambda m,key=k,f=frame:self.odom(key,f,m),4)
            self.create_subscription(Imu,BIAS,self.corrected,qos_profile_sensor_data)
            self.create_subscription(CompressedImage,RAW,self.camera,qos_profile_sensor_data)
            self.create_subscription(b.String,ESP,self.esp,10)
            self.eventfile=(work/'motion.jsonl').open('a',buffering=1)
            self.rescan()
        def rescan(self):
            self.last_graph=clock()
            required=[(MAN,'gpsrobot_webrtc_server'),(IMU,'gpsrobot_imu_ros_bridge'),
                      (ESP,'gpsrobot_serial_bridge'),(S2,'gpsrobot_serial_bridge'),
                      (BIAS,'gpsrobot_imu_bias_v3'),(RAW,'gpsrobot_camera_node'),
                      (self.pub.topic_name,'gpsrobot_manual_mode_manager'),(HUD,'gpsrobot_manual_mode_manager')]
            auto=[(v[0],v[1]) for v in list(self.incoming.values())+list(ODOM.values())]
            auto.extend([('/gpsrobot/nav/waypoints','gpsrobot_firebase_real_preview_v4'),
                         ('/gpsrobot/real/heading_enu_pose_v4','gpsrobot_heading_enu_v6_verify')])
            self.graph=next(('SOURCE_'+n for p,n in required if not check_unique(self,p,n)),'')
            self.auto_graph=next(('SOURCE_'+n for p,n in auto if not check_unique(self,p,n)),'')
        def estop(self,why):
            self.locked=why;self.gate.stop(True,why);self.fail(why)
        def fail(self,why):
            if self.hold.run or (self.hold.release and not self.braking):
                if self.hold.run:self.hold.drop(why)
                self.braking=True;self.still_after=clock()
                self.gate.stop()
                self.get_logger().warning('AUTO STOP '+why)
            self.emit(ZERO)
        def fault(self,reason):
            if self.hold.run:self.fail(reason)
        def esp(self,m):
            if m.data.startswith(('ERR','FAULT','WATCHDOG')):self.estop('S2_FAULT');return
            if not m.data.startswith('STATE,'):return
            now=clock()
            try:
                mode,c1,c2,stopped=state_line(m.data)
                if not age(self.esp_at,now,.45) or self.counts!=(c1,c2) or not stopped:
                    self.zero_since=None
                elif self.zero_since is None:self.zero_since=now
                self.enc_still=stopped;self.counts=(c1,c2);self.esp_at=now
            except Exception:self.estop('BAD_STATE')
        def corrected(self,m):
            try:
                ns=fresh_header(self,m,.20)
                wz=m.angular_velocity.z
                ok(m.header.frame_id=='base_link' and ns>self.bias_ns and finite(wz) and
                   m.angular_velocity_covariance[0]>=0 and 0<m.angular_velocity_covariance[8]<1.,'CORR_DATA')
                if ns-self.bias_ns>220000000 or self.corr_since is None:self.corr_since=clock()
                self.bias_ns=ns;self.corr=wz
            except Exception:
                self.corr=None;self.corr_since=None;self.fault('CORR_DATA')
        def camera(self,m):
            try:
                st=fresh_header(self,m,.4)
                ok(st>self.raw_ns and len(m.data)>100 and 'jpeg' in m.format.lower(),'C920_FRAME')
                self.raw_ns=st
            except Exception:
                self.raw_ns=0;self.fault('C920_FRAME')
        def odom(self,k,f,m):
            try:
                d=odometry(self,m,f,.42)
                prev=self.box.get(k)
                if prev:
                    ok(d['stamp']>prev['stamp'],'ODOM_REPLAY')
                    if k=='glob' and self.hold.run:
                        ok(math.hypot(d['x']-prev['x'],d['y']-prev['y'])<.32 and
                           abs(wrap(d['yaw']-prev['yaw']))<.22,'EKF_JUMP')
                self.box[k]=d
            except Exception:
                self.box.pop(k,None);self.fault(k+'_ODOM')
        def on_imu(self,m):
            previous=self.imu
            super().on_imu(m)
            if self.imu is None or (previous and (previous[3]!=self.imu[3] or self.imu[2]<=previous[2] or self.imu[2]-previous[2]>.25)):
                self.fault('IMU_RESET')
                self.corr_since=None
        def receive(self,k,m):
            try:
                d=obj(m.data);now=clock()
                old=self.box.get(k,{})
                if k=='gps':
                    if not validate_gps(d,now):self.fault('GPS_INVALID_OR_SIGMA')
                    if d.get('valid') is True:
                        ep=d['gnss_epoch_s'];t=d['sample_monotonic_s']
                        if self.prev_gps:
                            et,tt=self.prev_gps
                            if not (0<ep-et<=.350001 and 0<t-tt<=.35):self.fault('GPS_EPOCH_GAP')
                        self.prev_gps=ep,t
                    else:self.prev_gps=None
                if k=='head':
                    if not self.imu or not heading_ok(d,self.imu[3],now):self.fault('HEADING_UNVERIFIED')
                if k=='ai':
                    ok(finite(d.get('capture')) and d['capture']>self.cv_seq,'AI_REPLAY')
                    if not ai_ok(d,now):self.fault('AI_BLOCKED')
                    self.cv_seq=d['capture']
                if k=='link' and d.get('fault') is not False:self.estop('S2_LATCH')
                if k=='cloud' and (d.get('ok') is not True or d.get('request')!=old.get('request')):self.fault('CLOUD_STOP_OR_CHANGE')
                if k=='rpp':
                    ok(d['sample_monotonic_s']>self.prev_rpp,'RPP_ORDER')
                    self.prev_rpp=d['sample_monotonic_s']
                    if self.hold.run and (d.get('ticket')!=old.get('ticket') or d.get('state') not in RUN
                                          or d.get('rearm_required') is not False):
                        self.fault(str(d.get('state','RPP_BLOCKED')))
                self.box[k]=d
            except Exception:
                self.box.pop(k,None);self.fault('INVALID_'+k)
        def on_stop(self,m):self.estop('GLOBAL_STOP')
        def still(self,t):
            return (self.enc_still and self.zero_since is not None and t-self.zero_since>=.55
                    and self.esp_at>self.still_after and t-self.still_after>=.6 and
                    age(self.esp_at,t,.45) and self.corr is not None and abs(self.corr)<.04)
        def base_reason(self,t,ns):
            if self.locked or self.gate.locked:return self.locked or 'GLOBAL_STOP'
            if not lease_good(work/'alive',t):return 'WAIT_LAUNCH'
            if self.graph:return self.graph
            a=self.box.get('link',{})
            if not (a.get('verified') is True and a.get('fault') is False and a.get('stage')=='4'
                    and a.get('live') is self.live and (not self.live or a.get('zero') is True)
                    and age(a.get('at'),t,.32) and age(a.get('state_at'),t,.45) and age(self.esp_at,t,.45)):
                return 'S2_WAIT_PONG_OR_STATE'
            if not self.imu or not age(self.imu[2],t,.25) or not age(self.imu_rx,t,.25):return 'IMU_WAIT'
            if self.corr is None or self.corr_since is None or t-self.corr_since<1. or not 0<=ns-self.bias_ns<=220000000:
                return 'WAIT_IMU_BIAS'
            if not 0<=ns-self.raw_ns<=450000000:return 'C920_STALE'
            return ''
        def reasons(self,t,base,ns):
            if base:return base
            if self.auto_graph:return self.auto_graph
            g=self.box.get('gps',{});h=self.box.get('head',{})
            if not validate_gps(g,t):
                if g.get('valid') and finite(g.get('sigma_e'),g.get('sigma_n')) and max(g['sigma_e'],g['sigma_n'])>MAX_SIGMA:return 'GPS_SIGMA_HIGH'
                return 'GPS_'+str(g.get('reason','STALE'))[:32] if not g.get('valid') else 'GPS_AGE_OR_QUALITY'
            if not self.live:return 'DRY'
            if STRAIGHT and self.trial_prepared and self.hold.blocked:return 'TRIAL_ENDED'
            if not heading_ok(h,self.imu[3],t):return 'HDG_'+str(h.get('reason','WAIT'))[:42]
            if (not finite(h.get('offset_rad')) or
                abs(wrap(h['yaw_enu_rad']-h['offset_rad']-self.imu[0]))>.14):return 'IMU_HEADING_DISAGREE'
            for k in ODOM:
                if stale_odom(self.box.get(k),ns,.42):return k+'_STALE'
            loc=self.box['local'];glob=self.box['glob'];wheel=self.box['wheel']
            err=trip_pose(g,h,glob,loc)
            if err:return err
            if abs(self.imu[1]-self.corr)>.08:return 'IMU_BIAS_MISMATCH'
            if AI and not ai_ok(self.box.get('ai',{}),t):
                a=self.box.get('ai',{})
                return 'AI_STALE' if a.get('ok') is True else 'AI_'+str(a.get('reason','WAIT'))[:38]
            r=self.box.get('rpp',{});c=self.box.get('cloud',{})
            if STRAIGHT and not c:
                return self.idle_reason(t,loc,glob,wheel,g) or 'WAIT_3M'
            why=check_route(r,c,t)
            if why:return why
            if c['request'] in self.hold.blocked:return 'TRIAL_ENDED' if STRAIGHT else 'NEW_ROUTE_REQUIRED'
            if self.hold.run:
                if (abs(loc['v'])>.20 or abs(wheel['v'])>.25 or max(abs(self.corr),abs(loc['w']))>.53
                    or min(loc['v'],wheel['v'])<-.08):return 'MOTION_OVERSPEED_OR_REVERSE'
                if self.anchor:
                    x,y,y0,w0,i0,lt,gt=self.anchor
                    if abs(wrap((wheel['yaw']-w0)-(self.imu[0]-i0)))>math.radians(10):return 'ENCODER_IMU_MISMATCH'
                    if abs(wrap((loc['yaw']-y0)-(self.imu[0]-i0)))>math.radians(8):return 'EKF_IMU_MISMATCH'
                    if abs(math.hypot(loc['x']-x,loc['y']-y)-math.dist(gt,(glob['x'],glob['y'])))>1.:return 'POSITION_DISAGREEMENT'
                    if math.hypot(loc['x']-x,loc['y']-y)>MAX_LEN+1:return 'TRAVEL_LIMIT'
                return ''
            if (r.get('run') is not None or not finite(r.get('start_distance')) or r['start_distance']>MAX_START):
                return 'START_DISTANCE'
            return self.idle_reason(t,loc,glob,wheel,g)
        def idle_reason(self,t,loc,glob,wheel,g):
            if self.hold.release or self.braking or not self.still(t) or self.box['link'].get('armed') is not False:return 'WAIT_STANDSTILL'
            if max(abs(loc['v']),abs(glob['v']),abs(wheel['v']))>.025 or max(abs(loc['w']),abs(glob['w']))>.07 or g['speed']>.055:
                return 'WAIT_STOP'
            if self.gate.needs_release or self.gate.command!=ZERO or not age(self.last_beat,t,.25):return 'WAIT_VIDEO_RELEASE'
            return ''
        def binding(self):
            c=self.box.get('cloud',{});h=self.box.get('head',{})
            return (c.get('request'),c.get('digest'),c.get('ticket'),h.get('generation'),h.get('offset_rad'),self.gate.session)
        def sync(self,t,why):
            running=self.hold.run
            self.hold.sync(t,self.binding(),why)
            if running and not self.hold.run:self.fail(self.hold.note)
        def on_manual(self,m):
            t=clock()
            try:
                ok(len(m.data)<800,'MANUAL_SIZE')
                d=obj(m.data);z=d.pop('v7',None)
                ok(isinstance(z,list) and len(z)==4 and z[0] in ('I','S','H') and isinstance(z[2],str),'BAD_HOLD')
                seq=self.gate.seq;session=self.gate.session
                self.gate.accept(d,time.monotonic_ns())
                if self.gate.locked:self.estop('BAD_MANUAL');return
                if self.gate.session!=d['session'] or self.gate.seq!=d['seq'] or (session==d['session'] and seq>=d['seq']):
                    self.fault('MANUAL_REPLAY');return
                released=d['dir']=='STOP' and d['released'] is True and age(d['stamp_ns']/1e9,clock(),.2)
                if released and not self.gate.needs_release:self.last_beat=t
                if STRAIGHT and self.trial_prepared and d['dir']!='STOP':
                    self.hold.blocked.add('TRIAL_MOVED')
                if not released and (self.hold.run or self.braking or self.hold.release):
                    self.fail('MANUAL_TAKEOVER' if d['dir']!='STOP' else 'VIDEO_OR_HOLD_LOST');self.gate.stop();return
                if z[0]!='I' and not released:
                    self.gate.stop();self.fail('CONFLICT');return
                if z[0]=='I' and released and not self.hold.run and self.still(t):
                    self.hold.release=False;self.braking=False
                if z[0]!='I' or self.hold.run:
                    ns=self.get_clock().now().nanoseconds;t=clock()
                    why=self.reasons(t,self.base_reason(t,ns),ns)
                    prior=self.hold.run
                    self.hold.input(t,d['session'],z[0],z[1],z[2],z[3],self.binding(),why)
                    if prior and not self.hold.run:
                        self.fail(self.hold.note);self.gate.stop();return
                    if self.hold.run and not prior:
                        a=self.box['local'];g=self.box['glob']
                        self.anchor=(a['x'],a['y'],a['yaw'],self.box['wheel']['yaw'],self.imu[0],t,(g['x'],g['y']))
                        self.motion_since=None
                        self.heading_ref=None
                if not self.hold.run and d['dir']=='STOP':self.emit(ZERO)
            except Exception:
                self.estop('INVALID_OPERATOR_INPUT')
        def emit(self,cmd):
            v,w=cmd
            msg=b.TwistStamped();msg.header.frame_id='base_link'
            msg.header.stamp=self.get_clock().now().to_msg()
            msg.twist.linear.x=float(v);msg.twist.angular.z=float(w)
            self.pub.publish(msg)
            if cmd!=ZERO:self.last_nonzero=clock()
            self.last=cmd
            if self.gate.event is not None:
                self.guard.publish(message(b.String,self.gate.event));self.gate.event=None
        def auto_cmd(self,t):
            r=self.box['rpp'];h=self.hold
            if r.get('run')!=h.run:
                ok(t-h.started<.32 and r.get('run') is None,'RPP_NOT_BOUND')
                return ZERO
            ok(r['sample_monotonic_s']>=h.started and finite(r.get('deviation_m'))
               and 0<=r['deviation_m']<=MAX_DEVIATION,'RPP_GEOMETRY')
            cmd=s2pair(r['preview_v'],r['preview_w'],r['state'])
            if cmd!=ZERO:
                mode='TURN' if cmd[0]==0. else 'DRIVE'
                if not self.motion_since or self.motion_since[0]!=mode:
                    self.motion_since=(mode,t,self.counts,self.imu[0])
                elif t-self.motion_since[1]>1.6:
                    _,_,(a,b1),yaw=self.motion_since
                    ok(min(abs(self.counts[0]-a),abs(self.counts[1]-b1))>=6,'ENCODER_STALL')
                    if mode=='TURN':
                        ok(wrap(self.imu[0]-yaw)*math.copysign(1,cmd[1])>.035,'TURN_RESPONSE')
                    else:ok(a>self.counts[0] and b1>self.counts[1],'ENCODER_SIGN')
                    self.motion_since=(mode,t,self.counts,self.imu[0])
            else:self.motion_since=None
            if t-h.started>4 and t-max(h.started,self.last_nonzero)>3:raise ValueError('NO_PROGRESS')
            return cmd
        def tick(self):
            try:self.cycle()
            except Exception:
                self.estop('MANAGER_EXCEPTION')
                raise
        def cycle(self):
            t=clock()
            if self.last_ctrl is not None and not age(self.last_ctrl,t,.18):
                self.fault('CONTROL_WATCHDOG')
                self.gate.stop(reason='V7 watchdog')
            self.last_ctrl=t
            if t-self.last_graph>.25:self.rescan()
            ns=self.get_clock().now().nanoseconds;t=clock()
            base=self.base_reason(t,ns)
            why=self.reasons(t,base,ns)
            self.sync(t,why)
            cmd=ZERO
            if self.hold.run:
                try:cmd=self.auto_cmd(t)
                except Exception as exc:self.fail(str(exc)[:44]);cmd=ZERO
            else:
                manual=self.gate.output(time.monotonic_ns())
                if base or self.braking or self.hold.release:
                    if manual!=ZERO:self.gate.stop(reason=base or 'release required')
                    manual=ZERO
                cmd=self.heading_control(*manual)
            if not age(self.last_ctrl,clock(),.12):
                self.fault('CONTROL_LATE');self.gate.stop();cmd=ZERO
            self.emit(cmd)
            r=self.box.get('rpp',{});h=self.box.get('head',{});g=self.box.get('gps',{})
            note=self.hold.note
            mode='DRY' if not self.live else 'AUTO' if self.hold.run else 'MANUAL' if cmd!=ZERO else 'READY' if self.hold.token else 'IDLE'
            d=dict(at=clock(),mode=mode,reason='READY' if mode=='READY' else r.get('state') if mode=='AUTO' else why or 'STABILIZING',
                   manual=base or ('DRY_NO_MOTORS' if not self.live else 'WAIT_RELEASE' if self.braking or self.hold.release else 'MANUAL_READY'),
                   live=self.live,ai=AI,straight=STRAIGHT,ai_state=self.box.get('ai',{}).get('reason'),stop=note,
                   token=self.hold.token,run=self.hold.run,ticket=r.get('ticket'),digest=r.get('route_digest'),
                   length=r.get('length_m'),remaining=r.get('remaining_m'),deviation=r.get('deviation_m'),
                   head=h.get('reason'),baseline=h.get('baseline_m'),sigma=[g.get('sigma_e'),g.get('sigma_n')],
                   bearing=(90.-math.degrees(h['yaw_enu_rad']))%360. if h.get('independently_verified') and finite(h.get('yaw_enu_rad')) else None,
                   course=r.get('route_bearing_deg'),start_dist=r.get('start_distance'),
                   v=cmd[0],w=cmd[1],gps=g.get('reason'),gps_lag=g.get('epoch_lag_growth_s'),
                   gps_warm=g.get('warm_count'),gap_s=g.get('last_gap_s'),gaps=g.get('gaps'),
                   reduced_gsv=g.get('gsv_suppression_requested'),heading_sync=h.get('sync',{}).get('reason'))
            if AI and d['ai_state']=='ROAD' and not ai_ok(self.box['ai'],t):d['ai_state']='STALE'
            if STRAIGHT and self.live and why=='WAIT_3M' and 'cloud' not in self.box:
                self.trial_prepared=True
                g0=self.box['glob']
                d['trial_pose']=[g0['x'],g0['y'],h['yaw_enu_rad']]
            self.report.publish(message(b.String,d))
            if t-self.last_log>=.20 or self.logged!=mode:
                self.last_log=t;self.logged=mode
                record={k:v for k,v in d.items() if k not in ('token','run','ticket')}
                self.eventfile.write(wire(dict(record,local=self.box.get('local'),wheel=self.box.get('wheel'),
                          glob=self.box.get('glob'),counts=self.counts,corrected=self.corr,imu=self.imu))+'\n')
                tmp=work/'next.json';tmp.write_text(wire(record));tmp.replace(work/'status.json')
        def close(self):
            if b.rclpy.ok():self.estop('SHUTDOWN')
            self.eventfile.close()
    spin_one(b.rclpy,Driver)


WEB_BOX="""<section id="v7box">
<div id="v7line">Đang chờ dữ liệu V7</div>
<div id="v7hint">Mở video để xem điều kiện AUTO.</div>
<button type="button" id="v7hold" disabled>GIỮ AUTO V7</button>
</section>
<style>
#v7box{background:#172227;border:1px solid #41636a;color:#f3fafe;border-radius:8px;padding:8px;margin:3px 0 7px;line-height:1.35}
#v7hint{color:#bed3de;font-size:12px;margin:3px 0 7px}
#v7line{font-size:13px;font-weight:bold}
#v7hold{touch-action:none;user-select:none;-webkit-user-select:none;background:#0c745e;border-radius:6px;color:white;width:100%;font-weight:700;padding:12px;font-size:15px;border:1px solid #429886}
#v7hold:disabled{opacity:.45;background:#38434c}
#v7hold.active{background:#b4420a;border-color:#ff9a4a}
@media (orientation:landscape) and (min-width:600px){#v7box{width:40%;margin-left:60%}#v7hold{padding:9px}}
</style>"""
WEB_JS=r"""
const run7=document.getElementById('v7hold'), l7=document.getElementById('v7line'), h7=document.getElementById('v7hint');
let arm7=null, report7={}, challenge7='', reportTime7=-Infinity, count7=0;
function end7(){arm7=null;run7.className='';run7.textContent='GIỮ AUTO V7';}
function can7(){return ready() && performance.now()-reportTime7<220 && !!challenge7 && !!report7.token &&
report7.live===true && (report7.mode==='READY'||report7.mode==='AUTO') && held===null;}
function display7(d){
 report7=d.info||{};challenge7=d.challenge||'';reportTime7=performance.now();
 const a=report7,b=a.mode==='AUTO';
 if(arm7 && (!can7() || a.token!==arm7.key)){release();}
 run7.disabled= !arm7 && (!can7()||a.mode!=='READY');
 if(!a.mode){l7.textContent='MẤT TRẠNG THÁI V7';h7.textContent='Nhả nút, kiểm tra xe.';return;}
 const f=x=>typeof x==='number'?x.toFixed(2):'–';
 l7.textContent=(a.live?'LIVE':'DRY')+(a.straight?' · THẲNG 3 M':' · APP')+' · '+(a.mode||'CHỜ')+' · '+(a.reason||'')+' · '+(a.digest||'').slice(0,6);
 h7.textContent=(b?'v '+f(a.v)+' m/s  ω '+f(a.w)+' rad/s  Còn '+f(a.remaining)+' m':
 (a.mode==='READY'?'Xe '+f(a.bearing)+'° · Đầu tuyến '+f(a.course)+'° · Dài '+f(a.length)+' m · Lệch đầu '+f(a.start_dist)+' m':
 (a.manual||'')+' · '+(a.head||'')+' · '+f(a.length)+' m'))+(a.ai?' · AI '+(a.ai_state||'CHỜ'):'')+
 (!b && a.stop && a.stop!=='WAIT_ROUTE'?' · '+a.stop:'');
}
function packet7(){
 if(arm7 && !can7())end7();
 let act='I';if(arm7){act=arm7.start?'S':'H';arm7.start=false;}
 return [act,arm7?.n||0,arm7?.key||'',challenge7];
}
run7.onpointerdown=e=>{
 e.preventDefault();
 if(!e.isPrimary||e.button!==0||arm7||report7.mode!=='READY'||!can7())return;
 run7.setPointerCapture(e.pointerId);
 arm7={id:e.pointerId,n:++count7,key:report7.token,start:true};
 run7.textContent='ĐANG GIỮ · NHẢ ĐỂ DỪNG';run7.className='active';send('STOP');
};
run7.oncontextmenu=e=>e.preventDefault();
for(const k of ['pointerup','pointercancel','lostpointercapture'])run7.addEventListener(k,e=>{if(arm7?.id===e.pointerId)release();});
run7.addEventListener('pointermove',e=>{
 if(arm7?.id===e.pointerId){const r=run7.getBoundingClientRect();
 if(e.clientX<r.left||e.clientX>r.right||e.clientY<r.top||e.clientY>r.bottom)release();}
});
setInterval(()=>{if(arm7&&!can7())release();if(!arm7&&(!can7()||report7.mode!=='READY'))run7.disabled=true;},40);
"""
def page7(page):
    def sub(a,b):
        nonlocal page
        ok(page.count(a)==1,"WebRTC V6 khác giao diện dự kiến")
        page=page.replace(a,b)
    sub('<div id="pad">',WEB_BOX+'<div id="pad">')
    sub('function showSpeed(){',WEB_JS+'\nfunction showSpeed(){')
    sub('function release(){held=null;', 'function release(){end7();held=null;')
    sub('JSON.stringify({seq:id,dir,press:', 'JSON.stringify({v7:packet7(),seq:id,dir,press:')
    sub("if(b.dataset.dir==='STOP'){release();return;}","if(arm7||b.dataset.dir==='STOP'){release();return;}")
    sub('lastAckSeq=m.seq;lastAck=performance.now();','lastAckSeq=m.seq;lastAck=performance.now();display7(m.v7||{});')
    sub("if(dc===c){held=null;", "if(dc===c){end7();challenge7='';report7={};held=null;")
    sub('function attachChannel(p){','function attachChannel(p){end7();challenge7="";report7={};')
    sub("manual.textContent=m.dir+", "manual.textContent=(report7.mode==='AUTO'?'AUTO · lệnh MANUAL đang nhả':m.dir)+")
    sub("if(!ok&&held!==null)release();","if(!ok&&(held!==null||arm7))release();")
    sub("held.dir:'STOP');},100);","held.dir:'STOP');},75);")
    sub("MANUAL SPEED S2 ·","GPSRobot V7"+(" + AI" if AI else "")+" · S2 ·")
    return page
def run_video():
    v=load('_v7web',VISION/'gpsrobot_webrtc_server_speed_s2.py')
    v.PAGE=page7(v.PAGE)
    class Source(v.CameraSource):
        def __init__(self):
            super().__init__()
            self.hud={}
            self.create_subscription(v.String,HUD,self.status7,1)
            if AI:self.create_subscription(v.CompressedImage,OVERLAY,self.overlay,v.qos_profile_sensor_data)
        def status7(self,m):
            try:self.hud=obj(m.data)
            except Exception:self.hud={}
        def on_image(self,m):
            try:fresh_header(self,m,.40)
            except Exception:
                self.latest=None
                return
            if AI and age(getattr(self,'ov_at',None),clock(),.26):return
            super().on_image(m)
        def overlay(self,m):
            try:
                fresh_header(self,m,.36)
                self.ov_at=clock()
                super().on_image(m)
                self.latest=(self.seq,self.ov_at-(self.get_clock().now().nanoseconds-wallstamp(m))/1e9,bytes(m.data))
            except Exception:self.ov_at=None
        def publish_manual(self,manual,direction,released=False):
            if self.active_manual is not manual or not v.rclpy.ok():return
            manual.ros_seq+=1
            z=manual.extra if released and direction=='STOP' else ['I',0,'',clock()]
            d=dict(session=manual.session,seq=manual.ros_seq,press=manual.press,dir=direction,
                   released=released,speed=8 if direction=='STOP' else manual.speed,
                   turn=40 if direction=='STOP' else manual.turn,stamp_ns=time.monotonic_ns(),v7=z)
            self.manual_pub.publish(message(v.String,d))
    class Manual(v.DryManual):
        def __init__(self,source):
            super().__init__(source)
            self.extra=['I',0,'',clock()]
            self.probes=collections.deque(maxlen=8)
        def on_message(self,raw):
            try:
                ok(isinstance(raw,str) and len(raw)<=320,'PACKET')
                d=obj(raw);act,num,token,challenge=d.pop('v7')
                ok(act in ('I','S','H') and type(num) is int and isinstance(token,str) and len(token)<=24,'ACTION')
                now=clock()
                stamp=next((t for k,t in reversed(self.probes) if k==challenge),None)
                ok(type(d['seq']) is int,'ORDER')
                if d['seq']<=self.seq:return
                if act!='I':
                    ok(d['dir']=='STOP' and stamp is not None and age(stamp,now,.20)
                       and self.source.latest and age(self.source.latest[1],now,.45),'STALE')
                self.extra=[act,num,token,stamp if stamp is not None else now]
                # Original manual channel checks sequence, speed, press and camera.
                # Supplement its ACK in-band so the operator sees the exact current ticket.
                real=self.channel
                owner=self
                class Ack:
                    def __getattr__(self,k):return getattr(real,k)
                    def send(self,s):
                        info=owner.source.hud.copy()
                        info.pop('trial_pose',None)
                        if not age(info.get('at'),clock(),.18):info={}
                        probe=secrets.token_hex(8)
                        owner.probes.append((probe,clock()))
                        a=obj(s);a['v7']=dict(info=info,challenge=probe)
                        real.send(wire(a))
                self.channel=Ack()
                try:super().on_message(wire(d))
                finally:self.channel=real
            except Exception:self.stop('V7 invalid or late hold')
            finally:self.extra=['I',0,'',clock()]
    v.CameraSource=Source;v.DryManual=Manual
    v.logging.basicConfig(level=v.logging.WARNING)
    v.asyncio.run(v.main())


BASE_HASHES={
    "imu_http": "7d3cabde8b3f8fa700228438d1deb97fdd9a6185e8f30a5bc47960555695cb31",
    "imu_bridge": "f2d83e7a9affba0f1d03a67107edc0645c9e59de4e65cc964e4258d8327ebee8",
    "ground": "2752791bb62714f841463f04442ca9e3ab7db74f3445ea417bfcf610666c74d7",
    "wheel_legacy": "509e4bf07fdfd0c3812b2038fc500f5c9ff1c967fbb4cb010c772e7472551795",
    "wheel_v3": "b873bda1b153f964d9db89c2ca10f00cd8d19aae1b1aa221ee2922ec8ced0fc5",
    "bias": "7f97655ab66199069b8207b872220a7e506a8fe9d758007face6eb7b873f8050",
    "recovery": "01e0313db8fd1823f4b53753b706f3841eeaeb709fda6fb31264ca47c1787c59",
    "gnss": "75cd3404174cca97c087526ca3c473037873aa92be1cdbddfa3fec9f9d414a5e",
    "local_legacy": "302949e681176f4b268db2aa23f1f05bdca5d75bdc3e0cb8867e8b29e33a155e",
    "local_trial": "9e3d3d5c69aa7153ddbdcba5f95e37afb85b2df7bbf7715cfef037321748d347",
    "local_integrated": "9134f30d0fa067537ceeeac9a7752cf239e867e7297c2563ce3228396aa28f11",
    "heading": "762a2d292d3b78ca09042fc4aaa65de9e1618700d0cc5aec9ed81796b9b3659f",
    "global": "e2de771df78b4d4a0e621632485d2ea115132a3ca36b627404d70410055616c1",
    "rpp": "fe0bdff5dc23f3651589f6724c55e79bd49fe12a0e86246eddb4d9ce17c86092",
    "supervisor": "ad787ea27ab094aef0ca08470947e07d16907f1dfdfb5271d69eb1bca533f4ba",
    "live_firebase": "4a134c14789a53954061e211e743fbe8cb5dccdcf423456dc57e340333a6e56a",
    "command_firebase": "988c2bd6d2bccc36a96b3559431c2ab7b0779ed2c203cf6f148a78363e6f8321"
}
KNOWN_DEPS={
    "gpsrobot_manual_speed_s2.launch.py": "23dfdeb308d960ed67408e197fee13a2f1e4f26bd040859eb54a0140c1b84f7f",
    "gpsrobot_camera_node.py": "be2367fc3e10183016cd86a5d8421aefb1c1f1f0b146ef69d356bfdef0fd06da",
    "gpsrobot_manual_mode_manager_speed_s2.py": "2f74fd34e8e86453c7f85731cb01bfa60d0b6499dd3802bb0e42cbfbdde34ed9",
    "gpsrobot_webrtc_server_speed_s2.py": "d523aaca254180052acf3dfac793d2fadc266afbdc2498399801a0c31640b8ec",
    "rpp_core_v4.py": "7e5bfc0970f99dd98dc3d7bad461651976e476cbf93a71de1cc6e218a579977f",
    "path_geometry.py": "222b6443f7fb1588090f0471a59ed3c33eebd2f5bf5fdaf56e632b77f9fccdc7",
    "speed_plan.py": "609e8ac7449381d67b0e3672931e95b0d366e3777c95c430e0451a7de63cebb2",
    "gpsrobot_serial_bridge_speed_s2.py": "cc5f6b441944a82ce99af89fd5abff3d123a27ac6da5839d9bb07fedcd2a1f12",
    "wheel_odom_v3_trial.yaml": "216e739d251b48835fdab5e198d8da66b539057abe0c1a8a05941b2c5f90efc2",
    "ekf_local_v2.yaml": "302949e681176f4b268db2aa23f1f05bdca5d75bdc3e0cb8867e8b29e33a155e",
    "ekf_local_v3_trial.yaml": "9e3d3d5c69aa7153ddbdcba5f95e37afb85b2df7bbf7715cfef037321748d347",
    "ekf_local_v3_integrated.yaml": "9134f30d0fa067537ceeeac9a7752cf239e867e7297c2563ce3228396aa28f11",
    "ekf_global_v3.yaml": "e2de771df78b4d4a0e621632485d2ea115132a3ca36b627404d70410055616c1"
}

# Perception is a stop-only veto. No path into velocity or estimator data.
def corridor(mask):
    import numpy as np
    h,w=mask.shape
    pts=[]
    for y in [int(h*f) for f in (.90,.8,.7,.60)]:
        ix=np.flatnonzero(np.diff(np.r_[0,mask[y].astype('int8'),0]))
        runs=[(int(l),int(r)) for l,r in zip(ix[::2],ix[1::2]) if r-l>=.06*w]
        if len(runs)!=1:return ('AMBIGUOUS' if runs else 'NO_ROAD'),[]
        l,r=runs[0]
        if r-l<.10*w:return 'TOO_NARROW',[]
        if not (l<.46*w and r>.54*w):return 'OFF_CENTER',[]
        pts.append((int((l+r-1)/2),y))
    if any(abs(a[0]-b[0])>.30*w for a,b in zip(pts,pts[1:])):return 'SPLIT',[]
    return 'ROAD',pts
def risk(area,hole,boxes):
    import numpy as np
    h,w=area.shape
    ok(hole.shape==area.shape and h>=60 and w>=80,'MASK_SHAPE')
    y,x=np.ogrid[:h,:w]
    front=(y>=.48*h)&(abs(x/w-.5)<(.12+.29*(y/h-.48)/.52))
    danger=bool((hole&front).any())
    hit=False
    for box in boxes:
        ok(len(box)==4 and finite(*box),'BOX')
        a,b,c,d=box
        ok(0<=a<c<=w and 0<=b<d<=h,'BOX_SIZE')
        if d>.42*h and a<w*.78 and c>w*.22:hit=True
    why,points=corridor(area)
    if hit or danger:why='OBSTACLE' if hit else 'POTHOLE'
    return dict(ok=why=='ROAD',road=bool(points),hazard=hit or danger,
                reason=why,obstacles=len(boxes),centers=points)
def models():
    road=AIROOT/'models/best_landuong.pt';obs=AIROOT/'models/best_vatcan.pt'
    for p in (AIPY,road,obs):
        ok(p.is_file(),'Thiếu '+str(p))
    ok(sha(road)=='0672bfe88f986060f6c4f837ff5f6b532803bd040ad24928da3d5a765c7debcf',
       'best_landuong.pt khác trọng số đã kiểm tra')
    ok(obs.stat().st_size>10000 and obs.stat().st_uid==os.getuid() and not (obs.stat().st_mode & 2),'Kiểm tra quyền file best_vatcan.pt')
    return road,obs
def infer(models_pair,im):
    import cv2,numpy as np
    road,obstacle=models_pair
    ok(im is not None and im.shape==(480,640,3),'C920_RESOLUTION')
    r=road.predict(im,device='cpu',imgsz=640,retina_masks=True,conf=.25,verbose=False)[0]
    seg=np.zeros(im.shape[:2],bool);hole=seg.copy()
    if r.masks is not None:
        classes=r.boxes.cls.cpu().numpy().astype(int)
        masks=r.masks.data.cpu().numpy()
        ok(len(classes)==len(masks) and masks.shape[1:]==seg.shape,'MASK_SHAPE')
        for c,m in zip(classes,masks):
            label=str(r.names[int(c)]).lower()
            if label=='road':seg|=m>.5
            elif label=='pothole':hole|=m>.5
            else:raise ValueError("AI_CLASS")
    o=obstacle.predict(im,device='cpu',imgsz=480,conf=.35,verbose=False)[0]
    ok(o.boxes is not None,'OBJECT_OUTPUT')
    boxes=o.boxes.xyxy.cpu().tolist()
    info=risk(seg,hole,boxes)
    layer=im.copy();layer[seg]=(60,179,44);layer[hole]=(45,36,255)
    canvas=cv2.addWeighted(im,.66,layer,.34,0)
    for box,c in zip(boxes,o.boxes.cls.cpu().tolist()):
        a,b,x,y=map(int,box)
        cv2.rectangle(canvas,(a,b),(x,y),(18,130,255),2)
        cv2.putText(canvas,str(o.names[int(c)])[:30],(a,max(46,b-3)),0,.48,(255,255,255),1)
    if info['centers']:
        cv2.polylines(canvas,[np.asarray(info['centers'],dtype=np.int32)],False,(255,242,45),2)
    cv2.rectangle(canvas,(0,0),(639,29),(29,34,40),-1)
    color=(85,235,155) if info['ok'] else (108,138,255)
    cv2.putText(canvas,'V7  '+info['reason']+'   |   ROAD / POTHOLE   |   OBJ '+str(len(boxes)),(8,21),0,.54,color,1,cv2.LINE_AA)
    good,buf=cv2.imencode('.jpg',canvas,[cv2.IMWRITE_JPEG_QUALITY,79])
    ok(good,'JPEG_ENCODE')
    return info,buf.tobytes()

def packet(pipe,meta,data):
    head=wire(meta).encode()
    ok(0<len(head)<65536 and len(data)<2000000,'FRAME_SIZE')
    pipe.write(struct.pack('!II',len(head),len(data))+head+data);pipe.flush()
def read_packet(pipe):
    size=pipe.read(8)
    if not size:raise EOFError('AI worker EOF')
    a,b=struct.unpack('!II',size)
    ok(0<a<65536 and b<2000000,'AI_SIZE')
    meta=obj(pipe.read(a).decode());data=pipe.read(b)
    ok(len(data)==b,'AI_READ')
    return meta,data

def worker():
    # Route library logging away from the framed data stream.
    out=os.fdopen(os.dup(1),'wb')
    os.dup2(2,1)
    os.environ.update(YOLO_OFFLINE='true',YOLO_AUTOINSTALL='false',OMP_NUM_THREADS='2',MKL_NUM_THREADS='2')
    import cv2,numpy as np,torch
    from ultralytics import YOLO
    torch.set_num_threads(2);cv2.setNumThreads(1)
    road,obs=[YOLO(str(f)) for f in models()]
    ok(road.task=='segment' and {str(v).lower() for v in road.names.values()}=={'pothole','road'},'ROAD_LABELS')
    ok(obs.task in ('detect','segment') and len(obs.names)>0,'OBSTACLE_MODEL')
    infer((road,obs),np.zeros((480,640,3),dtype='uint8'))
    packet(out,dict(ready=True),b'')
    while True:
        try:meta,data=read_packet(sys.stdin.buffer)
        except EOFError:break
        im=cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_COLOR)
        result,frame=infer((road,obs),im)
        packet(out,result,frame)
def run_ai(work):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from sensor_msgs.msg import CompressedImage
    import threading,queue
    models()
    with (work/'ai_worker.log').open('ab') as log:
        proc=subprocess.Popen([str(AIPY),str(SELF),'--worker-v7'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                              stderr=log,cwd=AIROOT)
    class AI7(Node):
        def __init__(self):
            super().__init__('gpsrobot_vision_v7')
            self.pub=self.create_publisher(String,ROAD,5)
            self.preview=self.create_publisher(CompressedImage,OVERLAY,qos_profile_sensor_data)
            self.q=queue.Queue(maxsize=1);self.results=queue.Queue(maxsize=2)
            self.ready=False;self.birth=clock();self.last=self.birth;self.start=None
            self.create_subscription(CompressedImage,RAW,self.frame,qos_profile_sensor_data)
            self.create_timer(.022,self.poll)
            self.io=threading.Thread(target=self.loop,daemon=True);self.io.start()
        def frame(self,m):
            try:
                st=fresh_header(self,m,.18)
                ok(m.header.frame_id=='camera_link' and 'jpeg' in m.format.lower(),'FRAME')
                if not self.ready:return
                item=(m.header,clock()-(self.get_clock().now().nanoseconds-st)/1e9,bytes(m.data))
                with contextlib.suppress(queue.Empty):self.q.get_nowait()
                self.q.put_nowait(item)
            except Exception:self.block('CAMERA_AGE')
        def block(self,why):
            self.pub.publish(message(String,dict(ok=False,reason=why,hazard=True,road=False,at=clock(),capture=clock())))
        def loop(self):
            try:
                ok(read_packet(proc.stdout)[0].get('ready') is True,'WORKER_INIT')
                self.results.put(('boot',))
                while True:
                    item=self.q.get()
                    if item is None:break
                    h,t,data=item
                    if not age(t,clock(),.2):continue
                    packet(proc.stdin,{},data)
                    d,b=read_packet(proc.stdout)
                    self.results.put(('result',h,t,d,b))
            except Exception as exc:self.results.put(('error',type(exc).__name__))
        def poll(self):
            ok(proc.poll() is None and (self.ready or clock()-self.birth<90),'AI_WORKER_EXIT_OR_TIMEOUT')
            if self.ready and clock()-self.last>.45:
                self.block('AI_TIMEOUT');self.last=clock()
            try:item=self.results.get_nowait()
            except queue.Empty:return
            if item[0]=='boot':
                self.ready=True
                (work/'model_ready').write_text('V7')
                return
            if item[0]=='error':raise ValueError("AI_IO_"+item[1])
            _,h,t,d,frame=item
            now=clock();self.last=now
            if not age(t,now,.45):self.block('SLOW_FRAME');return
            d.update(at=now,capture=t,latency=now-t)
            self.pub.publish(message(String,d))
            jpg=CompressedImage();jpg.header=h;jpg.data=frame;jpg.format='jpeg'
            self.preview.publish(jpg)
    try:spin_one(rclpy,AI7)
    finally:
        if proc.poll() is None:proc.terminate()
        try:proc.wait(timeout=2)
        except subprocess.TimeoutExpired:proc.kill();proc.wait()
def test_ai():
    import numpy as np,io
    a=np.zeros((480,640),bool);a[:,100:540]=True
    empty=np.zeros_like(a)
    ok(risk(a,empty,[])['ok'],'AI_ROAD')
    ok(not risk(empty,empty,[])['ok'],'AI_MISSING')
    ok(risk(a,empty,[[310,96,445,395]])['reason']=='OBSTACLE','AI_BOX')
    h=empty.copy();h[385,320]=True
    ok(risk(a,h,[])['reason']=='POTHOLE','AI_POTHOLE')
    a[:,300:318]=False
    ok(risk(a,empty,[])['reason']=='AMBIGUOUS','AI_SPLIT')
    f=io.BytesIO();packet(f,dict(test=3),b'jpeg');f.seek(0)
    ok(read_packet(f)==({'test':3},b'jpeg'),'AI_PACKET')
    print('PASS AI · mask giả lập, vùng rủi ro, giao thức ảnh')


def ground_source(path):
    # Reuse original on-exit handlers, node/device/Tailscale preflight and C920.
    source=path.read_text()
    ok(sha(path)=='23dfdeb308d960ed67408e197fee13a2f1e4f26bd040859eb54a0140c1b84f7f','GROUND4 source differs')
    def replace(a,b):
        nonlocal source
        ok(source.count(a)==1,'GROUND4 signature change')
        source=source.replace(a,b)
    script=repr(str(SELF))
    replace("process('manual-mode-manager', VISION/'gpsrobot_manual_mode_manager_speed_s2.py')",
            "process('manual-mode-manager', "+script+", extra=['--child-v7','manager'])")
    replace("process('esp32-serial', BRIDGE, extra=['--ros-args'",
            "process('esp32-serial', "+script+", extra=['--child-v7','bridge','--ros-args'")
    replace("process('webrtc-manual', VISION/'gpsrobot_webrtc_server_speed_s2.py', PYTHON)",
            "process('webrtc-manual', "+script+", PYTHON, ['--child-v7','video'])")
    replace("AUTO isolated","V7 supervised | no motion on boot")
    compile(source,"ground_v7.launch.py","exec")
    return source
def ground_env(env,live):
    return dict(env,GPSROBOT_MANUAL_GROUND='1',GPSROBOT_MANUAL_GROUND_LIVE='1' if live else '0',
                GPSROBOT_MANUAL_INTEGRATION='1',GPSROBOT_MANUAL_STAND_TEST='0',
                GPSROBOT_BENCH_MOTORS='0',GPSROBOT_HEADING_STAND_TEST='0',GPSROBOT_RVIZ='0',
                GPSROBOT_SPEED_STAGE='4')
def reference_arguments(ref):
    return ['--reference-bearing',ref[0],'--reference-uncertainty',ref[1],'--reference-source',ref[2]] if ref else []
def child(role,args):
    work=Path(os.environ['V7_WORK'])
    ok(work.parent==ROOT/'logs' and work.is_dir() and work.stat().st_uid==os.getuid()
       and not work.stat().st_mode&0o077 and work.name.startswith('AUTO_V7_'),'Invalid work path')
    ok(sha(SELF)==os.environ['V7_SHA'] and os.environ['ROS_DOMAIN_ID']=='77','Unexpected launcher')
    ok(Path('/proc',os.environ['V7_PARENT']).is_dir(),'No launcher')
    if role=='bridge':return run_bridge(args)
    ok(not args,'Unexpected ROS arguments')
    if role=='manager':return run_manager(work)
    if role=='video':return run_video()
    if role=='gps':return run_gps()
    if role=='rpp':return run_rpp()
    if role=='firebase':return run_firebase()
    if AI and role=='ai':return run_ai(work)
    raise ValueError('Unknown role')
def cold_start(v6,plan):
    nodes=[n for n in v6.ros_nodes() if n.startswith("/gpsrobot") or n=='/rviz']
    ok(not nodes,"Dừng phiên trước bằng Ctrl+C. Đang thấy "+', '.join(nodes))
    paths={Path(e['file']).resolve() for e in plan['entries']}
    paths.update(p.resolve() for p in v6.dependency_paths() if p.suffix=='.py')
    for p in v6.proc_inventory():
        if p["exe"]==v6.EKF_EXE.resolve() or any(v6.resolve_arg(a,p["cwd"]) in paths for a in p['argv']):
            raise ValueError("Còn tiến trình của dự án, PID "+str(p['pid']))
    ports=[ident(p) for p in DEVICES]
    ok(len(set(x[3] for x in ports))==4,"Sai liên kết USB, thiết bị trùng")
    # Another serial terminal can hold the port without creating any ROS node.
    targets={port[3]:p for port,p in zip(ports,DEVICES)}
    for p in Path('/proc').iterdir():
        if not p.name.isdigit() or p.name==str(os.getpid()):continue
        try:
            if p.stat().st_uid!=os.getuid():continue
            for fd in (p/'fd').iterdir():
                try:info=fd.stat()
                except OSError:continue
                if stat.S_ISCHR(info.st_mode) and info.st_rdev in targets:
                    raise ValueError(targets[info.st_rdev]+' đang được dùng bởi PID '+p.name)
        except OSError:continue
    ok(WEBPY.is_file(),"Thiếu "+str(WEBPY))
    return ports
def verify_versions(plan):
    # Check the baseline including the post-warm-repair GNSS variant. These
    # values are local source fingerprints only. No user login is stored.
    bykey={e['key']:e for e in plan['entries']}
    for k,h in BASE_HASHES.items():
        if k not in bykey:
            ok(k in ('wheel_legacy','local_legacy','local_trial'),'Thiếu node '+k)
            continue
        allowed=[h]
        if k=='gnss':allowed.append('b0c52abe0b754a3fd9db1dfeea67fad4e3df9772611df5214fb5140ddb82bb09')
        ok(bykey[k]['sha256'] in allowed,'Khác bản đã đọc '+k)
    for p,h in plan['dependencies'].items():
        ok(KNOWN_DEPS.get(Path(p).name)==h,'Khác mã nguồn '+Path(p).name)
    ok(bykey['gnss']['gnss_sha256']=='1af5cbaf124a1cc6a0ddd231981d3be8e1386f811ca9b9f9b62c181f760a26aa','Khác parser BESTNAVA V4')
    ok(bykey['heading']['cmd'][3:]==['--run'],'Heading arguments')
    for e in plan['entries']:
        if e.get('kind')=='python':ok(e['cmd'][0]==SYS,'Python khác manifest gốc')
    return bykey

def describe(d):
    def f(x):return f'{x:.2f}' if finite(x) else '–'
    e,n=d['sigma']
    more=''
    if d['gps']!='ENU_PREVIEW':
        more=f" · warm {d['gps_warm']} · gap {f(d['gap_s'])} s ×{d['gaps']}"
    if d.get('reduced_gsv'):more+=' · UNLOG_GSV_REQ'
    if d.get('head')=='WAIT_GNSS_WHEEL_QUALITY':more+=' · '+str(d.get('heading_sync'))
    print(f"{d['mode']} | {d['manual']} | {d['reason']} | GPS {d['gps']} σ {f(e)}/{f(n)} m{more} | "
          f"{d['head']} {f(d.get('baseline'))} m | {(d.get('digest') or '')[:6]} "
          f"v {f(d['v'])} ω {f(d['w'])} | còn {f(d['remaining'])} m | {d['stop']}"+
          (' | AI '+str(d.get('ai_state')) if AI else ''),flush=True)
def shutdown_stack(v6,work):
    # Remove the drive lease first. Let ROS launch notify its own children once,
    # allowing a STOP and GSV restore before escalating to only our process groups.
    with contextlib.suppress(OSError):(work/'alive').unlink(missing_ok=True)
    time.sleep(.16)
    cohort=sorted(reversed(v6.CHILDREN),key=lambda row:row[0]!='ground')
    for k,p,grouped in cohort:
        if p.poll() is not None:continue
        try:
            if grouped and k!='ground':os.killpg(p.pid,signal.SIGINT)
            else:p.send_signal(signal.SIGINT)
        except ProcessLookupError:pass
    for timeout in (6.,3.):
        limit=clock()+timeout
        while clock()<limit and any(p.poll() is None for _,p,_ in cohort):time.sleep(.1)
        for k,p,grouped in cohort:
            if p.poll() is not None:continue
            try:
                if grouped:os.killpg(p.pid,signal.SIGTERM)
                else:p.terminate()
            except ProcessLookupError:pass
    for k,p,_ in cohort:
        if p.poll() is None:print('Chưa xác nhận thoát',k,'PID',p.pid,flush=True)
def start(opts):
    if os.environ.get('V7_ROS_READY')!='1' or os.environ.get('ROS_DISTRO')!='jazzy':
        ok(Path('/opt/ros/jazzy/setup.bash').is_file(),'Chạy file trên Ubuntu đã cài ROS 2 Jazzy của xe')
        os.execv('/bin/bash',['/bin/bash','-c',
            'set -e; source /opt/ros/jazzy/setup.bash; export V7_ROS_READY=1 ROS_DOMAIN_ID=77; exec /usr/bin/python3 -u "$@"',
            'gpsrobot_v7',str(SELF),*sys.argv[1:]])
    os.environ['ROS_DOMAIN_ID']='77'
    os.umask(0o077)
    ok(V6.is_file() and sha(V6)=='a795d95613093b4c620cd1cd6cd2855aef4ab54bb4db6854a33dfc44146c4007','Không đúng ONE_LAUNCH V6 đã gửi')
    v6=load('_v6',V6)
    v6.environment()
    lock=(ROOT/'launch/.auto_v7.lock').open('a')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:raise ValueError('Đã có phiên V7')
    plan=v6.validate_plan(json.loads(v6.MANIFEST.read_text()))
    bykey=verify_versions(plan)
    origin=obj((ROOT/'localization/enu_origin_v3_trial.json').read_text())
    ok(finite(origin.get('lat'),origin.get('lon')) and abs(origin['lat'])<90 and abs(origin['lon'])<=180,'ENU origin')
    origin_hash=sha(ROOT/'localization/enu_origin_v3_trial.json')
    patched=ground_source(ROOT/'launch/gpsrobot_manual_speed_s2.launch.py')
    if AI:models()
    tests(offline=False)
    ports=cold_start(v6,plan)
    print('\nGPSRobot V7  '+('C920 + AI' if AI else 'C920 nguyên bản, không AI'))
    print('Tuyến thẳng 3 m tại sân thử · không bấm nút trên bản đồ' if opts.straight_3m else 'Tuyến 2–8 m gửi từ App V5')
    print('Chỉ dùng sân kín, bằng phẳng, trống, có người giám sát trực tiếp và ngắt nguồn độc lập.')
    print('TẮT nguồn động cơ. MANUAL GROUND4 có thể chạy thật ở LIVE. Chưa nghiệm thu phần cứng.')
    if not opts.keep_gsv:print('LIVE cho phép tạm dừng GSV 1 Hz nếu phát hiện dồn dữ liệu. Không lưu cấu hình.')
    ref=None
    if not opts.dry:
        ok(sys.stdin.isatty(),'Cần Terminal tương tác hoặc --dry')
        s=input('Enter = DRY. Nếu đủ điều kiện, nhập LIVE <phương vị Bắc thật> <bất định độ> <nguồn đo> : ').strip()
        if s:ref=parse_ref(s)
    live=bool(ref)
    if live:
        print('LIVE · đứng yên đến MANUAL_READY (ít nhất 20 giây). Chưa đi nếu GPS_SIGMA_HIGH hoặc GPS quá hạn.')
        print('MANUAL 0,25–0,30 m/s trên đường đã đo. Baseline cần ít nhất 8 m và có thể dài hơn.')
        print('Chỉ thử khi đủ chỗ. Khi EXTERNAL_REFERENCE_PASS, nhả và chờ xe dừng.')
        print('Ở lại Camera và nhả hết nút, chờ nạp tuyến thẳng.' if opts.straight_3m else 'Gửi tuyến mới qua App V5 rồi mở Camera → START VIDEO.')
        print('Giữ AUTO V7 chỉ sau khi trạng thái READY và đã kiểm tra đúng tuyến.')
    else:print('DRY · không cấp lệnh chạy động cơ. Không tự mở khóa.')
    work=ROOT/'logs'/('AUTO_V7_'+('AI_' if AI else 'STD_')+time.strftime('%Y%m%d_%H%M%S')+'_'+secrets.token_hex(3))
    work.mkdir(mode=0o700,parents=True)
    print('Nhật ký',work,flush=True)
    launch=work/'ground_v7.launch.py';launch.write_text(patched)
    env=dict(os.environ,V7_WORK=str(work),V7_SHA=sha(SELF),V7_PARENT=str(os.getpid()),
             V7_STRAIGHT='1' if opts.straight_3m else '0',
             V7_GSV='yes' if live and not opts.keep_gsv else 'no',PYTHONDONTWRITEBYTECODE='1')
    env.pop('GPSROBOT_V4_CALIBRATION_SESSION',None)
    signal.signal(signal.SIGINT,v6.shutdown);signal.signal(signal.SIGTERM,v6.shutdown)
    signal.signal(signal.SIGHUP,v6.shutdown)
    def healthy():
        if v6.STOP:raise KeyboardInterrupt
        for k,p,_ in v6.CHILDREN:
            ok(p.poll() is None,'Dừng do tiến trình thoát '+k+' · xem '+str(work/(k+'.log')))
        for path,x in zip(DEVICES,ports):
            ok(ident(path)==x,'USB đổi hoặc mất '+path)
    def spawn(k,cmd,environment,cwd,interactive=False):
        print('Đang mở',k,'· đăng nhập theo V6' if interactive else '',flush=True)
        if interactive:
            p=subprocess.Popen(cmd,env=environment,cwd=cwd)
        else:
            with (work/(k+'.log')).open('ab') as log:
                p=subprocess.Popen(cmd,env=environment,cwd=cwd,start_new_session=True,
                                   stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT)
        v6.CHILDREN.append((k,p,not interactive))
        return p
    def role(x):return [SYS,'-u',str(SELF),'--child-v7',x]
    try:
        for e in plan['entries']:
            healthy()
            k=e['key'];ev=env.copy();cmd=e.get('cmd')
            if k=='ground':
                ev=ground_env(ev,live)
                cmd=['ros2','launch',str(launch)]
            if k=='gnss':
                ev['GNSS_V4']=e['gnss_v4'];cmd=role('gps')
            if k=='heading':cmd=cmd+reference_arguments(ref)
            if k=='rpp':cmd=role('rpp')
            if k=='command_firebase':cmd=role('firebase')
            p=spawn(k,cmd,ev,e.get('cwd',str(HOME)),k in v6.INTERACTIVE)
            if k=='imu_http':v6.wait_imu(p,True)
            elif k=='ground':
                v6.wait_nodes(v6.GROUND_NODES,p,45)
                if AI:
                    a=spawn('ai',role('ai'),env,HOME)
                    v6.wait_nodes({'/gpsrobot_vision_v7'},a,40)
            elif e['node']:v6.wait_nodes({e['node']},p,150 if k in v6.INTERACTIVE else 35)
        if AI:
            end=clock()+95
            while not (work/'model_ready').is_file():
                healthy();ok(clock()<end,'AI model timeout');time.sleep(.1)
        nodes=v6.ros_nodes()
        expect={e["node"] for e in plan["entries"] if e['node']}|v6.GROUND_NODES
        if AI:expect.add('/gpsrobot_vision_v7')
        ok(all(nodes.count(n)==1 for n in expect),'Thiếu hoặc trùng node ROS')
        healthy()
        print('V7 · '+('LIVE' if live else 'DRY')+' · Chờ dữ liệu. Ctrl+C dừng phiên.',flush=True)
        print('Nếu chưa có hướng đã xác minh, AUTO sẽ bị khóa. START bản đồ chỉ kiểm tra.')
        last=None;last_print=0.;tmp=work/'alive.tmp';born=clock();last_check=0.
        while not v6.STOP:
            healthy()
            if clock()-last_check>=.5:
                ok(sha(ROOT/'localization/enu_origin_v3_trial.json')==origin_hash,'ENU_ORIGIN_CHANGED')
                last_check=clock()
            tmp.write_text(str(clock()));tmp.replace(work/'alive')
            status=work/'status.json'
            if status.is_file():
                d=obj(status.read_text());now=clock()
                ok(age(d.get('at'),now,1.),'MANAGER_STALE')
                key=(d['mode'],d['manual'],d['reason'],d.get('head'),d['stop'])
                if key!=last or now-last_print>=2.:
                    describe(d);last_print=now;last=key
            else:ok(clock()-born<2,'MANAGER_NO_STATUS')
            time.sleep(.06)
    finally:
        shutdown_stack(v6,work)
        print('Đã yêu cầu dừng phiên. Tắt nguồn động cơ. Log tại',work,flush=True)

def synthetic(c,points,yaw=0.):
    p=c.build_plan(points);ctl=c.Controller();x,y=points[0];v,w=ZERO
    states=set();peak=0.
    for i in range(1100):
        v0,w0,state=ctl.step(p,(x,y),yaw,v,w,.1)
        states.add(state)
        if state=='ARRIVED':
            ok(v0==w0==0. and math.dist((x,y),points[-1])<=c.GOAL_TOL,'GOAL')
            ok(peak>0 and (not p.corners or 'TURN_CORNER' in states),'NO_MOTION')
            return i+1
        v,w=s2pair(v0,w0,state)
        ok((v==0. or .08<=v<=.10) and (not v or abs(w)<=.15) and
           (not w or v or .2<=abs(w)<=.30),'S2_LIMIT')
        peak=max(peak,v)
        x+=v*math.cos(yaw+.05*w)*.1;y+=v*math.sin(yaw+.05*w)*.1
        yaw=wrap(yaw+w*.1)
    raise ValueError('SIM_TIMEOUT '+str(points[:4])+' '+state)
def tests(offline=True):
    a=EpochGate()
    for i in range(41):a.observe(12000+i*.1,20+i*.1)
    ok(a.ready and not a.quiet(24.1) and a.quiet(24.351),'GPS_START')
    ok(not a.observe(12004,24.38)[0] and not a.ready,'GPS_DUPLICATE')
    ok(not a.observe(12002,24.4)[0],'GPS_REVERSED')
    ok(not a.observe(12004.1,25.)[0],'GPS_BACKLOG')
    ok(state_line('STATE,mode=0,count1=2,count2=-1,pwm1=0,pwm2=0,rpm1=0,rpm2=0')[3],'STATE')
    ok(not validate_gps({},1.) and not heading_ok({},1,10.),'BAD_DATA')
    for reason in ('GPS_INVALID','IMU_RESET','USB_CHANGED','RELEASE','ROUTE', 'TIMEOUT','AI_TIMEOUT','APP_STOP'):
        h=Hold();key=('r1','hash','ticket',1,0.,'peer')
        h.sync(1,key,'');h.sync(2.1,key,'')
        secret=h.token
        h.input(2.1,'peer','H',1,secret,2.1,key,'')
        ok(not h.run,'REPLAY_HEARTBEAT')
        h.input(2.11,'peer','S',1,secret,2.10,key,'')
        ok(h.run,'GUARD_START')
        if reason=='TIMEOUT':h.sync(2.36,key,'')
        elif reason=='ROUTE':h.sync(2.12,('r2',), '')
        elif reason=='RELEASE':h.input(2.12,'peer','I',1,'',2.12,key,'')
        else:h.sync(2.12,key,reason)
        ok(not h.run and not h.token and h.release,'GUARD_STOP')
        h.release=False;h.sync(4,key,'');h.sync(6,key,'')
        ok(not h.token,'REARM')
    ok(not ai_ok(dict(ok=True,road=True,hazard=False,capture=2.,at=2.6),2.65),'AI_STALE')
    c=getcore()
    arc=[(2+1.2*math.sin(i*math.pi/24),1.2*(1-math.cos(i*math.pi/24))) for i in range(13)]
    sims=[([(0.,0.),(4.,0.)],0.), ([(0.,0.),(3.,0.)],math.pi),
           ([(0.,0.),(3.,0.),(3.,3.)],0.), ([(0.,0.),(3.,0.),(3.,-3.)],0.),
           ([(0.,0.)]+arc+[(3.2,4.)],0.), ([(0.,0.),(2.,0.),(2.,2.),(4.,2.)],0.),
           ([(0.,0.),(2.,0.)],0.), ([(0.,0.),(8.,0.)],math.pi)]
    counts=[synthetic(c,p,y) for p,y in sims]
    if AI:test_ai()
    print('PASS · kiểm thử ngoại tuyến GNSS, dừng, chống chạy lại và',len(sims),'tuyến RPP → S2',counts)
    if offline:print('Không mở cổng USB, không khởi động ROS, chưa thử xe hoặc trọng số AI thật.')
def main():
    if len(sys.argv)>2 and sys.argv[1]=='--child-v7':
        return child(sys.argv[2],sys.argv[3:])
    if AI and sys.argv[1:]==['--worker-v7']:return worker()
    parser=argparse.ArgumentParser(description=__doc__)
    g=parser.add_mutually_exclusive_group()
    g.add_argument('--dry',action='store_true',help='chỉ chạy DRY')
    g.add_argument('--guide',action='store_true',help='hướng dẫn')
    g.add_argument('--self-test',action='store_true',help='kiểm thử ngoại tuyến')
    parser.add_argument('--keep-gsv',action='store_true',help='giữ cấu hình phát GSV')
    parser.add_argument('--straight-3m',action='store_true',help='một tuyến thẳng 3 m trên sân kín, thay tuyến App, vẫn phải giữ nút')
    opts=parser.parse_args()
    if opts.guide:return guide()
    if opts.self_test:return tests()
    return start(opts)
if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:pass
    except Exception as exc:
        print('V7 DỪNG |',type(exc).__name__,exc,file=sys.stderr,flush=True)
        if '--child-v7' in sys.argv or '--worker-v7' in sys.argv:raise
        sys.exit(1)

