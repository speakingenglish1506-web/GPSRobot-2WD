#!/usr/bin/env python3
"""GPSRobot V8 AI RELATIVE · ODOM FIX · thử nghiệm ROS 2 Jazzy, domain 77.
Tuyến App được đặt vào hệ tọa độ của xe tại START. Đặt mũi xe cùng chiều
đoạn đầu. Đích tương đối có thể lệch ghim. Không cần chạy MANUAL lấy hướng.
Chỉ thử ở sân kín, trống, phẳng, có người giám sát và ngắt nguồn độc lập.
Tắt động lực trước khi khởi động. Xem --guide. Chưa nghiệm thu trên xe."""
import argparse, collections, contextlib, fcntl, hashlib, importlib.util, json, math
import os, re, secrets, signal, stat, struct, subprocess, sys, time
from pathlib import Path
from numbers import Real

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
HUD = "/gpsrobot/diagnostics/auto_v8"
CLOUD = "/gpsrobot/control/route_grant_v8"
S2 = "/gpsrobot/diagnostics/serial_v8"
ROAD = "/gpsrobot/ai/status_v8"
OVERLAY = "/gpsrobot/ai/preview_v8/compressed"
MAN = "/gpsrobot/control/manual_speed_request_v1"
ZERO = (0.,0.)
RUN = {"ALIGN","ALIGN_WAIT_STOP","TRACK","BRAKE_CORNER","TURN_CORNER","BRAKE_GOAL","WAIT_STOP"}
MAX_V=.10
MAX_W=.30
MAX_LEN=2000.  # route length from App; retain existing ENU operating envelope
# Conservative trial screens. These are not GNSS accuracy guarantees.
MAX_SIGMA=2.0
MAX_START=3.0  # initial GNSS-to-route separation, not a travel distance
MAX_DEVIATION=.75
MAX_AUTO_SEC=110.  # default before a route is bound
STRAIGHT=False  # retained in V8 transport for compatibility
REL_CONTROLLER='RPP_RELATIVE_V8'
LOG_HEARTBEAT=.30
LINK_TTL=.25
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
    c=load("_v8core",CORE)
    c.GOAL_TOL=.25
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
                    gap=end-s-(.8*c.CORNER_TOL if i<len(self.corners) else .8*c.GOAL_TOL)
                    return min(v,.08 if gap<.25 else .09 if gap<.55 else MAX_V)
            return v
    c.SpeedPlan=TrialPlan
    return c

def guide():
    print(__doc__)
    print("""Dùng với GPSRobot_Project V6 + S2 GROUND4, App V8 và hai bộ trọng số của xe.
  --self-test       Mô phỏng ngoại tuyến, không cần ROS hoặc nguồn động cơ.
  --dry             Mở các node và nhận tuyến, chỉ phát lệnh 0. Mặc định.
  --relative-live   Cho phép AUTO tương đối sau START trên bản đồ V8.
Dừng phiên cũ bằng Ctrl+C. Ngắt nguồn động lực, vẫn cấp điện cho cảm biến
và ESP32. Khởi động --dry. Đăng nhập Firebase nếu hệ thống V6 yêu cầu.
Mở bản đồ, chọn tuyến mới và XÁC NHẬN ĐƯỜNG ĐI. Chờ DRY_ROUTE_OK.
Kiểm tra chiều ảnh C920, cảm biến, vùng trống, phanh và ngắt khẩn độc lập.
Kết thúc DRY bằng Ctrl+C. Mỗi lần chạy cần xác nhận tuyến mới.
Trong sân kín, đặt đầu xe cùng chiều đoạn đầu, bắt đầu với đường thẳng trống.
Mở --relative-live khi động lực còn TẮT. Chọn và xác nhận tuyến mới.
ROUTE_OK báo đang chờ mở video bằng START. Trước khi cấp nguồn động lực
phải kiểm tra xe đang đứng yên, lệnh v và ω đều bằng 0, đường còn trống.
Bấm START một lần, giữ tab Camera. Nếu có nguy hiểm, ngắt động lực ngay.
STOP, mất video, mất cảm biến hoặc đổi tuyến sẽ hủy lượt. Không tự chạy lại.
ARRIVED là dừng theo quãng đường và hình học tương đối. Không xác nhận
đã đến ghim GPS. Góc đặt ban đầu, trượt bánh và sai số IMU làm lệch đích.
AI chỉ chỉnh lái nhẹ khi thấy rõ hai biên vùng đường. Có thể bỏ sót vật cản.
Thử nghiệm này không dành cho giao thông, ngã rẽ có người hoặc nơi có xe.
START_DISTANCE là GPS cách đầu tuyến hơn 3 m hoặc thiếu tọa độ đầu tuyến.
WAIT_NEW_ROUTE nghĩa là cần xác nhận lại. AI_NO_ROAD cần kiểm tra ảnh C920.
Không dùng --sensor-trial, không cần nhập góc hoặc chạy MANUAL lấy hướng.""")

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

# Only accept the three explicit BESTNAV position types. Position and Doppler
# in the same GNSS epoch. Do not mix a separate PPPNAV position with SINGLE.
def ppp_bestnav(line):
    import zlib
    try:
        if not line.startswith('#BESTNAVA,'):return None,'PPP_FRAME'
        payload,crc=line[1:].rsplit('*',1)
        if len(crc)!=8 or (zlib.crc32(payload.encode('ascii'),0xffffffff)^0xffffffff)!=int(crc,16):
            return None,'PPP_CRC'
        header,body=payload.split(';',1);h=header.split(',');f=body.split(',')
        if h[2]!='GPS' or h[3]!='FINE':return None,'PPP_TIME'
        kind=f[1]
        if f[0]!='SOL_COMPUTED':return None,'PPP_NO_SOLUTION'
        if kind not in ('PPP','SINGLE','PPP_CONVERGING'):return None,'PPP_WAIT_BESTNAV_'+kind[:30]
        if f[6]!='WGS84':return None,'PPP_DATUM'
        t=int(h[4])*604800+float(h[5])/1000
        lat,lon,n,e,vertical=map(float,(f[2],f[3],f[7],f[8],f[9]))
        correction,solution=map(float,(f[11],f[12]))
        if not finite(t,lat,lon,n,e,vertical,correction,solution) or not (
            t>0 and -90<lat<90 and -180<=lon<=180 and 0<n<100 and 0<e<100 and
            0<vertical<100 and (0<correction<=30 if kind=='PPP' else 0<=correction<=30) and 0<=solution<=.20):
            return None,'PPP_AGE_OR_QUALITY'
        if len(f)<30 or f[21]!='SOL_COMPUTED' or f[22]!='DOPPLER_VELOCITY':
            return None,'PPP_NO_DOPPLER'
        speed,course,sd=map(float,(f[25],f[26],f[29]))
        if not finite(speed,course,sd) or not (0<=speed<100 and 0<=course<=360 and 0<sd<=.2):
            return None,'PPP_DOPPLER_QUALITY'
        return (t,lat,lon,n,e,speed,course,sd),kind
    except (ValueError,IndexError,UnicodeError,OverflowError):
        return None,'PPP_MALFORMED'

def test_ppp_bestnav():
    import zlib
    def frame(kind,correction='8.000',datum='WGS84'):
        s=('BESTNAVA,93,GPS,FINE,2451,291748000,0,0,18,26;SOL_COMPUTED,'+kind+
           ',18.75932470001,105.69506705740,8.2035,-24.1934,'+datum+
           ',0.3295,0.5200,0.7522,"9901",'+correction+
           ',0.000,40,28,28,0,1,12,11,51,SOL_COMPUTED,DOPPLER_VELOCITY,0.000,0.000,0.0089,52.727091,0.0017,0.0318,0.0159')
        return '#'+s+'*%08x'%(zlib.crc32(s.encode('ascii'),0xffffffff)^0xffffffff)
    data,status=ppp_bestnav(frame('PPP'))
    ok(status=='PPP' and data[3:5]==(.3295,.5200),'PPP SIGMA FIELD')
    for kind in ('SINGLE','PPP_CONVERGING'):
        d,st=ppp_bestnav(frame(kind,correction='0'))
        ok(d is not None and st==kind,'GNSS FALLBACK '+kind)
    for frame_bad in (frame('PPP','31'),frame('PPP','0'),
                      frame('PPP',datum='CGCS2000'),frame('PPP')[:-1],frame('PPP').replace('0.3295','0.0001')):
        ok(ppp_bestnav(frame_bad)[0] is None,'PPP FAIL CLOSED')

def run_gps():
    g=load('_v8gps',GPS)
    g._GPSRobotEpochGate=EpochGate
    ppp_status=['PPP_WAIT_BESTNAV']
    def checked_parse(line):
        data,ppp_status[0]=ppp_bestnav(line)
        return data
    g.v4.parse=checked_parse
    class G(g.GNSS):
        def report(self,valid,reason,**kw):
            gate=self._epoch_gate
            if reason=="INVALID_BESTNAV":
                reason=ppp_status[0]
            if valid:
                kw['position_type']=ppp_status[0]
            if reason=="WAITING_OR_STALE" and not gate.quiet(clock()):return
            if valid and (not gate.ready or gate.quiet(clock()) or not finite(
                    kw.get('x'),kw.get('y'),kw.get('sigma_e'),kw.get('sigma_n'))):
                valid=False;reason="GNSS_NOT_READY"
            kw.update(warm_count=len(gate.warm),
                      warm_span_s=gate.warm[-1][1]-gate.warm[0][1] if gate.warm else 0.,
                      last_gap_s=gate.last_gap,gaps=gate.gaps,
                      gsv_suppression_requested=self.changed,transport_revision='V8')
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
            if os.environ.get('V8_GSV')!='yes':return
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
            d.get('reason')=='ENU_PREVIEW' and d.get('transport_revision')=='V8' and
            d.get('transport_version')=='GNSS_FRESHNESS_V1' and d.get('position_type') in ('PPP','SINGLE','PPP_CONVERGING') and d.get('doppler_valid') is True and
            finite(*(d.get(k) for k in ('sigma_e','sigma_n','x','y','speed','doppler_sd','gnss_epoch_s','epoch_lag_growth_s'))) and
            0<d['sigma_e']<=MAX_SIGMA and 0<d['sigma_n']<=MAX_SIGMA and
            0<=d['speed']<=.5 and 0<d['doppler_sd']<=.1 and
            0<=d['epoch_lag_growth_s']<=.35 and age(d.get('sample_monotonic_s'),t,.35-d['epoch_lag_growth_s']))
def state_line(s):
    d=dict(e.split('=',1) for e in s.split(',')[1:])
    z=tuple(int(d[k]) for k in ('mode','count1','count2','pwm1','pwm2'))
    r=tuple(float(d[k]) for k in ('rpm1','rpm2'))
    ok(z[0] in (0,1,2) and all(abs(v)<=60 for v in z[3:]) and finite(*r),'BAD_ESP_STATE')
    return z[:3]+(z[0]==0 and z[3:]==(0,0) and max(map(abs,r))<.01,)
def to_start_frame(x,y,x0,y0,theta0):
    c,s=math.cos(theta0),math.sin(theta0)
    return c*(x-x0)+s*(y-y0), -s*(x-x0)+c*(y-y0)

def relative_pose(local,anchor):
    offset=anchor[7] if len(anchor)>7 else 0.
    x,y=to_start_frame(local['x'],local['y'],anchor[0],anchor[1],anchor[2]-offset)
    return [x,y,wrap(local['yaw']-anchor[2]+offset),local['v'],local['w']]

def confirmed_offset(bearing,route_bearing):
    ok(finite(bearing,route_bearing) and 0<=bearing<360 and 0<=route_bearing<360,'BAD_HEADING')
    return wrap(math.radians(route_bearing-bearing))

def verified_bearing(h, generation, now):
    if (h.get('valid') is True and h.get('aligned') is True and
        h.get('independently_verified') is True and generation is not None and
        h.get('generation') == generation and age(h.get('sample_monotonic_s'),now,.25)
        and finite(h.get('yaw_enu_rad'))):
        return (90.-math.degrees(h['yaw_enu_rad']))%360.
    return None

def relative_route(core,points):
    """Translate and rotate only. No scale, reflection, synthetic GPS or absolute yaw."""
    ok(2<=len(points)<=1000 and all(len(p)==2 and finite(*p) and math.hypot(*p)<5000
                                 for p in points),'ROUTE_OUTSIDE_ENU')
    a=points[0]
    first=next((p for p in points[1:] if math.dist(a,p)>.25),None)
    ok(first is not None,'NO_FIRST_LEG')
    theta=math.atan2(first[1]-a[1],first[0]-a[0])
    local=[to_start_frame(*p,*a,theta) for p in points]
    plan=core.build_plan(local)
    stops=[0.]+[z[0] for z in plan.corners]+[plan.s[-1]]
    ok(2.<=plan.s[-1]<=MAX_LEN,'ROUTE_LENGTH')
    ok(min(b-a for a,b in zip(stops,stops[1:]))>=1.,'CORNERS_TOO_CLOSE')
    return plan,theta

def map_start_distance(r,g):
    p=r.get('map_start')
    if isinstance(p,(list,tuple)) and len(p)==2 and finite(*p,g.get('x'),g.get('y')):
        return math.dist(p,(g['x'],g['y']))
    return None

def relative_step(control,plan,pose,dt):
    ok(isinstance(pose,(list,tuple)) and len(pose)==5 and finite(*pose),'BAD_LOCAL_POSE')
    x,y,yaw,vm,wm=pose
    v,w,state=control.step(plan,(x,y),yaw,vm,wm,dt)
    if control.deviation is not None and control.deviation>MAX_DEVIATION:
        return control.halt('DEVIATION')
    return v,w,state

def run_rpp():
    # No global pose subscription. Only the driver holding a fresh START can
    # supply an anchored local pose. This node has no motor command publisher.
    mod=load('_v8preview',ROOT/'navigation/real/gpsrobot_rpp_real_v4.py')
    core=getcore()
    origin=ROOT/'localization/enu_origin_v3_trial.json'
    initial=sha(origin)
    class Preview(mod.Node):
        def __init__(self):
            super().__init__('gpsrobot_rpp_real_v4')
            self.origin=obj(origin.read_text())
            self.permit={}
            self.reset()
            self.create_subscription(mod.Float64MultiArray,'/gpsrobot/nav/waypoints_v8',self.on_route,10)
            self.create_subscription(mod.String,HUD,self.receive,1)
            self.cmd=self.create_publisher(mod.TwistStamped,'/gpsrobot/diagnostics/rpp_real_candidate_v4',10)
            self.status=self.create_publisher(mod.String,'/gpsrobot/diagnostics/rpp_real_status_v4',10)
            self.create_timer(.1,self.tick)
        def reset(self):
            self.ticket=secrets.token_hex(12)
            self.binding=None
            self.control=core.Controller()
            self.last_tick=self.plan=self.route_digest=self.map_start=self.bearing=None
            self.wait='WAIT_ROUTE'
        def receive(self,m):
            try:self.permit=obj(m.data)
            except Exception:self.permit={}
        def on_route(self,m):
            self.reset()
            try:
                raw=list(m.data)
                if not raw:return
                digest=route_hash(raw)
                ok(sha(origin)==initial,'ENU_ORIGIN_CHANGED')
                pts=[mod.enu(a,b,self.origin['lat'],self.origin['lon']) for a,b in zip(raw[::2],raw[1::2])]
                plan,theta=relative_route(core,pts)
                self.bearing=(90.-math.degrees(theta))%360.
                self.map_start=pts[0]
                self.plan=plan
                self.route_digest=digest
            except Exception as exc:
                self.wait='ROUTE_REJECTED_'+str(exc)[:45]
                self.get_logger().warning(self.wait)
        def tick(self):
            t=clock()
            v=w=0.
            d=self.permit
            token=d.get('run')
            state='WAIT_STOP' if self.plan else self.wait
            enabled=(self.plan is not None and isinstance(token,str) and bool(re.fullmatch('[0-9a-f]{24}',token))
                     and age(d.get('at'),t,.18) and d.get('ticket')==self.ticket and d.get('live') is True
                     and d.get('digest')==self.route_digest and d.get('mode')=='AUTO' and d.get('relative') is True)
            if self.binding and (not enabled or token!=self.binding):
                if not self.control.latched:self.control.halt('REARM_NEW_ROUTE')
            if enabled and not self.control.latched:
                if self.binding is None:self.binding=token
                dt=.1 if self.last_tick is None else t-self.last_tick
                try:
                    v,w,state=relative_step(self.control,self.plan,d.get('relative_pose'),dt)
                except Exception as exc:
                    v,w,state=self.control.halt('RPP_ERROR_'+str(exc)[:32])
            self.last_tick=t if enabled else None
            if self.control.latched:v,w,state=0.,0.,self.control.latched
            out=dict(mode='REAL_PREVIEW',motor_enabled=False,state=state,
                route_ready=self.plan is not None,route_digest=self.route_digest,
                route_bearing_deg=self.bearing,map_start=self.map_start,
                v8_authorized=enabled,motion_status_topic=HUD,
                ticket=self.ticket,run=self.binding,controller=REL_CONTROLLER,
                length_m=self.plan.s[-1] if self.plan else None,
                sample_monotonic_s=t,preview_v=v,preview_w=w,
                rearm_required=self.control.latched is not None,
                corner_index=self.control.corner_index,corners_total=len(self.plan.corners) if self.plan else 0,
                remaining_m=self.control.remaining,deviation_m=self.control.deviation)
            cmd=mod.TwistStamped()
            cmd.header.stamp=self.get_clock().now().to_msg()
            cmd.header.frame_id='base_link'
            cmd.twist.linear.x=float(v)
            cmd.twist.angular.z=float(w)
            self.cmd.publish(cmd)
            self.status.publish(message(mod.String,out))
    spin_one(mod.rclpy,Preview)

def run_firebase():
    # Use installed V5 login/credentials, route validation, Android ACK and STOP.
    # A preview START is never an actuator authorization.
    fb=load('_v8app',APP)
    ctx={'node':None,'req':None,'grant':None,'next':0.}
    def fingerprint(command):
        return hashlib.sha256(json.dumps(command,sort_keys=True,allow_nan=False).encode()).digest()
    def publish(data):
        n=ctx['node']
        if n is not None and fb.rclpy.ok():
            m=fb.String();m.data=wire(data);n.lease.publish(m)
    def revoke(reason):
        ctx['grant']=None
        publish(dict(at=clock(),ok=False,reason=reason))
    class Cloud(fb.Firebase):
        def get(self,path,*a,**kw):
            before=clock()
            try:response=super().get(path,*a,**kw)
            except Exception:
                if path==fb.COMMAND_PATH and ctx['node'] is not None:revoke('FIREBASE_LOST')
                raise
            if path==fb.COMMAND_PATH and ctx['node'] is not None:
                cmd=response if isinstance(response,dict) else {}
                if cmd.get('id')!=ctx['req']:
                    ctx['req']=cmd.get('id')
                    revoke('APP_STOP_OR_NEW_COMMAND')
                grant=ctx['grant']
                if grant and (cmd.get('action')!='PREVIEW_ROUTE_V5' or cmd.get('mode')!='REAL_PREVIEW_V5'
                        or cmd.get('route_id')!=grant['route_id']):
                    revoke('APP_STOP_OR_NEW_COMMAND')
                    return response
                if grant and clock()>=ctx['next']:
                    ctx['next']=clock()+.45
                    try:
                        ok(cmd.get('action')=='PREVIEW_ROUTE_V5' and cmd.get('mode')=='REAL_PREVIEW_V5'
                           and cmd.get('id')==grant['request'] and cmd.get('route_id')==grant['route_id'],'CLOUD_COMMAND')
                        cloud=super().get('robot/route_preview_v1')
                        ok(fb.correlated_route(cmd,cloud)==grant['digest'] and age(before,clock(),1.45),'CLOUD_CHANGED')
                        publish(dict(grant,at=before))
                    except Exception:revoke('CLOUD_UNCONFIRMED')
            return response
    class Commands(fb.CommandNode):
        def create_publisher(self, msg_type, topic, *args, **kw):
            if topic == '/gpsrobot/nav/waypoints':
                topic = '/gpsrobot/nav/waypoints_v8'
            return super().create_publisher(msg_type, topic, *args, **kw)
        def __init__(self):
            super().__init__()
            self.sent_at=-1e9;self.prior_ticket=None
            self.lease=self.create_publisher(fb.String,CLOUD,10)
            ctx['node']=self
        def waypoints(self,points):
            self.sent_at=clock()
            return super().waypoints(points)
        def on_preview_status(self,key,m):
            super().on_preview_status(key,m)
            if key=='rpp':
                r=self.current_preview('rpp')
                if (not finite(r.get('sample_monotonic_s')) or r['sample_monotonic_s']<self.sent_at
                        or (self.prior_ticket and r.get('ticket')==self.prior_ticket)):
                    self.preview_status.pop('rpp',None)
        def stop(self):
            revoke('APP_STOP')
            return super().stop()
        def preview_request(self,cmd,cloud):
            revoke('APP_REQUEST')
            if cmd.get("action")=='PREVIEW_ROUTE_V5':
                self.prior_ticket=self.current_preview('rpp').get('ticket')
                self.preview_status.pop('rpp',None)  # every new request must get a new ticket
            check,out,extra=super().preview_request(cmd,cloud)
            if cmd.get('action')=='PREVIEW_START_V5':
                extra['message']='App V5 chỉ xem thử. Muốn chạy cần App V8 và xác nhận tuyến mới.'
            if cmd.get('action')=='PREVIEW_ROUTE_V5' and check=='VALID' and out=='PREVIEW_ROUTE_CONFIRMED':
                try:
                    digest=fb.correlated_route(cmd,cloud.get('robot/route_preview_v1'))
                    r=self.current_preview('rpp')
                    ok(fb.rpp_matches(r,digest,clock()) and re.fullmatch('[0-9a-f]{24}',r.get('ticket',''))
                       and r.get('run') is None and r.get('rearm_required') is False
                       and cmd['id']==ctx['req'],'ROUTE_ACK_MISMATCH')
                    ctx['grant']=dict(ok=True,request=cmd['id'],route_id=cmd['route_id'],digest=digest,ticket=r['ticket'])
                    ctx['next']=0.
                    # Re-read the command and publish the matching route before
                    # sending the Android ACK, even when START follows immediately.
                    confirmed=cloud.get(fb.COMMAND_PATH)
                    ok(ctx['grant'] and ctx['next']>0 and fingerprint(confirmed)==fingerprint(cmd),'APP_CHANGED_BEFORE_ACK')
                    extra['message']='Tuyến tương đối '+digest[:6]+'. Đặt xe cùng chiều đoạn đầu. Kiểm tra Terminal trước START.'
                except Exception:
                    out='PREVIEW_ROUTE_NOT_CONFIRMED'
                    extra['message']='Chưa có xác nhận mới từ RPP. Gửi lại tuyến.'
            if cmd.get('action')=='PREVIEW_ROUTE_V5' and out!='PREVIEW_ROUTE_CONFIRMED' and out!='PREVIEW_ROUTE_NOT_CONFIRMED':
                revoke(str(out)[:55])
            if cmd.get('action')=='PREVIEW_ROUTE_V5' and out=='PREVIEW_ROUTE_NOT_CONFIRMED' and check=='VALID':
                revoke('ROUTE_ACK_TIMING')
            return check,out,extra
    fb.Firebase=Cloud;fb.CommandNode=Commands
    sys.argv=[str(APP)]
    print('V8 RELATIVE · Firebase xác nhận tuyến, bấm START trên bản đồ V8.',flush=True)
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
    b=load('_v8bridge',BRIDGE)
    live=os.environ['GPSROBOT_MANUAL_GROUND_LIVE']=='1'
    port=ident(DEVICES[0])
    class Link(b.GpsRobotSerialBridge):
        def __init__(self):
            super().__init__()
            ok(self.enable_motors==self.manual_stand==live,'S2_MODE')
            self.es=self.create_publisher(b.String,S2,5)
            self.lease=Path(os.environ['V8_WORK'])/'alive'
            self.born=self.ping_at=clock()
        def allowed(self,t):
            return (lease_good(self.lease,t) and age(self.last_state,t,.45) and
                    check_unique(self,self.command_topic,'gpsrobot_manual_mode_manager'))
        def on_velocity(self,m):
            if live and (m.twist.linear.x or m.twist.angular.z) and not self.allowed(clock()):
                self.stop_stand('V8 command source, lease or feedback lost')
                return
            super().on_velocity(m)
        def on_timer(self):
            try:
                now=clock()
                ok(ident(DEVICES[0])==port,'ESP32_USB_CHANGED')
                if live and (self.armed or self.command not in (None,ZERO)) and not self.allowed(now):
                    self.stop_stand('V8 watchdog')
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

def start_id8(key,digest):
    """Bind the map confirmation to the exact coordinates and an in-memory key."""
    ok(isinstance(key,str) and re.fullmatch('[a-f0-9]{32}',key) and
       isinstance(digest,str) and re.fullmatch('[a-f0-9]{64}',digest),'BAD_START')
    return hashlib.sha256(('GPSRobotV8/'+key+'/'+digest).encode('ascii')).hexdigest()[:32]

def check_action8(act,num,token,rid,digest,proof,hud,now):
    ok(act in ('IDLE','START','PING') and type(num) is int and
       all(isinstance(f,str) for f in (token,rid,digest,proof)),'ACTION')
    if act=='IDLE':
        ok(num==0 and not (token or rid or digest or proof),'IDLE')
        return
    ok(0<num<2**53 and re.fullmatch('[0-9a-f]{24}',token) and
       re.fullmatch('[0-9a-f]{32}',rid) and re.fullmatch('[0-9a-f]{64}',digest),'BAD_KEY')
    ok(age(hud.get('at'),now,.18) and hud.get('live') is True and hud.get('straight') is STRAIGHT
       and hud.get('token')==token and hud.get('route_id')==rid and hud.get('digest')==digest,'WRONG_ROUTE')
    if act=='START':
        ok(hud.get('mode')=='READY' and not hud.get('run'),'NOT_READY')
        ok(secrets.compare_digest(rid,start_id8(proof,digest)),'UNCONFIRMED_START')
    else:ok(proof=='' and hud.get('mode') in ('READY','AUTO'),'BAD_PING')

class AutoSession:
    """A single authenticated START. A heartbeat can never start or resume motion."""
    def __init__(self):
        self.run=None;self.blocked=set();self.used_routes=set();self.last_id={}
        self.note='WAIT_ROUTE';self.token='';self.binding=None;self.key=None
        self.session=None;self.started=self.beat=-1e9
        self.guard_since=None;self.release=False;self.number=-1
    def drop(self,why):
        if self.run:
            self.blocked.add(self.binding[0])
            self.used_routes.add(self.binding[-1])
            self.release=True
        self.note=why;self.run=None;self.token='';self.guard_since=None
        self.key=None
    def sync(self,now,binding,why):
        if self.run:
            if why:self.drop(why)
            elif self.binding!=binding:self.drop('ROUTE_OR_IMU_CHANGED')
            elif not age(self.beat,now,LINK_TTL):self.drop('APP_TIMEOUT')
            elif not age(self.started,now,getattr(self,"route_timeout",MAX_AUTO_SEC)):self.drop('ROUTE_TIMEOUT')
            return
        if why or not binding or self.release or binding[0] in self.blocked or binding[-1] in self.used_routes:
            self.token='';self.key=None;self.guard_since=None
            return
        if binding!=self.key:
            self.guard_since=now;self.key=binding;self.token=''
        if self.guard_since is not None and now-self.guard_since>=1. and not self.token:
            self.token=secrets.token_hex(12)
    def input(self,now,session,action,number,token,stamp,binding,why):
        self.sync(now,binding,why)
        valid=(type(number) is int and 0<number<2**53 and isinstance(session,str) and
               len(binding)==7 and session==binding[-2] and age(stamp,now,.2) and
               self.token and token==self.token and not why)
        if self.run:
            if action=='IDLE':self.drop('APP_STOP')
            elif not valid or session!=self.session or number!=self.number or action!='PING':
                self.drop('LINK_OR_TAKEOVER')
            elif stamp>=self.beat:self.beat=stamp
        elif action=='START' and valid and number>self.last_id.get(session,0) and binding==self.key:
            self.last_id[session]=number
            self.number=number;self.session=session;self.binding=binding
            self.started=now;self.beat=stamp;self.run=secrets.token_hex(12);self.note='AUTO'


def check_route(r,c,t):
    if str(r.get('state','')).startswith('ROUTE_REJECTED_'):return r['state'][:60]
    if c.get('ok') is False:return str(c.get('reason','WAIT_NEW_ROUTE'))[:45]
    if not c or c.get('ok') is not True:return 'WAIT_NEW_ROUTE'
    if not age(c.get('at'),t,2.):return 'ROUTE_LEASE_EXPIRED'
    if not age(r.get('sample_monotonic_s'),t,.22):return 'RPP_STALE'
    if r.get('controller')!=REL_CONTROLLER or r.get('route_ready') is not True:return 'NO_RPP_ROUTE'
    if r.get('route_digest')!=c.get('digest') or r.get('ticket')!=c.get('ticket'):return 'ROUTE_CHANGED'
    if not all(isinstance(c.get(k),str) and re.fullmatch(pat,c[k]) for k,pat in (
        ('ticket','[a-f0-9]{24}'),('digest','[a-f0-9]{64}'),('request','[a-f0-9-]{36}'),('route_id','[a-f0-9]{32}'))):return 'BAD_ROUTE'
    if r.get('rearm_required') is not False or r.get('state') not in RUN:return str(r.get('state','RPP_HALT'))[:55]
    if not finite(r.get('length_m')) or not 2<=r['length_m']<=MAX_LEN:return 'ROUTE_LENGTH'
    if not finite(r.get('route_bearing_deg')) or not 0<=r['route_bearing_deg']<360:return 'BAD_ROUTE_BEARING'
    if type(r.get('corners_total')) is not int or not 0<=r['corners_total']<=1000:return 'BAD_CORNER_COUNT'
    return ''
def ai_ok(d,t):
    points=d.get('centers')
    visible=d.get('edges')
    return (d.get('ok') is True and d.get('road') is True and d.get('reason')=='ROAD'
            and d.get('hazard') is False and age(d.get('capture'),t,.50)
            and age(d.get('at'),t,.35) and d['capture']<=d['at']
            and isinstance(points,(list,tuple)) and len(points)==4
            and isinstance(visible,(list,tuple)) and len(visible)==4 and all(type(b) is bool for b in visible)
            and all(isinstance(p,(list,tuple)) and len(p)==2 and finite(*p) and 0<=p[0]<640 and p[1]==y
                    for p,y in zip(points,(432,384,336,288))))

def vision_command(r,ai,t):
    """A clear road is necessary. Vision cannot start, accelerate, pivot or cancel braking."""
    ok(ai_ok(ai,t),'AI_BLOCKED')
    v,w=s2pair(r['preview_v'],r['preview_w'],r['state'])
    if r['state']!='TRACK' or not v or abs(w)>=.065 or r['deviation_m']>=.18:
        return (v,w),0.
    if r['remaining_m']<.60:return (v,w),0.
    # On an unmirrored C920, x grows right and positive base_link yaw is left.
    seen=[(p[0]-319.5)/320. for p,good in zip(ai['centers'],ai['edges']) if good]
    if len(seen)<2 or max(seen)-min(seen)>.22:return (v,w),0.
    e=sum(seen)/len(seen)
    if abs(e)<.035:return (v,w),0.
    dw=max(-.025,min(.025,-.12*e))
    if abs(w)>.02 and dw*w<0:dw=0.
    final=round(max(-.15,min(.15,w+dw)),4)
    return (v,final),round(final-w,4)

def pose_variances(cov):
    # ROS fixed-length float64 arrays may expose NumPy scalars. Normalize
    # only the three pose variances, preserving strict checks on all packets.
    ok(len(cov)==36,'ODOM_COV')
    diag=(cov[0],cov[7],cov[35])
    ok(all(isinstance(x,Real) and not isinstance(x,bool) for x in diag),'ODOM_COV')
    values=tuple(float(x) for x in diag)
    ok(finite(*values) and min(values)>=0.,'ODOM_COV')
    return values

def odometry(node,m,frame,limit):
    stamp=fresh_header(node,m,limit)
    ok(m.header.frame_id==frame and m.child_frame_id=='base_link','ODOM_FRAME')
    p=m.pose.pose.position;q=m.pose.pose.orientation
    v=m.twist.twist.linear;w=m.twist.twist.angular
    vx,vy,vh=pose_variances(m.pose.covariance)
    ok(finite(p.x,p.y,q.w,q.x,q.y,q.z,v.x,v.y,w.z) and
       .99<=math.hypot(q.x,q.y,q.z,q.w)<=1.01,'ODOM_BAD')
    return dict(x=p.x,y=p.y,yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),
                v=v.x,vy=v.y,w=w.z,pvar=max(vx,vy),hvar=vh,stamp=stamp)
def stale_odom(d,ns,sec):
    return not d or not 0<=ns-d['stamp']<=sec*1e9

def odom_note(reason,box,issues,ns):
    if reason not in ('local_STALE','wheel_STALE'):return ''
    key=reason.split('_',1)[0]
    msg=box.get(key)
    if msg:
        ms=(ns-msg['stamp'])/1e6
        return ('Mẫu trễ %.1f ms'%ms) if ms>=0 else ('Dấu thời gian vượt %.1f ms'%-ms)
    code=issues.get(key,'NO_RX')
    return {'NO_RX':'Chưa nhận bản tin','STAMP':'Dấu thời gian ngoài 0–420 ms',
            'ODOM_FRAME':'Cần odom → base_link','ODOM_COV':'Phương sai không hợp lệ',
            'ODOM_BAD':'Giá trị hoặc quaternion sai','ODOM_REPLAY':'Dấu thời gian trùng hoặc lùi',
            'ODOM_JUMP':'Vị trí hoặc góc thay đổi đột ngột'}.get(code,'Không đọc được bản tin')+' ('+code+')'
def message(cls,d):
    x=cls();x.data=wire(d);return x


INBOX={
 'heading':('/gpsrobot/real/heading_enu_status_v4','gpsrobot_heading_enu_v6_verify'),
 'gps':('/gpsrobot/real/gps_status_v3','gpsrobot_gnss_ros_v3'),
 'rpp':('/gpsrobot/diagnostics/rpp_real_status_v4','gpsrobot_rpp_real_v4'),
 'link':(S2,'gpsrobot_serial_bridge'),
 'cloud':(CLOUD,'gpsrobot_firebase_real_preview_v4')}
ODOM={
 'local':('/gpsrobot/localization/odometry_v3_integrated','gpsrobot_ekf_local_v3_integrated','odom'),
 'wheel':('/gpsrobot/real/wheel_odom_v3','gpsrobot_wheel_odom_v3','odom')}
IMU='/gpsrobot/real/imu_status'
BIAS='/gpsrobot/real/imu_corrected_v3'
ESP='/gpsrobot/real/esp32_status'
def lease_good(path,now):
    try:return age(float(path.read_text()),now,LOG_HEARTBEAT)
    except (OSError,ValueError):return False
def run_manager(work):
    b=load('_v8manual',VISION/'gpsrobot_manual_mode_manager_speed_s2.py')
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu,CompressedImage
    from rclpy.qos import qos_profile_sensor_data
    class Driver(b.ManualManager):
        def __init__(self):
            super().__init__()
            self.auto=AutoSession();self.box={};self.locked=''
            self.odom_issues={}
            self.zero_since=None;self.counts=None;self.esp_at=-1e9;self.enc_still=False
            self.corr=None;self.corr_since=None;self.raw_ns=0;self.bias_ns=0
            self.last_ctrl=None;self.last_log=-1e9;self.logged=None;self.last_graph=-1e9
            self.graph='DISCOVERY';self.auto_graph='DISCOVERY';self.prev_gps=None
            self.prev_rpp=0.;self.motion_since=None;self.anchor=None
            self.dry_heading=None
            self.last_beat=-1e9;self.cv_seq=0.;self.travel=0.;self.ai_dw=0.;self.mismatch_since=None
            self.braking=False;self.last_nonzero=-1e9;self.still_after=-1e9
            self.report=self.create_publisher(b.String,HUD,5)
            self.incoming=dict(INBOX)
            if AI:self.incoming['ai']=(ROAD,'gpsrobot_vision_v8')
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
            auto.append(('/gpsrobot/nav/waypoints_v8','gpsrobot_firebase_real_preview_v4'))
            self.graph=next(('SOURCE_'+n for p,n in required if not check_unique(self,p,n)),'')
            self.auto_graph=next(('SOURCE_'+n for p,n in auto if not check_unique(self,p,n)),'')
        def estop(self,why):
            # A guard notification also produces a STOP from WebRTC.
            # Latch the first cause and never reflect that response in a loop.
            if self.locked:
                self.emit(ZERO)
                return
            self.locked=why
            self.gate.stop(True,why)
            self.fail(why)
        def fail(self,why):
            if self.auto.run or (self.auto.release and not self.braking):
                if self.auto.run:self.auto.drop(why)
                self.braking=True;self.still_after=clock()
                self.gate.stop()
                self.get_logger().warning('AUTO STOP '+why)
            self.emit(ZERO)
        def fault(self,reason):
            if self.auto.run:self.fail(reason)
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
                    if self.auto.run:
                        delta=math.hypot(d['x']-prev['x'],d['y']-prev['y'])
                        ok(delta<.15 and abs(wrap(d['yaw']-prev['yaw']))<.22,'ODOM_JUMP')
                        if k=='wheel':self.travel+=delta
                self.box[k]=d
                self.odom_issues.pop(k,None)
            except Exception as exc:
                self.box.pop(k,None);self.fault(k+'_ODOM')
                code=str(exc) if isinstance(exc,ValueError) else ''
                self.odom_issues[k]=code if code in ('STAMP','ODOM_FRAME','ODOM_COV',
                    'ODOM_BAD','ODOM_REPLAY','ODOM_JUMP') else 'ODOM_DECODE'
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
                if k=='ai':
                    ok(finite(d.get('capture')) and d['capture']>self.cv_seq,'AI_REPLAY')
                    if not ai_ok(d,now):self.fault('AI_BLOCKED')
                    self.cv_seq=d['capture']
                if k=='link' and d.get('fault') is not False:self.estop('S2_LATCH')
                if k=='cloud' and (d.get('ok') is not True or d.get('request')!=old.get('request')):self.fault('CLOUD_STOP_OR_CHANGE')
                if k=='rpp':
                    ok(d['sample_monotonic_s']>self.prev_rpp,'RPP_ORDER')
                    self.prev_rpp=d['sample_monotonic_s']
                    if self.auto.run and (d.get('ticket')!=old.get('ticket') or d.get('state') not in RUN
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
            g=self.box.get('gps',{})
            if not validate_gps(g,t):
                if g.get('valid') and finite(g.get('sigma_e'),g.get('sigma_n')) and max(g['sigma_e'],g['sigma_n'])>MAX_SIGMA:
                    return 'GPS_SIGMA_HIGH'
                return 'GPS_'+str(g.get('reason','STALE'))[:42] if not g.get('valid') else 'GPS_AGE_OR_QUALITY'
            for k in ODOM:
                if stale_odom(self.box.get(k),ns,.42):return k+'_STALE'
            loc=self.box['local']
            wheel=self.box['wheel']
            if not finite(*self.imu[:3],self.corr) or abs(self.imu[1]-self.corr)>.08:return 'IMU_BIAS_MISMATCH'
            if abs(loc['vy'])>.08 or abs(wheel['vy'])>.08:return 'LATERAL_VELOCITY'
            if abs(loc['v']-wheel['v'])>.14:return 'EKF_SPEED_MISMATCH'
            a=self.box.get('ai',{})
            if not ai_ok(a,t):
                return 'AI_STALE_OR_INVALID' if a.get('ok') is True else 'AI_'+str(a.get('reason','WAIT'))[:38]
            r=self.box.get('rpp',{})
            c=self.box.get('cloud',{})
            why=check_route(r,c,t)
            if why:return why
            if c['request'] in self.auto.blocked or c['route_id'] in self.auto.used_routes:return 'NEW_ROUTE_REQUIRED'
            if self.auto.run:
                if not self.live or self.anchor is None:return 'ANCHOR_MISSING'
                if (abs(loc['v'])>.20 or abs(wheel['v'])>.25 or max(abs(self.corr),abs(loc['w']))>.53
                    or min(loc['v'],wheel['v'])<-.08):return 'MOTION_OVERSPEED_OR_REVERSE'
                x,y,y0,w0,i0,gx,gy,offset=self.anchor
                dyaw=wrap(loc['yaw']-y0)
                if abs(wrap((wheel['yaw']-w0)-(self.imu[0]-i0)))>math.radians(10):return 'ENCODER_IMU_MISMATCH'
                if abs(wrap(dyaw-(self.imu[0]-i0)))>math.radians(8):return 'EKF_IMU_MISMATCH'
                if self.travel>self.route_length+1. or math.hypot(loc['x']-x,loc['y']-y)>self.route_length+1.:
                    return 'TRAVEL_LIMIT'
                # GNSS is a coarse consistency check only. Never inject the
                # direction of the App's first leg into either EKF.
                rx,ry=to_start_frame(loc['x'],loc['y'],x,y,y0-offset)
                sx,sy=to_start_frame(g['x'],g['y'],gx,gy,self.route_theta)
                if math.hypot(sx-rx,sy-ry)>max(3.,3.*max(g['sigma_e'],g['sigma_n'])):
                    return 'GNSS_DISPLACEMENT_CONFLICT'
                if self.heading_conflict(g,wrap(dyaw+offset),loc,t):return 'CHECK_FIRST_DIRECTION'
                return ''
            if r.get('run') is not None:return 'NEW_ROUTE_REQUIRED'
            dist=map_start_distance(r,g)
            if not finite(dist) or dist>MAX_START:return 'START_DISTANCE'
            if not self.still(t) or self.box['link'].get('armed') is not False:
                return 'WAIT_STANDSTILL'
            if max(abs(loc['v']),abs(wheel['v']))>.025 or max(abs(loc['w']),abs(wheel['w']))>.07 or g['speed']>.055:
                return 'WAIT_STOP'
            if not self.live:return 'DRY_ROUTE_OK'
            # With the last tab closed no new neutral heartbeat is possible
            # until a new map request opens video. Require a fresh neutral
            # packet from that session before issuing a READY token.
            if self.auto.release or self.braking or self.gate.needs_release or self.gate.command!=ZERO or not age(self.last_beat,t,.25):
                return 'WAIT_VIDEO_RELEASE'
            return ''
        def heading_conflict(self,g,dyaw,loc,t):
            # Veto sustained gross disagreement only when moving forward and
            # Doppler is informative. A stationary sample never defines yaw.
            if (loc['v']>.06 and abs(loc['w'])<.08 and abs(self.corr)<.08 and
                g['speed']>=max(.06,4*g['doppler_sd']) and finite(g.get('course_enu_rad')) and
                abs(wrap(g['course_enu_rad']-self.route_theta-dyaw))>math.radians(55)):
                if self.mismatch_since is None:self.mismatch_since=t
                return t-self.mismatch_since>=.75
            self.mismatch_since=None
            return False
        def binding(self):
            c=self.box.get('cloud',{})
            return (c.get('request'),c.get('digest'),c.get('ticket'),self.imu[3] if self.imu else None,
                    REL_CONTROLLER,self.gate.session,c.get('route_id'))
        def sync(self,t,why):
            running=self.auto.run
            self.auto.sync(t,self.binding(),why)
            if running and not self.auto.run:self.fail(self.auto.note)
        def on_manual(self,m):
            t=clock()
            try:
                ok(len(m.data)<800,'MANUAL_SIZE')
                d=obj(m.data);z=d.pop('v8',None)
                ok(isinstance(z,list) and len(z)==7 and z[0] in ('IDLE','START','PING') and isinstance(z[2],str),'BAD_SESSION')
                seq=self.gate.seq;session=self.gate.session
                self.gate.accept(d,time.monotonic_ns())
                if self.gate.locked:
                    if not self.locked:self.estop('BAD_MANUAL')
                    return
                if self.gate.session!=d['session'] or self.gate.seq!=d['seq'] or (session==d['session'] and seq>=d['seq']):
                    self.fault('MANUAL_REPLAY');return
                released=d['dir']=='STOP' and d['released'] is True and age(d['stamp_ns']/1e9,clock(),.2)
                if released and not self.gate.needs_release:self.last_beat=t
                if not self.live and released and z[0]=='IDLE':
                    bearing=z[6]
                    ok(bearing is None or (finite(bearing) and bearing in (0,90,180,270)),'BAD_HEADING')
                    self.dry_heading=(bearing,t,d['session'])
                if not released and (self.auto.run or self.braking or self.auto.release):
                    self.fail('MANUAL_TAKEOVER' if d['dir']!='STOP' else 'VIDEO_OR_LINK_LOST');self.gate.stop();return
                cloud=self.box.get('cloud',{})
                if z[0]!='IDLE' and (not released or not self.live or z[4]!=cloud.get('route_id') or z[5]!=cloud.get('digest')):
                    self.gate.stop();self.fail('CONFLICT');return
                if z[0]=='IDLE' and released and not self.auto.run and self.still(t):
                    self.auto.release=False;self.braking=False
                if z[0]!='IDLE' or self.auto.run:
                    ns=self.get_clock().now().nanoseconds;t=clock()
                    why=self.reasons(t,self.base_reason(t,ns),ns)
                    prior=self.auto.run
                    if not prior and not why and z[0]=='START':
                        length=self.box.get('rpp',{}).get('length_m')
                        ok(finite(length) and length>=2.,'ROUTE_LENGTH')
                        self.route_length=length
                        self.auto.route_timeout=max(MAX_AUTO_SEC,length/.08+60.+20.*self.box['rpp']['corners_total'])
                    self.auto.input(t,d['session'],z[0],z[1],z[2],z[3],self.binding(),why)
                    if prior and not self.auto.run:
                        self.fail(self.auto.note);self.gate.stop();return
                    if self.auto.run and not prior:
                        a=self.box['local']
                        g=self.box['gps']
                        offset=confirmed_offset(float(os.environ['GPSROBOT_CONFIRMED_BEARING']),self.box['rpp']['route_bearing_deg'])
                        self.anchor=(a['x'],a['y'],a['yaw'],self.box['wheel']['yaw'],self.imu[0],g['x'],g['y'],offset)
                        self.route_theta=math.radians(90.-self.box['rpp']['route_bearing_deg'])
                        self.travel=0.
                        self.mismatch_since=None
                        self.last_nonzero=-1e9
                        self.motion_since=None
                        self.heading_ref=None
                if not self.auto.run and d['dir']=='STOP':self.emit(ZERO)
            except Exception:
                self.estop('INVALID_OPERATOR_INPUT')
        def emit(self,cmd):
            # AUTO only. The S2 operator channel still supplies STOP and heartbeats.
            if not self.live or not self.auto.run:cmd=ZERO
            v,w=cmd
            msg=b.TwistStamped();msg.header.frame_id='base_link'
            msg.header.stamp=self.get_clock().now().to_msg()
            msg.twist.linear.x=float(v);msg.twist.angular.z=float(w)
            self.pub.publish(msg)
            if cmd!=ZERO:self.last_nonzero=clock()
            self.last=cmd
            if self.gate.event is not None:
                event,self.gate.event=self.gate.event,None
                self.guard.publish(message(b.String,event))
        def auto_cmd(self,t):
            r=self.box['rpp'];h=self.auto
            if r.get('run')!=h.run:
                ok(t-h.started<.32 and r.get('run') is None,'RPP_NOT_BOUND')
                return ZERO
            ok(r['sample_monotonic_s']>=h.started and r.get('v8_authorized') is True,'RPP_BINDING')
            if r['state']=='WAIT_STOP':
                ok(t-h.started<1.,'WAIT_STOP_TIMEOUT')
                return ZERO
            ok(finite(r.get('deviation_m'),r.get('remaining_m')) and
               0<=r['deviation_m']<=MAX_DEVIATION and 0<=r['remaining_m']<=self.route_length,'RPP_GEOMETRY')
            cmd,self.ai_dw=vision_command(r,self.box['ai'],t)
            if cmd!=ZERO:
                mode='DRIVE' if cmd[0] else 'LEFT' if cmd[1]>0 else 'RIGHT'
                if not self.motion_since or self.motion_since[0]!=mode:
                    self.motion_since=(mode,t,self.counts,self.imu[0])
                else:
                    _,begun,(a,b1),yaw=self.motion_since
                    left=a-self.counts[0]
                    right=b1-self.counts[1]
                    moved=min(abs(left),abs(right))>=6
                    if mode=='DRIVE':
                        if moved:ok(min(left,right)>0,'ENCODER_SIGN')
                        response=moved
                    else:
                        delta=wrap(self.imu[0]-yaw)*math.copysign(1,cmd[1])
                        ok(delta>-.05,'TURN_RESPONSE')
                        response=moved and delta>.035
                    # Rolling windows: a few good counts before a stall must
                    # not buy an additional full timeout.
                    if response:self.motion_since=(mode,t,self.counts,self.imu[0])
                    elif t-begun>1.6:raise ValueError('TURN_RESPONSE' if moved else 'ENCODER_STALL')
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
                self.gate.stop(reason='V8 watchdog')
            self.last_ctrl=t
            if t-self.last_graph>.25:self.rescan()
            ns=self.get_clock().now().nanoseconds;t=clock()
            base=self.base_reason(t,ns)
            why=self.reasons(t,base,ns)
            self.sync(t,why)
            cmd=ZERO
            self.ai_dw=0.
            if self.auto.run:
                try:cmd=self.auto_cmd(t)
                except Exception as exc:
                    why=str(exc)[:44] or 'AUTO_ERROR'
                    self.fail(why)
                    cmd=ZERO
            else:
                if self.gate.output(time.monotonic_ns())!=ZERO:
                    self.gate.stop(reason='AUTO only')
            if not age(self.last_ctrl,clock(),.12):
                self.fault('CONTROL_LATE');self.gate.stop();cmd=ZERO
            self.emit(cmd)
            r=self.box.get('rpp',{});a=self.box.get('ai',{});g=self.box.get('gps',{})
            note=self.auto.note
            if why in ('WAIT_VIDEO_RELEASE','DRY_ROUTE_OK') or (not why and not self.auto.run):
                note=''
            mode='DRY' if not self.live else 'AUTO' if self.auto.run else 'READY' if self.auto.token else 'IDLE'
            d=dict(at=clock(),mode=mode,reason='READY' if mode=='READY' else r.get('state') if mode=='AUTO' else why or 'STABILIZING',
                   manual=base or ('DRY_NO_MOTORS' if not self.live else 'WAIT_RELEASE' if self.braking or self.auto.release else 'AUTO_ONLY'),
                   live=self.live,ai=AI,straight=STRAIGHT,ai_state=self.box.get('ai',{}).get('reason'),stop=note,
                   token=self.auto.token,run=self.auto.run,ticket=r.get('ticket'),digest=r.get('route_digest'),
                   route_id=self.box.get('cloud',{}).get('route_id'),operator=self.gate.session,
                   length=r.get('length_m'),remaining=r.get('remaining_m'),deviation=r.get('deviation_m'),
                   relative=True,relative_pose=relative_pose(self.box['local'],self.anchor) if self.auto.run else None,
                   head='RELATIVE',verified_bearing=verified_bearing(self.box.get('heading',{}),self.imu[3] if self.imu else None,t),sigma=[g.get('sigma_e'),g.get('sigma_n')],fix=g.get('position_type'),
                   ai_dw=self.ai_dw,edge_rows=sum(b is True for b in a['edges']) if isinstance(a.get('edges'),list) else 0,
                   course=r.get('route_bearing_deg'),start_dist=map_start_distance(r,g) if not self.auto.run else None,
                   v=cmd[0],w=cmd[1],gps=g.get('reason'),gps_lag=g.get('epoch_lag_growth_s'),
                   gps_warm=g.get('warm_count'),gap_s=g.get('last_gap_s'),gaps=g.get('gaps'),
                   reduced_gsv=g.get('gsv_suppression_requested'))
            if not self.live and self.dry_heading and age(self.dry_heading[1],t,.25) and self.dry_heading[2]==self.gate.session:
                d['heading_rx']=self.dry_heading[0]
                b0=d['verified_bearing'] if d['verified_bearing'] is not None else d['heading_rx']
                if finite(b0,d['course']):d['heading_offset_deg']=math.degrees(confirmed_offset(b0,d['course']))
            if why in ('local_STALE','wheel_STALE'):
                d['odom_note']=odom_note(why,self.box,self.odom_issues,ns)
            if AI and d['ai_state']=='ROAD' and not ai_ok(self.box['ai'],t):d['ai_state']='STALE'
            self.report.publish(message(b.String,d))
            if t-self.last_log>=.20 or self.logged!=mode:
                self.last_log=t;self.logged=mode
                record={k:v for k,v in d.items() if k not in ('token','run','ticket','operator')}
                self.eventfile.write(wire(dict(record,local=self.box.get('local'),wheel=self.box.get('wheel'),
                          travel=self.travel,counts=self.counts,corrected=self.corr,imu=self.imu))+'\n')
                tmp=work/'next.json';tmp.write_text(wire(record));tmp.replace(work/'status.json')
        def close(self):
            if b.rclpy.ok():self.estop('SHUTDOWN')
            self.eventfile.close()
    spin_one(b.rclpy,Driver)


WEB_BOX="""<section id="v8box" aria-label="Điều khiển tự động">
<div id="v8info" aria-live="polite">
<div id="v8line">Đang chờ dữ liệu xe</div>
<div id="v8hint">Chờ video và kết nối điều khiển.</div>
<div id="v8note"></div>
</div>
<button type="button" id="v8stop">STOP</button>
<span id="v8trial" hidden></span>
<div style="grid-column:span 2">Hướng mũi xe (kiểm tra DRY):
<select id="heading8"><option value="">Chưa xác nhận</option><option value="0">Bắc</option><option value="90">Đông</option><option value="180">Nam</option><option value="270">Tây</option></select>
<div id="headingResult8"></div></div>
</section>
<style>
#v8box{position:sticky;top:0;z-index:9;background:#13242b;border:1px solid #365360;color:#f1fbff;border-radius:10px;padding:8px;margin:4px 0 7px;line-height:1.3;display:grid;grid-template-columns:minmax(0,1fr) minmax(86px,26%);gap:6px;align-items:center}
#v8line{font-size:13px;font-weight:700;color:#93ead1}
#v8hint,#v8note{font-size:12px;margin-top:3px;color:#d5e3ea}
#v8note{color:#ffd893}
#v8note:empty{display:none}
#v8box button{touch-action:manipulation;user-select:none;border-radius:8px;color:white;font-weight:750;min-height:52px;padding:9px;font-size:17px}
#v8stop{background:#b5222a;border:1px solid #fc828a}
#v8trial{grid-column:span 2;background:#0c745e;border:1px solid #67c4ae}
#v8trial:disabled{background:#34434c;color:#9cb0b8}
#v8stop:active{background:#811620}
</style>"""
WEB_JS=r"""
const trial8=document.getElementById('v8trial'), stop8=document.getElementById('v8stop');
const line8=document.getElementById('v8line'),hint8=document.getElementById('v8hint'),note8=document.getElementById('v8note');
let waiting8=null,run8=null,report8={},challenge8='',rx8=-Infinity,used8=false,touched8=false;
const now8=()=>performance.now();
function end8(note){
 if(waiting8||run8)note8.textContent=note||'Đã hủy AUTO. Kiểm tra xe dừng hẳn.';
 waiting8=null;run8=null;trial8.disabled=true;
}
function cancel8(note){end8(note);release();}
function manualStop8(){touched8=true;cancel8('Đã yêu cầu STOP. Kiểm tra xe dừng hẳn.');}
stop8.onpointerdown=e=>{e.preventDefault();manualStop8();};
stop8.onclick=manualStop8;
stop8.oncontextmenu=e=>e.preventDefault();
function current8(s){
 return s && s.generation===generation && pc && dc && pc===s.peer && dc===s.channel && !document.hidden &&
 !['closed','failed','disconnected'].includes(pc.connectionState) && !['closed','closing'].includes(dc.readyState);
}
function fresh8(){
 return ready() && held===null && now8()-rx8<220 && !!challenge8 && !!report8.token &&
 report8.live===true && report8.paired===true && (report8.mode==='READY'||report8.mode==='AUTO');
}
function match8(x,a){return x.rid===a.route_id && x.hash===a.digest && x.trial===a.straight;}
function active8(){
 return current8(run8) && fresh8() && match8(run8,report8) && report8.token===run8.token &&
 report8.ticket===run8.ticket && (run8.ack ? report8.mode==='AUTO' && report8.run===run8.ack :
 now8()-run8.at<430 && now8()<run8.until && Date.now()<run8.wall);
}
function startFromMap8(rid,hash,proof,ms){
 // A map tap is consumed even if the camera or validation fails. Starting
 // or re-opening the video in any other way never sets a pending request.
 if(touched8||used8||pc||dc||held||document.hidden||!Number.isInteger(ms)||ms<1||ms>8000 ||
 !/^[0-9a-f]{32}$/.test(rid)||!/^[0-9a-f]{64}$/.test(hash)||!/^[0-9a-f]{32}$/.test(proof))return false;
 used8=true;
 const until=now8()+ms,wall=Date.now()+ms;
 start();
 if(!pc||!dc||document.hidden)return false;
 waiting8={generation,peer:pc,channel:dc,rid,hash,proof,until,wall,trial:false,ticket:'',first:false,video:false};
 note8.textContent='Đã nhận START. Đang kết nối và đối chiếu tuyến. STOP để hủy.';
 return true;
}
function begin8(p){
 if(!current8(p)||!fresh8()||!match8(p,report8)||report8.mode!=='READY'||!report8.ticket||
    now8()>=p.until||Date.now()>=p.wall||dc.bufferedAmount>4096){cancel8('Chưa sẵn sàng. Xác nhận lại tuyến.');return;}
 waiting8=null;
 run8={...p,at:now8(),token:report8.token,ticket:report8.ticket,ack:null,first:true};
 trial8.disabled=true;
 note8.textContent='Đang chờ xe phản hồi START…';
 send('STOP'); // neutral manual axes, independent V8 START field
}
function expired8(p){
 return !current8(p) || held!==null || now8()>=p.until || Date.now()>=p.wall ||
 (p.first && now8()-rx8>=220) || (p.video && !ready());
}
function process8(a){
 const p=waiting8;
 if(expired8(p)){cancel8('START hết hạn hoặc mất tín hiệu. Xác nhận tuyến mới.');return;}
 if(!a.mode||!match8(p,a)||!a.ticket||(p.ticket&&p.ticket!==a.ticket)){
  cancel8('Không khớp tuyến hoặc thiếu trạng thái xe. Xác nhận lại.');return;
 }
 p.ticket=a.ticket;p.first=true;
 if(!a.live||a.mode==='DRY'){cancel8('DRY · Đã nhận tuyến. Động cơ khóa.');return;}
 if(!['READY','WAIT_VIDEO_RELEASE','STABILIZING'].includes(a.reason) ||
    !['IDLE','READY'].includes(a.mode)){
   cancel8('Đã hủy START · '+(a.reason||a.mode)+'. Xác nhận lại sau khi xử lý.');return;
 }
 if(ready())p.video=true;
 if(a.mode==='READY' && fresh8())begin8(p);
}
function headingPreview8(){
 const a=report8,sel=document.getElementById('heading8'),out=document.getElementById('headingResult8');
 const automatic=Number.isFinite(a.verified_bearing), b=automatic?a.verified_bearing:sel.value===''?null:Number(sel.value);
 if(now8()-rx8>220||b===null||!Number.isFinite(a.course)){out.textContent='Chờ hướng và tuyến';return;}
 const delta=((a.course-b+540)%360)-180;
 out.textContent=(automatic?'Cảm biến đã xác minh':'Hướng người dùng chọn')+' · '+b.toFixed(1)+'° · Căn hướng '+delta.toFixed(1)+'° (phải dương) · DRY · '+(a.heading_rx===b?'Python ACK':'Chờ Python ACK')+(Number.isFinite(a.heading_offset_deg)?' · Offset '+a.heading_offset_deg.toFixed(1)+'°':'');
}
document.getElementById('heading8').onchange=headingPreview8;
function display8(d){
 const previous=rx8;
 report8=d.info||{};challenge8=d.challenge||'';rx8=now8();
 headingPreview8();
 const a=report8,auto=a.mode==='AUTO',fmt=x=>typeof x==='number'?x.toFixed(2):'–';
 if((run8||waiting8?.first) && rx8-previous>=220)cancel8('Mất phản hồi. Kiểm tra xe dừng hẳn.');
 if(run8){
  if(!active8() || (auto && !a.run))cancel8(a.stop==='ARRIVED'?'Đã đến đích tương đối. Kiểm tra xe dừng hẳn.':'AUTO đã hủy. Kiểm tra trạng thái xe.');
  else if(auto){run8.ack=a.run;note8.textContent='AUTO tương đối. Bấm STOP để dừng.';}
 }
 if(waiting8)process8(a);
 trial8.hidden=true;
 trial8.disabled=used8||!fresh8()||a.mode!=='READY'||a.straight!==true;
 if(!a.mode){line8.textContent='MẤT TRẠNG THÁI XE';hint8.textContent='Kiểm tra kết nối và xe.';return;}
 line8.textContent=(a.live?'LIVE':'DRY')+' · '+'TƯƠNG ĐỐI'+' · '+a.mode+
  (a.reason!==a.mode?' · '+(a.reason||''):'')+' · '+(a.digest||'').slice(0,6);
 hint8.textContent=(auto?'v '+fmt(a.v)+' m/s · Còn '+fmt(a.remaining)+' m':
 a.mode==='READY'?'Cùng chiều đoạn đầu · Dài '+fmt(a.length)+' m · Lệch '+fmt(a.start_dist)+' m':
 (a.manual||'')+' · '+(a.head||'')+' · '+fmt(a.length)+' m')+
 (a.ai?' · AI '+(a.ai_state||'CHỜ'):'')+(!auto&&a.stop&&a.stop!=='WAIT_ROUTE'?' · '+a.stop:'');
 if(a.odom_note)hint8.textContent+=' · '+a.odom_note;
}
function packet8(){
 if(run8&&!active8())end8('Hết tín hiệu AUTO. Kiểm tra xe dừng hẳn.');
 if(!run8){const sel=document.getElementById('heading8');return ['IDLE',0,'',challenge8,'','','',sel.value===''?null:Number(sel.value)];}
 const first=run8.first,proof=first?run8.proof:'';
 run8.first=false;run8.proof='';
 return [first?'START':'PING',1,run8.token,challenge8,run8.rid,run8.hash,proof,null];
}
function clear8(){
 end8();report8={};challenge8='';rx8=-Infinity;trial8.hidden=true;
 line8.textContent='Chưa có phản hồi mới từ xe';
 hint8.textContent='Kiểm tra video, kết nối và trạng thái xe.';
}
setInterval(()=>{
 if(waiting8&&expired8(waiting8))cancel8('Kết nối chậm hoặc đã hủy. Xác nhận lại tuyến.');
 if(run8&&!active8())cancel8('Mất kết nối hoặc chưa nhận AUTO. Kiểm tra xe dừng hẳn.');
 if(!fresh8()||report8.mode!=='READY'||used8)trial8.disabled=true;
 if(rx8!==-Infinity&&now8()-rx8>350){line8.textContent='MẤT PHẢN HỒI XE';hint8.textContent='Kiểm tra xe và kết nối.';}
},40);
"""
def page8(page):
    def sub(a,b):
        nonlocal page
        ok(page.count(a)==1,"WebRTC V6 khác giao diện dự kiến")
        page=page.replace(a,b)
    sub('<div id="videoBox">',WEB_BOX+'<div id="videoBox">')
    sub('function showSpeed(){',WEB_JS+'\nfunction showSpeed(){')
    sub('function release(){held=null;', 'function release(){end8();held=null;')
    sub('JSON.stringify({seq:id,dir,press:', 'JSON.stringify({v8:packet8(),seq:id,dir,press:')
    # Keep the WebRTC neutral heartbeat and the visible dedicated STOP.
    # No directional controls are active in this profile.
    a=page.index('for(const b of buttons){b.disabled=')
    z=page.index("window.addEventListener('blur',release);",a)
    page=page[:a]+"for(const b of buttons){b.disabled=true;}\n"+page[z:]
    sub("for(const b of buttons)b.disabled=b.dataset.dir!=='STOP'&&!ok;", "")
    sub('lastAckSeq=m.seq;lastAck=performance.now();',"""lastAckSeq=m.seq;
    const reply8=sentAt.get(m.seq);if(!reply8||performance.now()-reply8.time>200){
        if(run8||waiting8)cancel8('Phản hồi chậm. Kiểm tra xe.');return;}
    lastAck=performance.now();display8(m.v8||{});""")
    sub("if(dc===c){held=null;", "if(dc===c){clear8();held=null;")
    sub('function attachChannel(p){','function attachChannel(p){clear8();')
    sub("manual.textContent=m.dir+", "manual.textContent=report8.mode==='AUTO'?'AUTO tương đối':m.dir+")
    sub("if(!ok&&held!==null)release();","if(!ok&&(held!==null||run8))release();")
    sub("send(ok&&held?held.dir:'STOP');},100);","send('STOP');},75);")
    sub("window.addEventListener('blur',release);","window.addEventListener('blur',manualStop8);")
    sub("if(document.hidden)release();","if(document.hidden)manualStop8();")
    sub("document.getElementById('stop').onclick=stop;", "document.getElementById('stop').onclick=()=>{touched8=true;stop();};")
    sub("function stop(){release();dc=null;", "function stop(){release();clear8();dc=null;")
    sub("if(pc===p)status.textContent='WebRTC: '+p.connectionState;",
        "if(pc===p){status.textContent='WebRTC: '+p.connectionState;if(['disconnected','closed','failed'].includes(p.connectionState))manualStop8();}")
    sub("MANUAL SPEED S2 ·","GPSRobot V8"+(" + AI" if AI else "")+" · S2 ·")
    page=page.replace('</style>', '#pad,#speedBox{display:none!important}</style>',1)
    page=page.replace('Ready - MANUAL ', 'AUTO tương đối · ')
    return page


def run_video():
    v=load('_v8web',VISION/'gpsrobot_webrtc_server_speed_s2.py')
    v.PAGE=page8(v.PAGE)
    class Source(v.CameraSource):
        def __init__(self):
            super().__init__()
            self.hud={}
            self.create_subscription(v.String,HUD,self.status8,1)
            if AI:self.create_subscription(v.CompressedImage,OVERLAY,self.overlay,v.qos_profile_sensor_data)
        def status8(self,m):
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
            z=manual.extra if released and direction=='STOP' and manual.extra else ['IDLE',0,'',clock(),'','',None]
            d=dict(session=manual.session,seq=manual.ros_seq,press=manual.press,dir=direction,
                   released=released,speed=8 if direction=='STOP' else manual.speed,
                   turn=40 if direction=='STOP' else manual.turn,stamp_ns=time.monotonic_ns(),v8=z)
            self.manual_pub.publish(message(v.String,d))
    class Manual(v.DryManual):
        def __init__(self,source):
            super().__init__(source)
            self.extra=None
            self.probes=collections.deque(maxlen=8)
            self.seen_start=False
            self.active8=None
        def stop(self,reason='watchdog'):
            self.active8=None
            return super().stop(reason)
        def on_message(self,raw):
            try:
                ok(self.source.active_manual is self and isinstance(raw,str) and len(raw)<=400,'PACKET')
                d=obj(raw)
                data=d.pop('v8')
                ok(isinstance(data,list) and len(data)==8,'PROTOCOL')
                act,num,token,challenge,rid,digest,proof,bearing=data
                ok(bearing is None or (finite(bearing) and bearing in (0,90,180,270)),'BAD_HEADING')
                ok(act=='IDLE' and self.source.hud.get('live') is False or bearing is None,'HEADING_MODE')
                ok(set(d)=={'seq','dir','press','speed','turn'} and type(d['seq']) is int and
                   0<d['seq']<2**53 and isinstance(challenge,str) and len(challenge)<=16,'ORDER')
                if d['seq']<=self.seq:return
                now=clock()
                stamp=next((t for k,t in reversed(self.probes) if k==challenge),None)
                info=self.source.hud
                check_action8(act,num,token,rid,digest,proof,info,now)
                if act!='IDLE':
                    ok(info.get('operator')==self.session and d['dir']=='STOP' and
                       stamp is not None and age(stamp,now,.20)
                       and self.source.latest and age(self.source.latest[1],now,.45),'STALE')
                    binding=(num,token,rid,digest)
                    if act=='START':
                        ok(not self.seen_start and not self.active8,'REPLAY')
                        self.seen_start=True
                        self.active8=binding
                    else:ok(self.active8==binding,'NO_START')
                else:self.active8=None
                self.extra=[act,num,token,stamp if stamp is not None else now,rid,digest,bearing]
                real=self.channel
                owner=self
                class Ack:
                    def __getattr__(self,k):return getattr(real,k)
                    def send(self,s):
                        info=owner.source.hud.copy()
                        info.pop('relative_pose',None)
                        if not age(info.get('at'),clock(),.18):info={}
                        if info:
                            info['paired']=info.pop('operator',None)==owner.session
                            if not info['paired']:info['token']=''
                        probe=secrets.token_hex(8)
                        owner.probes.append((probe,clock()))
                        a=obj(s);a['v8']=dict(info=info,challenge=probe)
                        real.send(wire(a))
                self.channel=Ack()
                try:
                    super().on_message(wire(d))
                    ok(self.seq==d['seq'],'IGNORED_REQUEST')
                finally:self.channel=real
            except Exception:self.stop('V8 invalid or late packet')
            finally:self.extra=None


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

# Road segmentation can trim forward steering only. No estimator input.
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
    # A row clipped by either frame edge gives no reliable midline.
    edges=[not bool(area[row,:max(1,w//50)].any() or area[row,-max(1,w//50):].any())
           for _,row in points]
    if hit or danger:why='OBSTACLE' if hit else 'POTHOLE'
    return dict(ok=why=='ROAD',road=bool(points),hazard=hit or danger,
                reason=why,obstacles=len(boxes),centers=points,edges=edges)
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
    if info['centers'] and sum(info['edges'])>=2:
        cv2.polylines(canvas,[np.asarray(info['centers'],dtype=np.int32)],False,(255,242,45),2)
    cv2.rectangle(canvas,(0,0),(639,29),(29,34,40),-1)
    color=(85,235,155) if info['ok'] else (108,138,255)
    cv2.putText(canvas,'V8  '+info['reason']+'   |   ROAD / POTHOLE   |   OBJ '+str(len(boxes)),(8,21),0,.54,color,1,cv2.LINE_AA)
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
        proc=subprocess.Popen([str(AIPY),str(SELF),'--worker-v8'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                              stderr=log,cwd=AIROOT)
    class AI8(Node):
        def __init__(self):
            super().__init__('gpsrobot_vision_v8')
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
                (work/'model_ready').write_text('V8')
                return
            if item[0]=='error':raise ValueError("AI_IO_"+item[1])
            _,h,t,d,frame=item
            now=clock();self.last=now
            if not age(t,now,.45):self.block('SLOW_FRAME');return
            d.update(at=now,capture=t,latency=now-t)
            self.pub.publish(message(String,d))
            jpg=CompressedImage();jpg.header=h;jpg.data=frame;jpg.format='jpeg'
            self.preview.publish(jpg)
    try:spin_one(rclpy,AI8)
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


# Android is built on the operator's laptop using a temporary project copy.
def patch_android(main, camera, sender):
    def change(s,old,new,label):
        ok(s.count(old)==1,'Mã Android khác V5 ở '+label+'. Chưa thay đổi dự án gốc.')
        return s.replace(old,new,1)
    for marker in ('// LIVE_PREVIEW_ACK_V5','"PREVIEW_ROUTE_V5" -> outcome == "PREVIEW_ROUTE_CONFIRMED"',
                   'snapshot.child("route_id")','snapshot.child("motor_enabled")','snapshot.child("executed")',
                   'complete(safe && valid && expected,'):
        ok(marker in sender,'Thiếu xác nhận tuyến trong FirebaseCommandSender.kt')
    for marker in ('LaunchedEffect(liveStartRouteId)','if (selectedTab == 1) selectedTab = 5 else onCancelPendingStart()',
                   'onStartConsumed = { startRouteId = null }','onStop = { stopLivePreview() }',
                   'liveRouteId == id && selectedPoint == destination','"waypoints" to newRoute.flatMap { listOf(it.latitude, it.longitude) }',
                   'FirebaseCommandSender.sendAutoPreview("PREVIEW_ROUTE_V5", id)',
                   'FirebaseCommandSender.sendAutoPreview("PREVIEW_STOP_V5", id)',
                   'requestGeneration == previewRequestGeneration'):
        ok(marker in main,'Không khớp MainActivity V5 ở '+marker[:40])
    for marker in ('val launchRoute = remember','mutableStateOf(activeUrl == null)',
                   'Lifecycle.Event.ON_PAUSE','onRelease = { view ->','if (!started && finishedUrl == url)',
                   'LaunchedEffect(Unit) { if (launchRoute != null) onStartConsumed() }'):
        ok(marker in camera,'Không khớp CameraPreviewScreen V5 ở '+marker[:40])
    ok('AUTO_TAP_V8' not in main+camera,'Đã có mã V8. Hãy dùng mã gốc V5 làm đầu vào.')
    main=change(main,'    private var pendingStartUntil = 0L',r'''    // AUTO_TAP_V8. Kept in RAM only. No durable START in Firebase.
    private var tapKey8: String? = null
    private var sentHash8: String? = null
    private fun hex8(data: ByteArray): String = data.joinToString("") {
        (it.toInt() and 255).toString(16).padStart(2, '0')
    }
    private fun hashRoute8(route: List<LatLng>): String {
        val md = java.security.MessageDigest.getInstance("SHA-256")
        val buf = java.nio.ByteBuffer.allocate(8).order(java.nio.ByteOrder.BIG_ENDIAN)
        for (point in route) {
            for (coord in doubleArrayOf(point.latitude, point.longitude)) {
                buf.putDouble(0, if (coord == 0.0) 0.0 else coord)
                md.update(buf.array())
            }
        }
        return hex8(md.digest())
    }
    private fun routeId8(key: String, digest: String): String {
        val bytes = ("GPSRobotV8/" + key + "/" + digest).toByteArray(Charsets.US_ASCII)
        return hex8(java.security.MessageDigest.getInstance("SHA-256").digest(bytes)).take(32)
    }
    private var pendingStartUntil = 0L''','biến trạng thái')
    for anchor in ('    private fun clearPlannedRoute() {','    private fun stopLivePreview() {'):
        main=change(main,anchor,anchor+'\n        tapKey8 = null\n        sentHash8 = null',anchor)
    main=change(main,'                        val id = java.util.UUID.randomUUID().toString().replace("-", "")','''                        val key8 = java.util.UUID.randomUUID().toString().replace("-", "")
                        val digest8 = hashRoute8(newRoute)
                        val id = routeId8(key8, digest8)''','mã tuyến')
    main=change(main,'''                                        confirmedPoint = if (success) destination else null
                                        robotStatus = message''','''                                        val matched8 = success && hashRoute8(plannedRoute) == digest8
                                        tapKey8 = if (matched8) key8 else null
                                        sentHash8 = if (matched8) digest8 else null
                                        confirmedPoint = if (matched8) destination else null
                                        robotStatus = if (matched8) "V8 · Đã xác nhận " + digest8.take(6) +
                                            ". Kiểm tra đường trống. Bấm START một lần để chạy AUTO khi LIVE."
                                            else if (success) "Tuyến đã thay đổi. Xác nhận lại." else message''','ACK')
    begin='                    onStart = {\n                        val id = liveRouteId'
    end='                    onPause = { stopLivePreview() },'
    ok(main.count(begin)==main.count(end)==1,'Sai khối START bản đồ V5')
    a=main.index(begin);b=main.index(end,a)
    ok('"PREVIEW_START_V5"' in main[a:b] and 'val destination = confirmedPoint' in main[a:b] and b-a<1800,'Không nhận ra START V5')
    main=main[:a]+r'''                    onStart = {
                        val id = liveRouteId
                        val destination = confirmedPoint
                        val key8 = tapKey8
                        val hash8 = sentHash8
                        if (!previewMode || id == null || destination == null || destination != selectedPoint ||
                            key8 == null || hash8 == null || plannedRoute.size !in 2..1000 ||
                            hashRoute8(plannedRoute) != hash8 || routeId8(key8, hash8) != id ||
                            startRouteId != null || isFinishing || isDestroyed || !hasWindowFocus() ||
                            com.google.firebase.auth.FirebaseAuth.getInstance().currentUser == null) {
                            robotStatus = "V8 · Cần xác nhận lại tuyến LIVE"
                        } else {
                            previewRequestGeneration++
                            tapKey8 = null
                            sentHash8 = null
                            confirmedPoint = null
                            val until8 = android.os.SystemClock.elapsedRealtime() + 8000L
                            startRouteId = "$id.$hash8.$key8.$until8"
                            robotStatus = "Đã dùng START. Xem trạng thái xe ở Camera. Muốn chạy lại hãy xác nhận tuyến mới."
                        }
                        false // LaunchedEffect owns the one tab switch
                    },
'''+main[b:]
    main=change(main,'5 -> CameraPreviewScreen(liveStartRouteId, onStartConsumed)',
                '5 -> CameraPreviewScreen(liveStartRouteId, onStartConsumed, onStop)','mở Camera')
    main=change(main,'LIVE: START kiểm tra AUTO; động cơ AUTO đang khóa','V8 · START một lần để chạy AUTO khi LIVE','nhãn V5')
    main=change(main,'                    } else {\n\n                        Row(\n                            horizontalArrangement =\n                                Arrangement.spacedBy(6.dp)\n                        ) {\n\n                            Button(\n                                onClick = onStart',
        '''                    } else {
                        Text("V8 · START một lần. Xe có thể tự chạy khi LIVE.", fontSize = 12.sp)
                        Row(
                            horizontalArrangement =
                                Arrangement.spacedBy(6.dp)
                        ) {
                            Button(
                                onClick = onStart''','cảnh báo START')
    main=main.replace('Xem thử GPS V4 + IMU V2','GPSRobot V8 · GPS + IMU')
    main=main.replace('MẤT GPS / GPS KHÔNG ĐẠT — MANUAL DRY. Nhả nút rồi nhấn lại; không tự chạy AUTO.',
                      'Cảnh báo GPS. Kiểm tra xe và báo trạng thái ở Camera.')
    main=main.replace(' · PREVIEW, động cơ khóa',' · Xem trạng thái điều khiển V8 ở Camera')
    camera=change(camera,'fun CameraPreviewScreen(startRouteId: String? = null, onStartConsumed: () -> Unit = {}) { // MAP_START_V5',
        '''fun CameraPreviewScreen(startRouteId: String? = null, onStartConsumed: () -> Unit = {},
    onAutoStop: () -> Unit = {}) { // AUTO_TAP_V8''','tham số Camera')
    camera=change(camera,'val launchRoute = remember { startRouteId?.takeIf { it.matches(Regex("[0-9a-f]{32}")) } }',
        '''val launchRoute = remember { startRouteId?.takeIf {
        it.matches(Regex("[0-9a-f]{32}[.][0-9a-f]{64}[.][0-9a-f]{32}[.][0-9]{1,18}"))
    } }''','dữ liệu START')
    camera=change(camera,'    val lifecycle = remember(context) { cameraLifecycle(context) }',
        '''    val lifecycle = remember(context) { cameraLifecycle(context) }
    val cancelled8 = remember { java.util.concurrent.atomic.AtomicBoolean(false) }
    val currentStop8 by rememberUpdatedState(onAutoStop)
    fun cancel8() {
        if (launchRoute != null && cancelled8.compareAndSet(false, true)) {
            currentView?.evaluateJavascript("if(typeof stop==='function')stop();", null)
            currentStop8()
        }
    }''','dừng khi đổi màn hình')
    camera=change(camera,'onDispose { lifecycle?.removeObserver(observer) }','onDispose { cancel8()\n            lifecycle?.removeObserver(observer) }','thoát tab')
    camera=change(camera,'                message = "Đã dừng camera khi rời ứng dụng"',
        '                cancel8()\n                message = "Đã yêu cầu dừng khi rời ứng dụng"','rời App')
    camera=change(camera,'                message = "Đã đóng camera"',
        '                cancel8()\n                message = "Đã đóng camera"','đóng Camera')
    camera=change(camera,'settings.javaScriptEnabled = true','keepScreenOn = true\n                            settings.javaScriptEnabled = true','WebView')
    camera=change(camera,'''                                            view.evaluateJavascript("document.getElementById('start')?.click(); if(typeof requestMapAuto==='function')requestMapAuto('$id');", null)''',r'''                                            val parts8 = id.split('.')
                                            val left8 = (parts8[3].toLongOrNull() ?: 0L) - android.os.SystemClock.elapsedRealtime()
                                            val shown8 = view.isShown && view.hasWindowFocus() &&
                                                view === currentView && view.url == url && activeUrl == url &&
                                                lifecycle?.currentState == Lifecycle.State.RESUMED
                                            if (!cancelled8.get() && shown8 && left8 in 1L..8000L) {
                                                val script8 = "typeof startFromMap8==='function' && startFromMap8('" +
                                                    parts8[0] + "','" + parts8[1] + "','" + parts8[2] + "'," + left8 + ")"
                                                view.evaluateJavascript(script8) { result8 ->
                                                    if (result8 != "true" && currentView === view && !cancelled8.get()) {
                                                        cancel8()
                                                        activeUrl = null
                                                        message = "Không nhận được START V8. Kiểm tra phiên Ubuntu rồi xác nhận lại."
                                                    }
                                                }
                                            } else {
                                                cancel8()
                                                activeUrl = null
                                                message = "START đã hết hạn hoặc App mất tiêu điểm. Xác nhận tuyến mới."
                                            }''','lệnh Camera')
    camera=camera.replace('Text("ĐÓNG CAMERA", fontSize = 12.sp)',
        'Text(if (launchRoute != null) "STOP · ĐÓNG CAMERA" else "ĐÓNG CAMERA", fontSize = 12.sp)')
    camera=camera.replace('C920 · WebRTC · LIVE có liên động','GPSRobot V8 · C920 · WebRTC')
    ok('requestMapAuto(' not in camera and '"PREVIEW_START_V5"' not in main and
       main.count('startRouteId = "$id.')==1 and camera.count('startFromMap8(')==1,'Mã START bị trùng hoặc còn sót')
    return main,camera


def make_app(install=False,check=False):
    import shutil,tempfile,zipfile
    os.umask(0o077)
    root=HOME/'AndroidStudioProjects/GPSRobot'
    folder=Path('app/src/main/java/com/example/gpsrobot')
    targets=['MainActivity.kt','CameraPreviewScreen.kt','FirebaseCommandSender.kt']
    for p in [root/'gradlew']+[root/folder/n for n in targets]:
        ok(p.is_file(),'Thiếu '+str(p))
    orig=[(root/folder/n).read_text(encoding='utf-8') for n in targets]
    patched=patch_android(*orig)
    print('APP V8 · khớp các đoạn V5 cần sửa. Mã nguồn gốc không đổi.',flush=True)
    if check:return
    # Build without editing the Android project. Do not copy old build output.
    env=os.environ.copy()
    if not env.get('JAVA_HOME'):
        for path in (HOME/'android-studio/jbr',Path('/opt/android-studio/jbr'),Path('/snap/android-studio/current/jbr')):
            if (path/'bin/java').is_file():
                env['JAVA_HOME']=str(path)
                break
    with tempfile.TemporaryDirectory(prefix='GPSRobot_V8_') as td:
        copy=Path(td)/'GPSRobot'
        shutil.copytree(root,copy,ignore=shutil.ignore_patterns(
             '.git','.idea','.gradle','.kotlin','.cxx','build','*.apk','*.aab','*.bak','*.bak_*','*.backup_*','captures'))
        for name,body in zip(targets,patched):
            file=copy/folder/name
            ok(not file.samefile(root/folder/name),'Bản sao liên kết tới mã nguồn gốc')
            file.write_text(body,encoding='utf-8')
        print('Đang tạo APK debug V8 từ bản sao dự án Android…',flush=True)
        subprocess.run(['bash','gradlew',':app:assembleDebug','--console=plain','--no-build-cache'],
                       cwd=copy,env=env,timeout=1200,check=True)
        apk=copy/'app/build/outputs/apk/debug/app-debug.apk'
        ok(apk.is_file() and zipfile.is_zipfile(apk),'Không thấy APK hợp lệ')
        with zipfile.ZipFile(apk) as z:
            ok('AndroidManifest.xml' in z.namelist() and z.testzip() is None and
               any(b'startFromMap8(' in z.read(n) for n in z.namelist() if re.fullmatch(r'classes\d*\.dex',n)),
               'APK thiếu mã START V8')
        out=SELF.parent/('GPSRobot_V8_'+time.strftime('%Y%m%d_%H%M%S')+'_'+secrets.token_hex(2)+'.apk')
        with out.open('xb') as dst,apk.open('rb') as src:shutil.copyfileobj(src,dst)
        ok(sha(out)==sha(apk),'Lỗi sao chép APK')
    print('APK V8 đã tạo tại',out,flush=True)
    if not install:return
    candidates=[shutil.which('adb')]
    for name in ('ANDROID_HOME','ANDROID_SDK_ROOT'):
        if env.get(name):candidates.append(str(Path(env[name])/'platform-tools/adb'))
    candidates.append(str(HOME/'Android/Sdk/platform-tools/adb'))
    adb=next((s for s in candidates if s and os.access(s,os.X_OK)),None)
    ok(adb,'Thiếu ADB. Cài thủ công APK ở đường dẫn trên.')
    devices=subprocess.check_output([adb,'devices','-l'],text=True,timeout=20).splitlines()
    devices=[s.split() for s in devices if s.strip() and not s.startswith(('List of devices','*'))]
    ok(len(devices)==1 and len(devices[0])>=2 and devices[0][1]=='device' and
       not devices[0][0].startswith('emulator-'),'Chưa cài. Cắm đúng một điện thoại USB, cho phép gỡ lỗi hoặc cài APK thủ công.')
    # -d restricts installation to a USB device. Never uninstall on signature mismatch.
    result=subprocess.run([adb,'-d','install','-r',str(out)],capture_output=True,text=True,timeout=180)
    print(result.stdout.strip(),result.stderr.strip(),flush=True)
    ok(result.returncode==0 and 'Success' in result.stdout.splitlines(),
       'Chưa xác nhận cài đặt. Không gỡ App hiện có. Kiểm tra USB và chữ ký APK.')
    print('ĐÃ CÀI APP V8 · dùng chung cho bản thường và AI.',flush=True)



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
            "process('manual-mode-manager', "+script+", extra=['--child-v8','manager'])")
    replace("process('esp32-serial', BRIDGE, extra=['--ros-args'",
            "process('esp32-serial', "+script+", extra=['--child-v8','bridge','--ros-args'")
    replace("process('webrtc-manual', VISION/'gpsrobot_webrtc_server_speed_s2.py', PYTHON)",
            "process('webrtc-manual', "+script+", PYTHON, ['--child-v8','video'])")
    replace("AUTO isolated","V8 supervised | no motion on boot")
    compile(source,"ground_v8.launch.py","exec")
    return source
def ground_env(env,live):
    return dict(env,GPSROBOT_MANUAL_GROUND='1',GPSROBOT_MANUAL_GROUND_LIVE='1' if live else '0',
                GPSROBOT_MANUAL_INTEGRATION='1',GPSROBOT_MANUAL_STAND_TEST='0',
                GPSROBOT_BENCH_MOTORS='0',GPSROBOT_HEADING_STAND_TEST='0',GPSROBOT_RVIZ='0',
                GPSROBOT_SPEED_STAGE='4')
def child(role,args):
    work=Path(os.environ['V8_WORK'])
    ok(work.parent==ROOT/'logs' and work.is_dir() and work.stat().st_uid==os.getuid()
       and not work.stat().st_mode&0o077 and work.name.startswith('AUTO_V8_'),'Invalid work path')
    ok(sha(SELF)==os.environ['V8_SHA'] and os.environ['ROS_DOMAIN_ID']=='77','Unexpected launcher')
    ok(Path('/proc',os.environ['V8_PARENT']).is_dir(),'No launcher')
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
    reason=d['reason']
    if d.get('odom_note'):reason+=' · '+d['odom_note']
    if reason=='WAIT_VIDEO_RELEASE':reason='ROUTE_OK · chờ START trên bản đồ V8 và video'
    if reason in ('WAIT_NEW_ROUTE','APP_STOP_OR_NEW_COMMAND','NEW_ROUTE_REQUIRED','ROUTE_LEASE_EXPIRED',
                  'CLOUD_UNCONFIRMED','APP_STOP','ROUTE_ACK_TIMING'):reason+=' · xác nhận tuyến mới'
    if reason=='WAIT_IMU_BIAS':reason+=' · giữ xe đứng yên ít nhất 20 giây'
    if reason=='GPS_SIGMA_HIGH':reason+=' · kiểm tra tầm nhìn bầu trời của anten'
    if reason=='CHECK_FIRST_DIRECTION':reason+=' · kiểm tra chiều xe và đoạn đầu tuyến'
    if reason=='AI_NO_ROAD':reason+=' · kiểm tra hình và góc C920'
    if reason=='START_DISTANCE':reason+=' · cần điểm đầu cách GPS hiện tại tối đa 3 m'
    ai='AI '+str(d.get('ai_state'))+' '+str(d['edge_rows'])+'/4 · Δω '+f(d['ai_dw'])
    print(f"{d['mode']} | {reason} | TƯƠNG ĐỐI | {d['fix'] or d['gps']} σ {f(e)}/{f(n)} m | "
          f"đầu {f(d['start_dist'])} m · tuyến {f(d['length'])} m · còn {f(d['remaining'])} m | "
          f"v {f(d['v'])} ω {f(d['w'])} | {ai} | {d['stop']}",flush=True)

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
    if os.environ.get('V8_ROS_READY')!='1' or os.environ.get('ROS_DISTRO')!='jazzy':
        ok(Path('/opt/ros/jazzy/setup.bash').is_file(),'Chạy file trên Ubuntu đã cài ROS 2 Jazzy của xe')
        os.execv('/bin/bash',['/bin/bash','-c',
            'set -e; source /opt/ros/jazzy/setup.bash; export V8_ROS_READY=1 ROS_DOMAIN_ID=77; exec /usr/bin/python3 -u "$@"',
            'gpsrobot_v8',str(SELF),*sys.argv[1:]])
    os.environ['ROS_DOMAIN_ID']='77'
    os.umask(0o077)
    ok(V6.is_file() and sha(V6)=='a795d95613093b4c620cd1cd6cd2855aef4ab54bb4db6854a33dfc44146c4007','Không đúng ONE_LAUNCH V6 đã gửi')
    v6=load('_v6',V6)
    v6.environment()
    lock=(ROOT/'launch/.auto_v7.lock').open('a')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:raise ValueError('Đã có phiên V7 hoặc V8')
    plan=v6.validate_plan(json.loads(v6.MANIFEST.read_text()))
    verify_versions(plan)
    origin=obj((ROOT/'localization/enu_origin_v3_trial.json').read_text())
    ok(finite(origin.get('lat'),origin.get('lon')) and abs(origin['lat'])<90 and abs(origin['lon'])<=180,'ENU origin')
    origin_hash=sha(ROOT/'localization/enu_origin_v3_trial.json')
    patched=ground_source(ROOT/'launch/gpsrobot_manual_speed_s2.launch.py')
    if AI:models()
    tests(offline=False)
    ports=cold_start(v6,plan)
    print('\nGPSRobot V8  '+('C920 + AI' if AI else 'C920 nguyên bản, không AI'))
    live=opts.relative_live
    ok(not live,'HEADING_TRIAL_DRY_ONLY: chua kiem chung tren xe')
    print('TƯƠNG ĐỐI · sân kín trống, có người giám sát và ngắt khẩn độc lập. Tắt nguồn động lực khi khởi động.')
    print('Đặt mũi xe cùng chiều đoạn đầu. Đích tương đối có thể lệch ghim GPS. Không lái MANUAL.')
    print('Giữ xe đứng yên ít nhất 20 giây để IMU tự cân chỉnh. Không chạm bánh xe.')
    if live:
        print('LIVE · chờ ROUTE_OK sau khi xác nhận tuyến mới. START trên bản đồ V8, giữ tab Camera. STOP để hủy.')
        if not opts.keep_gsv:print('Tạm dừng GSV 1 Hz khi phát hiện dồn dữ liệu. Không lưu cấu hình.')
    else:print('DRY · khóa chuyển động. Xác nhận tuyến mới trên App và chờ DRY_ROUTE_OK.')
    work=ROOT/'logs'/('AUTO_V8_'+('AI_' if AI else 'STD_')+time.strftime('%Y%m%d_%H%M%S')+'_'+secrets.token_hex(3))
    work.mkdir(mode=0o700,parents=True)
    print('Nhật ký',work,flush=True)
    launch=work/'ground_v8.launch.py';launch.write_text(patched)
    env=dict(os.environ,V8_WORK=str(work),V8_SHA=sha(SELF),V8_PARENT=str(os.getpid()),
             V8_GSV='yes' if live and not opts.keep_gsv else 'no',PYTHONDONTWRITEBYTECODE='1')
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
    def role(x):return [SYS,'-u',str(SELF),'--child-v8',x]
    try:
        for e in plan['entries']:
            healthy()
            k=e['key'];ev=env.copy();cmd=e.get('cmd')
            if k=='ground':
                ev=ground_env(ev,live)
                cmd=['ros2','launch',str(launch)]
            if k=='gnss':
                ev['GNSS_V4']=e['gnss_v4'];cmd=role('gps')
            if k=='rpp':cmd=role('rpp')
            if k=='command_firebase':cmd=role('firebase')
            p=spawn(k,cmd,ev,e.get('cwd',str(HOME)),k in v6.INTERACTIVE)
            if k=='imu_http':v6.wait_imu(p,True)
            elif k=='ground':
                v6.wait_nodes(v6.GROUND_NODES,p,45)
                if AI:
                    a=spawn('ai',role('ai'),env,HOME)
                    v6.wait_nodes({'/gpsrobot_vision_v8'},a,40)
            elif e['node']:v6.wait_nodes({e['node']},p,150 if k in v6.INTERACTIVE else 35)
        if AI:
            end=clock()+95
            while not (work/'model_ready').is_file():
                healthy();ok(clock()<end,'AI model timeout');time.sleep(.1)
        nodes=v6.ros_nodes()
        expect={e["node"] for e in plan["entries"] if e['node']}|v6.GROUND_NODES
        if AI:expect.add('/gpsrobot_vision_v8')
        ok(all(nodes.count(n)==1 for n in expect),'Thiếu hoặc trùng node ROS')
        healthy()
        print('V8 · '+('LIVE' if live else 'DRY')+' · Chờ dữ liệu. Ctrl+C dừng phiên.',flush=True)
        print('Đang dùng EKF local. Hướng ENU từ node V6 chỉ dùng để theo dõi, không dùng để lái.')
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
    for i in range(int(1000+150*p.s[-1]+220*len(p.corners))):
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
def test_tap8():
    proof='a'*32;digest='b'*64;rid=start_id8(proof,digest);token='c'*24
    ok(rid=='f0f0c187b00425f84a355a7e54b676b5','APP_ROUTE_CODE')
    status=dict(at=100.,live=True,straight=False,mode='READY',route_id=rid,digest=digest,token=token)
    check_action8('START',1,token,rid,digest,proof,status,100.05)
    check_action8('PING',1,token,rid,digest,'',dict(status,mode='AUTO'),100.1)
    for act,key,where,st in [('H',proof,rid,status),('START','',rid,status),
        ('START','f'*32,rid,status),('START',proof,'e'*32,status),
        ('START',proof,rid,dict(status,at=99.)),('START',proof,rid,dict(status,live=False)),
        ('START',proof,rid,dict(status,mode='AUTO')),('START',proof,rid,dict(status,straight=True)),
        ('PING',proof,rid,status),('START',proof,rid,dict(status,digest='0'*64))]:
        try:check_action8(act,1,token,where,digest,key,st,100.05)
        except ValueError:continue
        raise ValueError('APP_GUARD')
    ss=AutoSession();binding=('req',digest,'ticket',1,0.,'phone',rid)
    ss.sync(10.,binding,'');ss.sync(11.1,binding,'')
    permit=ss.token
    ss.input(11.1,'phone','START',1,permit,11.08,binding,'')
    run=ss.run
    ok(run,'TAP_MISSING')
    for i in range(1,51):
        t=11.1+i*.075
        ss.input(t,'phone','PING',1,permit,t-.04,binding,'')
        ok(ss.run==run,'HEARTBEAT')
    ss.input(t+.02,'phone','IDLE',0,'',t,binding,'')
    ok(not ss.run and not ss.token,'APP_STOP')
    ss.release=False
    altered=('new',*binding[1:])
    ss.sync(t+2,altered,'');ss.sync(t+3.5,altered,'')
    ok(not ss.token and not ss.run,'REPLAY_AFTER_STOP')

def test_relative(core):
    import numpy as np
    # Synthetic camera geometry, never published to ROS.
    def road(offset=0,full=False):
        a=np.zeros((480,640),bool)
        if full:a[:]=True
        else:a[:,120+offset:520+offset]=True
        return dict(risk(a,np.zeros_like(a),[]),at=30.02,capture=30.)
    track=dict(preview_v=.10,preview_w=0.,state='TRACK',deviation_m=0.,remaining_m=3.)
    plus=vision_command(track,road(-60),30.05)
    minus=vision_command(track,road(60),30.05)
    ok(0<plus[1]<=.025 and -.025<=minus[1]<0 and plus[0][0]==minus[0][0]==.1,'VISION_SIGN')
    ok(vision_command(track,road(full=True),30.05)==((.1,0.),0.),'VISION_CLIPPED')
    for state in ('WAIT_STOP','BRAKE_GOAL','BRAKE_CORNER'):
        ok(vision_command(dict(track,state=state),road(-60),30.05)==(ZERO,0.),'BRAKE_OVERRIDE')
    for bad in (dict(road(),hazard=True),dict(road(),capture=29.),dict(road(),road=False),
                dict(road(),centers=[]),dict(road(),edges=[1]*4)):
        try:vision_command(track,bad,30.05)
        except ValueError:continue
        raise ValueError('BAD_CAMERA_ALLOWED')
    gps=dict(valid=True,reason='ENU_PREVIEW',epoch_ready=True,transport_revision='V8',
             transport_version='GNSS_FRESHNESS_V1',doppler_valid=True,doppler_sd=.0145,
             speed=.0023,x=17.48,y=.10,sigma_e=1.2292,sigma_n=1.3133,
             sample_monotonic_s=100.,gnss_epoch_s=12345.,epoch_lag_growth_s=.022)
    for kind in ('SINGLE','PPP_CONVERGING','PPP'):
        g=dict(gps,position_type=kind)
        ok(validate_gps(g,100.10) and not validate_gps(g,100.40),'GNSS_FRESHNESS')
        ok(not validate_gps(dict(g,valid=False),100.1),'GNSS_INVALID')
    ok(map_start_distance(dict(map_start=[17.48,2.557]),g)<MAX_START,'START_NEAR')
    ok(map_start_distance(dict(map_start=[17.48,4.]),g)>MAX_START,'START_FAR')
    def transform(x,y,angle,x0,y0):
        return (x0+x*math.cos(angle)-y*math.sin(angle),y0+x*math.sin(angle)+y*math.cos(angle))
    paths=[[(0.,0.),(11.48,0.)],[(0.,0.),(12.38788572,0.)],
           [(0.,0.),(5.,0.),(5.,6.48)],[(0.,0.),(5.,0.),(5.,-6.48)]]
    for n,pts in enumerate(paths):
        angle=wrap(1.19*n-2.4)
        raw=[transform(x,y,angle,28.,-9.) for x,y in pts]
        plan,theta=relative_route(core,raw)
        ok(abs(wrap(theta-angle))<1e-9 and math.dist(plan.p[-1],pts[-1])<1e-8,'ROUTE_ROTATION')
        anchor=(21.,-3.,3.10)
        x,y,yaw,v,w=0.,0.,0.,0.,0.
        ctl=core.Controller()
        view=road(0)
        for i in range(2600):
            lx,ly=transform(x,y,anchor[2],*anchor[:2])
            local=dict(x=lx,y=ly,yaw=wrap(yaw+anchor[2]),v=v,w=w)
            v0,w0,state=relative_step(ctl,plan,relative_pose(local,anchor),.1)
            if state=='ARRIVED':
                ok(v0==w0==v==w==0. and math.dist((x,y),pts[-1])<=core.GOAL_TOL,'RELATIVE_STOP')
                break
            r=dict(state=state,preview_v=v0,preview_w=w0,deviation_m=ctl.deviation,remaining_m=ctl.remaining)
            (v,w),_=vision_command(r,view,30.05)
            x+=.1*v*math.cos(yaw+.05*w)
            y+=.1*v*math.sin(yaw+.05*w)
            yaw=wrap(yaw+.1*w)
        else:raise ValueError('RELATIVE_TIMEOUT')
    ok(relative_step(core.Controller(),plan,[0.,.90,0.,0.,0.],.1)[2]=='DEVIATION','RELATIVE_OFF_ROUTE')
    print('PASS RELATIVE · 4 tuyến giả lập 11,48–12,39 m, quay hệ trục, rẽ trái/phải, dừng, AI chỉnh lái và báo lỗi')

def test_pose_variances(offline):
    ok(pose_variances([0.1]*36)==(.1,.1,.1),'TEST_ODOM_FLOAT')
    for bad in (-1.,float('nan'),float('inf'),True,'0.1'):
        cv=[.1]*36
        cv[7]=bad
        try:pose_variances(cv)
        except ValueError:continue
        raise ValueError('TEST_ODOM_COV_REJECTION')
    if offline:
        try:import numpy as np
        except ImportError:return
        cv=np.full(36,.1,dtype=np.float64)
        ok(pose_variances(cv)==(.1,.1,.1),'TEST_ODOM_NUMPY')
        print('PASS ODOM · mẫu thử NumPy float64, kiểm tra phương sai.')
    else:
        # Test the actual installed ROS message binding without publishing.
        from nav_msgs.msg import Odometry
        cv=Odometry().pose.covariance
        sample=pose_variances(cv)
        ok(all(type(x) is float for x in sample),'TEST_ODOM_ROS')
        kind=type(cv[0])
        print('ODOM ROS · mẫu thử',kind.__module__+'.'+kind.__name__,
              '· bản cũ',('nhận' if finite(cv[0]) else 'loại'),
              '· bản sửa nhận. Đang chờ dữ liệu thật.',flush=True)

def tests(offline=True):
    test_pose_variances(offline)
    for bearing,route,expected in [(0,90,math.pi/2),(90,0,-math.pi/2),(180,180,0),(270,90,math.pi)]:
        off=confirmed_offset(bearing,route)
        ok(abs(wrap(off-expected))<1e-9,'HEADING_OFFSET')
        pose=relative_pose(dict(x=1.,y=0.,yaw=0.,v=0.,w=0.),(0.,0.,0.,0.,0.,0.,0.,off))
        ok(math.dist(pose[:2],(math.cos(off),math.sin(off)))<1e-9 and abs(wrap(pose[2]-off))<1e-9,'HEADING_FRAME')
    print('PASS HEADING FRAME: 4 synthetic directions')
    
    h=dict(valid=True,aligned=True,independently_verified=True,generation=1,sample_monotonic_s=10.,yaw_enu_rad=0.)
    ok(verified_bearing(h,1,10.1)==90.,'HEADING_VERIFIED')
    ok(verified_bearing(h,2,10.1) is None and verified_bearing(h,1,11.) is None and verified_bearing(dict(h,independently_verified=False),1,10.1) is None,'HEADING_REJECT')
    print('PASS HEADING SOURCE: verified, stale, generation, unverified')
    test_tap8()
    test_ppp_bestnav()
    a=EpochGate()
    for i in range(41):a.observe(12000+i*.1,20+i*.1)
    ok(a.ready and not a.quiet(24.1) and a.quiet(24.351),'GPS_START')
    ok(not a.observe(12004,24.38)[0] and not a.ready,'GPS_DUPLICATE')
    ok(not a.observe(12002,24.4)[0],'GPS_REVERSED')
    ok(not a.observe(12004.1,25.)[0],'GPS_BACKLOG')
    ok(state_line('STATE,mode=0,count1=2,count2=-1,pwm1=0,pwm2=0,rpm1=0,rpm2=0')[3],'STATE')
    ok(not validate_gps({},1.),'BAD_DATA')
    for reason in ('GPS_INVALID','IMU_RESET','USB_CHANGED','RELEASE','ROUTE', 'TIMEOUT','AI_TIMEOUT','APP_STOP'):
        h=AutoSession();key=('r1','hash','ticket',1,0.,'peer','rid')
        h.sync(1,key,'');h.sync(2.1,key,'')
        secret=h.token
        h.input(2.1,'peer','PING',1,secret,2.1,key,'')
        ok(not h.run,'REPLAY_HEARTBEAT')
        h.input(2.11,'peer','START',1,secret,2.10,key,'')
        ok(h.run,'GUARD_START')
        if reason=='TIMEOUT':h.sync(2.36,key,'')
        elif reason=='ROUTE':h.sync(2.12,('r2',), '')
        elif reason=='RELEASE':h.input(2.12,'peer','IDLE',1,'',2.12,key,'')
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
    test_relative(c)
    print('PASS mô phỏng · START một lần, GNSS, dừng, chống chạy lại và',len(sims),'tuyến RPP → lệnh S2',counts)
    if offline:print('Không mở cổng USB, không khởi động ROS, chưa thử xe hoặc trọng số AI thật.')
    else:print('PASS chỉ xác nhận mô phỏng. Chờ trạng thái sau khi các node khởi động.')
def main():
    if len(sys.argv)>2 and sys.argv[1]=='--child-v8':
        return child(sys.argv[2],sys.argv[3:])
    if AI and sys.argv[1:]==['--worker-v8']:return worker()
    parser=argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    g=parser.add_mutually_exclusive_group()
    g.add_argument('--relative-live',action='store_true',help='thử AUTO tương đối có giám sát trong sân kín')
    g.add_argument('--dry',action='store_true',help='chỉ chạy DRY')
    g.add_argument('--guide',action='store_true',help='hướng dẫn')
    g.add_argument('--self-test',action='store_true',help='kiểm thử ngoại tuyến')
    g.add_argument('--check-app',action='store_true',help='kiểm tra mã nguồn Android, không cài')
    g.add_argument('--build-app',action='store_true',help='tạo APK V8 trên bản sao của dự án Android V5')
    g.add_argument('--install-app',action='store_true',help='tạo APK và cài bản cập nhật qua USB')
    parser.add_argument('--keep-gsv',action='store_true',help='giữ cấu hình phát GSV')
    opts=parser.parse_args()
    if opts.guide:return guide()
    if opts.check_app or opts.install_app or opts.build_app:return make_app(opts.install_app,opts.check_app)
    if opts.self_test:return tests()
    return start(opts)
if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:pass
    except Exception as exc:
        print('V8 DỪNG |',type(exc).__name__,exc,file=sys.stderr,flush=True)
        if '--child-v8' in sys.argv or '--worker-v8' in sys.argv:raise
        sys.exit(1)

