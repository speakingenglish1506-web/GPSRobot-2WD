#!/usr/bin/env python3
"""HWT905-RS485 heading/turn diagnostic; read-only. No GPS or motor control."""
import argparse, math, statistics, struct, threading, time, json, webbrowser
from pathlib import Path
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

def crc16(data):
    c=0xffff
    for b in data:
        c ^= b
        for _ in range(8): c=(c>>1)^(0xa001 if c&1 else 0)
    return c

def request(reg,n):
    p=struct.pack('>BBHH',0x50,3,reg,n)
    return p+struct.pack('<H',crc16(p))

def decode(p,n):
    if len(p)!=5+2*n or p[:3]!=bytes((0x50,3,2*n)) or crc16(p[:-2])!=int.from_bytes(p[-2:],'little'):
        raise ValueError('Khung Modbus sai / thiếu')
    return struct.unpack('>'+str(n)+'h',p[3:-2])

def wrap(x): return (x+180)%360-180

def mean_angle(xs):
    return math.degrees(math.atan2(sum(math.sin(math.radians(x)) for x in xs),sum(math.cos(math.radians(x)) for x in xs)))

def heading(yaw): return (90-yaw)%360

def direction(h): return ('Bắc','Đông Bắc','Đông','Đông Nam','Nam','Tây Nam','Tây','Tây Bắc')[int((h+22.5)//45)%8]

def unpack(v):
    gx,gy,gz,hx,hy,hz,r,p,y=v
    return tuple(x*2000/32768 for x in (gx,gy,gz)),tuple(x*180/32768 for x in (r,p,y)),math.sqrt(hx*hx+hy*hy+hz*hz)

def rate(g,angles,bias):
    # ZYX Euler yaw rate; clockwise compass convention is negative yaw.
    r,p=map(math.radians,angles[:2]); _,gy,gz=(a-b for a,b in zip(g,bias))
    return -(gy*math.sin(r)+gz*math.cos(r))/math.cos(p)

# MOUNT_REFERENCE_V1: independently confirmed flat-ground chassis reference.
# Fixed across reset/recovery; never re-zero while moving or after a fault.
# Reference is the nominal world-up direction expressed in the IMU frame.
MOUNT_UP = (0.07652794714747764, 0.11930026390048516, 0.9899045006154218)
BODY_TILT_LIMIT_DEG = 10.0

def body_tilt_deg(r,p):
    r,p=map(math.radians,(r,p))
    u=(-math.sin(p),math.sin(r)*math.cos(p),math.cos(r)*math.cos(p))
    dot=sum(x*y for x,y in zip(u,MOUNT_UP))
    return math.degrees(math.acos(max(-1.,min(1.,dot))))

MOUNT_OFFSET_DEG = math.degrees(math.acos(max(-1.,min(1.,MOUNT_UP[2]))))

class Tracker:
    # No magnetic correction during tracking: a stable field is not proof of correct North.
    # Bias updating is only allowed in explicitly confirmed stationary mode.
    def __init__(self): self.reset()
    def reset(self):
        self.gyro_window=deque(maxlen=3)
        self.raw_gyro=None
        self.warm=deque(); self.initial=None; self.bias=None; self.turn=0.; self.prev=None
        self.norm0=None; self.broken=False; self.reason='Giữ xe trên nền ngang, đứng yên 5 giây'; self.last=None
        self.hold=False; self.hold_rows=deque(); self.hold_status='Tắt'; self.bias_updates=0
        self.generation=getattr(self,'generation',0)+1
    def set_hold(self,enabled):
        self.hold=bool(enabled and self.initial is not None and not self.broken)
        self.hold_rows.clear(); self.hold_status='Chờ 3 giây đứng yên' if self.hold else 'Tắt'
        return self.hold
    def ingest(self,t,v):
        g,a,n=unpack(v)
        self.raw_gyro=g
        self.gyro_window.append(g)
        g=tuple(statistics.median(
            row[i] for row in self.gyro_window
        ) for i in range(3))
        r,p,y=a; tilt=body_tilt_deg(r,p); level=tilt<=BODY_TILT_LIMIT_DEG
        self.last=(t,g,a,n)
        if self.broken:return
        if self.initial is None:
            stationary=level and max(map(abs,g))<=1.5 and n>0
            if not stationary or (self.warm and t-self.warm[-1][0]>.25):self.warm.clear()
            if not stationary:return
            self.warm.append((t,g,a,n))
            while len(self.warm)>1 and t-self.warm[1][0]>=5:self.warm.popleft()
            if t-self.warm[0][0]>=5 and len(self.warm)>=75:
                ys=[x[2][2] for x in self.warm]; ym=mean_angle(ys)
                ns=[x[3] for x in self.warm]; nm=statistics.mean(ns)
                if max(abs(wrap(x-ym)) for x in ys)>2 or max(abs(x/nm-1) for x in ns)>.10:
                    self.reason='Yaw / từ trường chưa ổn định; tiếp tục giữ yên';return
                self.initial=heading(ym); self.bias=tuple(statistics.mean(x[1][i] for x in self.warm) for i in range(3)); self.norm0=nm
                self.prev=(t,rate(g,a,self.bias)); self.reason='Theo dõi bằng gyro — hướng Bắc chưa kiểm chứng'; self.warm.clear()
            return
        dt=t-self.prev[0]
        if not 0<dt<=.25 or not level:
            self.broken = True
            self.set_hold(False)
            cause='SAMPLE_GAP' if not 0<dt<=.25 else 'BODY_TILT'
            self.reason = (
                f'IMU FAULT: cause={cause}, dt={dt:.4f}s, '
                f'roll={r:.2f}deg, pitch={p:.2f}deg, '
                f'body_tilt={tilt:.2f}deg, limit={BODY_TILT_LIMIT_DEG:.1f}deg'
            )
            print(self.reason, flush=True)
            return
        q=rate(g,a,self.bias)
        # Continue tracking normally until stationary has been explicitly confirmed and checked.
        if self.hold:
            residual=max(abs(x-b) for x,b in zip(g,self.bias))
            if residual>.5:
                self.set_hold(False); self.hold_status='Đã thoát: phát hiện chuyển động'
            else:
                self.hold_rows.append((t,g,a))
                while len(self.hold_rows)>1 and t-self.hold_rows[1][0]>=3:self.hold_rows.popleft()
                if t-self.hold_rows[0][0]>=3 and len(self.hold_rows)>=45:
                    rows=self.hold_rows; stable=all(max(z[1][i] for z in rows)-min(z[1][i] for z in rows)<=.3 for i in range(3)) and all(max(z[2][i] for z in rows)-min(z[2][i] for z in rows)<=.5 for i in range(2))
                    if stable:
                        self.bias=tuple(statistics.mean(z[1][i] for z in rows) for i in range(3)); self.bias_updates+=1
                        self.hold_status='Đứng yên: cập nhật bias, giữ hướng'; self.prev=(t,0.); return
                    self.hold_rows.clear()
                    self.hold_status='Dữ liệu chưa ổn định; thu thập lại 3 giây'
        self.turn+=(q+self.prev[1])*.5*dt; self.prev=(t,q)
    def state(self,now):
        d=dict(valid=False,ready=False,reason=self.reason,progress=0,generation=self.generation)
        if self.last is None or now-self.last[0]>.35:
            if self.initial is not None:self.broken=True;self.set_hold(False);self.reason='Mất dữ liệu; cần khởi tạo lại'
            d['reason']='Chưa có dữ liệu / mất kết nối';return d
        t,g,a,n=self.last; r,p,y=a; h=heading(y)
        d.update(
            sample_monotonic_s=t,
            sample_age_s=now-t
        )
        d.update(valid=True,raw=h,yaw=y,roll=r,pitch=p,gz=g[2],norm=n,direction=direction(h),level=body_tilt_deg(r,p)<=BODY_TILT_LIMIT_DEG,
                 body_tilt_deg=body_tilt_deg(r,p), mount_offset_deg=MOUNT_OFFSET_DEG,
                 body_tilt_limit_deg=BODY_TILT_LIMIT_DEG, mount_reference_version='MOUNT_REFERENCE_V1')
        d.update(gx=g[0], gy=g[1])
        if self.raw_gyro is not None:
            d.update(
                raw_gx=self.raw_gyro[0],
                raw_gy=self.raw_gyro[1],
                raw_gz=self.raw_gyro[2]
            )
        if self.bias is not None:
            d.update(
                bias_x=self.bias[0],
                bias_y=self.bias[1],
                residual_x=g[0]-self.bias[0],
                residual_y=g[1]-self.bias[1],
                residual_z=g[2]-self.bias[2]
            )
        if self.initial is None:
            d['progress']=min(5,self.warm[-1][0]-self.warm[0][0]) if self.warm else 0
        elif not self.broken:
            est=(self.initial+self.turn)%360; delta=wrap(h-est); mag=100*(n/self.norm0-1)
            enu=wrap(90-est)
            d.update(
                yaw_rate_rad_s=-math.radians(rate(g,a,self.bias)),
                yaw_relative_rad=-math.radians(self.turn),
                tracking_rate_rad_s=-math.radians(self.prev[1])
            )
            d.update(ready=True,initial=self.initial,turn=self.turn,estimate=est,estimate_direction=direction(est),difference=delta,mag_pct=mag,bias_z=self.bias[2],warning=abs(delta)>5 or abs(mag)>15,enu_deg=enu,enu_rad=math.radians(enu),hold=self.hold,hold_status=self.hold_status,bias_updates=self.bias_updates,absolute_verified=False)
        return d


def shortest_turn(target,current):
    # Positive clockwise (right), negative counterclockwise (left); tie chooses right.
    e=wrap(target-current)
    return 180. if e==-180. else e

HTML='<!doctype html><html lang="vi"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>IMU Heading V2</title><style>\n*{box-sizing:border-box}body{margin:0;background:#edf2f7;color:#172b40;font:16px system-ui}main{max-width:960px;margin:auto;padding:18px}section{background:white;border:1px solid #dce3ec;border-radius:14px;padding:18px;margin:12px 0}h1{font-size:25px;margin:0}h2{font-size:18px;margin:0 0 12px}.grid{display:grid;grid-template-columns:1fr 1fr;gap:20px;align-items:center}svg{width:100%;max-height:300px}.big{font-size:36px;font-weight:750;color:#1459ad}.sub{color:#526579;font-size:14px}button,input{padding:10px;margin:4px 3px;border:1px solid #aabbd0;background:#f6f9fc;border-radius:8px;font:inherit}button{cursor:pointer}button:disabled{opacity:.4}input{width:120px}p{margin:7px 0}#warning{color:#a34d13;font-weight:650}#result{font-size:22px;font-weight:700;color:#1459ad} @media(max-width:600px){.grid{grid-template-columns:1fr;gap:8px}}\n</style><main><h1>IMU HEADING V2</h1><p class="sub">HWT905-RS485 · Không GPS · Không động cơ · Chỉ đọc</p><section><b id="status">Đang kết nối…</b><div class="grid"><svg viewBox="0 0 300 300"><circle cx="150" cy="150" r="116" fill="#f8fafc" stroke="#acbaca" stroke-width="2"/><g id="ticks"></g><g text-anchor="middle" font-weight="bold" fill="#172b40"><text x="150" y="24">Bắc 0°</text><text x="150" y="291">Nam 180°</text><text x="13" y="155">T</text><text x="287" y="155">Đ</text></g><g id="goal" visibility="hidden"><path d="M150 38 L143 52 L157 52 Z" fill="#16844b"/><path d="M150 52 V150" stroke="#16844b" stroke-width="2" stroke-dasharray="5 4"/></g><g id="rawarrow" visibility="hidden"><path d="M150 48 L140 150 L160 150 Z" fill="#ea8535" opacity=".85"/></g><g id="arrow" visibility="hidden"><path d="M150 39 L136 157 L150 145 L164 157 Z" fill="#1762b2"/><circle cx="150" cy="150" r="5" fill="#172b40"/></g></svg><div><p class="sub">Hướng ước lượng (xanh dương)</p><div class="big" id="estimate">—</div><p id="dir">—</p><p>Yaw quy đổi (cam): <b id="raw">—</b></p><p>ENU: <b id="enu">—</b></p><p>Góc quay tích lũy: <b id="turn">—</b></p><p id="detail" class="sub"></p></div></div><p id="warning"></p><button id="reset">Khởi tạo lại (5 s)</button></section><section><h2>Hướng mục tiêu (phương vị)</h2><p class="sub">Nhập hướng cần đến (0–360°, Bắc 0°, Đông 90°). Xanh lá: mục tiêu. Xoay IMU bằng tay; không có lệnh động cơ.</p><input id="angle" type="number" min="0" max="360" step="any" value="130"><button id="set">Đặt hướng</button><button data-heading="0">Bắc</button><button data-heading="90">Đông</button><button data-heading="180">Nam</button><button data-heading="270">Tây</button><button id="clear">Hủy</button><p id="target">Chưa chọn hướng</p><p id="result">—</p><p id="verdict" class="sub"></p></section><section><h2>Giảm trôi khi đứng yên</h2><p class="sub">Chỉ bật khi IMU thực sự đứng yên. Sau 3 giây ổn định, cập nhật bias gyro và giữ hướng. Tắt trước khi xoay, kể cả xoay chậm. Không dùng chế độ này để điều khiển xe đang chạy.</p><button id="hold">Xác nhận đứng yên</button><button id="resume">Tiếp tục theo dõi</button><p id="holdstatus">—</p></section><section class="sub">Không tự bù theo từ kế trong khi theo dõi; ngưỡng chênh 5° / biến thiên norm 15% chỉ để cảnh báo, không chứng nhận hướng đúng. ENU = wrap(90° − phương vị). Hướng Bắc địa lý, độ trôi dài hạn và lắp trên xe chưa kiểm chứng. Không dùng AUTO.</section></main><script>\nconst el=id=>document.getElementById(id),ns=\'http://www.w3.org/2000/svg\',fmt=x=>x.toFixed(2)+\'°\';let last=null,target=null,busy=false,generation=null;const buttons=[el(\'set\'),...document.querySelectorAll(\'[data-heading]\')];\nconst wrap=x=>((x+180)%360+360)%360-180;const shortest=(a,b)=>{let e=wrap(a-b);return e===-180?180:e};\nfor(let a=0;a<360;a+=10){let l=document.createElementNS(ns,\'line\'),r=a*Math.PI/180;for(const [k,v] of Object.entries({x1:150+100*Math.sin(r),y1:150-100*Math.cos(r),x2:150+112*Math.sin(r),y2:150-112*Math.cos(r),stroke:\'#8799ad\',\'stroke-width\':a%30===0?2:1}))l.setAttribute(k,v);el(\'ticks\').append(l)}\nfunction show(s){last=s;let ok=s.ready===true;if(generation!==s.generation){target=null;generation=s.generation}el(\'status\').textContent=s.reason+(s.valid&&!ok&&s.progress>0?\' · \'+s.progress.toFixed(1)+\'/5 s\':\'\');buttons.forEach(b=>b.disabled=!ok||s.hold);el(\'hold\').disabled=!ok||s.hold;el(\'resume\').disabled=!ok||!s.hold;el(\'estimate\').textContent=ok?fmt(s.estimate):\'—\';el(\'dir\').textContent=ok?s.estimate_direction:\'—\';el(\'raw\').textContent=s.valid&&s.level?fmt(s.raw):\'—\';el(\'enu\').textContent=ok?fmt(s.enu_deg)+\' / \'+s.enu_rad.toFixed(4)+\' rad\':\'—\';el(\'turn\').textContent=ok?fmt(s.turn):\'—\';el(\'arrow\').setAttribute(\'visibility\',ok?\'visible\':\'hidden\');el(\'rawarrow\').setAttribute(\'visibility\',s.valid&&s.level?\'visible\':\'hidden\');if(ok)el(\'arrow\').setAttribute(\'transform\',\'rotate(\'+s.estimate+\' 150 150)\');if(s.valid&&s.level)el(\'rawarrow\').setAttribute(\'transform\',\'rotate(\'+s.raw+\' 150 150)\');el(\'detail\').textContent=s.valid?\'Roll \'+fmt(s.roll)+\' | Pitch \'+fmt(s.pitch)+\' | Gyro Z \'+s.gz.toFixed(3)+\'°/s\'+(ok?\' | Yaw−gyro \'+fmt(s.difference)+\' | Từ trường \'+s.mag_pct.toFixed(1)+\'%\':\'\'):\'\';el(\'warning\').textContent=ok&&s.warning?\'Cảnh báo: Yaw và gyro không nhất quán hoặc từ trường thay đổi. Không bù theo Yaw.\':\'\';el(\'holdstatus\').textContent=ok?s.hold_status+\' | Bias Z \'+s.bias_z.toFixed(4)+\'°/s | Cập nhật \'+s.bias_updates:\'—\';if(!ok)target=null;el(\'goal\').setAttribute(\'visibility\',ok&&target!==null?\'visible\':\'hidden\');if(ok&&target!==null){el(\'goal\').setAttribute(\'transform\',\'rotate(\'+target+\' 150 150)\');let e=shortest(target,s.estimate);el(\'target\').textContent=\'Mục tiêu \'+fmt(target)+\' | Hiện tại \'+fmt(s.estimate);el(\'result\').textContent=Math.abs(e)<.005?\'Đúng hướng ước lượng\':\'Còn \'+fmt(Math.abs(e))+(e>=0?\' về phải\':\' về trái\');el(\'verdict\').textContent=s.hold?\'Đang giữ hướng; tắt chế độ đứng yên trước khi xoay.\':Math.abs(e)<=2&&Math.abs(s.gz)<1?\'Trong ngưỡng ±2° theo ước lượng; chưa xác minh vật lý.\':\'Đang theo dõi hướng mục tiêu\';}else{el(\'target\').textContent=\'Chưa chọn hướng\';el(\'result\').textContent=\'—\';el(\'verdict\').textContent=\'\'}}\nfunction setTarget(x){if(last?.ready&&!last.hold&&Number.isFinite(x)&&x>=0&&x<=360){target=x%360;el(\'angle\').value=x;show(last)}}el(\'set\').onclick=()=>{if(el(\'angle\').value!==\'\')setTarget(Number(el(\'angle\').value))};document.querySelectorAll(\'[data-heading]\').forEach(b=>b.onclick=()=>setTarget(Number(b.dataset.heading)));el(\'clear\').onclick=()=>{target=null;if(last)show(last)};\nasync function cmd(path){try{let r=await fetch(path,{method:\'POST\'});if(!r.ok)throw Error();if(path===\'/reset\'){target=null;show({reason:\'Đang khởi tạo lại\'})}}catch(e){show({reason:\'Không thực hiện được lệnh\'})}}el(\'reset\').onclick=()=>cmd(\'/reset\');el(\'hold\').onclick=()=>cmd(\'/hold\');el(\'resume\').onclick=()=>cmd(\'/resume\');\nasync function update(){if(busy)return;busy=true;let c=new AbortController(),t=setTimeout(()=>c.abort(),900);try{let r=await fetch(\'/state\',{cache:\'no-store\',signal:c.signal});if(!r.ok)throw Error();show(await r.json())}catch(e){show({reason:\'Mất kết nối máy chủ\'})}finally{clearTimeout(t);busy=false}}setInterval(update,100);update();</script></html>'
class Device:
    def __init__(self,port):self.port=port;self.tracker=Tracker();self.lock=threading.Lock();self.stop=threading.Event();self.good=self.bad=0;self.error=None
    def run(self):
        import serial
        while not self.stop.is_set():
            try:
                with serial.Serial(self.port,230400,timeout=.04,write_timeout=.2,exclusive=True) as s:
                    def read(reg,n):
                        s.reset_input_buffer();s.write(request(reg,n));return decode(s.read(5+2*n),n)
                    if read(0x24,1)!=(0,):raise RuntimeError('IMU không ở chế độ 9 trục (0); không tự đổi cấu hình')
                    while not self.stop.is_set():
                        start=time.monotonic()
                        try:
                            v=read(0x37,9)
                            with self.lock:self.tracker.ingest(time.monotonic(),v);self.good+=1;self.error=None
                        except ValueError:
                            with self.lock:self.bad+=1
                        self.stop.wait(max(0,.05-(time.monotonic()-start)))
            except (OSError,ValueError,RuntimeError,serial.SerialException) as e:
                with self.lock:
                    self.error=str(e)
                    if self.tracker.initial is not None:self.tracker.broken=True;self.tracker.reason='Kết nối gián đoạn; khởi tạo lại'
                    self.tracker.last=None;self.tracker.warm.clear()
                self.stop.wait(1)
    def get(self):
        with self.lock:
            d=self.tracker.state(time.monotonic());d.update(good=self.good,bad=self.bad)
            if self.error:d['reason']=self.error
            return d
    def reset(self):
        with self.lock:self.tracker.reset()
    def hold(self,enabled):
        with self.lock:
            if enabled and not self.tracker.state(time.monotonic()).get("ready"):return False
            return self.tracker.set_hold(enabled) if enabled else (self.tracker.set_hold(False) or True)

def server_for(dev,port):
    class Handler(BaseHTTPRequestHandler):
        def send(self,data,mime):
            self.send_response(200);self.send_header('Content-Type',mime);self.send_header('Content-Length',str(len(data)));self.send_header('Cache-Control','no-store');self.end_headers();self.wfile.write(data)
        def do_GET(self):
            if self.path=='/':self.send(HTML.encode(),'text/html; charset=utf-8')
            elif self.path=='/state':self.send(json.dumps(dev.get(),allow_nan=False).encode(),'application/json')
            else:self.send_error(404)
        def do_POST(self):
            if self.path=='/reset':dev.reset();self.send(b'{}','application/json')
            elif self.path in ('/hold','/resume'):
                if dev.hold(self.path=='/hold'):self.send(b'{}','application/json')
                else:self.send_error(409,'IMU not ready')
            else:self.send_error(404)
        def log_message(self,*args):pass
    return ThreadingHTTPServer(('127.0.0.1',port),Handler)

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--imu-port');p.add_argument('--port',type=int,default=8771);args=p.parse_args()
    try:import serial
    except ImportError:raise SystemExit('Thiếu pyserial: sudo apt install python3-serial')
    port=args.imu_port or ('/dev/gpsrobot_imu' if Path('/dev/gpsrobot_imu').exists() else '/dev/ttyUSB0');dev=Device(port);server=server_for(dev,args.port);th=threading.Thread(target=dev.run,daemon=True);th.start();url=f'http://127.0.0.1:{args.port}/';print(f'IMU {port} | 230400 | {url} | Ctrl+C de dung',flush=True)
    try:webbrowser.open(url);server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:pass
    finally:dev.stop.set();th.join(2);server.server_close()
if __name__=='__main__':main()
