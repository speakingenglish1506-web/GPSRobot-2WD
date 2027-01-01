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

class Tracker:
    def __init__(self): self.reset()
    def reset(self):
        self.warm=deque();self.initial=None;self.bias=None;self.turn=0.;self.prev=None;self.norm0=None;self.broken=False;self.reason='Giữ IMU nằm ngang, đứng yên 5 giây';self.last=None
    def ingest(self,t,v):
        g,a,n=unpack(v);r,p,y=a;level=max(abs(r),abs(p))<=10
        self.last=(t,g,a,n)
        if self.broken:return
        if self.initial is None:
            stationary=level and max(map(abs,g))<=1.5 and n>0
            if not stationary or (self.warm and t-self.warm[-1][0]>.25):self.warm.clear()
            if not stationary:return
            self.warm.append((t,g,a,n))
            while len(self.warm)>1 and t-self.warm[1][0]>=5:self.warm.popleft()
            if t-self.warm[0][0]>=5 and len(self.warm)>=75:
                ys=[x[2][2] for x in self.warm];ym=mean_angle(ys)
                if max(abs(wrap(x-ym)) for x in ys)>2:
                    self.reason='Yaw chưa ổn định; tiếp tục giữ yên';return
                self.initial=heading(ym);self.bias=tuple(statistics.mean(x[1][i] for x in self.warm) for i in range(3));self.norm0=statistics.mean(x[3] for x in self.warm)
                self.prev=(t,rate(g,a,self.bias));self.reason='Đang theo dõi góc quay bằng gyro';self.warm.clear()
            return
        dt=t-self.prev[0]
        if not level or not 0<dt<=.25:
            self.broken=True;self.reason='Mất liên tục hoặc nghiêng >10°; giữ yên rồi bấm Khởi tạo lại';return
        q=rate(g,a,self.bias);self.turn+=(q+self.prev[1])*.5*dt;self.prev=(t,q)
    def state(self,now):
        d=dict(valid=False,ready=False,reason=self.reason,progress=0)
        if self.last is None or now-self.last[0]>.35:
            if self.initial is not None:self.broken=True;self.reason='Mất dữ liệu; cần khởi tạo lại'
            d['reason']='Chưa có dữ liệu / mất kết nối';return d
        t,g,a,n=self.last;r,p,y=a;h=heading(y)
        d.update(valid=True,raw=h,yaw=y,roll=r,pitch=p,gz=g[2],norm=n,direction=direction(h),level=max(abs(r),abs(p))<=10)
        if self.initial is None:
            d['progress']=min(5,self.warm[-1][0]-self.warm[0][0]) if self.warm else 0
        elif not self.broken:
            est=(self.initial+self.turn)%360;delta=wrap(h-est);mag=100*(n/self.norm0-1)
            d.update(ready=True,initial=self.initial,turn=self.turn,estimate=est,estimate_direction=direction(est),difference=delta,mag_pct=mag,bias_z=self.bias[2],warning=abs(delta)>5 or abs(mag)>15)
        return d

HTML='''<!doctype html><html lang="vi"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>IMU Heading & Turn V1</title><style>
*{box-sizing:border-box}body{margin:0;background:#eff3f8;color:#172b40;font:16px system-ui}main{max-width:900px;margin:auto;padding:18px}section{background:white;border:1px solid #dce3ec;border-radius:14px;padding:18px;margin:12px 0}h1{font-size:25px;margin:0}h2{font-size:18px;margin:0 0 12px}.grid{display:grid;grid-template-columns:1fr 1fr;gap:20px;align-items:center}svg{width:100%;max-height:320px}.big{font-size:40px;font-weight:750;color:#1459ad}.sub{color:#526579;font-size:14px}button{padding:12px;margin:4px 3px;border:1px solid #aabbd0;background:#f6f9fc;border-radius:8px;font:inherit;cursor:pointer}button:disabled{opacity:.4}p{margin:7px 0}#warning{color:#a34d13;font-weight:650}#result{font-size:22px;font-weight:700} @media(max-width:600px){.grid{grid-template-columns:1fr;gap:8px}}
</style><main><h1>IMU HEADING & TURN V1</h1><p class="sub">HWT905-RS485 · Không GPS · Không động cơ · Chỉ đọc</p><section><b id="status">Đang kết nối…</b><div class="grid"><svg viewBox="0 0 300 300"><circle cx="150" cy="150" r="116" fill="#f8fafc" stroke="#acbaca" stroke-width="2"/><g id="ticks"></g><g text-anchor="middle" font-weight="bold" fill="#172b40"><text x="150" y="24">Bắc 0°</text><text x="150" y="291">Nam 180°</text><text x="13" y="155">T</text><text x="287" y="155">Đ</text></g><g id="rawarrow" visibility="hidden"><path d="M150 48 L140 150 L160 150 Z" fill="#ea8535" opacity=".85"/></g><g id="arrow" visibility="hidden"><path d="M150 39 L136 157 L150 145 L164 157 Z" fill="#1762b2"/><circle cx="150" cy="150" r="5" fill="#172b40"/></g></svg><div><p class="sub">Hướng theo gyro từ mốc khởi động (ước lượng)</p><div class="big" id="estimate">—</div><p id="dir">—</p><p>Hướng Yaw IMU (cam): <b id="raw">—</b></p><p>Hướng gyro (xanh) − góc quay tích lũy: <b id="turn">—</b></p><p id="detail" class="sub"></p></div></div><p id="warning"></p><button id="reset">Khởi tạo lại (giữ yên 5 s)</button></section><section><h2>Thử rẽ theo hướng yêu cầu</h2><p class="sub">Bấm khi đang đứng yên, sau đó xoay IMU bằng tay, không thay đổi độ nghiêng.</p><button data-turn="-90">Trái 90°</button><button data-turn="90">Phải 90°</button><button data-turn="180">Phải 180°</button><button data-turn="0">Thử đi thẳng</button><button id="clear">Hủy bài thử</button><p id="target">Chưa chọn bài thử</p><p id="result">—</p><p id="verdict" class="sub"></p></section><section class="sub">Phương vị IMU = (90° − Yaw) mod 360° theo quy ước cũ, chưa xác minh Bắc địa lý. Không dùng offset từ đường A–B. Gyro tích phân có trôi; cảnh báo chênh >5° hoặc norm từ trường đổi >15% chỉ là ngưỡng chẩn đoán, không chứng minh độ chính xác. Mốc khởi động có thể bị nhiễu. Không dùng AUTO.</section></main><script>
const el=id=>document.getElementById(id),ns='http://www.w3.org/2000/svg',fmt=x=>x.toFixed(2)+'°';let last=null,trial=null,busy=false;const buttons=[...document.querySelectorAll('[data-turn]')];
for(let a=0;a<360;a+=10){let l=document.createElementNS(ns,'line'),r=a*Math.PI/180;for(const [k,v] of Object.entries({x1:150+100*Math.sin(r),y1:150-100*Math.cos(r),x2:150+112*Math.sin(r),y2:150-112*Math.cos(r),stroke:'#8799ad','stroke-width':a%30===0?2:1}))l.setAttribute(k,v);el('ticks').append(l)}
function show(s){last=s;let ok=s.ready===true;el('status').textContent=s.reason+(s.valid&&!ok&&s.progress>0?' · '+s.progress.toFixed(1)+'/5 s':'');buttons.forEach(b=>b.disabled=!ok||Math.abs(s.gz)>2);el('estimate').textContent=ok?fmt(s.estimate):'—';el('dir').textContent=ok?s.estimate_direction:'—';el('raw').textContent=s.valid&&s.level?fmt(s.raw):'—';el('turn').textContent=ok?fmt(s.turn):'—';el('arrow').setAttribute('visibility',ok?'visible':'hidden');el('rawarrow').setAttribute('visibility',s.valid&&s.level?'visible':'hidden');if(ok)el('arrow').setAttribute('transform','rotate('+s.estimate+' 150 150)');if(s.valid&&s.level)el('rawarrow').setAttribute('transform','rotate('+s.raw+' 150 150)');el('detail').textContent=s.valid?'Roll '+fmt(s.roll)+' | Pitch '+fmt(s.pitch)+' | Gyro Z '+s.gz.toFixed(3)+'°/s'+(ok?' | Yaw−gyro '+fmt(s.difference)+' | Từ trường '+s.mag_pct.toFixed(1)+'%':''):'';el('warning').textContent=ok&&s.warning?'Cảnh báo: Yaw và gyro không nhất quán hoặc từ trường thay đổi; không tự hiệu chỉnh theo Yaw.':'';if(!ok){trial=null;el('target').textContent='Chờ khởi tạo / chọn lại bài thử';el('result').textContent='—';el('verdict').textContent='';return}if(trial){let moved=s.turn-trial.start,err=trial.angle-moved;el('target').textContent='Yêu cầu '+fmt(trial.angle)+' | Đã quay '+fmt(moved);el('result').textContent='Còn '+fmt(Math.abs(err))+(err>=0?' về phải':' về trái');el('verdict').textContent=Math.abs(err)<=2&&Math.abs(s.gz)<1?'Đạt góc theo gyro (±2°); chưa kiểm chứng góc vật lý.':'Đang theo dõi góc quay';}}
buttons.forEach(b=>b.onclick=()=>{if(last?.ready){trial={start:last.turn,angle:Number(b.dataset.turn)};show(last)}});el('clear').onclick=()=>{trial=null;el('target').textContent='Chưa chọn bài thử';el('result').textContent='—';el('verdict').textContent=''};el('reset').onclick=async()=>{try{let r=await fetch('/reset',{method:'POST'});if(!r.ok)throw Error();trial=null;show({reason:'Đang khởi tạo lại'});}catch(e){show({reason:'Không thể khởi tạo lại'});}};
async function update(){if(busy)return;busy=true;let c=new AbortController(),t=setTimeout(()=>c.abort(),900);try{let r=await fetch('/state',{cache:'no-store',signal:c.signal});if(!r.ok)throw Error();show(await r.json())}catch(e){show({reason:'Mất kết nối máy chủ'})}finally{clearTimeout(t);busy=false}}setInterval(update,100);update();</script></main></html>'''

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
            else:self.send_error(404)
        def log_message(self,*args):pass
    return ThreadingHTTPServer(('127.0.0.1',port),Handler)

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--imu-port');p.add_argument('--port',type=int,default=8770);args=p.parse_args()
    try:import serial
    except ImportError:raise SystemExit('Thiếu pyserial: sudo apt install python3-serial')
    port=args.imu_port or ('/dev/gpsrobot_imu' if Path('/dev/gpsrobot_imu').exists() else '/dev/ttyUSB0');dev=Device(port);server=server_for(dev,args.port);th=threading.Thread(target=dev.run,daemon=True);th.start();url=f'http://127.0.0.1:{args.port}/';print(f'IMU {port} | 230400 | {url} | Ctrl+C de dung',flush=True)
    try:webbrowser.open(url);server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:pass
    finally:dev.stop.set();th.join(2);server.server_close()
if __name__=='__main__':main()
