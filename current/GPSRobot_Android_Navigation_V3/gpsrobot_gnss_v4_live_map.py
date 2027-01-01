#!/usr/bin/env python3
"""Local diagnostic map, exact V4 parser and Doppler integration. No AUTO."""
import argparse, csv, json, math, statistics as st, time, zlib, tarfile, io
from pathlib import Path
from datetime import datetime

def parse(line):
    try:
        if not line.startswith('#BESTNAVA,'): return None
        body, cs = line[1:].rsplit('*',1)
        if len(cs)!=8 or (zlib.crc32(body.encode('ascii'),0xffffffff)^0xffffffff)!=int(cs,16): return None
        h,p=body.split(';',1); h=h.split(','); f=p.split(',')
        if h[2]!='GPS' or h[3]!='FINE': return None
        t=int(h[4])*604800+float(h[5])/1000
        if f[0]!='SOL_COMPUTED' or f[1]!='SINGLE' or f[6]!='WGS84': return None
        lat,lon,n,e=map(float,(f[2],f[3],f[8],f[9]))
        if not all(map(math.isfinite,(t,lat,lon,n,e))) or not (-90<lat<90 and -180<=lon<=180 and 0<n<100 and 0<e<100): return None
        speed=course=sd=None
        if len(f)>=30 and f[21]=='SOL_COMPUTED' and f[22]=='DOPPLER_VELOCITY':
            v,c,s=map(float,(f[25],f[26],f[29]))
            if all(map(math.isfinite,(v,c,s))) and 0<=v<100 and 0<=c<=360 and 0<s<=0.2:
                speed,course,sd=v,c,s
        return t,lat,lon,n,e,speed,course,sd
    except (ValueError,IndexError,UnicodeError): return None

class Local:
    def __init__(self,lat,lon):
        self.lat=lat;self.lon=lon
        p=math.radians(lat); a=6378137.; e2=0.00669437999014; w=math.sqrt(1-e2*math.sin(p)**2)
        self.n=math.pi/180*a*(1-e2)/w**3;self.e=math.pi/180*a/w*math.cos(p)
    def xy(self,lat,lon): return ((lon-self.lon+180)%360-180)*self.e,(lat-self.lat)*self.n
    def ll(self,x,y): return self.lat+y/self.n, (self.lon+x/self.e+180)%360-180


class Relative:
    """Trapezoidal velocity integration; no deadband or forced stationary hold.
    Gaps invalidate the segment; never silently re-anchor it.
    """
    def __init__(self,t,speed,course):
        self.t=t; self.v=self.velocity(speed,course); self.x=self.y=0.; self.valid=True
    @staticmethod
    def velocity(speed,course):
        a=math.radians(course); return speed*math.sin(a),speed*math.cos(a)
    def update(self,t,speed,course):
        dt=t-self.t
        if dt<=0:return None
        if not self.valid or dt>.35 or speed is None or course is None:
            self.valid=False;return None
        v=self.velocity(speed,course)
        self.x+=(v[0]+self.v[0])*.5*dt;self.y+=(v[1]+self.v[1])*.5*dt
        self.t=t;self.v=v
        return self.x,self.y

import threading, webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

class State:
    def __init__(self):
        self.lock=threading.Lock(); self.warm=[]; self.local=None; self.rel=None
        self.last=None; self.last_epoch=None; self.anchor_t=None; self.reason='Đang chờ BESTNAV'; self.bad=0
    def ingest(self,line,now=None):
        if not line.startswith('#BESTNAVA,'): return
        now=time.monotonic() if now is None else now
        p=parse(line)
        with self.lock:
            if p is None:
                self.bad+=1; self.last=None; self.reason='BESTNAV không hợp lệ hoặc không phải SINGLE/WGS84'
                self.warm=[]
                if self.rel: self.rel.valid=False
                return
            t,lat,lon,n,e,s,c,sd=p
            if self.last_epoch is not None and t==self.last_epoch:return
            gap=self.last_epoch is not None and not 0<t-self.last_epoch<=.35
            if self.last is not None and now-self.last[0]>1.5:gap=True
            self.last_epoch=t
            self.last=(now,p)
            if self.local is None:
                if gap or s is None or s>.03:self.warm=[];return
                self.warm.append(p)
                if t-self.warm[0][0]>=30:
                    if len(self.warm)>=240:
                        self.local=Local(st.mean(r[1] for r in self.warm),st.mean(r[2] for r in self.warm))
                        self.rel=Relative(t,s,c);self.anchor_t=t
                    self.warm=[]
            elif self.rel.valid:
                if gap:self.rel.valid=False
                else:self.rel.update(t,s,c)
    def get(self,now=None):
        now=time.monotonic() if now is None else now
        with self.lock:
            if self.last is None or now-self.last[0]>1.5:
                if self.last is not None:
                    self.warm=[]
                    if self.rel:self.rel.valid=False
                return dict(valid=False,reason='Mất dữ liệu / quá cũ' if self.last else self.reason)
            _,p=self.last;t,lat,lon,n,e,s,c,sd=p
            d=dict(valid=True,raw=[lat,lon],sigma=math.hypot(n,e),speed=s,relative=None,anchor_seconds=0,age=None,offset=None,bad=self.bad)
            if self.local is None:
                d['anchor_seconds']=max(0,t-self.warm[0][0]) if self.warm else 0
                d['reason']='Giữ anten đứng yên 30 giây để lấy mốc V4'
            elif not self.rel.valid:d['reason']='V4 mất tính liên tục. Khởi động lại để lấy mốc mới.'
            else:
                d['relative']=self.local.ll(self.rel.x,self.rel.y);d['age']=t-self.anchor_t
                d['offset']=math.dist(self.local.xy(lat,lon),(self.rel.x,self.rel.y))
                d['reason']='V4 tương đối; vượt 120 giây, chưa kiểm chứng trôi dài hạn' if d['age']>120 else 'V4 tương đối; không phải hiệu chỉnh sai số tuyệt đối'
            return d

HTML=r'''<!doctype html><html lang="vi"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>GPSRobot V4 – So sánh LIVE</title>
<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css"><style>
body{margin:0;background:#f1f5f9;color:#172333;font:15px system-ui,sans-serif}header{padding:12px 16px;background:white}h2{margin:0 0 8px}#status{font-weight:600}#map{height:calc(100dvh - 255px);min-height:300px}#raw{color:#b91c1c}#rel{color:#047857}a,button{margin-right:12px}p{margin:5px 0}small{display:block;padding:8px 16px}#info{font-variant-numeric:tabular-nums}</style></head><body>
<header><h2>GPSRobot V4 · So sánh LIVE</h2><p id="status">Đang chờ GPS...</p><p id="raw">GPS thô: —</p><p id="rel">V4 tương đối: —</p><p id="info">—</p><button id="center">Về vị trí GPS</button><a id="graw" target="_blank" rel="noopener" hidden>Google Maps – GPS thô</a><a id="grel" target="_blank" rel="noopener" hidden>Google Maps – V4</a></header><div id="map"></div><small>Đỏ: GPS thô; xanh lá: V4 từ mốc 30 giây; vòng đỏ: độ bất định ngang GPS tự báo (không phải giới hạn sai số). Bản đồ không phải mốc trắc địa. Không dùng AUTO.</small>
<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script><script>
const el=id=>document.getElementById(id), fmt=p=>p.map(x=>x.toFixed(9)).join(', '), url=p=>'https://www.google.com/maps/search/?api=1&query='+encodeURIComponent(p.join(','));
let map=null,red=null,green=null,circle=null,line=null,last=null,busy=false;
if(typeof L!=='undefined'){
 map=L.map('map').setView([0,0],2);L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png',{maxNativeZoom:19,maxZoom:22,attribution:'&copy; <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a> contributors'}).addTo(map);L.control.scale({imperial:false}).addTo(map);
}else el('map').textContent='Không tải được thư viện bản đồ. Vẫn xem được tọa độ và đường dẫn Google Maps.';
function show(s){
 el('status').textContent=s.reason;
 if(!s.valid){el('raw').textContent='GPS thô: —';el('rel').textContent='V4: —';el('info').textContent='Không hiển thị tọa độ cũ';el('graw').hidden=el('grel').hidden=true;[red,green,circle,line].forEach(x=>{if(x)x.remove()});red=green=circle=line=last=null;return;}
 el('raw').textContent='GPS thô: '+fmt(s.raw);el('graw').href=url(s.raw);el('graw').hidden=false;
 el('rel').textContent=s.relative?'V4 tương đối: '+fmt(s.relative):'V4: '+s.reason+' ('+s.anchor_seconds.toFixed(1)+' s)';
 el('info').textContent='Bất định GPS: '+s.sigma.toFixed(2)+' m | Tốc độ: '+(s.speed===null?'—':s.speed.toFixed(3)+' m/s')+(s.relative?' | Chênh hai điểm: '+s.offset.toFixed(2)+' m | Tuổi mốc: '+s.age.toFixed(1)+' s':'');
 el('grel').hidden=!s.relative;if(s.relative)el('grel').href=url(s.relative);
 if(!map)return;
 if(!last)map.setView(s.raw,20);last=s.raw;
 if(!red)red=L.circleMarker(s.raw,{radius:9,color:'#dc2626',weight:3,fillOpacity:.1}).addTo(map).bindTooltip('GPS thô');else red.setLatLng(s.raw);
 if(!circle)circle=L.circle(s.raw,{radius:s.sigma,color:'#dc2626',weight:1,fillOpacity:.06}).addTo(map);else circle.setLatLng(s.raw).setRadius(s.sigma);
 if(s.relative){if(!green)green=L.circleMarker(s.relative,{radius:5,color:'#fff',weight:1,fillColor:'#059669',fillOpacity:1}).addTo(map).bindTooltip('V4 tương đối');else green.setLatLng(s.relative);if(!line)line=L.polyline([s.raw,s.relative],{color:'#475569',dashArray:'4 4',weight:1}).addTo(map);else line.setLatLngs([s.raw,s.relative]);}
 else{if(green)green.remove();if(line)line.remove();green=line=null;}
}
el('center').onclick=()=>{if(map&&last)map.setView(last,20)};
async function update(){if(busy)return;busy=true;const c=new AbortController(),timer=setTimeout(()=>c.abort(),1000);try{const r=await fetch('/state',{cache:'no-store',signal:c.signal});if(!r.ok)throw Error('HTTP');show(await r.json());}catch(e){show({valid:false,reason:'Mất kết nối máy chủ'});}finally{clearTimeout(timer);busy=false;}}
setInterval(update,200);update();</script></body></html>'''

def server_for(state,port):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path=='/':data=HTML.encode();mime='text/html; charset=utf-8'
            elif self.path=='/state':data=json.dumps(state.get(),allow_nan=False).encode();mime='application/json'
            else:self.send_error(404);return
            self.send_response(200);self.send_header('Content-Type',mime);self.send_header('Content-Length',str(len(data)));self.send_header('Cache-Control','no-store');self.end_headers();self.wfile.write(data)
        def log_message(self,*args):pass
    return ThreadingHTTPServer(('127.0.0.1',port),Handler)

def main():
    import serial
    state=State();server=server_for(state,8768)
    with serial.Serial('/dev/gpsrobot_gps',115200,timeout=.15,write_timeout=1,exclusive=True) as s:
        def command(c):
            s.write((c+'\r\n').encode());s.flush();end=time.monotonic()+3
            while time.monotonic()<end:
                l=s.readline().decode('ascii',errors='replace').strip()
                if l.upper().startswith('$COMMAND,'+c.upper()+',RESPONSE: OK*'):return True
            return False
        try:
            if not command('BESTNAVA 0.1'):raise RuntimeError('BESTNAVA 10 Hz ACK missing')
            th=threading.Thread(target=server.serve_forever,daemon=True);th.start()
            print('http://127.0.0.1:8768/ | Giu anten yen 30s | Ctrl+C de dung',flush=True)
            webbrowser.open('http://127.0.0.1:8768/')
            while True:state.ingest(s.readline().decode('ascii',errors='replace').strip())
        except KeyboardInterrupt:pass
        finally:
            if 'th' in locals():server.shutdown()
            server.server_close()
            try:
                if not command('BESTNAVA 1'):print('WARNING: BESTNAVA 1 Hz restore ACK missing')
            except Exception as e:print('WARNING: restore failed:',e)

if __name__=='__main__':
    try:main()
    except Exception as e:raise SystemExit('GPS V4 LIVE stopped: '+str(e))
