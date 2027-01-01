#!/usr/bin/env python3
"""WebRTC video and manual command dry-run. No motion outputs."""
import asyncio
import logging
import json
import secrets
import os
import re
import stat
from pathlib import Path
import subprocess
import time
from fractions import Fraction

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from aiohttp import web
from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription, VideoStreamTrack
from aiortc.mediastreams import MediaStreamError
from av import VideoFrame

PORT = 8765
TOPIC = '/gpsrobot/camera/image_raw/compressed'
def load_token():
    directory = Path.home() / '.config' / 'gpsrobot'
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    path = directory / 'webrtc_token'
    try:
        fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
    except FileExistsError:
        pass
    else:
        with os.fdopen(fd, 'w', encoding='ascii') as file:
            file.write(secrets.token_urlsafe(24) + '\n')
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW)
    with os.fdopen(fd, 'r', encoding='ascii') as file:
        info = os.fstat(file.fileno())
        if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
            raise RuntimeError('Unsafe token file permissions; require owner and mode 600')
        token = file.read(128).strip()
    if not re.fullmatch(r'[A-Za-z0-9_-]{32}', token):
        raise RuntimeError('Invalid WebRTC token file')
    return token

TOKEN = load_token()
LOG = logging.getLogger('gpsrobot_webrtc')


# Fixed, shared staged limits; fail closed if launch does not select a valid stage.
SPEED_STAGE = os.environ.get('GPSROBOT_SPEED_STAGE', '1')
STAGE_LIMITS = {'1': (25, 60), '2': (50, 80), '3': (75, 100), '4': (100, 120)}
if SPEED_STAGE not in STAGE_LIMITS:
    raise RuntimeError('Invalid speed stage')
V_LIMIT, W_LIMIT = STAGE_LIMITS[SPEED_STAGE]

PAGE = '<!doctype html><html><meta name="viewport" content="width=device-width,initial-scale=1"><title>GPSRobot WebRTC</title><style>\n*{box-sizing:border-box}\nhtml{margin:0;background:#151515;color:white;-webkit-text-size-adjust:100%}\nbody{margin:0;padding:6px;font:13px sans-serif;background:#151515;color:white;overflow-wrap:anywhere}\nh2,p{margin:0}\nheader{display:flex;flex-wrap:wrap;align-items:baseline;gap:3px 8px;margin-bottom:6px;line-height:16px}\nh2{font-size:13px;line-height:17px}\n#status,#stats{font-size:11px;line-height:15px}\n#stats:empty{display:none}\n#videoBox{position:relative;width:100%;height:0;padding-bottom:75%;background:#000;border-radius:5px;overflow:hidden;margin:0 auto 6px}\nvideo{position:absolute;top:0;left:0;display:block;width:100%;height:100%;object-fit:contain;background:black}\n#toolbar{display:flex;gap:6px;margin:0 auto 6px}\nbutton{font:inherit;min-width:0;cursor:pointer}\n#toolbar button{flex:1;padding:4px;min-height:32px;font-size:12px}\n#pad{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));grid-template-rows:repeat(3,48px);gap:5px;width:100%;max-width:520px;margin:0 auto 6px}\n#pad button{touch-action:none;user-select:none;-webkit-user-select:none;font-weight:bold;font-size:14px;margin:0;padding:2px;border:1px solid #777;border-radius:7px;background:#343434;color:white}\n#pad button[data-dir=STOP]{background:#b91c1c;color:white}\n#pad button:disabled{opacity:.45}\n#manual{font-size:12px;line-height:16px;min-height:32px;margin:0 auto 6px}\n#speedBox{width:100%;max-width:520px;margin:0 auto 6px;padding:7px 9px;background:#222;border:1px solid #555;border-radius:7px}\n#speedRow{display:flex;justify-content:space-between;font-size:13px;line-height:18px}\n#speedSlider,#turnSlider{width:100%;margin:5px 0 0;accent-color:#4ade80;touch-action:pan-x}\n#speedSlider:disabled,#turnSlider:disabled{opacity:.55}\n@media (min-width:600px) and (orientation:landscape){\n #videoBox{float:left;width:58%;padding-bottom:43.5%;margin:0 0 6px}\n #toolbar,#pad,#manual,#speedBox{width:40%;margin-left:60%;margin-right:0}\n #pad{grid-template-rows:repeat(3,44px)}\n body::after{content:"";display:block;clear:both}\n}\n</style><body><header><h2>MANUAL SPEED S2 · STAGE_TOKEN · DRY</h2><p id="status">Ready - MANUAL DRY RUN</p><p id="stats"></p></header><div id="videoBox"><video id="video" autoplay playsinline muted></video></div><div id="toolbar"><button id="start">START VIDEO</button><button id="stop">STOP VIDEO</button></div><div id="pad"><span></span><button data-dir="FORWARD">↑ TIẾN</button><span></span><button data-dir="LEFT">← TRÁI</button><button data-dir="STOP">STOP</button><button data-dir="RIGHT">PHẢI →</button><span></span><button data-dir="BACK">↓ LÙI</button><span></span></div><div id="speedBox"><div id="speedRow"><label for="speedSlider">TỐC ĐỘ</label><strong id="speedValue">0.08 m/s</strong></div><input id="speedSlider" type="range" min="8" max="VMAX_TOKEN" step="1" value="8" aria-label="Tốc độ tiến lùi"><div id="speedRow"><label for="turnSlider">TỐC ĐỘ QUAY</label><strong id="turnValue">0.40 rad/s</strong></div><input id="turnSlider" type="range" min="20" max="WMAX_TOKEN" step="1" value="40" aria-label="Tốc độ quay"></div><p id="manual">Chờ video và kết nối lệnh</p><script>\nlet pc=null, ticker=null, generation=0, dc=null, seq=0, held=null, lastFrame=-Infinity, lastAck=-Infinity, sentAt=new Map(), lastAckSeq=-1, pressCounter=0;\nconst v=document.getElementById(\'video\'), status=document.getElementById(\'status\'), stats=document.getElementById(\'stats\');\nconst manual=document.getElementById(\'manual\'), buttons=[...document.querySelectorAll(\'[data-dir]\')];\nconst speedSlider=document.getElementById(\'speedSlider\'), speedValue=document.getElementById(\'speedValue\'), turnSlider=document.getElementById(\'turnSlider\'), turnValue=document.getElementById(\'turnValue\');\nfunction showSpeed(){speedValue.textContent=(Number(speedSlider.value)/100).toFixed(2)+\' m/s\';}\nspeedSlider.oninput=()=>{if(held!==null){speedSlider.value=String(held.speed); }showSpeed();};\nturnSlider.oninput=()=>{if(held!==null)turnSlider.value=String(held.turn);turnValue.textContent=(Number(turnSlider.value)/100).toFixed(2)+\' rad/s\';};\nfunction ready(){return dc?.readyState===\'open\' && pc?.connectionState===\'connected\' && !document.hidden && performance.now()-lastFrame<500 && performance.now()-lastAck<1000;}\nfunction send(dir){if(dc?.readyState!==\'open\'||dc.bufferedAmount>4096)return;const id=++seq;sentAt.set(id,{time:performance.now(),dir});while(sentAt.size>64)sentAt.delete(sentAt.keys().next().value);try{dc.send(JSON.stringify({seq:id,dir,press:held?.press ?? pressCounter,speed:dir===\'STOP\'?8:(held?.speed ?? 8),turn:dir===\'STOP\'?40:(held?.turn ?? 40)}));}catch(e){}}\nfunction release(){held=null;speedSlider.disabled=false;turnSlider.disabled=false;send(\'STOP\');}\nfunction attachChannel(p){const c=p.createDataChannel(\'manual-dry\',{ordered:false,maxRetransmits:0});dc=c;seq=0;pressCounter=0;lastAckSeq=-1;lastAck=-Infinity;sentAt.clear();c.onopen=()=>{if(dc===c)send(\'STOP\');};c.onclose=()=>{if(dc===c){held=null;speedSlider.disabled=false;turnSlider.disabled=false;manual.textContent=\'Mất kênh lệnh\';}};c.onmessage=e=>{if(dc!==c)return;try{const m=JSON.parse(e.data);if(m.dry!==true||!Number.isInteger(m.seq)||m.seq<=lastAckSeq)return;lastAckSeq=m.seq;lastAck=performance.now();const t=sentAt.get(m.seq);if(t&&t.dir!==\'STOP\'&&m.dir===\'STOP\'&&held!==null){release();}manual.textContent=m.dir+\' | L=\'+Number(m.l).toFixed(3)+\' R=\'+Number(m.r).toFixed(3)+\' m/s | RTT \'+(t===undefined?\'?\':Math.round(lastAck-t.time))+\' ms | DRY\';}catch(e){}};}\nif(typeof v.requestVideoFrameCallback===\'function\'){const mark=()=>{lastFrame=performance.now();v.requestVideoFrameCallback(mark);};v.requestVideoFrameCallback(mark);}\nfor(const b of buttons){b.disabled=b.dataset.dir!==\'STOP\';b.onpointerdown=e=>{e.preventDefault();if(b.dataset.dir===\'STOP\'){release();return;}if(!ready()||held!==null)return;b.setPointerCapture(e.pointerId);held={dir:b.dataset.dir,id:e.pointerId,press:++pressCounter,speed:Number(speedSlider.value),turn:Number(turnSlider.value)};speedSlider.disabled=true;turnSlider.disabled=true;send(held.dir);};for(const name of [\'pointerup\',\'pointercancel\',\'lostpointercapture\'])b.addEventListener(name,e=>{if(held?.id===e.pointerId)release();});b.oncontextmenu=e=>e.preventDefault();}\nwindow.addEventListener(\'blur\',release);document.addEventListener(\'visibilitychange\',()=>{if(document.hidden)release();});\nsetInterval(()=>{const ok=ready();for(const b of buttons)b.disabled=b.dataset.dir!==\'STOP\'&&!ok;if(!ok&&held!==null)release();if(dc?.readyState===\'open\')send(ok&&held?held.dir:\'STOP\');},100);\nfunction stop(){release();dc=null;lastFrame=-Infinity;lastAck=-Infinity;manual.textContent=\'Đã dừng DRY\';generation++;if(ticker)clearInterval(ticker);ticker=null;if(pc)pc.close();pc=null;v.srcObject=null;stats.textContent=\'\';status.textContent=\'Stopped\';}\nfunction gather(p){return new Promise((resolve,reject)=>{if(p.iceGatheringState===\'complete\')return resolve();const done=()=>{if(p.iceGatheringState===\'complete\'){clearTimeout(t);p.removeEventListener(\'icegatheringstatechange\',done);resolve();}};const t=setTimeout(()=>{p.removeEventListener(\'icegatheringstatechange\',done);reject(new Error(\'ICE gathering timeout\'));},10000);p.addEventListener(\'icegatheringstatechange\',done);done();});}\nasync function start(){stop();const g=generation;try{const p=new RTCPeerConnection({iceServers:[]});pc=p;status.textContent=\'Connecting...\';p.addTransceiver(\'video\',{direction:\'recvonly\'});attachChannel(p);p.ontrack=e=>{if(pc===p){v.srcObject=new MediaStream([e.track]);v.play().catch(()=>{});}};p.onconnectionstatechange=()=>{if(pc===p)status.textContent=\'WebRTC: \'+p.connectionState;};await p.setLocalDescription(await p.createOffer());await gather(p);if(g!==generation)return;const resp=await fetch(location.pathname+\'/offer\',{method:\'POST\',headers:{\'Content-Type\':\'application/json\'},body:JSON.stringify(p.localDescription)});if(!resp.ok)throw new Error(\'HTTP \'+resp.status+\' \'+await resp.text());const answer=await resp.json();if(g!==generation)return;await p.setRemoteDescription(answer);let previous=0, last=performance.now();ticker=setInterval(async()=>{if(pc!==p)return;try{const report=await p.getStats();for(const r of report.values()){if(r.type===\'inbound-rtp\'&&(r.kind===\'video\'||r.mediaType===\'video\')){const now=performance.now();const fps=((r.framesDecoded||0)-previous)*1000/Math.max(1,now-last);stats.textContent=\'Received FPS: \'+fps.toFixed(1)+\' | frames: \'+(r.framesDecoded||0);previous=r.framesDecoded||0;last=now;}}}catch(e){}},1000);}catch(e){if(g===generation){stop();status.textContent=\'ERROR: \'+e.message;}}}\ndocument.getElementById(\'start\').onclick=start;document.getElementById(\'stop\').onclick=stop;window.addEventListener(\'pagehide\',stop);document.addEventListener(\'visibilitychange\',()=>{if(document.hidden)stop();});\n</script></body></html>'
PAGE = PAGE.replace('</header>', '</header><div style="display:flex;gap:6px;margin:6px 0"><button id="modeAuto">AUTO</button><button id="modeManual">MANUAL</button><button id="modeStop">DỪNG AUTO / STOP</button></div><p id="modeState">Chờ trạng thái robot</p>')
PAGE = PAGE.replace('</script>', r"""
let autoLease=false; // MAP_START_V5
let currentModeStatus=null, currentModeAt=-Infinity, pendingMap=null;
function routeReady(id){return /^[0-9a-f]{32}$/.test(id||'') && currentModeStatus?.route_id===id && performance.now()-currentModeAt<750 && currentModeStatus.mode!=='AUTO' && !currentModeStatus.fallback_latched && currentModeStatus.reason!=='FAULT_LATCHED' && Array.isArray(currentModeStatus.auto_blockers) && currentModeStatus.auto_blockers.every(x=>x==='NO_AUTO_OPERATOR_LEASE');}
function requestMapAuto(id){if(!/^[0-9a-f]{32}$/.test(id)||document.hidden)return;pendingMap={id,until:performance.now()+15000};}
setInterval(()=>{if(!pendingMap)return;const p=pendingMap;if(document.hidden||performance.now()>p.until){pendingMap=null;document.getElementById('modeState').textContent='START chưa được phép; xem auto_blockers, chọn START mới.';return;}if(ready()&&routeReady(p.id)){pendingMap=null;selectMode('AUTO',p.id);}},100);
function selectMode(mode,routeId=currentModeStatus?.route_id){
    pendingMap=null;
    if(dc?.readyState!=='open')return;
    release();
    if(mode==='AUTO'&&(!ready()||!routeReady(routeId)))return;
    autoLease=mode==='AUTO';
    dc.send(JSON.stringify({mode:mode,seq:++seq,...(mode==='AUTO'?{route_id:routeId}:{})}));
}
document.getElementById('modeAuto').onclick=()=>{if(confirm('Yêu cầu AUTO thử nghiệm? Chỉ trong khu vực khép kín đã được cho phép.'))selectMode('AUTO');};
document.getElementById('modeManual').onclick=()=>selectMode('MANUAL');
document.getElementById('modeStop').onclick=()=>selectMode('STOP');
const padStop=document.querySelector('[data-dir=STOP]');
for(const b of buttons)b.addEventListener('pointerdown',()=>{pendingMap=null;});
document.getElementById('stop').addEventListener('click',()=>{pendingMap=null;});
padStop.addEventListener('pointerdown',()=>{if(autoLease)selectMode('STOP');});
setInterval(()=>{if(!autoLease)return;if(!ready()){selectMode('STOP');autoLease=false;return;}if(dc.bufferedAmount<4096)dc.send(JSON.stringify({mode:'HEARTBEAT',seq:++seq}));},100);
window.addEventListener('blur',()=>{pendingMap=null;if(autoLease)selectMode('STOP');autoLease=false;});
window.addEventListener('pagehide',()=>{pendingMap=null;autoLease=false;});
// authoritative ROS status is delivered over the already authenticated datachannel.
const oldStop=stop; stop=function(){pendingMap=null;autoLease=false;currentModeStatus=null;currentModeAt=-Infinity;oldStop();};
const oldAttach=attachChannel;
attachChannel=function(p){oldAttach(p);autoLease=false;const c=dc,old=c.onmessage;c.onmessage=e=>{try{const x=JSON.parse(e.data);if(x.mode_status){const d=x.mode_status;currentModeStatus=d;currentModeAt=performance.now();document.getElementById('modeState').textContent=d.mode+' | '+d.reason+' | '+(d.auto_blockers||[]).join(', ');if(d.fallback_latched||d.reason==='AUTO_BLOCKED_REARM_REQUIRED')autoLease=false;return;}}catch(err){}old(e);};};
</script>""")
PAGE = PAGE.replace('VMAX_TOKEN', str(V_LIMIT)).replace('WMAX_TOKEN', str(W_LIMIT)).replace('STAGE_TOKEN', SPEED_STAGE)

GROUND = os.environ.get('GPSROBOT_MANUAL_GROUND') == '1'
LIVE_STAND = os.environ.get('GPSROBOT_MANUAL_STAND_TEST') == '1'
LIVE_GROUND = GROUND and os.environ.get('GPSROBOT_MANUAL_GROUND_LIVE') == '1'
MODE_LABEL = ('GROUND LIVE' if LIVE_GROUND else 'GROUND DRY') if GROUND else ('STAND LIVE' if LIVE_STAND else 'DRY')
if GROUND or LIVE_STAND:
    PAGE = re.sub(r'DRY RUN|DRY', lambda _: MODE_LABEL, PAGE)


class CameraSource(Node):
    def __init__(self):
        super().__init__('gpsrobot_webrtc_server')
        self.latest = None
        self.seq = 0
        self.active_manual = None
        self.manual_pub = self.create_publisher(String, '/gpsrobot/control/manual_speed_request_v1', 10)
        self.guard_sub = self.create_subscription(String, '/gpsrobot/control/manual_guard', self.on_guard, 10)
        self.mode_pub=self.create_publisher(String,'/gpsrobot/control/mode_request_v3',10)
        self.mode_sub=self.create_subscription(String,'/gpsrobot/diagnostics/mode_live',self.on_mode_status,10)
        self.mode_status_at=0.0
        self.subscription = self.create_subscription(CompressedImage, TOPIC, self.on_image, qos_profile_sensor_data)

    def on_mode_status(self,msg):
        p=self.active_manual
        if p is None or p.channel is None or p.channel.readyState!='open' or p.channel.bufferedAmount>=4096 or time.monotonic()-self.mode_status_at<.25:return
        try:
            d=json.loads(msg.data)
            if d.get('fallback_latched') and d.get('mode')=='MANUAL':p.mode_selected='MANUAL'
            p.channel.send(json.dumps({'mode_status':d}));self.mode_status_at=time.monotonic()
        except Exception:pass
    def publish_mode(self,p,mode,route_id=None):
        if self.active_manual is not p or not rclpy.ok():return
        p.mode_seq+=1
        x=String();x.data=json.dumps(dict(session=p.session,seq=p.mode_seq,stamp_ns=time.monotonic_ns(),mode=mode,route_id=route_id));self.mode_pub.publish(x)
    def on_image(self, msg):
        self.seq += 1
        self.latest = (self.seq, time.monotonic(), bytes(msg.data))

    def publish_manual(self, manual, direction, released=False):
        if self.active_manual is not manual or not rclpy.ok():
            return
        manual.ros_seq += 1
        msg = String()
        msg.data = json.dumps({'session': manual.session, 'seq': manual.ros_seq,
                               'press': manual.press, 'dir': direction,
                               'released': released, 'speed': 8 if direction == 'STOP' else manual.speed, 'turn': 40 if direction == 'STOP' else manual.turn, 'stamp_ns': time.monotonic_ns()})
        self.manual_pub.publish(msg)

    def on_guard(self, msg):
        try:
            data = json.loads(msg.data)
            manual = self.active_manual
            if (manual is not None and data['session'] == manual.session
                    and data['press'] == manual.press):
                manual.stop('mode manager guard')
        except (ValueError, KeyError, TypeError):
            return


def decode_jpeg(data):
    image = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise MediaStreamError
    return VideoFrame.from_ndarray(image, format='bgr24')


class RosVideoTrack(VideoStreamTrack):
    def __init__(self, source):
        super().__init__()
        self.source = source
        self.last_seq = -1
        self.start = None
        self.last_pts = -1
        self.next_send = 0.0

    async def recv(self):
        await asyncio.sleep(max(0, self.next_send - time.monotonic()))
        deadline = time.monotonic() + 2.0
        while self.readyState == 'live':
            now = time.monotonic()
            latest = self.source.latest
            if latest and latest[0] != self.last_seq and now-latest[1] < 0.8:
                seq, stamp, data = latest
                frame = await asyncio.to_thread(decode_jpeg, data)
                self.last_seq = seq
                if time.monotonic()-stamp >= 0.8:
                    continue
                if self.start is None:
                    self.start = stamp
                pts = max(self.last_pts+1, int((stamp-self.start)*90000))
                frame.pts = pts
                frame.time_base = Fraction(1, 90000)
                self.last_pts = pts
                self.next_send = time.monotonic()+0.04
                return frame
            if now >= deadline:
                LOG.warning('Camera frame timeout - ending video track')
                raise MediaStreamError
            await asyncio.sleep(0.01)
        raise MediaStreamError


def tailnet_answer(sdp, ip):
    lines = sdp.splitlines()
    candidates = [line for line in lines if line.startswith('a=candidate:')]
    matching = [line for line in candidates if len(line.split()) >= 8 and line.split()[4] == ip]
    if not matching:
        raise RuntimeError('ICE has no Tailscale candidate')
    return '\r\n'.join(line for line in lines if not line.startswith('a=candidate:') or line in matching)+'\r\n'


class DryManual:
    SPEEDS = {'FORWARD': (1,0), 'BACK': (-1,0), 'LEFT': (0,1), 'RIGHT': (0,-1), 'STOP': (0,0)}
    def __init__(self, source):
        self.source = source
        self.seq = -1
        self.dir = 'STOP'
        self.timer = None
        self.channel = None
        self.needs_stop = True
        self.press = 0
        self.blocked_press = 0
        self.session = secrets.token_hex(16)
        self.ros_seq = 0
        self.mode_seq=0;self.mode_selected="STOP"
        self.speed = 8
        self.turn = 40
        source.active_manual = self

    def wheels(self, direction):
        v,w = self.SPEEDS[direction]
        v,w = v*self.speed/100, w*self.turn/100
        return v-0.389*w/2, v+0.389*w/2

    def set_dir(self, direction, reason='command'):
        if self.dir != direction:
            self.dir = direction
            l,r = self.wheels(direction)
            LOG.info(('MANUAL ' + MODE_LABEL) + ' | %s | L=%+.3f R=%+.3f m/s | %s',direction,l,r,reason)

    def stop(self, reason='watchdog'):
        self.needs_stop = True
        self.blocked_press = max(self.blocked_press, self.press)
        self.source.publish_manual(self, 'STOP')
        if self.timer is not None:
            self.timer.cancel()
            self.timer = None
        self.set_dir('STOP',reason)

    def on_message(self, message):
        if not isinstance(message,str) or len(message)>128:
            return
        try: x=json.loads(message)
        except ValueError:return
        if isinstance(x,dict) and 'mode' in x:
            seq=x.get('seq');mode=x.get('mode')
            if type(seq) is not int or seq<=self.seq or seq>2**53-1 or mode not in ('AUTO','MANUAL','STOP','HEARTBEAT'):return
            self.seq=seq
            if mode=='HEARTBEAT':
                if self.mode_selected=='AUTO':self.source.publish_mode(self,mode)
            else:
                rid=x.get('route_id')
                if mode=='AUTO' and (not isinstance(rid,str) or not re.fullmatch(r'[0-9a-f]{32}',rid)):return
                self.stop('mode selected');self.mode_selected=mode;self.source.publish_mode(self,mode,rid)
            return
        try:
            data=json.loads(message)
            seq, direction, press=data['seq'],data['dir'],data['press']
            speed,turn=data['speed'],data['turn']
            if type(speed) is not int or not 8 <= speed <= V_LIMIT or type(turn) is not int or not 20 <= turn <= W_LIMIT:
                self.stop('invalid speed')
                return
            if type(press) is not int or not 0 <= press <= 2**53-1 or press < self.press:
                return
            if type(seq) is not int or seq<=self.seq or seq>2**53-1 or not isinstance(direction,str) or direction not in self.SPEEDS:
                return
        except (ValueError,KeyError,TypeError):
            return
        self.seq=seq
        if direction != 'STOP' and press == self.press and (speed != self.speed or turn != self.turn):
            self.stop('speed changed during press')
            return
        if direction != 'STOP' and press > self.press:
            self.speed, self.turn = speed, turn
        self.press=press
        if self.mode_selected=='AUTO' and direction!='STOP':
            self.stop('AUTO selected');direction='STOP'
        requested_stop = direction == 'STOP'
        latest=self.source.latest
        if direction=='STOP':
            self.needs_stop = False
            self.blocked_press = max(self.blocked_press, press)
        elif latest is None or time.monotonic()-latest[1]>=0.5:
            self.stop('camera stale')
            direction='STOP'
        elif self.needs_stop or press <= self.blocked_press:
            LOG.debug('Motion rejected: waiting for STOP')
            direction='STOP'
        self.stop_timer()
        self.set_dir(direction)
        if direction!='STOP':
            self.timer=asyncio.get_running_loop().call_later(0.5,self.stop)
        l,r=self.wheels(self.dir)
        self.source.publish_manual(self, self.dir, released=requested_stop)
        if self.channel is not None and self.channel.readyState=='open' and self.channel.bufferedAmount<4096:
            self.channel.send(json.dumps({'dry':True,'seq':seq,'dir':self.dir,'l':l,'r':r}))

    def stop_timer(self):
        if self.timer is not None:
            self.timer.cancel()
            self.timer=None

    def attach(self, channel):
        if channel.label!='manual-dry' or self.channel is not None:
            channel.close()
            return
        self.channel=channel
        channel.on('message',self.on_message)
        channel.on('close',self.close_mode)

    def close_mode(self):
        self.stop('channel closed')
        if self.mode_selected=='AUTO':self.source.publish_mode(self,'STOP')
        self.mode_selected='STOP'


async def main():
    ip = subprocess.check_output(['tailscale','ip','-4'], text=True).strip().splitlines()[0]
    rclpy.init()
    source = CameraSource()
    peers = set()
    lock = asyncio.Lock()
    runner = None

    async def spin_ros():
        while rclpy.ok():
            rclpy.spin_once(source, timeout_sec=0)
            await asyncio.sleep(0.005)

    async def page(request):
        if request.remote != '100.69.27.41':
            raise web.HTTPForbidden(text='Only configured Android device allowed')
        return web.Response(text=PAGE, content_type='text/html', headers={'Cache-Control':'no-store'})

    async def offer(request):
        if request.remote != '100.69.27.41':
            raise web.HTTPForbidden(text='Only configured Android device allowed')
        data = await request.json()
        if data.get('type') != 'offer' or not isinstance(data.get('sdp'), str):
            raise web.HTTPBadRequest(text='Invalid offer')
        async with lock:
            for previous in tuple(peers):
                await previous.close()
                peers.discard(previous)
            pc = RTCPeerConnection(RTCConfiguration(iceServers=[]))
            peers.add(pc)
            dry = DryManual(source)
            pc.on("datachannel", dry.attach)
            @pc.on('connectionstatechange')
            async def connection_state():
                LOG.info('WebRTC state: %s', pc.connectionState)
                if pc.connectionState != 'connected':
                    dry.close_mode()
                if pc.connectionState in ('failed','closed'):
                    if pc.connectionState != 'closed':
                        await pc.close()
                    peers.discard(pc)
            try:
                await asyncio.wait_for(pc.setRemoteDescription(RTCSessionDescription(sdp=data['sdp'],type='offer')),15)
                pc.addTrack(RosVideoTrack(source))
                await asyncio.wait_for(pc.setLocalDescription(await pc.createAnswer()),15)
                sdp = tailnet_answer(pc.localDescription.sdp,ip)
                return web.json_response({'sdp':sdp,'type':pc.localDescription.type})
            except Exception as exc:
                LOG.exception('WebRTC setup failed')
                await pc.close()
                peers.discard(pc)
                raise web.HTTPBadRequest(text=str(exc))

    app=web.Application(client_max_size=128*1024)
    app.router.add_get('/'+TOKEN,page)
    app.router.add_post('/'+TOKEN+'/offer',offer)
    task=asyncio.create_task(spin_ros())
    try:
        runner=web.AppRunner(app,access_log=None)
        await runner.setup()
        await web.TCPSite(runner,ip,PORT).start()
        print(f'\n===== GPSROBOT WEBRTC READY =====\nhttp://{ip}:{PORT}/{TOKEN}\n' + ('MANUAL GROUND LIVE - supervised closed area only' if LIVE_GROUND else 'MANUAL GROUND DRY - motors locked' if GROUND else 'MANUAL STAND LIVE - wheels off ground only' if LIVE_STAND else 'MANUAL DRY - motors locked'),flush=True)
        await task
    finally:
        task.cancel()
        await asyncio.gather(task,return_exceptions=True)
        for pc in tuple(peers):
            await pc.close()
        if runner:
            await runner.cleanup()
        source.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__=='__main__':
    logging.basicConfig(level=logging.INFO,format='%(levelname)s %(message)s')
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
