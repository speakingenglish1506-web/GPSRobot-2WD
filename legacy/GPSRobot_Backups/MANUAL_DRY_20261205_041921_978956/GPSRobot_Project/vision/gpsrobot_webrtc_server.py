#!/usr/bin/env python3
"""Receive-only WebRTC test for GPSRobot; no motor or Firebase commands."""
import asyncio
import logging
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

PAGE = '''<!doctype html><html><meta name="viewport" content="width=device-width,initial-scale=1"><title>GPSRobot WebRTC</title><style>body{background:#151515;color:white;font:16px sans-serif;margin:16px}video{width:100%;max-width:720px;background:black}button{padding:12px;margin:8px}</style><h2>GPSRobot - Live Camera</h2><video id="video" autoplay playsinline muted></video><p id="status">Ready - video only</p><button id="start">START VIDEO</button><button id="stop">STOP VIDEO</button><p id="stats"></p><script>
let pc=null, ticker=null, generation=0;
const v=document.getElementById('video'), status=document.getElementById('status'), stats=document.getElementById('stats');
function stop(){generation++;if(ticker)clearInterval(ticker);ticker=null;if(pc)pc.close();pc=null;v.srcObject=null;stats.textContent='';status.textContent='Stopped';}
function gather(p){return new Promise((resolve,reject)=>{if(p.iceGatheringState==='complete')return resolve();const done=()=>{if(p.iceGatheringState==='complete'){clearTimeout(t);p.removeEventListener('icegatheringstatechange',done);resolve();}};const t=setTimeout(()=>{p.removeEventListener('icegatheringstatechange',done);reject(new Error('ICE gathering timeout'));},10000);p.addEventListener('icegatheringstatechange',done);done();});}
async function start(){stop();const g=generation;try{const p=new RTCPeerConnection({iceServers:[]});pc=p;status.textContent='Connecting...';p.addTransceiver('video',{direction:'recvonly'});p.ontrack=e=>{if(pc===p){v.srcObject=new MediaStream([e.track]);v.play().catch(()=>{});}};p.onconnectionstatechange=()=>{if(pc===p)status.textContent='WebRTC: '+p.connectionState;};await p.setLocalDescription(await p.createOffer());await gather(p);if(g!==generation)return;const resp=await fetch(location.pathname+'/offer',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(p.localDescription)});if(!resp.ok)throw new Error('HTTP '+resp.status+' '+await resp.text());const answer=await resp.json();if(g!==generation)return;await p.setRemoteDescription(answer);let previous=0, last=performance.now();ticker=setInterval(async()=>{if(pc!==p)return;try{const report=await p.getStats();for(const r of report.values()){if(r.type==='inbound-rtp'&&(r.kind==='video'||r.mediaType==='video')){const now=performance.now();const fps=((r.framesDecoded||0)-previous)*1000/Math.max(1,now-last);stats.textContent='Received FPS: '+fps.toFixed(1)+' | frames: '+(r.framesDecoded||0);previous=r.framesDecoded||0;last=now;}}}catch(e){}},1000);}catch(e){if(g===generation){stop();status.textContent='ERROR: '+e.message;}}}
document.getElementById('start').onclick=start;document.getElementById('stop').onclick=stop;window.addEventListener('pagehide',stop);document.addEventListener('visibilitychange',()=>{if(document.hidden)stop();});
</script></html>'''

class CameraSource(Node):
    def __init__(self):
        super().__init__('gpsrobot_webrtc_server')
        self.latest = None
        self.seq = 0
        self.subscription = self.create_subscription(CompressedImage, TOPIC, self.on_image, qos_profile_sensor_data)

    def on_image(self, msg):
        self.seq += 1
        self.latest = (self.seq, time.monotonic(), bytes(msg.data))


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
            @pc.on('connectionstatechange')
            async def connection_state():
                LOG.info('WebRTC state: %s', pc.connectionState)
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
        print(f'\n===== GPSROBOT WEBRTC READY =====\nhttp://{ip}:{PORT}/{TOKEN}\nVideo only - open on Android 5G\n',flush=True)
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
