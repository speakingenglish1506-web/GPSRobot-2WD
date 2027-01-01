#!/usr/bin/env python3
"""Install the isolated manual ground profile, with version checks and backups."""
from pathlib import Path
from datetime import datetime
import hashlib
import shutil
import subprocess
import os
import sys

EXPECTED = {'GPSRobot_ESP32/ros2_bridge/gpsrobot_serial_bridge.py': '74f02e46debcc625e13a212b6f964defe4387c0e898b9778154eb7a88cc42438',
 'GPSRobot_Project/launch/gpsrobot.sh': '98e3a540df484c654b60d939584940394487c3604bfeccb5ec6ef243162bb36f',
 'GPSRobot_Project/launch/gpsrobot_real_all.launch.py': 'a194a1feb591717f427eff3d2efc0bd58fd4f4cce7a4e65d5eaa8dde5d189523',
 'GPSRobot_Project/vision/gpsrobot_manual_mode_manager.py': 'fb451ca787d85daf0658bf5b0ee96d52048b1cfa4b92e7d2639ee08d24dd9721',
 'GPSRobot_Project/vision/gpsrobot_webrtc_server.py': '652c72252eaa4ed0e5edc7c282d7f7741ee2f45c1fac28d3ed61fe925cab3270'}
UPDATED = {'GPSRobot_Project/vision/gpsrobot_manual_mode_manager.py': '#!/usr/bin/env python3\n'
                                                            '"""DRY-only manual gate with session, sequence and press identity."""\n'
                                                            'import json\n'
                                                            'import os\n'
                                                            'import re\n'
                                                            'import time\n'
                                                            'import rclpy\n'
                                                            'from rclpy.node import Node\n'
                                                            'from geometry_msgs.msg import TwistStamped\n'
                                                            'from std_msgs.msg import String\n'
                                                            '\n'
                                                            'class ManualGate:\n'
                                                            "    SPEEDS = {'STOP': (0.0, 0.0), 'FORWARD': (0.08, 0.0),\n"
                                                            "              'BACK': (-0.08, 0.0), 'LEFT': (0.0, 0.2), 'RIGHT': (0.0, "
                                                            '-0.2)}\n'
                                                            '    def __init__(self):\n'
                                                            '        self.command = (0.0, 0.0)\n'
                                                            '        self.received = None\n'
                                                            '        self.session = None\n'
                                                            '        self.retired = set()\n'
                                                            '        self.seq = -1\n'
                                                            '        self.press = 0\n'
                                                            '        self.blocked_press = 0\n'
                                                            '        self.needs_release = True\n'
                                                            '        self.locked = False\n'
                                                            '        self.event = None\n'
                                                            '        self.speed = 8\n'
                                                            '\n'
                                                            '    def stop(self, lock=False, reason=None):\n'
                                                            '        self.command = (0.0, 0.0)\n'
                                                            '        self.received = None\n'
                                                            '        self.blocked_press = max(self.blocked_press, self.press)\n'
                                                            '        self.needs_release = True\n'
                                                            '        self.locked = self.locked or lock\n'
                                                            '        if reason and self.session is not None:\n'
                                                            "            self.event = {'session': self.session, 'press': self.press, "
                                                            "'reason': reason}\n"
                                                            '\n'
                                                            '    def expire(self, now):\n'
                                                            '        if self.received is not None and now - self.received >= 250_000_000:\n'
                                                            "            self.stop(reason='request watchdog')\n"
                                                            '\n'
                                                            '    def accept(self, data, now):\n'
                                                            '        self.expire(now)\n'
                                                            '        if self.locked:\n'
                                                            '            return\n'
                                                            '        try:\n'
                                                            "            session, seq, press = data['session'], data['seq'], "
                                                            "data['press']\n"
                                                            "            direction, released, stamp = data['dir'], data['released'], "
                                                            "data['stamp_ns']\n"
                                                            "            speed = data.get('speed', 8)\n"
                                                            '            valid = (isinstance(session, str) and '
                                                            "re.fullmatch(r'[0-9a-f]{32}', session)\n"
                                                            '                     and type(seq) is int and 1 <= seq <= 2**53-1\n'
                                                            '                     and type(press) is int and 0 <= press <= 2**53-1\n'
                                                            '                     and isinstance(direction, str) and direction in '
                                                            'self.SPEEDS\n'
                                                            '                     and type(speed) is int and 3 <= speed <= 8\n'
                                                            '                     and type(released) is bool and (not released or '
                                                            "direction == 'STOP')\n"
                                                            '                     and type(stamp) is int and stamp >= 0)\n'
                                                            '        except (KeyError, TypeError):\n'
                                                            '            valid = False\n'
                                                            '        if not valid:\n'
                                                            "            self.stop(True, 'invalid request')\n"
                                                            '            return\n'
                                                            '        if session in self.retired:\n'
                                                            '            return\n'
                                                            '        fresh = 0 <= now-stamp <= 200_000_000\n'
                                                            '        if session != self.session:\n'
                                                            '            # No new peer may start by sending a movement command.\n'
                                                            "            if direction != 'STOP' or not fresh:\n"
                                                            "                self.stop(reason='unexpected session')\n"
                                                            '                return\n'
                                                            '            if self.session is not None:\n'
                                                            '                self.retired.add(self.session)\n'
                                                            '            self.stop()\n'
                                                            '            self.session, self.seq, self.press, self.blocked_press = session, '
                                                            '-1, 0, 0\n'
                                                            '        if seq <= self.seq or press < self.press:\n'
                                                            '            return\n'
                                                            '        previous_press = self.press\n'
                                                            '        self.seq, self.press = seq, press\n'
                                                            "        if direction == 'STOP':\n"
                                                            '            self.stop()\n'
                                                            '            if released and fresh:\n'
                                                            '                self.needs_release = False\n'
                                                            '            return\n'
                                                            '        if not fresh:\n'
                                                            "            self.stop(reason='stale request')\n"
                                                            '            return\n'
                                                            '        if self.needs_release or press <= self.blocked_press:\n'
                                                            "            self.stop(reason='rearm required')\n"
                                                            '            return\n'
                                                            '        if press == previous_press and speed != self.speed:\n'
                                                            "            self.stop(reason='speed changed during press')\n"
                                                            '            return\n'
                                                            '        self.speed = speed\n'
                                                            '        v,w = self.SPEEDS[direction]\n'
                                                            '        self.command = (round(v*speed/8, 4), round(w*speed/8, 4))\n'
                                                            '        self.received = now\n'
                                                            '\n'
                                                            '    def output(self, now):\n'
                                                            '        self.expire(now)\n'
                                                            '        return (0.0, 0.0) if self.locked else self.command\n'
                                                            '\n'
                                                            'class ManualManager(Node):\n'
                                                            '    def __init__(self):\n'
                                                            "        super().__init__('gpsrobot_manual_mode_manager')\n"
                                                            '        self.gate = ManualGate()\n'
                                                            '        self.last = None\n'
                                                            "        self.ground = os.environ.get('GPSROBOT_MANUAL_GROUND') == '1'\n"
                                                            "        self.live = (os.environ.get('GPSROBOT_MANUAL_GROUND_LIVE') == '1' if "
                                                            "self.ground else os.environ.get('GPSROBOT_MANUAL_STAND_TEST') == '1')\n"
                                                            "        self.label = ('MODE MANUAL GROUND LIVE' if self.live else 'MODE "
                                                            "MANUAL GROUND DRY') if self.ground else ('MODE MANUAL STAND LIVE' if "
                                                            "self.live else 'MODE MANUAL DRY')\n"
                                                            '        self.pub = self.create_publisher(TwistStamped, '
                                                            "'/gpsrobot/control/manual_stand_cmd' if self.live else "
                                                            "'/gpsrobot/real/cmd_vel', 1)\n"
                                                            '        self.guard = self.create_publisher(String, '
                                                            "'/gpsrobot/control/manual_guard', 10)\n"
                                                            '        self.create_subscription(String, '
                                                            "'/gpsrobot/control/manual_request_v2', self.on_manual, 10)\n"
                                                            "        self.create_subscription(String, '/gpsrobot/control/stop_request', "
                                                            'self.on_stop, 10)\n'
                                                            '        self.create_timer(0.05, self.tick)\n'
                                                            "        self.get_logger().warning(self.label + ' | press guard v2 | AUTO "
                                                            "isolated')\n"
                                                            '    def on_manual(self,msg):\n'
                                                            '        try:\n'
                                                            '            data = json.loads(msg.data) if len(msg.data) <= 512 else None\n'
                                                            '        except (ValueError, TypeError):\n'
                                                            '            data = None\n'
                                                            '        self.gate.accept(data, time.monotonic_ns())\n'
                                                            '        self.tick()\n'
                                                            '    def on_stop(self,msg):\n'
                                                            "        self.gate.stop(True, 'global stop')\n"
                                                            "        self.get_logger().warning('GLOBAL STOP latched; restart dry launch to "
                                                            "re-enable')\n"
                                                            '        self.tick()\n'
                                                            '    def tick(self):\n'
                                                            '        v,w=self.gate.output(time.monotonic_ns())\n'
                                                            '        msg=TwistStamped()\n'
                                                            '        msg.header.stamp=self.get_clock().now().to_msg()\n'
                                                            "        msg.header.frame_id='base_link'\n"
                                                            '        msg.twist.linear.x=v\n'
                                                            '        msg.twist.angular.z=w\n'
                                                            '        self.pub.publish(msg)\n'
                                                            '        if self.gate.event is not None:\n'
                                                            '            event=self.gate.event\n'
                                                            '            self.gate.event=None\n'
                                                            '            feedback=String()\n'
                                                            '            feedback.data=json.dumps(event)\n'
                                                            '            self.guard.publish(feedback)\n'
                                                            "            self.get_logger().warning('MANUAL GUARD STOP | "
                                                            "'+event['reason']+' | release and new press required')\n"
                                                            '        if self.last != (v,w):\n'
                                                            '            self.last=(v,w)\n'
                                                            "            self.get_logger().info(f'{self.label} | v={v:+.3f} w={w:+.3f}')\n"
                                                            '\n'
                                                            'def main():\n'
                                                            '    rclpy.init()\n'
                                                            '    node=ManualManager()\n'
                                                            '    try:\n'
                                                            '        rclpy.spin(node)\n'
                                                            '    except KeyboardInterrupt:\n'
                                                            '        pass\n'
                                                            '    finally:\n'
                                                            '        if rclpy.ok():\n'
                                                            '            node.gate.stop(True)\n'
                                                            '            node.tick()\n'
                                                            '        node.destroy_node()\n'
                                                            '        if rclpy.ok(): rclpy.shutdown()\n'
                                                            '\n'
                                                            "if __name__ == '__main__': main()\n",
 'GPSRobot_Project/vision/gpsrobot_webrtc_server.py': '#!/usr/bin/env python3\n'
                                                      '"""WebRTC video and manual command dry-run. No motion outputs."""\n'
                                                      'import asyncio\n'
                                                      'import logging\n'
                                                      'import json\n'
                                                      'import secrets\n'
                                                      'import os\n'
                                                      'import re\n'
                                                      'import stat\n'
                                                      'from pathlib import Path\n'
                                                      'import subprocess\n'
                                                      'import time\n'
                                                      'from fractions import Fraction\n'
                                                      '\n'
                                                      'import cv2\n'
                                                      'import numpy as np\n'
                                                      'import rclpy\n'
                                                      'from rclpy.node import Node\n'
                                                      'from rclpy.qos import qos_profile_sensor_data\n'
                                                      'from sensor_msgs.msg import CompressedImage\n'
                                                      'from std_msgs.msg import String\n'
                                                      'from aiohttp import web\n'
                                                      'from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription, '
                                                      'VideoStreamTrack\n'
                                                      'from aiortc.mediastreams import MediaStreamError\n'
                                                      'from av import VideoFrame\n'
                                                      '\n'
                                                      'PORT = 8765\n'
                                                      "TOPIC = '/gpsrobot/camera/image_raw/compressed'\n"
                                                      'def load_token():\n'
                                                      "    directory = Path.home() / '.config' / 'gpsrobot'\n"
                                                      '    directory.mkdir(mode=0o700, parents=True, exist_ok=True)\n'
                                                      "    path = directory / 'webrtc_token'\n"
                                                      '    try:\n'
                                                      '        fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, '
                                                      '0o600)\n'
                                                      '    except FileExistsError:\n'
                                                      '        pass\n'
                                                      '    else:\n'
                                                      "        with os.fdopen(fd, 'w', encoding='ascii') as file:\n"
                                                      "            file.write(secrets.token_urlsafe(24) + '\\n')\n"
                                                      '    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW)\n'
                                                      "    with os.fdopen(fd, 'r', encoding='ascii') as file:\n"
                                                      '        info = os.fstat(file.fileno())\n'
                                                      '        if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or '
                                                      'info.st_mode & 0o077:\n'
                                                      "            raise RuntimeError('Unsafe token file permissions; require owner and "
                                                      "mode 600')\n"
                                                      '        token = file.read(128).strip()\n'
                                                      "    if not re.fullmatch(r'[A-Za-z0-9_-]{32}', token):\n"
                                                      "        raise RuntimeError('Invalid WebRTC token file')\n"
                                                      '    return token\n'
                                                      '\n'
                                                      'TOKEN = load_token()\n'
                                                      "LOG = logging.getLogger('gpsrobot_webrtc')\n"
                                                      '\n'
                                                      'PAGE = \'<!doctype html><html><meta name="viewport" '
                                                      'content="width=device-width,initial-scale=1"><title>GPSRobot '
                                                      'WebRTC</title><style>\\n*{box-sizing:border-box}\\nhtml{margin:0;background:#151515;color:white;-webkit-text-size-adjust:100%}\\nbody{margin:0;padding:6px;font:13px '
                                                      'sans-serif;background:#151515;color:white;overflow-wrap:anywhere}\\nh2,p{margin:0}\\nheader{display:flex;flex-wrap:wrap;align-items:baseline;gap:3px '
                                                      '8px;margin-bottom:6px;line-height:16px}\\nh2{font-size:13px;line-height:17px}\\n#status,#stats{font-size:11px;line-height:15px}\\n#stats:empty{display:none}\\n#videoBox{position:relative;width:100%;height:0;padding-bottom:75%;background:#000;border-radius:5px;overflow:hidden;margin:0 '
                                                      'auto '
                                                      '6px}\\nvideo{position:absolute;top:0;left:0;display:block;width:100%;height:100%;object-fit:contain;background:black}\\n#toolbar{display:flex;gap:6px;margin:0 '
                                                      'auto 6px}\\nbutton{font:inherit;min-width:0;cursor:pointer}\\n#toolbar '
                                                      'button{flex:1;padding:4px;min-height:32px;font-size:12px}\\n#pad{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));grid-template-rows:repeat(3,48px);gap:5px;width:100%;max-width:520px;margin:0 '
                                                      'auto 6px}\\n#pad '
                                                      'button{touch-action:none;user-select:none;-webkit-user-select:none;font-weight:bold;font-size:14px;margin:0;padding:2px;border:1px '
                                                      'solid #777;border-radius:7px;background:#343434;color:white}\\n#pad '
                                                      'button[data-dir=STOP]{background:#b91c1c;color:white}\\n#pad '
                                                      'button:disabled{opacity:.45}\\n#manual{font-size:12px;line-height:16px;min-height:32px;margin:0 '
                                                      'auto 6px}\\n#speedBox{width:100%;max-width:520px;margin:0 auto 6px;padding:7px '
                                                      '9px;background:#222;border:1px solid '
                                                      '#555;border-radius:7px}\\n#speedRow{display:flex;justify-content:space-between;font-size:13px;line-height:18px}\\n#speedSlider{width:100%;margin:5px '
                                                      '0 '
                                                      '0;accent-color:#4ade80;touch-action:pan-x}\\n#speedSlider:disabled{opacity:.55}\\n@media '
                                                      '(min-width:600px) and (orientation:landscape){\\n '
                                                      '#videoBox{float:left;width:58%;padding-bottom:43.5%;margin:0 0 6px}\\n '
                                                      '#toolbar,#pad,#manual,#speedBox{width:40%;margin-left:60%;margin-right:0}\\n '
                                                      '#pad{grid-template-rows:repeat(3,44px)}\\n '
                                                      'body::after{content:"";display:block;clear:both}\\n}\\n</style><body><header><h2>MANUAL '
                                                      '· DRY</h2><p id="status">Ready - MANUAL DRY RUN</p><p id="stats"></p></header><div '
                                                      'id="videoBox"><video id="video" autoplay playsinline muted></video></div><div '
                                                      'id="toolbar"><button id="start">START VIDEO</button><button id="stop">STOP '
                                                      'VIDEO</button></div><div id="pad"><span></span><button data-dir="FORWARD">↑ '
                                                      'TIẾN</button><span></span><button data-dir="LEFT">← TRÁI</button><button '
                                                      'data-dir="STOP">STOP</button><button data-dir="RIGHT">PHẢI '
                                                      '→</button><span></span><button data-dir="BACK">↓ '
                                                      'LÙI</button><span></span></div><div id="speedBox"><div id="speedRow"><label '
                                                      'for="speedSlider">TỐC ĐỘ</label><strong id="speedValue">0.08 '
                                                      'm/s</strong></div><input id="speedSlider" type="range" min="3" max="8" step="1" '
                                                      'value="8" aria-label="Tốc độ tiến lùi"></div><p id="manual">Chờ video và kết nối '
                                                      'lệnh</p><script>\\nlet pc=null, ticker=null, generation=0, dc=null, seq=0, '
                                                      'held=null, lastFrame=-Infinity, lastAck=-Infinity, sentAt=new Map(), lastAckSeq=-1, '
                                                      "pressCounter=0;\\nconst v=document.getElementById(\\'video\\'), "
                                                      "status=document.getElementById(\\'status\\'), "
                                                      "stats=document.getElementById(\\'stats\\');\\nconst "
                                                      "manual=document.getElementById(\\'manual\\'), "
                                                      "buttons=[...document.querySelectorAll(\\'[data-dir]\\')];\\nconst "
                                                      "speedSlider=document.getElementById(\\'speedSlider\\'), "
                                                      "speedValue=document.getElementById(\\'speedValue\\');\\nfunction "
                                                      "showSpeed(){speedValue.textContent=(Number(speedSlider.value)/100).toFixed(2)+\\' "
                                                      "m/s\\';}\\nspeedSlider.oninput=()=>{if(held!==null){speedSlider.value=String(held.speed); "
                                                      "}showSpeed();};\\nfunction ready(){return dc?.readyState===\\'open\\' && "
                                                      "pc?.connectionState===\\'connected\\' && !document.hidden && "
                                                      'performance.now()-lastFrame<500 && performance.now()-lastAck<1000;}\\nfunction '
                                                      "send(dir){if(dc?.readyState!==\\'open\\'||dc.bufferedAmount>4096)return;const "
                                                      'id=++seq;sentAt.set(id,{time:performance.now(),dir});while(sentAt.size>64)sentAt.delete(sentAt.keys().next().value);try{dc.send(JSON.stringify({seq:id,dir,press:held?.press '
                                                      "?? pressCounter,speed:dir===\\'STOP\\'?8:(held?.speed ?? "
                                                      '8)}));}catch(e){}}\\nfunction '
                                                      "release(){held=null;speedSlider.disabled=false;send(\\'STOP\\');}\\nfunction "
                                                      'attachChannel(p){const '
                                                      "c=p.createDataChannel(\\'manual-dry\\',{ordered:false,maxRetransmits:0});dc=c;seq=0;pressCounter=0;lastAckSeq=-1;lastAck=-Infinity;sentAt.clear();c.onopen=()=>{if(dc===c)send(\\'STOP\\');};c.onclose=()=>{if(dc===c){held=null;speedSlider.disabled=false;manual.textContent=\\'Mất "
                                                      "kênh lệnh\\';}};c.onmessage=e=>{if(dc!==c)return;try{const "
                                                      'm=JSON.parse(e.data);if(m.dry!==true||!Number.isInteger(m.seq)||m.seq<=lastAckSeq)return;lastAckSeq=m.seq;lastAck=performance.now();const '
                                                      "t=sentAt.get(m.seq);if(t&&t.dir!==\\'STOP\\'&&m.dir===\\'STOP\\'&&held!==null){release();}manual.textContent=m.dir+\\' "
                                                      "| L=\\'+Number(m.l).toFixed(3)+\\' R=\\'+Number(m.r).toFixed(3)+\\' m/s | RTT "
                                                      "\\'+(t===undefined?\\'?\\':Math.round(lastAck-t.time))+\\' ms | "
                                                      "DRY\\';}catch(e){}};}\\nif(typeof "
                                                      "v.requestVideoFrameCallback===\\'function\\'){const "
                                                      'mark=()=>{lastFrame=performance.now();v.requestVideoFrameCallback(mark);};v.requestVideoFrameCallback(mark);}\\nfor(const '
                                                      'b of '
                                                      "buttons){b.disabled=b.dataset.dir!==\\'STOP\\';b.onpointerdown=e=>{e.preventDefault();if(b.dataset.dir===\\'STOP\\'){release();return;}if(!ready()||held!==null)return;b.setPointerCapture(e.pointerId);held={dir:b.dataset.dir,id:e.pointerId,press:++pressCounter,speed:Number(speedSlider.value)};speedSlider.disabled=true;send(held.dir);};for(const "
                                                      'name of '
                                                      "[\\'pointerup\\',\\'pointercancel\\',\\'lostpointercapture\\'])b.addEventListener(name,e=>{if(held?.id===e.pointerId)release();});b.oncontextmenu=e=>e.preventDefault();}\\nwindow.addEventListener(\\'blur\\',release);document.addEventListener(\\'visibilitychange\\',()=>{if(document.hidden)release();});\\nsetInterval(()=>{const "
                                                      'ok=ready();for(const b of '
                                                      "buttons)b.disabled=b.dataset.dir!==\\'STOP\\'&&!ok;if(!ok&&held!==null)release();if(dc?.readyState===\\'open\\')send(ok&&held?held.dir:\\'STOP\\');},100);\\nfunction "
                                                      "stop(){release();dc=null;lastFrame=-Infinity;lastAck=-Infinity;manual.textContent=\\'Đã "
                                                      'dừng '
                                                      "DRY\\';generation++;if(ticker)clearInterval(ticker);ticker=null;if(pc)pc.close();pc=null;v.srcObject=null;stats.textContent=\\'\\';status.textContent=\\'Stopped\\';}\\nfunction "
                                                      'gather(p){return new '
                                                      "Promise((resolve,reject)=>{if(p.iceGatheringState===\\'complete\\')return "
                                                      'resolve();const '
                                                      "done=()=>{if(p.iceGatheringState===\\'complete\\'){clearTimeout(t);p.removeEventListener(\\'icegatheringstatechange\\',done);resolve();}};const "
                                                      "t=setTimeout(()=>{p.removeEventListener(\\'icegatheringstatechange\\',done);reject(new "
                                                      "Error(\\'ICE gathering "
                                                      "timeout\\'));},10000);p.addEventListener(\\'icegatheringstatechange\\',done);done();});}\\nasync "
                                                      'function start(){stop();const g=generation;try{const p=new '
                                                      "RTCPeerConnection({iceServers:[]});pc=p;status.textContent=\\'Connecting...\\';p.addTransceiver(\\'video\\',{direction:\\'recvonly\\'});attachChannel(p);p.ontrack=e=>{if(pc===p){v.srcObject=new "
                                                      "MediaStream([e.track]);v.play().catch(()=>{});}};p.onconnectionstatechange=()=>{if(pc===p)status.textContent=\\'WebRTC: "
                                                      "\\'+p.connectionState;};await p.setLocalDescription(await p.createOffer());await "
                                                      'gather(p);if(g!==generation)return;const resp=await '
                                                      "fetch(location.pathname+\\'/offer\\',{method:\\'POST\\',headers:{\\'Content-Type\\':\\'application/json\\'},body:JSON.stringify(p.localDescription)});if(!resp.ok)throw "
                                                      "new Error(\\'HTTP \\'+resp.status+\\' \\'+await resp.text());const answer=await "
                                                      'resp.json();if(g!==generation)return;await p.setRemoteDescription(answer);let '
                                                      'previous=0, '
                                                      'last=performance.now();ticker=setInterval(async()=>{if(pc!==p)return;try{const '
                                                      'report=await p.getStats();for(const r of '
                                                      "report.values()){if(r.type===\\'inbound-rtp\\'&&(r.kind===\\'video\\'||r.mediaType===\\'video\\')){const "
                                                      'now=performance.now();const '
                                                      "fps=((r.framesDecoded||0)-previous)*1000/Math.max(1,now-last);stats.textContent=\\'Received "
                                                      "FPS: \\'+fps.toFixed(1)+\\' | frames: "
                                                      "\\'+(r.framesDecoded||0);previous=r.framesDecoded||0;last=now;}}}catch(e){}},1000);}catch(e){if(g===generation){stop();status.textContent=\\'ERROR: "
                                                      "\\'+e.message;}}}\\ndocument.getElementById(\\'start\\').onclick=start;document.getElementById(\\'stop\\').onclick=stop;window.addEventListener(\\'pagehide\\',stop);document.addEventListener(\\'visibilitychange\\',()=>{if(document.hidden)stop();});\\n</script></body></html>'\n"
                                                      '\n'
                                                      "GROUND = os.environ.get('GPSROBOT_MANUAL_GROUND') == '1'\n"
                                                      "LIVE_STAND = os.environ.get('GPSROBOT_MANUAL_STAND_TEST') == '1'\n"
                                                      "LIVE_GROUND = GROUND and os.environ.get('GPSROBOT_MANUAL_GROUND_LIVE') == '1'\n"
                                                      "MODE_LABEL = ('GROUND LIVE' if LIVE_GROUND else 'GROUND DRY') if GROUND else "
                                                      "('STAND LIVE' if LIVE_STAND else 'DRY')\n"
                                                      'if GROUND or LIVE_STAND:\n'
                                                      "    PAGE = re.sub(r'DRY RUN|DRY', lambda _: MODE_LABEL, PAGE)\n"
                                                      '\n'
                                                      '\n'
                                                      'class CameraSource(Node):\n'
                                                      '    def __init__(self):\n'
                                                      "        super().__init__('gpsrobot_webrtc_server')\n"
                                                      '        self.latest = None\n'
                                                      '        self.seq = 0\n'
                                                      '        self.active_manual = None\n'
                                                      '        self.manual_pub = self.create_publisher(String, '
                                                      "'/gpsrobot/control/manual_request_v2', 10)\n"
                                                      '        self.guard_sub = self.create_subscription(String, '
                                                      "'/gpsrobot/control/manual_guard', self.on_guard, 10)\n"
                                                      '        self.subscription = self.create_subscription(CompressedImage, TOPIC, '
                                                      'self.on_image, qos_profile_sensor_data)\n'
                                                      '\n'
                                                      '    def on_image(self, msg):\n'
                                                      '        self.seq += 1\n'
                                                      '        self.latest = (self.seq, time.monotonic(), bytes(msg.data))\n'
                                                      '\n'
                                                      '    def publish_manual(self, manual, direction, released=False):\n'
                                                      '        if self.active_manual is not manual or not rclpy.ok():\n'
                                                      '            return\n'
                                                      '        manual.ros_seq += 1\n'
                                                      '        msg = String()\n'
                                                      "        msg.data = json.dumps({'session': manual.session, 'seq': manual.ros_seq,\n"
                                                      "                               'press': manual.press, 'dir': direction,\n"
                                                      "                               'released': released, 'speed': 8 if direction == "
                                                      "'STOP' else manual.speed, 'stamp_ns': time.monotonic_ns()})\n"
                                                      '        self.manual_pub.publish(msg)\n'
                                                      '\n'
                                                      '    def on_guard(self, msg):\n'
                                                      '        try:\n'
                                                      '            data = json.loads(msg.data)\n'
                                                      '            manual = self.active_manual\n'
                                                      "            if (manual is not None and data['session'] == manual.session\n"
                                                      "                    and data['press'] == manual.press):\n"
                                                      "                manual.stop('mode manager guard')\n"
                                                      '        except (ValueError, KeyError, TypeError):\n'
                                                      '            return\n'
                                                      '\n'
                                                      '\n'
                                                      'def decode_jpeg(data):\n'
                                                      '    image = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)\n'
                                                      '    if image is None:\n'
                                                      '        raise MediaStreamError\n'
                                                      "    return VideoFrame.from_ndarray(image, format='bgr24')\n"
                                                      '\n'
                                                      '\n'
                                                      'class RosVideoTrack(VideoStreamTrack):\n'
                                                      '    def __init__(self, source):\n'
                                                      '        super().__init__()\n'
                                                      '        self.source = source\n'
                                                      '        self.last_seq = -1\n'
                                                      '        self.start = None\n'
                                                      '        self.last_pts = -1\n'
                                                      '        self.next_send = 0.0\n'
                                                      '\n'
                                                      '    async def recv(self):\n'
                                                      '        await asyncio.sleep(max(0, self.next_send - time.monotonic()))\n'
                                                      '        deadline = time.monotonic() + 2.0\n'
                                                      "        while self.readyState == 'live':\n"
                                                      '            now = time.monotonic()\n'
                                                      '            latest = self.source.latest\n'
                                                      '            if latest and latest[0] != self.last_seq and now-latest[1] < 0.8:\n'
                                                      '                seq, stamp, data = latest\n'
                                                      '                frame = await asyncio.to_thread(decode_jpeg, data)\n'
                                                      '                self.last_seq = seq\n'
                                                      '                if time.monotonic()-stamp >= 0.8:\n'
                                                      '                    continue\n'
                                                      '                if self.start is None:\n'
                                                      '                    self.start = stamp\n'
                                                      '                pts = max(self.last_pts+1, int((stamp-self.start)*90000))\n'
                                                      '                frame.pts = pts\n'
                                                      '                frame.time_base = Fraction(1, 90000)\n'
                                                      '                self.last_pts = pts\n'
                                                      '                self.next_send = time.monotonic()+0.04\n'
                                                      '                return frame\n'
                                                      '            if now >= deadline:\n'
                                                      "                LOG.warning('Camera frame timeout - ending video track')\n"
                                                      '                raise MediaStreamError\n'
                                                      '            await asyncio.sleep(0.01)\n'
                                                      '        raise MediaStreamError\n'
                                                      '\n'
                                                      '\n'
                                                      'def tailnet_answer(sdp, ip):\n'
                                                      '    lines = sdp.splitlines()\n'
                                                      "    candidates = [line for line in lines if line.startswith('a=candidate:')]\n"
                                                      '    matching = [line for line in candidates if len(line.split()) >= 8 and '
                                                      'line.split()[4] == ip]\n'
                                                      '    if not matching:\n'
                                                      "        raise RuntimeError('ICE has no Tailscale candidate')\n"
                                                      "    return '\\r\\n'.join(line for line in lines if not "
                                                      "line.startswith('a=candidate:') or line in matching)+'\\r\\n'\n"
                                                      '\n'
                                                      '\n'
                                                      'class DryManual:\n'
                                                      "    SPEEDS = {'FORWARD': (0.08,0.08), 'BACK': (-0.08,-0.08),\n"
                                                      "              'LEFT': (-0.0389,0.0389), 'RIGHT': (0.0389,-0.0389), 'STOP': "
                                                      '(0.0,0.0)}\n'
                                                      '    def __init__(self, source):\n'
                                                      '        self.source = source\n'
                                                      '        self.seq = -1\n'
                                                      "        self.dir = 'STOP'\n"
                                                      '        self.timer = None\n'
                                                      '        self.channel = None\n'
                                                      '        self.needs_stop = True\n'
                                                      '        self.press = 0\n'
                                                      '        self.blocked_press = 0\n'
                                                      '        self.session = secrets.token_hex(16)\n'
                                                      '        self.ros_seq = 0\n'
                                                      '        self.speed = 8\n'
                                                      '        source.active_manual = self\n'
                                                      '\n'
                                                      '    def wheels(self, direction):\n'
                                                      '        l,r = self.SPEEDS[direction]\n'
                                                      '        return l*self.speed/8, r*self.speed/8\n'
                                                      '\n'
                                                      "    def set_dir(self, direction, reason='command'):\n"
                                                      '        if self.dir != direction:\n'
                                                      '            self.dir = direction\n'
                                                      '            l,r = self.wheels(direction)\n'
                                                      "            LOG.info(('MANUAL ' + MODE_LABEL) + ' | %s | L=%+.3f R=%+.3f m/s | "
                                                      "%s',direction,l,r,reason)\n"
                                                      '\n'
                                                      "    def stop(self, reason='watchdog'):\n"
                                                      '        self.needs_stop = True\n'
                                                      '        self.blocked_press = max(self.blocked_press, self.press)\n'
                                                      "        self.source.publish_manual(self, 'STOP')\n"
                                                      '        if self.timer is not None:\n'
                                                      '            self.timer.cancel()\n'
                                                      '            self.timer = None\n'
                                                      "        self.set_dir('STOP',reason)\n"
                                                      '\n'
                                                      '    def on_message(self, message):\n'
                                                      '        if not isinstance(message,str) or len(message)>128:\n'
                                                      '            return\n'
                                                      '        try:\n'
                                                      '            data=json.loads(message)\n'
                                                      "            seq, direction, press=data['seq'],data['dir'],data['press']\n"
                                                      "            speed=data.get('speed', 8)\n"
                                                      '            if type(speed) is not int or not 3 <= speed <= 8:\n'
                                                      "                self.stop('invalid speed')\n"
                                                      '                return\n'
                                                      '            if type(press) is not int or not 0 <= press <= 2**53-1 or press < '
                                                      'self.press:\n'
                                                      '                return\n'
                                                      '            if type(seq) is not int or seq<=self.seq or seq>2**53-1 or not '
                                                      'isinstance(direction,str) or direction not in self.SPEEDS:\n'
                                                      '                return\n'
                                                      '        except (ValueError,KeyError,TypeError):\n'
                                                      '            return\n'
                                                      '        self.seq=seq\n'
                                                      "        if direction != 'STOP' and press == self.press and speed != self.speed:\n"
                                                      "            self.stop('speed changed during press')\n"
                                                      '            return\n'
                                                      "        if direction != 'STOP' and press > self.press:\n"
                                                      '            self.speed = speed\n'
                                                      '        self.press=press\n'
                                                      "        requested_stop = direction == 'STOP'\n"
                                                      '        latest=self.source.latest\n'
                                                      "        if direction=='STOP':\n"
                                                      '            self.needs_stop = False\n'
                                                      '            self.blocked_press = max(self.blocked_press, press)\n'
                                                      '        elif latest is None or time.monotonic()-latest[1]>=0.5:\n'
                                                      "            self.stop('camera stale')\n"
                                                      "            direction='STOP'\n"
                                                      '        elif self.needs_stop or press <= self.blocked_press:\n'
                                                      "            LOG.debug('Motion rejected: waiting for STOP')\n"
                                                      "            direction='STOP'\n"
                                                      '        self.stop_timer()\n'
                                                      '        self.set_dir(direction)\n'
                                                      "        if direction!='STOP':\n"
                                                      '            self.timer=asyncio.get_running_loop().call_later(0.5,self.stop)\n'
                                                      '        l,r=self.wheels(self.dir)\n'
                                                      '        self.source.publish_manual(self, self.dir, released=requested_stop)\n'
                                                      "        if self.channel is not None and self.channel.readyState=='open' and "
                                                      'self.channel.bufferedAmount<4096:\n'
                                                      '            '
                                                      "self.channel.send(json.dumps({'dry':True,'seq':seq,'dir':self.dir,'l':l,'r':r}))\n"
                                                      '\n'
                                                      '    def stop_timer(self):\n'
                                                      '        if self.timer is not None:\n'
                                                      '            self.timer.cancel()\n'
                                                      '            self.timer=None\n'
                                                      '\n'
                                                      '    def attach(self, channel):\n'
                                                      "        if channel.label!='manual-dry' or self.channel is not None:\n"
                                                      '            channel.close()\n'
                                                      '            return\n'
                                                      '        self.channel=channel\n'
                                                      "        channel.on('message',self.on_message)\n"
                                                      "        channel.on('close',lambda: self.stop('channel closed'))\n"
                                                      '\n'
                                                      '\n'
                                                      'async def main():\n'
                                                      "    ip = subprocess.check_output(['tailscale','ip','-4'], "
                                                      'text=True).strip().splitlines()[0]\n'
                                                      '    rclpy.init()\n'
                                                      '    source = CameraSource()\n'
                                                      '    peers = set()\n'
                                                      '    lock = asyncio.Lock()\n'
                                                      '    runner = None\n'
                                                      '\n'
                                                      '    async def spin_ros():\n'
                                                      '        while rclpy.ok():\n'
                                                      '            rclpy.spin_once(source, timeout_sec=0)\n'
                                                      '            await asyncio.sleep(0.005)\n'
                                                      '\n'
                                                      '    async def page(request):\n'
                                                      "        if request.remote != '100.69.27.41':\n"
                                                      "            raise web.HTTPForbidden(text='Only configured Android device allowed')\n"
                                                      "        return web.Response(text=PAGE, content_type='text/html', "
                                                      "headers={'Cache-Control':'no-store'})\n"
                                                      '\n'
                                                      '    async def offer(request):\n'
                                                      "        if request.remote != '100.69.27.41':\n"
                                                      "            raise web.HTTPForbidden(text='Only configured Android device allowed')\n"
                                                      '        data = await request.json()\n'
                                                      "        if data.get('type') != 'offer' or not isinstance(data.get('sdp'), str):\n"
                                                      "            raise web.HTTPBadRequest(text='Invalid offer')\n"
                                                      '        async with lock:\n'
                                                      '            for previous in tuple(peers):\n'
                                                      '                await previous.close()\n'
                                                      '                peers.discard(previous)\n'
                                                      '            pc = RTCPeerConnection(RTCConfiguration(iceServers=[]))\n'
                                                      '            peers.add(pc)\n'
                                                      '            dry = DryManual(source)\n'
                                                      '            pc.on("datachannel", dry.attach)\n'
                                                      "            @pc.on('connectionstatechange')\n"
                                                      '            async def connection_state():\n'
                                                      "                LOG.info('WebRTC state: %s', pc.connectionState)\n"
                                                      "                if pc.connectionState != 'connected':\n"
                                                      "                    dry.stop('peer state '+pc.connectionState)\n"
                                                      "                if pc.connectionState in ('failed','closed'):\n"
                                                      "                    if pc.connectionState != 'closed':\n"
                                                      '                        await pc.close()\n'
                                                      '                    peers.discard(pc)\n'
                                                      '            try:\n'
                                                      '                await '
                                                      "asyncio.wait_for(pc.setRemoteDescription(RTCSessionDescription(sdp=data['sdp'],type='offer')),15)\n"
                                                      '                pc.addTrack(RosVideoTrack(source))\n'
                                                      '                await asyncio.wait_for(pc.setLocalDescription(await '
                                                      'pc.createAnswer()),15)\n'
                                                      '                sdp = tailnet_answer(pc.localDescription.sdp,ip)\n'
                                                      '                return '
                                                      "web.json_response({'sdp':sdp,'type':pc.localDescription.type})\n"
                                                      '            except Exception as exc:\n'
                                                      "                LOG.exception('WebRTC setup failed')\n"
                                                      '                await pc.close()\n'
                                                      '                peers.discard(pc)\n'
                                                      '                raise web.HTTPBadRequest(text=str(exc))\n'
                                                      '\n'
                                                      '    app=web.Application(client_max_size=128*1024)\n'
                                                      "    app.router.add_get('/'+TOKEN,page)\n"
                                                      "    app.router.add_post('/'+TOKEN+'/offer',offer)\n"
                                                      '    task=asyncio.create_task(spin_ros())\n'
                                                      '    try:\n'
                                                      '        runner=web.AppRunner(app,access_log=None)\n'
                                                      '        await runner.setup()\n'
                                                      '        await web.TCPSite(runner,ip,PORT).start()\n'
                                                      "        print(f'\\n===== GPSROBOT WEBRTC READY "
                                                      "=====\\nhttp://{ip}:{PORT}/{TOKEN}\\n' + ('MANUAL GROUND LIVE - supervised closed "
                                                      "area only' if LIVE_GROUND else 'MANUAL GROUND DRY - motors locked' if GROUND else "
                                                      "'MANUAL STAND LIVE - wheels off ground only' if LIVE_STAND else 'MANUAL DRY - "
                                                      "motors locked'),flush=True)\n"
                                                      '        await task\n'
                                                      '    finally:\n'
                                                      '        task.cancel()\n'
                                                      '        await asyncio.gather(task,return_exceptions=True)\n'
                                                      '        for pc in tuple(peers):\n'
                                                      '            await pc.close()\n'
                                                      '        if runner:\n'
                                                      '            await runner.cleanup()\n'
                                                      '        source.destroy_node()\n'
                                                      '        if rclpy.ok():\n'
                                                      '            rclpy.shutdown()\n'
                                                      '\n'
                                                      "if __name__=='__main__':\n"
                                                      "    logging.basicConfig(level=logging.INFO,format='%(levelname)s %(message)s')\n"
                                                      '    try:\n'
                                                      '        asyncio.run(main())\n'
                                                      '    except KeyboardInterrupt:\n'
                                                      '        pass\n',
 'GPSRobot_Project/launch/gpsrobot.sh': '#!/usr/bin/env bash\n'
                                        '# Use: bash ~/GPSRobot_Project/launch/gpsrobot.sh [start|status]\n'
                                        'source /opt/ros/jazzy/setup.bash\n'
                                        'set -Eeuo pipefail\n'
                                        'HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"\n'
                                        '\n'
                                        'case "${1:-start}" in\n'
                                        '  start)\n'
                                        "    echo '=== GPSRobot REAL ==='\n"
                                        "    echo 'Start: 1 Terminal + 1 RViz. Stop: Ctrl+C in THIS Terminal.'\n"
                                        "    echo 'No cmd_vel or navigation START; ESP32 enable_motors=false.'\n"
                                        '    exec ros2 launch "$HERE/gpsrobot_real_all.launch.py"\n'
                                        '    ;;\n'
                                        '  manual-ground|manual-ground-live)\n'
                                        '    export GPSROBOT_MANUAL_GROUND=1\n'
                                        '    export GPSROBOT_MANUAL_GROUND_LIVE=0\n'
                                        '    export GPSROBOT_MANUAL_INTEGRATION=1\n'
                                        '    export GPSROBOT_MANUAL_STAND_TEST=0 GPSROBOT_BENCH_MOTORS=0 GPSROBOT_HEADING_STAND_TEST=0 '
                                        'GPSROBOT_RVIZ=0\n'
                                        '    if [[ "$1" == manual-ground-live ]]; then\n'
                                        "      echo 'Motor power OFF. Closed flat area only. Local operator at physical power cutoff.'\n"
                                        "      echo 'No GPS/IMU/AUTO/Firebase map controls in this profile.'\n"
                                        "      read -r -p 'Type GROUND to authorize supervised low-speed test: ' answer\n"
                                        '      [[ "$answer" == GROUND ]] || { echo \'Cancelled\'; exit 1; }\n'
                                        '      export GPSROBOT_MANUAL_GROUND_LIVE=1\n'
                                        '    fi\n'
                                        '    exec ros2 launch "$HERE/gpsrobot_manual_ground.launch.py"\n'
                                        '    ;;\n'
                                        '  stop-old)\n'
                                        '    python3 "$HERE/stop_old_gpsrobot.py"\n'
                                        '    ;;\n'
                                        '  status)\n'
                                        "    echo '=== GPSRobot nodes ==='\n"
                                        "    ros2 node list | grep -E 'gpsrobot|^/rviz$' || true\n"
                                        "    echo '=== Active publishers ==='\n"
                                        '    for topic in /gps/fix /gpsrobot/sensors/imu/data \\\n'
                                        '        /gpsrobot/real/esp32_status /gpsrobot/real/wheel_odom \\\n'
                                        '        /gpsrobot/localization/odometry /gpsrobot/real/gps_enu_pose \\\n'
                                        '        /gpsrobot/localization/global_preview; do\n'
                                        '      printf \'%s: \' "$topic"\n'
                                        '      ros2 topic info "$topic" 2>/dev/null | grep \'Publisher count:\' || echo \'not available\'\n'
                                        '    done\n'
                                        '    ;;\n'
                                        '  *)\n'
                                        '    echo "Use: bash $HERE/gpsrobot.sh [start|status|stop-old|manual-ground|manual-ground-live]" '
                                        '>&2\n'
                                        '    exit 2\n'
                                        '    ;;\n'
                                        'esac\n',
 'GPSRobot_Project/launch/gpsrobot_manual_ground.launch.py': '#!/usr/bin/env python3\n'
                                                             '"""Isolated, supervised manual-only test. No GPS, IMU, EKF, RPP or '
                                                             'Firebase."""\n'
                                                             'import os\n'
                                                             'import stat\n'
                                                             'import subprocess\n'
                                                             'import sys\n'
                                                             'from pathlib import Path\n'
                                                             'from launch import LaunchDescription\n'
                                                             'from launch.actions import ExecuteProcess, LogInfo, OpaqueFunction, '
                                                             'RegisterEventHandler, EmitEvent\n'
                                                             'from launch.event_handlers import OnProcessExit\n'
                                                             'from launch.events import Shutdown\n'
                                                             '\n'
                                                             'HOME = Path.home()\n'
                                                             "ROOT = HOME / 'GPSRobot_Project'\n"
                                                             "VISION = ROOT / 'vision'\n"
                                                             "BRIDGE = HOME / 'GPSRobot_ESP32/ros2_bridge/gpsrobot_serial_bridge.py'\n"
                                                             "PYTHON = ROOT / '.venv_webrtc/bin/python'\n"
                                                             '\n'
                                                             '\n'
                                                             'def build(context, *args, **kwargs):\n'
                                                             "    if os.environ.get('GPSROBOT_MANUAL_GROUND') != '1':\n"
                                                             "        raise RuntimeError('Use gpsrobot.sh manual-ground or "
                                                             "manual-ground-live')\n"
                                                             "    if any(os.environ.get(k) == '1' for k in ('GPSROBOT_MANUAL_STAND_TEST', "
                                                             "'GPSROBOT_BENCH_MOTORS', 'GPSROBOT_HEADING_STAND_TEST')):\n"
                                                             "        raise RuntimeError('Conflicting motor modes')\n"
                                                             "    live = os.environ.get('GPSROBOT_MANUAL_GROUND_LIVE') == '1'\n"
                                                             "    for path in (BRIDGE, PYTHON, VISION/'gpsrobot_camera_node.py', "
                                                             "VISION/'gpsrobot_manual_mode_manager.py', "
                                                             "VISION/'gpsrobot_webrtc_server.py'):\n"
                                                             '        if not path.is_file():\n'
                                                             "            raise RuntimeError(f'Missing {path}')\n"
                                                             "    for port in ('/dev/gpsrobot_esp32', '/dev/gpsrobot_camera'):\n"
                                                             '        if not os.path.exists(port) or not '
                                                             'stat.S_ISCHR(os.stat(port).st_mode) or not os.access(port, os.R_OK | '
                                                             'os.W_OK):\n'
                                                             "            raise RuntimeError(f'Missing or inaccessible device: {port}')\n"
                                                             "    result = subprocess.run(['ros2','node','list'], capture_output=True, "
                                                             'text=True, timeout=12, check=True)\n'
                                                             '    old = [n for n in result.stdout.splitlines() if '
                                                             "n.strip().startswith('/gpsrobot') or n.strip() == '/rviz']\n"
                                                             '    if old:\n'
                                                             "        raise RuntimeError('Stop old GPSRobot nodes first: '+', "
                                                             "'.join(old))\n"
                                                             "    ip = subprocess.check_output(['tailscale','ip','-4'], text=True, "
                                                             'timeout=5).strip().splitlines()\n'
                                                             "    if not ip or ip[0] != '100.93.33.100':\n"
                                                             "        raise RuntimeError('Expected saved Tailscale IP 100.93.33.100; check "
                                                             "connection before starting')\n"
                                                             '    def process(name, file, interpreter=sys.executable, extra=()):\n'
                                                             "        return ExecuteProcess(cmd=[str(interpreter), '-u', str(file), "
                                                             "*extra], name=name, output='log')\n"
                                                             "    camera = process('camera-c920', VISION/'gpsrobot_camera_node.py')\n"
                                                             "    manager = process('manual-mode-manager', "
                                                             "VISION/'gpsrobot_manual_mode_manager.py')\n"
                                                             "    bridge = process('esp32-serial', BRIDGE, "
                                                             "extra=['--ros-args','-p','port:=/dev/gpsrobot_esp32','-p','enable_motors:='+str(live).lower(),'-p','manual_stand:='+str(live).lower()])\n"
                                                             "    video = process('webrtc-manual', VISION/'gpsrobot_webrtc_server.py', "
                                                             'PYTHON)\n'
                                                             '    processes = [camera, manager, bridge, video]\n'
                                                             '    handlers = [RegisterEventHandler(OnProcessExit(target_action=p, '
                                                             "on_exit=[EmitEvent(event=Shutdown(reason='Ground process exited: '+name))])) "
                                                             "for p,name in zip(processes, ['camera','manager','bridge','WebRTC'])]\n"
                                                             "    return [LogInfo(msg='MANUAL GROUND '+('LIVE' if live else 'DRY')+' | "
                                                             "AUTO isolated | max 0.08 m/s | GPS/IMU not required'), *handlers, "
                                                             '*processes]\n'
                                                             '\n'
                                                             '\n'
                                                             'def generate_launch_description():\n'
                                                             '    return LaunchDescription([OpaqueFunction(function=build)])\n'}


def install(home):
    home=Path(home)
    for name,digest in EXPECTED.items():
        p=home/name
        if not p.is_file() or hashlib.sha256(p.read_bytes()).hexdigest()!=digest:
            raise RuntimeError('Version mismatch; no changes made: '+str(p))
    for name,text in UPDATED.items():
        p=home/name
        if name not in EXPECTED and p.exists():
            raise RuntimeError('New file already exists; no changes made: '+str(p))
        if p.suffix=='.py': compile(text,str(p),'exec')
        if p.suffix=='.sh': subprocess.run(['bash','-n'],input=text,text=True,check=True)
    backup=home/'GPSRobot_Backups'/('MANUAL_GROUND_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    backup.mkdir(parents=True,mode=0o700)
    for name in UPDATED:
        if name in EXPECTED:
            dst=backup/name
            dst.parent.mkdir(parents=True,exist_ok=True)
            shutil.copy2(home/name,dst)
    written=[]
    try:
        for name,text in UPDATED.items():
            p=home/name
            p.parent.mkdir(parents=True,exist_ok=True)
            written.append(name)
            p.write_text(text,encoding='utf-8')
            if p.read_text(encoding='utf-8')!=text: raise RuntimeError('Write verification failed: '+name)
    except BaseException:
        for name in reversed(written):
            p=home/name
            if name in EXPECTED: shutil.copy2(backup/name,p)
            elif p.exists(): p.unlink()
        raise
    print('===== MANUAL GROUND INSTALL SUCCESS =====')
    print('Backup:',backup)
    print('Original bridge, firmware and full GPS launch unchanged.')
    print('Start DRY first: bash ~/GPSRobot_Project/launch/gpsrobot.sh manual-ground')

if __name__=='__main__': install(Path.home())
