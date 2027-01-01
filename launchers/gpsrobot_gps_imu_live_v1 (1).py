#!/usr/bin/env python3
"""Read-only IMU overlay on the existing GPS V4 diagnostic. No AUTO."""
import argparse
import importlib.util
import math
import struct
import sys
import threading
import time
from pathlib import Path


def crc16(data):
    crc = 0xffff
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xa001 if crc & 1 else 0)
    return crc


REQUEST = bytes.fromhex('50 03 00 3D 00 03')
REQUEST += struct.pack('<H', crc16(REQUEST))


def decode(frame):
    if len(frame) != 11 or frame[:3] != b'\x50\x03\x06':
        raise ValueError('IMU frame length/header')
    if crc16(frame[:-2]) != int.from_bytes(frame[-2:], 'little'):
        raise ValueError('IMU CRC')
    return tuple(x * 180.0 / 32768 for x in struct.unpack('>hhh', frame[3:9]))


def heading(yaw):
    # Same provisional convention as gpsrobot_imu_map_reference.py.
    # Not verified against geographical north; no offset applied.
    return (90.0 - yaw) % 360.0


class IMU:
    def __init__(self, port):
        self.port = port
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.last = None
        self.error = 'Đang kết nối IMU'
        self.worker = threading.Thread(target=self.run, daemon=True)

    def fail(self, msg):
        with self.lock:
            self.last = None
            self.error = str(msg)

    def run(self):
        import serial
        while not self.stop.is_set():
            try:
                with serial.Serial(self.port, 230400, timeout=.08, write_timeout=.2, exclusive=True) as s:
                    while not self.stop.is_set():
                        start = time.monotonic()
                        s.reset_input_buffer()
                        s.write(REQUEST)
                        s.flush()
                        try:
                            angles = decode(s.read(11))
                        except ValueError as e:
                            self.fail(e)
                        else:
                            with self.lock:
                                self.last = (time.monotonic(), angles)
                        self.stop.wait(max(0, .1 - (time.monotonic() - start)))
            except (OSError, serial.SerialException) as e:
                self.fail(e)
                self.stop.wait(1)

    def get(self):
        with self.lock:
            if self.last is None:
                return {'valid': False, 'reason': self.error}
            stamp, (roll, pitch, yaw) = self.last
            age = time.monotonic() - stamp
            if age > .6:
                return {'valid': False, 'reason': 'Dữ liệu IMU quá cũ'}
            return dict(valid=True, roll=roll, pitch=pitch, yaw=yaw,
                        heading=heading(yaw), level=abs(roll)<=15 and abs(pitch)<=15,
                        age=age)


PANEL = '''<div id="imuPanel" style="display:flex;align-items:center;gap:14px;flex-wrap:wrap;margin:8px 0">
<svg width="100" height="100" viewBox="0 0 100 100" role="img" aria-label="La bàn IMU"><circle cx="50" cy="50" r="34" fill="#f8fafc" stroke="#94a3b8"/><g font-size="11" font-weight="bold" text-anchor="middle" fill="#172333"><text x="50" y="12">B</text><text x="50" y="96">N</text><text x="9" y="54">T</text><text x="91" y="54">Đ</text></g><g id="imuNeedle" style="display:none"><path d="M50 20 L41 46 L50 41 L59 46 Z" fill="#2563eb"/><path d="M50 80 L43 54 L50 59 L57 54 Z" fill="#94a3b8"/><circle cx="50" cy="50" r="3" fill="#172333"/></g></svg>
<div style="flex:1;min-width:220px"><b id="imuHeading">IMU: Đang chờ dữ liệu</b><p id="imuAngles">—</p><p id="imuNote" style="color:#92400e">Hướng ước lượng, chưa xác minh Bắc địa lý. Không dùng AUTO.</p></div></div>'''

JS = '''
let imuArrow=null;
const oldShow=show;
function updateIMU(s){
 const i=s.imu, needle=el('imuNeedle');
 if(!i||!i.valid){
  el('imuHeading').textContent='IMU: '+(i?i.reason:'Mất kết nối');
  el('imuAngles').textContent='—';needle.style.display='none';
 }else{
  const h=i.heading, dirs=['Bắc','Đông Bắc','Đông','Đông Nam','Nam','Tây Nam','Tây','Tây Bắc'];
  el('imuHeading').textContent='Hướng ước lượng: '+h.toFixed(1)+'° · '+dirs[Math.round(h/45)%8];
  el('imuAngles').textContent='Yaw '+i.yaw.toFixed(2)+'° | Roll '+i.roll.toFixed(2)+'° | Pitch '+i.pitch.toFixed(2)+'°';
  needle.style.display=i.level?'':'none';needle.setAttribute('transform','rotate('+h+' 50 50)');
 }
 el('imuNote').textContent=i&&i.valid&&!i.level?'IMU đang nghiêng >15°; ẩn mũi tên.':'Hướng ước lượng (90° − Yaw), chưa xác minh Bắc địa lý. Không dùng AUTO.';
 if(!map||!s.valid||!i||!i.valid||!i.level){if(imuArrow){imuArrow.remove();imuArrow=null;}return;}
 const p=s.relative||s.raw;
 if(!imuArrow){imuArrow=L.marker(p,{interactive:false,zIndexOffset:1000,icon:L.divIcon({className:'imu-arrow-icon',iconSize:[64,64],iconAnchor:[32,32],html:'<svg width="64" height="64" viewBox="0 0 64 64" style="overflow:visible"><g class="imu-map-needle"><path d="M32 3 L22 31 L32 25 L42 31 Z" fill="#2563eb" stroke="white" stroke-width="1.5"/><path d="M32 25 V32" stroke="#2563eb" stroke-width="3"/></g></svg>'})}).addTo(map);}
 imuArrow.setLatLng(p);
 const g=imuArrow.getElement()?.querySelector('.imu-map-needle');
 if(g)g.setAttribute('transform','rotate('+i.heading+' 32 32)');
}
show=function(s){oldShow(s);updateIMU(s);};
'''


def patch_html(html):
    for token in ('</header>', 'setInterval(update,200);update();', '</style>'):
        if html.count(token)!=1:
            raise RuntimeError('GPS V4 HTML không đúng phiên bản: '+token)
    return (html.replace('</header>', PANEL+'</header>')
            .replace('</style>', '#map{height:calc(100dvh - 375px);min-height:300px}.imu-arrow-icon{background:none;border:0}</style>')
            .replace('setInterval(update,200);update();', JS+'\nsetInterval(update,200);update();')
            .replace('GPSRobot V4 · So sánh LIVE','GPSRobot V4 + IMU · Hướng LIVE'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--imu-port', default='/dev/gpsrobot_imu')
    parser.add_argument('--gps-script', type=Path, default=Path(__file__).resolve().with_name('gpsrobot_gnss_v4_live_map.py'))
    args = parser.parse_args()
    if not args.gps_script.is_file():
        parser.error('Không tìm thấy GPS V4 gốc: '+str(args.gps_script))
    import serial  # fail clearly if dependency absent
    spec = importlib.util.spec_from_file_location('gpsrobot_v4_original', args.gps_script)
    if spec is None or spec.loader is None:
        raise RuntimeError('Không nạp được GPS V4')
    v4 = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(v4)
    v4.HTML = patch_html(v4.HTML)
    imu = IMU(args.imu_port)
    OriginalState = v4.State
    class CombinedState(OriginalState):
        def get(self, now=None):
            d = super().get(now)
            d['imu'] = imu.get()
            return d
    v4.State = CombinedState
    print('IMU LIVE:', args.imu_port, '230400 baud | 90° - Yaw, chưa xác minh Bắc địa lý', flush=True)
    imu.worker.start()
    try:
        v4.main()
    finally:
        imu.stop.set()
        imu.worker.join(timeout=2)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except Exception as e:
        sys.exit('GPS + IMU LIVE stopped: '+str(e))
