#!/usr/bin/env python3
"""UM980 B2b-PPP standalone experiment; no motor or ROS access."""
import math
import re
import time
from datetime import datetime
from pathlib import Path
import sys


def crc32_unicore(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ (0xEDB88320 if crc & 1 else 0)
    return crc


def parse(line):
    try:
        body, checksum = line.rsplit('*', 1)
        if not body.startswith(('#PPPNAVA,', '#BESTNAVA,')):
            return None
        if crc32_unicore(body[1:].encode('ascii')) != int(checksum, 16):
            return None
        header, payload = body.split(';', 1)
        f = payload.split(',')
        lat, lon = float(f[2]), float(f[3])
        n, e = float(f[8]), float(f[9])
        if not all(map(math.isfinite, (lat, lon, n, e))) or n < 0 or e < 0:
            return None
        return header.split(',')[0], f[0], f[1], lat, lon, n, e, f[11], f[12]
    except (ValueError, IndexError, UnicodeError):
        return None


def main():
    import serial
    folder = Path.home() / 'GPSRobot_Backups' / ('B2B_PPP_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    folder.mkdir(parents=True)
    print('Report:', folder, flush=True)
    with serial.Serial('/dev/gpsrobot_gps', 115200, timeout=0.2, exclusive=True) as s, (folder/'raw.log').open('w', buffering=1) as log:
        def read():
            line = s.readline().decode('ascii', errors='replace').strip()
            if line:
                log.write(line+'\n')
            return line
        def command(cmd, seconds=3, required=True):
            print('SEND:', cmd, flush=True)
            s.write((cmd+'\r\n').encode('ascii'))
            s.flush()
            lines = []
            end = time.monotonic()+seconds
            while time.monotonic()<end:
                line = read()
                if line:
                    lines.append(line)
                if line.lower().startswith('$command,'):
                    print(line, flush=True)
            ack = any(x.upper().startswith('$COMMAND,'+cmd.upper()+',RESPONSE: OK*') for x in lines)
            if required and not ack:
                raise RuntimeError('No confirmed ACK: '+cmd)
            return lines
        before = command('CONFIG', 5)
        (folder/'config_before.txt').write_text('\n'.join(before)+'\n')
        if not re.search(r'CONFIG SIGNALGROUP\s+2\b', '\n'.join(before).upper()):
            raise RuntimeError('SIGNALGROUP 2 not confirmed; no PPP settings changed.')
        command('CONFIG PPP ENABLE B2b-PPP')
        command('CONFIG PPP DATUM WGS84')
        command('CONFIG PPP CONVERGE 50 50')
        command('PPPNAVA 1')
        command('BESTNAVA 1')
        after = command('CONFIG', 5)
        (folder/'config_after.txt').write_text('\n'.join(after)+'\n')
        print('Monitor 30 minutes. Ctrl+C stops monitoring only. No SAVECONFIG.', flush=True)
        start = time.monotonic(); last = start-30; latest = {}; rejected = 0
        with (folder/'summary.txt').open('w', buffering=1) as summary:
            try:
                while time.monotonic()-start<1800:
                    line = read(); now = time.monotonic()
                    if line.startswith(('#PPPNAVA,','#BESTNAVA,')):
                        p = parse(line)
                        if p:
                            latest[p[0]] = (now, p)
                        else:
                            rejected += 1
                    if now-last>=30:
                        last=now
                        report=[f'=== {(now-start)/60:.1f} min | rejected NAV frames: {rejected} ===']
                        for name in ('#PPPNAVA','#BESTNAVA'):
                            item=latest.get(name)
                            if not item or now-item[0]>3:
                                report.append(name+' NO FRESH DATA'); continue
                            _, p=item
                            _, status, mode, lat, lon, n, e, station, age=p
                            report.append(f'{name} {status} {mode} '+(f'RMS_est={math.hypot(n,e):.3f}m lat={lat:.10f} lon={lon:.10f} station={station} diff_age={age}' if status=='SOL_COMPUTED' else 'NO FIX'))
                        msg='\n'.join(report)
                        print(msg, flush=True); summary.write(msg+'\n')
            except KeyboardInterrupt:
                pass
        print('Saved:', folder, flush=True)
        print('PPP configuration remains in receiver RAM; no SAVECONFIG sent.', flush=True)


if __name__=='__main__':
    if '--self-test' in sys.argv:
        p='#PPPNAVA,79,GPS,FINE,2448,116549000,0,0,18,24;SOL_COMPUTED,PPP_CONVERGING,18.67659124304,105.70151088727,32.8580,-24.0246,WGS84,16.9601,25.5280,31.6579,"9901",60.000,0.000,41,27,27,18,32,00,0b,ff*223fbaa3'
        b='#BESTNAVA,79,GPS,FINE,2448,116549000,0,0,18,18;SOL_COMPUTED,SINGLE,18.67653615183,105.70165963283,5.1362,-24.0242,WGS84,1.5897,1.8664,2.4728,"0",0.000,0.000,41,28,28,0,1,12,11,51,SOL_COMPUTED,DOPPLER_VELOCITY,0.000,0.000,0.0014,331.518903,-0.0021,0.0227,0.0212*b9e57893'
        assert parse(p)[2]=='PPP_CONVERGING'
        assert parse(b)[2]=='SINGLE'
        assert parse(p.replace('16.9601','16.9602')) is None
        assert parse('#PPPNAVA,bad') is None
        print('PASS: two real NAV frames, CRC and corrupted/truncated frame rejection')
    else:
        main()
