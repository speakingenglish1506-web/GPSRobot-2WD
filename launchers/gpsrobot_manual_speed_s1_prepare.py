#!/usr/bin/env python3
"""Prepare isolated GPSRobot MANUAL SPEED S1. No automatic flash or launch."""
from pathlib import Path
from datetime import datetime
import hashlib, shutil, subprocess, sys, os

EXPECTED = {'GPSRobot_Backups/LOAD_ASSIST_V3_20261205_062217_912429/GPSRobot_USB_V2/GPSRobot_USB_V2.ino': 'c48dd5a77da46cc71ab9609781bc295f5620577518f251d995146abffe8d38e9',
 'GPSRobot_ESP32/ros2_bridge/gpsrobot_serial_bridge.py': '74f02e46debcc625e13a212b6f964defe4387c0e898b9778154eb7a88cc42438',
 'GPSRobot_Project/launch/gpsrobot_manual_ground.launch.py': '4b2e84f2780a0eee3b12a184a7782d2e68fd7b3b62a47b68ecbbb399c84c5d82',
 'GPSRobot_Project/vision/gpsrobot_manual_mode_manager.py': 'f6968ff0eeca6c1e8318e1f742969b26798b9e9a9357d96c4ccf57cf79e72cf2',
 'GPSRobot_Project/vision/gpsrobot_webrtc_server.py': '45241dbff97774416647ea8d0284de31dab6ab932ad886ffd502c8dc6e899ecd'}
FILES = {'GPSRobot_ESP32/ros2_bridge/gpsrobot_serial_bridge_speed_s1.py': 'import math\n'
                                                                  'import time\n'
                                                                  '\n'
                                                                  'import serial\n'
                                                                  'import rclpy\n'
                                                                  'from rclpy.node import Node\n'
                                                                  'from geometry_msgs.msg import TwistStamped\n'
                                                                  'from std_msgs.msg import String\n'
                                                                  '\n'
                                                                  '\n'
                                                                  'class GpsRobotSerialBridge(Node):\n'
                                                                  '    def __init__(self):\n'
                                                                  "        super().__init__('gpsrobot_serial_bridge')\n"
                                                                  '\n'
                                                                  "        self.declare_parameter('port', "
                                                                  "'/dev/gpsrobot_esp32')\n"
                                                                  "        self.declare_parameter('enable_motors', "
                                                                  'False)\n'
                                                                  "        self.declare_parameter('manual_stand', "
                                                                  'False)\n'
                                                                  '        self.manual_stand = '
                                                                  "self.get_parameter('manual_stand').value\n"
                                                                  '        if self.manual_stand and not '
                                                                  "self.get_parameter('enable_motors').value:\n"
                                                                  "            raise RuntimeError('Manual stand "
                                                                  "requires explicit motor authorization')\n"
                                                                  '        self.command_topic = '
                                                                  "'/gpsrobot/control/manual_stand_cmd' if "
                                                                  "self.manual_stand else '/gpsrobot/real/cmd_vel'\n"
                                                                  '        self.last_state = None\n'
                                                                  '        self.firmware_verified = False\n'
                                                                  '        self.seen_zero = False\n'
                                                                  '\n'
                                                                  '        self.enable_motors = '
                                                                  "self.get_parameter('enable_motors').value\n"
                                                                  "        port = self.get_parameter('port').value\n"
                                                                  '\n'
                                                                  '        self.status_pub = self.create_publisher(\n'
                                                                  "            String, '/gpsrobot/real/esp32_status', "
                                                                  '10\n'
                                                                  '        )\n'
                                                                  '\n'
                                                                  '        self.command = None\n'
                                                                  '        self.last_command_time = 0.0\n'
                                                                  '        self.last_stamp = -1\n'
                                                                  '        self.last_status_time = 0.0\n'
                                                                  '        self.armed = False\n'
                                                                  '        self.fault = False\n'
                                                                  '        self.rx_buffer = bytearray()\n'
                                                                  '\n'
                                                                  '        self.esp = serial.Serial(\n'
                                                                  '            port, 115200, timeout=0, '
                                                                  'write_timeout=0.2\n'
                                                                  '        )\n'
                                                                  '\n'
                                                                  '        time.sleep(2)\n'
                                                                  '        self.esp.reset_input_buffer()\n'
                                                                  '\n'
                                                                  "        self.send('STOP')\n"
                                                                  "        self.send('PING')\n"
                                                                  '\n'
                                                                  '        # Subscribe only after serial '
                                                                  'initialization and STOP/PING.\n'
                                                                  '        self.create_subscription(\n'
                                                                  '            TwistStamped,\n'
                                                                  '            self.command_topic,\n'
                                                                  '            self.on_velocity,\n'
                                                                  '            1\n'
                                                                  '        )\n'
                                                                  '\n'
                                                                  '        self.create_timer(0.1, self.on_timer)\n'
                                                                  '\n'
                                                                  '        self.get_logger().info(\n'
                                                                  "            f'ESP32 port={port} "
                                                                  "enable_motors={self.enable_motors}'\n"
                                                                  '        )\n'
                                                                  '\n'
                                                                  '        if not self.enable_motors:\n'
                                                                  '            self.get_logger().info(\n'
                                                                  "                'SAFE MODE: motor commands "
                                                                  "disabled'\n"
                                                                  '            )\n'
                                                                  '\n'
                                                                  '    def send(self, command):\n'
                                                                  '        self.esp.write((command + '
                                                                  "'\\n').encode('ascii'))\n"
                                                                  '        self.esp.flush()\n'
                                                                  '\n'
                                                                  '    def stop_stand(self, reason=None):\n'
                                                                  '        self.command = (0.0, 0.0)\n'
                                                                  '        if reason:\n'
                                                                  '            self.fault = True\n'
                                                                  "            self.get_logger().error('STAND LOCK | ' "
                                                                  "+ reason + ' | restart required')\n"
                                                                  '        if self.armed or reason:\n'
                                                                  "            self.send('STOP')\n"
                                                                  '            self.armed = False\n'
                                                                  '\n'
                                                                  '    def on_velocity(self, message):\n'
                                                                  '        v = float(message.twist.linear.x)\n'
                                                                  '        w = float(message.twist.angular.z)\n'
                                                                  '\n'
                                                                  '        left = v - 0.5 * 0.389 * w\n'
                                                                  '        right = v + 0.5 * 0.389 * w\n'
                                                                  '\n'
                                                                  '        valid = (\n'
                                                                  '            math.isfinite(v)\n'
                                                                  '            and math.isfinite(w)\n'
                                                                  '            and abs(v) <= 0.25\n'
                                                                  '            and abs(w) <= 0.40\n'
                                                                  '            and abs(left) <= 0.25\n'
                                                                  '            and abs(right) <= 0.25\n'
                                                                  '        )\n'
                                                                  '\n'
                                                                  '        if self.manual_stand:\n'
                                                                  '            stamp = message.header.stamp.sec * '
                                                                  '10**9 + message.header.stamp.nanosec\n'
                                                                  '            age = '
                                                                  'self.get_clock().now().nanoseconds - stamp\n'
                                                                  '            valid = (valid and '
                                                                  "message.header.frame_id == 'base_link'\n"
                                                                  '                     and (v,w) in ({(0.,0.)} | '
                                                                  '{(sign*n/100,0.) for sign in (-1,1) for n in '
                                                                  'range(8,26)} | {(0.,sign*n/100) for sign in (-1,1) '
                                                                  'for n in range(20,41)})\n'
                                                                  '                     and all(x == 0.0 for x in '
                                                                  '(message.twist.linear.y, message.twist.linear.z, '
                                                                  'message.twist.angular.x, '
                                                                  'message.twist.angular.y)))\n'
                                                                  '            if not valid:\n'
                                                                  "                self.stop_stand(f'invalid command "
                                                                  'v={v!r} w={w!r} '
                                                                  "frame={message.header.frame_id!r}')\n"
                                                                  '                return\n'
                                                                  '            if not 0 <= age <= 200_000_000:\n'
                                                                  '                # A late STOP while already idle '
                                                                  'cannot authorize movement.\n'
                                                                  '                # Require a new, fresh zero before '
                                                                  'accepting any nonzero command.\n'
                                                                  '                if (age > 200_000_000 and (v,w) == '
                                                                  '(0.,0.)\n'
                                                                  '                        and not self.armed and '
                                                                  'self.command in (None, (0.,0.))):\n'
                                                                  '                    self.seen_zero = False\n'
                                                                  '                    self.stop_stand()\n'
                                                                  '                    self.get_logger().warning(\n'
                                                                  "                        f'STAND IDLE | discarded "
                                                                  'stale zero age_ms={age/1e6:.1f}; waiting fresh '
                                                                  "STOP',\n"
                                                                  '                        throttle_duration_sec=2.0)\n'
                                                                  '                    return\n'
                                                                  "                self.stop_stand(f'stale or future "
                                                                  "command age_ms={age/1e6:.1f} v={v!r} w={w!r}')\n"
                                                                  '                return\n'
                                                                  '            if stamp <= self.last_stamp:\n'
                                                                  '                return\n'
                                                                  '            self.last_stamp = stamp\n'
                                                                  '            if (v,w) == (0.,0.):\n'
                                                                  '                self.seen_zero = True\n'
                                                                  '                self.last_command_time = '
                                                                  'time.monotonic()\n'
                                                                  '                self.stop_stand()\n'
                                                                  '                return\n'
                                                                  '            if self.fault:\n'
                                                                  '                return\n'
                                                                  '            if not self.firmware_verified or not '
                                                                  'self.seen_zero or self.last_state is None or '
                                                                  'time.monotonic()-self.last_state > 2.5:\n'
                                                                  "                self.stop_stand('no initial zero or "
                                                                  "fresh ESP32 status')\n"
                                                                  '                return\n'
                                                                  '            if self.armed and '
                                                                  'time.monotonic()-self.last_command_time >= .25:\n'
                                                                  "                self.stop_stand('bridge command "
                                                                  "watchdog')\n"
                                                                  '                return\n'
                                                                  '        if not valid:\n'
                                                                  '            self.fault = True\n'
                                                                  '            self.get_logger().error(\n'
                                                                  "                'Invalid velocity: motion locked'\n"
                                                                  '            )\n'
                                                                  '            return\n'
                                                                  '\n'
                                                                  '        if not self.enable_motors and self.command '
                                                                  '!= (v, w):\n'
                                                                  "            self.get_logger().info(f'BRIDGE DRY RX "
                                                                  "| v={v:+.3f} w={w:+.3f} | motors disabled')\n"
                                                                  '        self.command = (v, w)\n'
                                                                  '        self.last_command_time = time.monotonic()\n'
                                                                  '\n'
                                                                  '    def receive(self):\n'
                                                                  '        size = min(self.esp.in_waiting, 1024)\n'
                                                                  '\n'
                                                                  '        if size:\n'
                                                                  '            '
                                                                  'self.rx_buffer.extend(self.esp.read(size))\n'
                                                                  '\n'
                                                                  '        if len(self.rx_buffer) > 4096:\n'
                                                                  '            self.rx_buffer.clear()\n'
                                                                  '            self.get_logger().warning(\n'
                                                                  "                'ESP32 input buffer overflow'\n"
                                                                  '            )\n'
                                                                  '\n'
                                                                  "        while b'\\n' in self.rx_buffer:\n"
                                                                  '            line, _, rest = '
                                                                  "self.rx_buffer.partition(b'\\n')\n"
                                                                  '            self.rx_buffer = bytearray(rest)\n'
                                                                  '\n'
                                                                  '            text = line.decode(\n'
                                                                  "                errors='replace'\n"
                                                                  '            ).strip()\n'
                                                                  '\n'
                                                                  '            if not text:\n'
                                                                  '                continue\n'
                                                                  '\n'
                                                                  "            if text == 'PONG "
                                                                  "GPSROBOT_MANUAL_SPEED_S1':\n"
                                                                  '                self.firmware_verified = True\n'
                                                                  "            elif text.startswith('PONG'):\n"
                                                                  '                self.firmware_verified = False\n'
                                                                  "                self.stop_stand('wrong firmware; "
                                                                  "SPEED S1 required')\n"
                                                                  "            if text.startswith('STATE,mode='):\n"
                                                                  '                self.last_state = time.monotonic()\n'
                                                                  '            message = String()\n'
                                                                  '            message.data = text\n'
                                                                  '            self.status_pub.publish(message)\n'
                                                                  '\n'
                                                                  '            if text.startswith((\n'
                                                                  "                'PONG', 'STATE', 'FAULT', "
                                                                  "'WATCHDOG', 'ERR'\n"
                                                                  '            )):\n'
                                                                  "                self.get_logger().info('ESP32: ' + "
                                                                  'text)\n'
                                                                  '\n'
                                                                  '            if text.startswith((\n'
                                                                  "                'FAULT', 'WATCHDOG', 'ERR'\n"
                                                                  '            )):\n'
                                                                  '                self.fault = True\n'
                                                                  '\n'
                                                                  '    def on_timer(self):\n'
                                                                  '        try:\n'
                                                                  '            self.receive()\n'
                                                                  '            now = time.monotonic()\n'
                                                                  '\n'
                                                                  '            if self.manual_stand and not '
                                                                  'self.fault:\n'
                                                                  '                sources = '
                                                                  'self.get_publishers_info_by_topic(self.command_topic)\n'
                                                                  '                if len(sources) != 1 or '
                                                                  'sources[0].node_name != '
                                                                  "'gpsrobot_manual_mode_manager':\n"
                                                                  '                    if self.armed or self.command '
                                                                  'not in (None, (0.,0.)):\n'
                                                                  "                        self.stop_stand('unexpected "
                                                                  "or missing command publisher')\n"
                                                                  '                    else:\n'
                                                                  '                        self.command = (0.,0.)\n'
                                                                  '                if self.armed and (self.last_state '
                                                                  'is None or now-self.last_state > 2.5 or '
                                                                  'now-self.last_command_time >= .25):\n'
                                                                  "                    self.stop_stand('bridge status "
                                                                  "or command watchdog')\n"
                                                                  '            if self.enable_motors:\n'
                                                                  '                fresh = (\n'
                                                                  '                    self.command is not None\n'
                                                                  '                    and now - '
                                                                  'self.last_command_time < 0.25\n'
                                                                  '                )\n'
                                                                  '\n'
                                                                  '                zero = self.command is not None and '
                                                                  'self.command == (0.0, 0.0)\n'
                                                                  '                if self.fault or not fresh or '
                                                                  'zero:\n'
                                                                  '                    if self.armed:\n'
                                                                  "                        self.send('STOP')\n"
                                                                  '                        self.armed = False\n'
                                                                  '                else:\n'
                                                                  '                    if not self.armed:\n'
                                                                  "                        self.send('ARM')\n"
                                                                  '                        self.armed = True\n'
                                                                  '\n'
                                                                  '                    v, w = self.command\n'
                                                                  '                    '
                                                                  "self.send(f'V={v:.4f},{w:.4f}')\n"
                                                                  '\n'
                                                                  '            if now - self.last_status_time >= 1.0:\n'
                                                                  "                self.send('STATUS')\n"
                                                                  '                self.last_status_time = now\n'
                                                                  '\n'
                                                                  '        except (serial.SerialException, OSError) as '
                                                                  'error:\n'
                                                                  '            self.fault = True\n'
                                                                  '            self.armed = False\n'
                                                                  '            self.get_logger().error(\n'
                                                                  "                f'USB connection lost: {error}'\n"
                                                                  '            )\n'
                                                                  '            raise\n'
                                                                  '\n'
                                                                  '    def close(self):\n'
                                                                  '        if self.esp.is_open:\n'
                                                                  '            try:\n'
                                                                  "                self.send('STOP')\n"
                                                                  '            except (serial.SerialException, '
                                                                  'OSError):\n'
                                                                  '                pass\n'
                                                                  '\n'
                                                                  '            self.esp.close()\n'
                                                                  '\n'
                                                                  '\n'
                                                                  'def main():\n'
                                                                  '    rclpy.init()\n'
                                                                  '    node = None\n'
                                                                  '\n'
                                                                  '    try:\n'
                                                                  '        node = GpsRobotSerialBridge()\n'
                                                                  '        rclpy.spin(node)\n'
                                                                  '\n'
                                                                  '    except KeyboardInterrupt:\n'
                                                                  '        pass\n'
                                                                  '\n'
                                                                  '    finally:\n'
                                                                  '        if node is not None:\n'
                                                                  '            node.close()\n'
                                                                  '            node.destroy_node()\n'
                                                                  '\n'
                                                                  '        if rclpy.ok():\n'
                                                                  '            rclpy.shutdown()\n'
                                                                  '\n'
                                                                  '\n'
                                                                  "if __name__ == '__main__':\n"
                                                                  '    main()\n',
 'GPSRobot_Project/launch/gpsrobot_manual_speed.sh': '#!/usr/bin/env bash\n'
                                                     'source /opt/ros/jazzy/setup.bash\n'
                                                     'set -Eeuo pipefail\n'
                                                     'HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"\n'
                                                     'export GPSROBOT_MANUAL_GROUND=1 GPSROBOT_MANUAL_GROUND_LIVE=0 '
                                                     'GPSROBOT_MANUAL_INTEGRATION=1\n'
                                                     'export GPSROBOT_MANUAL_STAND_TEST=0 GPSROBOT_BENCH_MOTORS=0 '
                                                     'GPSROBOT_HEADING_STAND_TEST=0 GPSROBOT_RVIZ=0\n'
                                                     'case "${1:-dry}" in\n'
                                                     ' dry) ;;\n'
                                                     ' live) [[ "${2:-}" == GROUND ]] || { echo \'Use live GROUND only '
                                                     "with motor power OFF and local power cutoff.'; exit 1; }\n"
                                                     "       echo 'SPEED S1 LIVE: motor power OFF at startup; "
                                                     "supervised closed flat area only.'\n"
                                                     '       export GPSROBOT_MANUAL_GROUND_LIVE=1 ;;\n'
                                                     " *) echo 'Use dry or live GROUND'; exit 2 ;;\n"
                                                     'esac\n'
                                                     'exec ros2 launch "$HERE/gpsrobot_manual_speed_s1.launch.py"\n',
 'GPSRobot_Project/launch/gpsrobot_manual_speed_s1.launch.py': '#!/usr/bin/env python3\n'
                                                               '"""Isolated, supervised manual-only test. No GPS, IMU, '
                                                               'EKF, RPP or Firebase."""\n'
                                                               'import os\n'
                                                               'import stat\n'
                                                               'import subprocess\n'
                                                               'import sys\n'
                                                               'from pathlib import Path\n'
                                                               'from launch import LaunchDescription\n'
                                                               'from launch.actions import ExecuteProcess, LogInfo, '
                                                               'OpaqueFunction, RegisterEventHandler, EmitEvent\n'
                                                               'from launch.event_handlers import OnProcessExit\n'
                                                               'from launch.events import Shutdown\n'
                                                               '\n'
                                                               'HOME = Path.home()\n'
                                                               "ROOT = HOME / 'GPSRobot_Project'\n"
                                                               "VISION = ROOT / 'vision'\n"
                                                               'BRIDGE = HOME / '
                                                               "'GPSRobot_ESP32/ros2_bridge/gpsrobot_serial_bridge_speed_s1.py'\n"
                                                               "PYTHON = ROOT / '.venv_webrtc/bin/python'\n"
                                                               '\n'
                                                               '\n'
                                                               'def build(context, *args, **kwargs):\n'
                                                               "    if os.environ.get('GPSROBOT_MANUAL_GROUND') != "
                                                               "'1':\n"
                                                               "        raise RuntimeError('Use gpsrobot.sh "
                                                               "manual-ground or manual-ground-live')\n"
                                                               "    if any(os.environ.get(k) == '1' for k in "
                                                               "('GPSROBOT_MANUAL_STAND_TEST', "
                                                               "'GPSROBOT_BENCH_MOTORS', "
                                                               "'GPSROBOT_HEADING_STAND_TEST')):\n"
                                                               "        raise RuntimeError('Conflicting motor modes')\n"
                                                               '    live = '
                                                               "os.environ.get('GPSROBOT_MANUAL_GROUND_LIVE') == '1'\n"
                                                               '    for path in (BRIDGE, PYTHON, '
                                                               "VISION/'gpsrobot_camera_node.py', "
                                                               "VISION/'gpsrobot_manual_mode_manager_speed_s1.py', "
                                                               "VISION/'gpsrobot_webrtc_server_speed_s1.py'):\n"
                                                               '        if not path.is_file():\n'
                                                               "            raise RuntimeError(f'Missing {path}')\n"
                                                               "    for port in ('/dev/gpsrobot_esp32', "
                                                               "'/dev/gpsrobot_camera'):\n"
                                                               '        if not os.path.exists(port) or not '
                                                               'stat.S_ISCHR(os.stat(port).st_mode) or not '
                                                               'os.access(port, os.R_OK | os.W_OK):\n'
                                                               "            raise RuntimeError(f'Missing or "
                                                               "inaccessible device: {port}')\n"
                                                               "    result = subprocess.run(['ros2','node','list'], "
                                                               'capture_output=True, text=True, timeout=12, '
                                                               'check=True)\n'
                                                               '    old = [n for n in result.stdout.splitlines() if '
                                                               "n.strip().startswith('/gpsrobot') or n.strip() == "
                                                               "'/rviz']\n"
                                                               '    if old:\n'
                                                               "        raise RuntimeError('Stop old GPSRobot nodes "
                                                               "first: '+', '.join(old))\n"
                                                               '    ip = '
                                                               "subprocess.check_output(['tailscale','ip','-4'], "
                                                               'text=True, timeout=5).strip().splitlines()\n'
                                                               "    if not ip or ip[0] != '100.93.33.100':\n"
                                                               "        raise RuntimeError('Expected saved Tailscale "
                                                               "IP 100.93.33.100; check connection before starting')\n"
                                                               '    def process(name, file, '
                                                               'interpreter=sys.executable, extra=()):\n'
                                                               '        return ExecuteProcess(cmd=[str(interpreter), '
                                                               "'-u', str(file), *extra], name=name, output='log')\n"
                                                               "    camera = process('camera-c920', "
                                                               "VISION/'gpsrobot_camera_node.py')\n"
                                                               "    manager = process('manual-mode-manager', "
                                                               "VISION/'gpsrobot_manual_mode_manager_speed_s1.py')\n"
                                                               "    bridge = process('esp32-serial', BRIDGE, "
                                                               "extra=['--ros-args','-p','port:=/dev/gpsrobot_esp32','-p','enable_motors:='+str(live).lower(),'-p','manual_stand:='+str(live).lower()])\n"
                                                               "    video = process('webrtc-manual', "
                                                               "VISION/'gpsrobot_webrtc_server_speed_s1.py', PYTHON)\n"
                                                               '    processes = [camera, manager, bridge, video]\n'
                                                               '    handlers = '
                                                               '[RegisterEventHandler(OnProcessExit(target_action=p, '
                                                               "on_exit=[EmitEvent(event=Shutdown(reason='Ground "
                                                               "process exited: '+name))])) for p,name in "
                                                               'zip(processes, '
                                                               "['camera','manager','bridge','WebRTC'])]\n"
                                                               "    return [LogInfo(msg='MANUAL GROUND '+('LIVE' if "
                                                               "live else 'DRY')+' | AUTO isolated | SPEED S1 max 0.25 "
                                                               "m/s | 0.40 rad/s | GPS/IMU not required'), *handlers, "
                                                               '*processes]\n'
                                                               '\n'
                                                               '\n'
                                                               'def generate_launch_description():\n'
                                                               '    return '
                                                               'LaunchDescription([OpaqueFunction(function=build)])\n',
 'GPSRobot_Project/vision/gpsrobot_manual_mode_manager_speed_s1.py': '#!/usr/bin/env python3\n'
                                                                     '"""DRY-only manual gate with session, sequence '
                                                                     'and press identity."""\n'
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
                                                                     "    SPEEDS = {'STOP': (0,0), 'FORWARD': (1,0), "
                                                                     "'BACK': (-1,0), 'LEFT': (0,1), 'RIGHT': (0,-1)}\n"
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
                                                                     '        self.turn = 40\n'
                                                                     '\n'
                                                                     '    def stop(self, lock=False, reason=None):\n'
                                                                     '        self.command = (0.0, 0.0)\n'
                                                                     '        self.received = None\n'
                                                                     '        self.blocked_press = '
                                                                     'max(self.blocked_press, self.press)\n'
                                                                     '        self.needs_release = True\n'
                                                                     '        self.locked = self.locked or lock\n'
                                                                     '        if reason and self.session is not None:\n'
                                                                     "            self.event = {'session': "
                                                                     "self.session, 'press': self.press, 'reason': "
                                                                     'reason}\n'
                                                                     '\n'
                                                                     '    def expire(self, now):\n'
                                                                     '        if self.received is not None and now - '
                                                                     'self.received >= 250_000_000:\n'
                                                                     "            self.stop(reason='request "
                                                                     "watchdog')\n"
                                                                     '\n'
                                                                     '    def accept(self, data, now):\n'
                                                                     '        self.expire(now)\n'
                                                                     '        if self.locked:\n'
                                                                     '            return\n'
                                                                     '        try:\n'
                                                                     '            session, seq, press = '
                                                                     "data['session'], data['seq'], data['press']\n"
                                                                     '            direction, released, stamp = '
                                                                     "data['dir'], data['released'], data['stamp_ns']\n"
                                                                     "            speed, turn = data['speed'], "
                                                                     "data['turn']\n"
                                                                     '            valid = (isinstance(session, str) '
                                                                     "and re.fullmatch(r'[0-9a-f]{32}', session)\n"
                                                                     '                     and type(seq) is int and 1 '
                                                                     '<= seq <= 2**53-1\n'
                                                                     '                     and type(press) is int and '
                                                                     '0 <= press <= 2**53-1\n'
                                                                     '                     and isinstance(direction, '
                                                                     'str) and direction in self.SPEEDS\n'
                                                                     '                     and type(speed) is int and '
                                                                     '8 <= speed <= 25\n'
                                                                     '                     and type(turn) is int and '
                                                                     '20 <= turn <= 40\n'
                                                                     '                     and type(released) is bool '
                                                                     "and (not released or direction == 'STOP')\n"
                                                                     '                     and type(stamp) is int and '
                                                                     'stamp >= 0)\n'
                                                                     '        except (KeyError, TypeError):\n'
                                                                     '            valid = False\n'
                                                                     '        if not valid:\n'
                                                                     "            self.stop(True, 'invalid request')\n"
                                                                     '            return\n'
                                                                     '        if session in self.retired:\n'
                                                                     '            return\n'
                                                                     '        fresh = 0 <= now-stamp <= 200_000_000\n'
                                                                     '        if session != self.session:\n'
                                                                     '            # No new peer may start by sending a '
                                                                     'movement command.\n'
                                                                     "            if direction != 'STOP' or not "
                                                                     'fresh:\n'
                                                                     "                self.stop(reason='unexpected "
                                                                     "session')\n"
                                                                     '                return\n'
                                                                     '            if self.session is not None:\n'
                                                                     '                self.retired.add(self.session)\n'
                                                                     '            self.stop()\n'
                                                                     '            self.session, self.seq, self.press, '
                                                                     'self.blocked_press = session, -1, 0, 0\n'
                                                                     '        if seq <= self.seq or press < '
                                                                     'self.press:\n'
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
                                                                     '        if self.needs_release or press <= '
                                                                     'self.blocked_press:\n'
                                                                     "            self.stop(reason='rearm required')\n"
                                                                     '            return\n'
                                                                     '        if press == previous_press and (speed != '
                                                                     'self.speed or turn != self.turn):\n'
                                                                     "            self.stop(reason='speed changed "
                                                                     "during press')\n"
                                                                     '            return\n'
                                                                     '        self.speed, self.turn = speed, turn\n'
                                                                     '        v,w = self.SPEEDS[direction]\n'
                                                                     '        self.command = (v*speed/100, '
                                                                     'w*turn/100)\n'
                                                                     '        self.received = now\n'
                                                                     '\n'
                                                                     '    def output(self, now):\n'
                                                                     '        self.expire(now)\n'
                                                                     '        return (0.0, 0.0) if self.locked else '
                                                                     'self.command\n'
                                                                     '\n'
                                                                     'class ManualManager(Node):\n'
                                                                     '    def __init__(self):\n'
                                                                     '        '
                                                                     "super().__init__('gpsrobot_manual_mode_manager')\n"
                                                                     '        self.gate = ManualGate()\n'
                                                                     '        self.last = None\n'
                                                                     '        self.ground = '
                                                                     "os.environ.get('GPSROBOT_MANUAL_GROUND') == '1'\n"
                                                                     '        self.live = '
                                                                     "(os.environ.get('GPSROBOT_MANUAL_GROUND_LIVE') "
                                                                     "== '1' if self.ground else "
                                                                     "os.environ.get('GPSROBOT_MANUAL_STAND_TEST') == "
                                                                     "'1')\n"
                                                                     "        self.label = ('MODE MANUAL GROUND LIVE' "
                                                                     "if self.live else 'MODE MANUAL GROUND DRY') if "
                                                                     "self.ground else ('MODE MANUAL STAND LIVE' if "
                                                                     "self.live else 'MODE MANUAL DRY')\n"
                                                                     '        self.pub = '
                                                                     'self.create_publisher(TwistStamped, '
                                                                     "'/gpsrobot/control/manual_stand_cmd' if "
                                                                     "self.live else '/gpsrobot/real/cmd_vel', 1)\n"
                                                                     '        self.guard = '
                                                                     'self.create_publisher(String, '
                                                                     "'/gpsrobot/control/manual_guard', 10)\n"
                                                                     '        self.create_subscription(String, '
                                                                     "'/gpsrobot/control/manual_speed_request_v1', "
                                                                     'self.on_manual, 10)\n'
                                                                     '        self.create_subscription(String, '
                                                                     "'/gpsrobot/control/stop_request', self.on_stop, "
                                                                     '10)\n'
                                                                     '        self.create_timer(0.05, self.tick)\n'
                                                                     "        self.get_logger().warning(self.label + ' "
                                                                     "| press guard v2 | AUTO isolated')\n"
                                                                     '    def on_manual(self,msg):\n'
                                                                     '        try:\n'
                                                                     '            data = json.loads(msg.data) if '
                                                                     'len(msg.data) <= 512 else None\n'
                                                                     '        except (ValueError, TypeError):\n'
                                                                     '            data = None\n'
                                                                     '        self.gate.accept(data, '
                                                                     'time.monotonic_ns())\n'
                                                                     '        self.tick()\n'
                                                                     '    def on_stop(self,msg):\n'
                                                                     "        self.gate.stop(True, 'global stop')\n"
                                                                     "        self.get_logger().warning('GLOBAL STOP "
                                                                     "latched; restart dry launch to re-enable')\n"
                                                                     '        self.tick()\n'
                                                                     '    def tick(self):\n'
                                                                     '        '
                                                                     'v,w=self.gate.output(time.monotonic_ns())\n'
                                                                     '        msg=TwistStamped()\n'
                                                                     '        '
                                                                     'msg.header.stamp=self.get_clock().now().to_msg()\n'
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
                                                                     "            self.get_logger().warning('MANUAL "
                                                                     "GUARD STOP | '+event['reason']+' | release and "
                                                                     "new press required')\n"
                                                                     '        if self.last != (v,w):\n'
                                                                     '            self.last=(v,w)\n'
                                                                     '            '
                                                                     "self.get_logger().info(f'{self.label} | "
                                                                     "v={v:+.3f} w={w:+.3f}')\n"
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
 'GPSRobot_Project/vision/gpsrobot_webrtc_server_speed_s1.py': '#!/usr/bin/env python3\n'
                                                               '"""WebRTC video and manual command dry-run. No motion '
                                                               'outputs."""\n'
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
                                                               'from aiortc import RTCConfiguration, '
                                                               'RTCPeerConnection, RTCSessionDescription, '
                                                               'VideoStreamTrack\n'
                                                               'from aiortc.mediastreams import MediaStreamError\n'
                                                               'from av import VideoFrame\n'
                                                               '\n'
                                                               'PORT = 8765\n'
                                                               "TOPIC = '/gpsrobot/camera/image_raw/compressed'\n"
                                                               'def load_token():\n'
                                                               "    directory = Path.home() / '.config' / 'gpsrobot'\n"
                                                               '    directory.mkdir(mode=0o700, parents=True, '
                                                               'exist_ok=True)\n'
                                                               "    path = directory / 'webrtc_token'\n"
                                                               '    try:\n'
                                                               '        fd = os.open(path, os.O_WRONLY | os.O_CREAT | '
                                                               'os.O_EXCL | os.O_NOFOLLOW, 0o600)\n'
                                                               '    except FileExistsError:\n'
                                                               '        pass\n'
                                                               '    else:\n'
                                                               "        with os.fdopen(fd, 'w', encoding='ascii') as "
                                                               'file:\n'
                                                               '            file.write(secrets.token_urlsafe(24) + '
                                                               "'\\n')\n"
                                                               '    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW)\n'
                                                               "    with os.fdopen(fd, 'r', encoding='ascii') as "
                                                               'file:\n'
                                                               '        info = os.fstat(file.fileno())\n'
                                                               '        if not stat.S_ISREG(info.st_mode) or '
                                                               'info.st_uid != os.getuid() or info.st_mode & 0o077:\n'
                                                               "            raise RuntimeError('Unsafe token file "
                                                               "permissions; require owner and mode 600')\n"
                                                               '        token = file.read(128).strip()\n'
                                                               "    if not re.fullmatch(r'[A-Za-z0-9_-]{32}', token):\n"
                                                               "        raise RuntimeError('Invalid WebRTC token "
                                                               "file')\n"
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
                                                               'auto '
                                                               '6px}\\nbutton{font:inherit;min-width:0;cursor:pointer}\\n#toolbar '
                                                               'button{flex:1;padding:4px;min-height:32px;font-size:12px}\\n#pad{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));grid-template-rows:repeat(3,48px);gap:5px;width:100%;max-width:520px;margin:0 '
                                                               'auto 6px}\\n#pad '
                                                               'button{touch-action:none;user-select:none;-webkit-user-select:none;font-weight:bold;font-size:14px;margin:0;padding:2px;border:1px '
                                                               'solid '
                                                               '#777;border-radius:7px;background:#343434;color:white}\\n#pad '
                                                               'button[data-dir=STOP]{background:#b91c1c;color:white}\\n#pad '
                                                               'button:disabled{opacity:.45}\\n#manual{font-size:12px;line-height:16px;min-height:32px;margin:0 '
                                                               'auto '
                                                               '6px}\\n#speedBox{width:100%;max-width:520px;margin:0 '
                                                               'auto 6px;padding:7px 9px;background:#222;border:1px '
                                                               'solid '
                                                               '#555;border-radius:7px}\\n#speedRow{display:flex;justify-content:space-between;font-size:13px;line-height:18px}\\n#speedSlider,#turnSlider{width:100%;margin:5px '
                                                               '0 '
                                                               '0;accent-color:#4ade80;touch-action:pan-x}\\n#speedSlider:disabled,#turnSlider:disabled{opacity:.55}\\n@media '
                                                               '(min-width:600px) and (orientation:landscape){\\n '
                                                               '#videoBox{float:left;width:58%;padding-bottom:43.5%;margin:0 '
                                                               '0 6px}\\n '
                                                               '#toolbar,#pad,#manual,#speedBox{width:40%;margin-left:60%;margin-right:0}\\n '
                                                               '#pad{grid-template-rows:repeat(3,44px)}\\n '
                                                               'body::after{content:"";display:block;clear:both}\\n}\\n</style><body><header><h2>MANUAL '
                                                               'SPEED S1 · DRY</h2><p id="status">Ready - MANUAL DRY '
                                                               'RUN</p><p id="stats"></p></header><div '
                                                               'id="videoBox"><video id="video" autoplay playsinline '
                                                               'muted></video></div><div id="toolbar"><button '
                                                               'id="start">START VIDEO</button><button id="stop">STOP '
                                                               'VIDEO</button></div><div id="pad"><span></span><button '
                                                               'data-dir="FORWARD">↑ TIẾN</button><span></span><button '
                                                               'data-dir="LEFT">← TRÁI</button><button '
                                                               'data-dir="STOP">STOP</button><button '
                                                               'data-dir="RIGHT">PHẢI →</button><span></span><button '
                                                               'data-dir="BACK">↓ LÙI</button><span></span></div><div '
                                                               'id="speedBox"><div id="speedRow"><label '
                                                               'for="speedSlider">TỐC ĐỘ</label><strong '
                                                               'id="speedValue">0.08 m/s</strong></div><input '
                                                               'id="speedSlider" type="range" min="8" max="25" '
                                                               'step="1" value="8" aria-label="Tốc độ tiến lùi"><div '
                                                               'id="speedRow"><label for="turnSlider">TỐC ĐỘ '
                                                               'QUAY</label><strong id="turnValue">0.40 '
                                                               'rad/s</strong></div><input id="turnSlider" '
                                                               'type="range" min="20" max="40" step="1" value="40" '
                                                               'aria-label="Tốc độ quay"></div><p id="manual">Chờ '
                                                               'video và kết nối lệnh</p><script>\\nlet pc=null, '
                                                               'ticker=null, generation=0, dc=null, seq=0, held=null, '
                                                               'lastFrame=-Infinity, lastAck=-Infinity, sentAt=new '
                                                               'Map(), lastAckSeq=-1, pressCounter=0;\\nconst '
                                                               "v=document.getElementById(\\'video\\'), "
                                                               "status=document.getElementById(\\'status\\'), "
                                                               "stats=document.getElementById(\\'stats\\');\\nconst "
                                                               "manual=document.getElementById(\\'manual\\'), "
                                                               "buttons=[...document.querySelectorAll(\\'[data-dir]\\')];\\nconst "
                                                               "speedSlider=document.getElementById(\\'speedSlider\\'), "
                                                               "speedValue=document.getElementById(\\'speedValue\\'), "
                                                               "turnSlider=document.getElementById(\\'turnSlider\\'), "
                                                               "turnValue=document.getElementById(\\'turnValue\\');\\nfunction "
                                                               "showSpeed(){speedValue.textContent=(Number(speedSlider.value)/100).toFixed(2)+\\' "
                                                               "m/s\\';}\\nspeedSlider.oninput=()=>{if(held!==null){speedSlider.value=String(held.speed); "
                                                               "}showSpeed();};\\nturnSlider.oninput=()=>{if(held!==null)turnSlider.value=String(held.turn);turnValue.textContent=(Number(turnSlider.value)/100).toFixed(2)+\\' "
                                                               "rad/s\\';};\\nfunction ready(){return "
                                                               "dc?.readyState===\\'open\\' && "
                                                               "pc?.connectionState===\\'connected\\' && "
                                                               '!document.hidden && performance.now()-lastFrame<500 && '
                                                               'performance.now()-lastAck<1000;}\\nfunction '
                                                               "send(dir){if(dc?.readyState!==\\'open\\'||dc.bufferedAmount>4096)return;const "
                                                               'id=++seq;sentAt.set(id,{time:performance.now(),dir});while(sentAt.size>64)sentAt.delete(sentAt.keys().next().value);try{dc.send(JSON.stringify({seq:id,dir,press:held?.press '
                                                               "?? pressCounter,speed:dir===\\'STOP\\'?8:(held?.speed "
                                                               "?? 8),turn:dir===\\'STOP\\'?40:(held?.turn ?? "
                                                               '40)}));}catch(e){}}\\nfunction '
                                                               "release(){held=null;speedSlider.disabled=false;turnSlider.disabled=false;send(\\'STOP\\');}\\nfunction "
                                                               'attachChannel(p){const '
                                                               "c=p.createDataChannel(\\'manual-dry\\',{ordered:false,maxRetransmits:0});dc=c;seq=0;pressCounter=0;lastAckSeq=-1;lastAck=-Infinity;sentAt.clear();c.onopen=()=>{if(dc===c)send(\\'STOP\\');};c.onclose=()=>{if(dc===c){held=null;speedSlider.disabled=false;turnSlider.disabled=false;manual.textContent=\\'Mất "
                                                               'kênh '
                                                               "lệnh\\';}};c.onmessage=e=>{if(dc!==c)return;try{const "
                                                               'm=JSON.parse(e.data);if(m.dry!==true||!Number.isInteger(m.seq)||m.seq<=lastAckSeq)return;lastAckSeq=m.seq;lastAck=performance.now();const '
                                                               "t=sentAt.get(m.seq);if(t&&t.dir!==\\'STOP\\'&&m.dir===\\'STOP\\'&&held!==null){release();}manual.textContent=m.dir+\\' "
                                                               "| L=\\'+Number(m.l).toFixed(3)+\\' "
                                                               "R=\\'+Number(m.r).toFixed(3)+\\' m/s | RTT "
                                                               "\\'+(t===undefined?\\'?\\':Math.round(lastAck-t.time))+\\' "
                                                               "ms | DRY\\';}catch(e){}};}\\nif(typeof "
                                                               "v.requestVideoFrameCallback===\\'function\\'){const "
                                                               'mark=()=>{lastFrame=performance.now();v.requestVideoFrameCallback(mark);};v.requestVideoFrameCallback(mark);}\\nfor(const '
                                                               'b of '
                                                               "buttons){b.disabled=b.dataset.dir!==\\'STOP\\';b.onpointerdown=e=>{e.preventDefault();if(b.dataset.dir===\\'STOP\\'){release();return;}if(!ready()||held!==null)return;b.setPointerCapture(e.pointerId);held={dir:b.dataset.dir,id:e.pointerId,press:++pressCounter,speed:Number(speedSlider.value),turn:Number(turnSlider.value)};speedSlider.disabled=true;turnSlider.disabled=true;send(held.dir);};for(const "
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
                                                               'function start(){stop();const g=generation;try{const '
                                                               'p=new '
                                                               "RTCPeerConnection({iceServers:[]});pc=p;status.textContent=\\'Connecting...\\';p.addTransceiver(\\'video\\',{direction:\\'recvonly\\'});attachChannel(p);p.ontrack=e=>{if(pc===p){v.srcObject=new "
                                                               "MediaStream([e.track]);v.play().catch(()=>{});}};p.onconnectionstatechange=()=>{if(pc===p)status.textContent=\\'WebRTC: "
                                                               "\\'+p.connectionState;};await "
                                                               'p.setLocalDescription(await p.createOffer());await '
                                                               'gather(p);if(g!==generation)return;const resp=await '
                                                               "fetch(location.pathname+\\'/offer\\',{method:\\'POST\\',headers:{\\'Content-Type\\':\\'application/json\\'},body:JSON.stringify(p.localDescription)});if(!resp.ok)throw "
                                                               "new Error(\\'HTTP \\'+resp.status+\\' \\'+await "
                                                               'resp.text());const answer=await '
                                                               'resp.json();if(g!==generation)return;await '
                                                               'p.setRemoteDescription(answer);let previous=0, '
                                                               'last=performance.now();ticker=setInterval(async()=>{if(pc!==p)return;try{const '
                                                               'report=await p.getStats();for(const r of '
                                                               "report.values()){if(r.type===\\'inbound-rtp\\'&&(r.kind===\\'video\\'||r.mediaType===\\'video\\')){const "
                                                               'now=performance.now();const '
                                                               "fps=((r.framesDecoded||0)-previous)*1000/Math.max(1,now-last);stats.textContent=\\'Received "
                                                               "FPS: \\'+fps.toFixed(1)+\\' | frames: "
                                                               "\\'+(r.framesDecoded||0);previous=r.framesDecoded||0;last=now;}}}catch(e){}},1000);}catch(e){if(g===generation){stop();status.textContent=\\'ERROR: "
                                                               "\\'+e.message;}}}\\ndocument.getElementById(\\'start\\').onclick=start;document.getElementById(\\'stop\\').onclick=stop;window.addEventListener(\\'pagehide\\',stop);document.addEventListener(\\'visibilitychange\\',()=>{if(document.hidden)stop();});\\n</script></body></html>'\n"
                                                               '\n'
                                                               "GROUND = os.environ.get('GPSROBOT_MANUAL_GROUND') == "
                                                               "'1'\n"
                                                               'LIVE_STAND = '
                                                               "os.environ.get('GPSROBOT_MANUAL_STAND_TEST') == '1'\n"
                                                               'LIVE_GROUND = GROUND and '
                                                               "os.environ.get('GPSROBOT_MANUAL_GROUND_LIVE') == '1'\n"
                                                               "MODE_LABEL = ('GROUND LIVE' if LIVE_GROUND else "
                                                               "'GROUND DRY') if GROUND else ('STAND LIVE' if "
                                                               "LIVE_STAND else 'DRY')\n"
                                                               'if GROUND or LIVE_STAND:\n'
                                                               "    PAGE = re.sub(r'DRY RUN|DRY', lambda _: "
                                                               'MODE_LABEL, PAGE)\n'
                                                               '\n'
                                                               '\n'
                                                               'class CameraSource(Node):\n'
                                                               '    def __init__(self):\n'
                                                               "        super().__init__('gpsrobot_webrtc_server')\n"
                                                               '        self.latest = None\n'
                                                               '        self.seq = 0\n'
                                                               '        self.active_manual = None\n'
                                                               '        self.manual_pub = '
                                                               'self.create_publisher(String, '
                                                               "'/gpsrobot/control/manual_speed_request_v1', 10)\n"
                                                               '        self.guard_sub = '
                                                               'self.create_subscription(String, '
                                                               "'/gpsrobot/control/manual_guard', self.on_guard, 10)\n"
                                                               '        self.subscription = '
                                                               'self.create_subscription(CompressedImage, TOPIC, '
                                                               'self.on_image, qos_profile_sensor_data)\n'
                                                               '\n'
                                                               '    def on_image(self, msg):\n'
                                                               '        self.seq += 1\n'
                                                               '        self.latest = (self.seq, time.monotonic(), '
                                                               'bytes(msg.data))\n'
                                                               '\n'
                                                               '    def publish_manual(self, manual, direction, '
                                                               'released=False):\n'
                                                               '        if self.active_manual is not manual or not '
                                                               'rclpy.ok():\n'
                                                               '            return\n'
                                                               '        manual.ros_seq += 1\n'
                                                               '        msg = String()\n'
                                                               "        msg.data = json.dumps({'session': "
                                                               "manual.session, 'seq': manual.ros_seq,\n"
                                                               "                               'press': manual.press, "
                                                               "'dir': direction,\n"
                                                               "                               'released': released, "
                                                               "'speed': 8 if direction == 'STOP' else manual.speed, "
                                                               "'turn': 40 if direction == 'STOP' else manual.turn, "
                                                               "'stamp_ns': time.monotonic_ns()})\n"
                                                               '        self.manual_pub.publish(msg)\n'
                                                               '\n'
                                                               '    def on_guard(self, msg):\n'
                                                               '        try:\n'
                                                               '            data = json.loads(msg.data)\n'
                                                               '            manual = self.active_manual\n'
                                                               "            if (manual is not None and data['session'] "
                                                               '== manual.session\n'
                                                               "                    and data['press'] == "
                                                               'manual.press):\n'
                                                               "                manual.stop('mode manager guard')\n"
                                                               '        except (ValueError, KeyError, TypeError):\n'
                                                               '            return\n'
                                                               '\n'
                                                               '\n'
                                                               'def decode_jpeg(data):\n'
                                                               '    image = cv2.imdecode(np.frombuffer(data, '
                                                               'dtype=np.uint8), cv2.IMREAD_COLOR)\n'
                                                               '    if image is None:\n'
                                                               '        raise MediaStreamError\n'
                                                               '    return VideoFrame.from_ndarray(image, '
                                                               "format='bgr24')\n"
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
                                                               '        await asyncio.sleep(max(0, self.next_send - '
                                                               'time.monotonic()))\n'
                                                               '        deadline = time.monotonic() + 2.0\n'
                                                               "        while self.readyState == 'live':\n"
                                                               '            now = time.monotonic()\n'
                                                               '            latest = self.source.latest\n'
                                                               '            if latest and latest[0] != self.last_seq '
                                                               'and now-latest[1] < 0.8:\n'
                                                               '                seq, stamp, data = latest\n'
                                                               '                frame = await '
                                                               'asyncio.to_thread(decode_jpeg, data)\n'
                                                               '                self.last_seq = seq\n'
                                                               '                if time.monotonic()-stamp >= 0.8:\n'
                                                               '                    continue\n'
                                                               '                if self.start is None:\n'
                                                               '                    self.start = stamp\n'
                                                               '                pts = max(self.last_pts+1, '
                                                               'int((stamp-self.start)*90000))\n'
                                                               '                frame.pts = pts\n'
                                                               '                frame.time_base = Fraction(1, 90000)\n'
                                                               '                self.last_pts = pts\n'
                                                               '                self.next_send = '
                                                               'time.monotonic()+0.04\n'
                                                               '                return frame\n'
                                                               '            if now >= deadline:\n'
                                                               "                LOG.warning('Camera frame timeout - "
                                                               "ending video track')\n"
                                                               '                raise MediaStreamError\n'
                                                               '            await asyncio.sleep(0.01)\n'
                                                               '        raise MediaStreamError\n'
                                                               '\n'
                                                               '\n'
                                                               'def tailnet_answer(sdp, ip):\n'
                                                               '    lines = sdp.splitlines()\n'
                                                               '    candidates = [line for line in lines if '
                                                               "line.startswith('a=candidate:')]\n"
                                                               '    matching = [line for line in candidates if '
                                                               'len(line.split()) >= 8 and line.split()[4] == ip]\n'
                                                               '    if not matching:\n'
                                                               "        raise RuntimeError('ICE has no Tailscale "
                                                               "candidate')\n"
                                                               "    return '\\r\\n'.join(line for line in lines if not "
                                                               "line.startswith('a=candidate:') or line in "
                                                               "matching)+'\\r\\n'\n"
                                                               '\n'
                                                               '\n'
                                                               'class DryManual:\n'
                                                               "    SPEEDS = {'FORWARD': (1,0), 'BACK': (-1,0), "
                                                               "'LEFT': (0,1), 'RIGHT': (0,-1), 'STOP': (0,0)}\n"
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
                                                               '        self.turn = 40\n'
                                                               '        source.active_manual = self\n'
                                                               '\n'
                                                               '    def wheels(self, direction):\n'
                                                               '        v,w = self.SPEEDS[direction]\n'
                                                               '        v,w = v*self.speed/100, w*self.turn/100\n'
                                                               '        return v-0.389*w/2, v+0.389*w/2\n'
                                                               '\n'
                                                               "    def set_dir(self, direction, reason='command'):\n"
                                                               '        if self.dir != direction:\n'
                                                               '            self.dir = direction\n'
                                                               '            l,r = self.wheels(direction)\n'
                                                               "            LOG.info(('MANUAL ' + MODE_LABEL) + ' | %s "
                                                               "| L=%+.3f R=%+.3f m/s | %s',direction,l,r,reason)\n"
                                                               '\n'
                                                               "    def stop(self, reason='watchdog'):\n"
                                                               '        self.needs_stop = True\n'
                                                               '        self.blocked_press = max(self.blocked_press, '
                                                               'self.press)\n'
                                                               "        self.source.publish_manual(self, 'STOP')\n"
                                                               '        if self.timer is not None:\n'
                                                               '            self.timer.cancel()\n'
                                                               '            self.timer = None\n'
                                                               "        self.set_dir('STOP',reason)\n"
                                                               '\n'
                                                               '    def on_message(self, message):\n'
                                                               '        if not isinstance(message,str) or '
                                                               'len(message)>128:\n'
                                                               '            return\n'
                                                               '        try:\n'
                                                               '            data=json.loads(message)\n'
                                                               '            seq, direction, '
                                                               "press=data['seq'],data['dir'],data['press']\n"
                                                               "            speed,turn=data['speed'],data['turn']\n"
                                                               '            if type(speed) is not int or not 8 <= '
                                                               'speed <= 25 or type(turn) is not int or not 20 <= turn '
                                                               '<= 40:\n'
                                                               "                self.stop('invalid speed')\n"
                                                               '                return\n'
                                                               '            if type(press) is not int or not 0 <= '
                                                               'press <= 2**53-1 or press < self.press:\n'
                                                               '                return\n'
                                                               '            if type(seq) is not int or seq<=self.seq '
                                                               'or seq>2**53-1 or not isinstance(direction,str) or '
                                                               'direction not in self.SPEEDS:\n'
                                                               '                return\n'
                                                               '        except (ValueError,KeyError,TypeError):\n'
                                                               '            return\n'
                                                               '        self.seq=seq\n'
                                                               "        if direction != 'STOP' and press == self.press "
                                                               'and (speed != self.speed or turn != self.turn):\n'
                                                               "            self.stop('speed changed during press')\n"
                                                               '            return\n'
                                                               "        if direction != 'STOP' and press > "
                                                               'self.press:\n'
                                                               '            self.speed, self.turn = speed, turn\n'
                                                               '        self.press=press\n'
                                                               "        requested_stop = direction == 'STOP'\n"
                                                               '        latest=self.source.latest\n'
                                                               "        if direction=='STOP':\n"
                                                               '            self.needs_stop = False\n'
                                                               '            self.blocked_press = '
                                                               'max(self.blocked_press, press)\n'
                                                               '        elif latest is None or '
                                                               'time.monotonic()-latest[1]>=0.5:\n'
                                                               "            self.stop('camera stale')\n"
                                                               "            direction='STOP'\n"
                                                               '        elif self.needs_stop or press <= '
                                                               'self.blocked_press:\n'
                                                               "            LOG.debug('Motion rejected: waiting for "
                                                               "STOP')\n"
                                                               "            direction='STOP'\n"
                                                               '        self.stop_timer()\n'
                                                               '        self.set_dir(direction)\n'
                                                               "        if direction!='STOP':\n"
                                                               '            '
                                                               'self.timer=asyncio.get_running_loop().call_later(0.5,self.stop)\n'
                                                               '        l,r=self.wheels(self.dir)\n'
                                                               '        self.source.publish_manual(self, self.dir, '
                                                               'released=requested_stop)\n'
                                                               '        if self.channel is not None and '
                                                               "self.channel.readyState=='open' and "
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
                                                               "        if channel.label!='manual-dry' or self.channel "
                                                               'is not None:\n'
                                                               '            channel.close()\n'
                                                               '            return\n'
                                                               '        self.channel=channel\n'
                                                               "        channel.on('message',self.on_message)\n"
                                                               "        channel.on('close',lambda: self.stop('channel "
                                                               "closed'))\n"
                                                               '\n'
                                                               '\n'
                                                               'async def main():\n'
                                                               '    ip = '
                                                               "subprocess.check_output(['tailscale','ip','-4'], "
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
                                                               "            raise web.HTTPForbidden(text='Only "
                                                               "configured Android device allowed')\n"
                                                               '        return web.Response(text=PAGE, '
                                                               "content_type='text/html', "
                                                               "headers={'Cache-Control':'no-store'})\n"
                                                               '\n'
                                                               '    async def offer(request):\n'
                                                               "        if request.remote != '100.69.27.41':\n"
                                                               "            raise web.HTTPForbidden(text='Only "
                                                               "configured Android device allowed')\n"
                                                               '        data = await request.json()\n'
                                                               "        if data.get('type') != 'offer' or not "
                                                               "isinstance(data.get('sdp'), str):\n"
                                                               "            raise web.HTTPBadRequest(text='Invalid "
                                                               "offer')\n"
                                                               '        async with lock:\n'
                                                               '            for previous in tuple(peers):\n'
                                                               '                await previous.close()\n'
                                                               '                peers.discard(previous)\n'
                                                               '            pc = '
                                                               'RTCPeerConnection(RTCConfiguration(iceServers=[]))\n'
                                                               '            peers.add(pc)\n'
                                                               '            dry = DryManual(source)\n'
                                                               '            pc.on("datachannel", dry.attach)\n'
                                                               "            @pc.on('connectionstatechange')\n"
                                                               '            async def connection_state():\n'
                                                               "                LOG.info('WebRTC state: %s', "
                                                               'pc.connectionState)\n'
                                                               "                if pc.connectionState != 'connected':\n"
                                                               "                    dry.stop('peer state "
                                                               "'+pc.connectionState)\n"
                                                               '                if pc.connectionState in '
                                                               "('failed','closed'):\n"
                                                               '                    if pc.connectionState != '
                                                               "'closed':\n"
                                                               '                        await pc.close()\n'
                                                               '                    peers.discard(pc)\n'
                                                               '            try:\n'
                                                               '                await '
                                                               "asyncio.wait_for(pc.setRemoteDescription(RTCSessionDescription(sdp=data['sdp'],type='offer')),15)\n"
                                                               '                pc.addTrack(RosVideoTrack(source))\n'
                                                               '                await '
                                                               'asyncio.wait_for(pc.setLocalDescription(await '
                                                               'pc.createAnswer()),15)\n'
                                                               '                sdp = '
                                                               'tailnet_answer(pc.localDescription.sdp,ip)\n'
                                                               '                return '
                                                               "web.json_response({'sdp':sdp,'type':pc.localDescription.type})\n"
                                                               '            except Exception as exc:\n'
                                                               "                LOG.exception('WebRTC setup failed')\n"
                                                               '                await pc.close()\n'
                                                               '                peers.discard(pc)\n'
                                                               '                raise '
                                                               'web.HTTPBadRequest(text=str(exc))\n'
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
                                                               "=====\\nhttp://{ip}:{PORT}/{TOKEN}\\n' + ('MANUAL "
                                                               "GROUND LIVE - supervised closed area only' if "
                                                               "LIVE_GROUND else 'MANUAL GROUND DRY - motors locked' "
                                                               "if GROUND else 'MANUAL STAND LIVE - wheels off ground "
                                                               "only' if LIVE_STAND else 'MANUAL DRY - motors "
                                                               "locked'),flush=True)\n"
                                                               '        await task\n'
                                                               '    finally:\n'
                                                               '        task.cancel()\n'
                                                               '        await '
                                                               'asyncio.gather(task,return_exceptions=True)\n'
                                                               '        for pc in tuple(peers):\n'
                                                               '            await pc.close()\n'
                                                               '        if runner:\n'
                                                               '            await runner.cleanup()\n'
                                                               '        source.destroy_node()\n'
                                                               '        if rclpy.ok():\n'
                                                               '            rclpy.shutdown()\n'
                                                               '\n'
                                                               "if __name__=='__main__':\n"
                                                               '    '
                                                               "logging.basicConfig(level=logging.INFO,format='%(levelname)s "
                                                               "%(message)s')\n"
                                                               '    try:\n'
                                                               '        asyncio.run(main())\n'
                                                               '    except KeyboardInterrupt:\n'
                                                               '        pass\n'}
FIRMWARE = '#include <Arduino.h>\n#include <math.h>\n#include <stdio.h>\n#include <string.h>\n\n// GPSRobot 2WD USB V2\n// Hardware parameters inherited from the supplied trajectory code.\n\nconstexpr int pwm1Pin = 5, in11 = 2, in12 = 4;\nconstexpr int pwm2Pin = 15, in21 = 23, in22 = 22;\nconstexpr int enc1A = 32, enc1B = 14;\nconstexpr int enc2A = 13, enc2B = 26;\n\nconstexpr float wheelDiameter = 0.20f;\nconstexpr float wheelTrack = 0.389f;\nconstexpr float countsPerRev = 998.4f;\n\nconstexpr int encoderSign1 = -1, encoderSign2 = -1;\nconstexpr int motorSign1 = 1, motorSign2 = 1;\n\nconstexpr float kp1 = 0.09026f, ki1 = 0.25189f;\nconstexpr float kp2 = 0.10667f, ki2 = 0.39373f;\nconstexpr float ffOffset1 = 15.0f, ffOffset2 = 18.0f;\nconstexpr float ffSlope1 = 0.50f, ffSlope2 = 0.60f;\n\nconstexpr int maxPwm = 60;\nconstexpr int maxPiPwm = 40; // Provisional supervised-load-test ceiling\nconstexpr float loadAssistMaxPwm = 12.0f;\nconstexpr int minTestPwm = 20, maxTestPwm = 60;\nconstexpr unsigned long testDurationMs = 650;\nconstexpr unsigned long watchdogMs = 400;\n\nconstexpr float maxBodyV = 0.25f;\nconstexpr float maxBodyW = 0.40f;\nconstexpr float maxWheelV = 0.25f;\nconstexpr float maxAccel = 0.40f;\n\nportMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;\n\nvolatile int32_t count1 = 0, count2 = 0;\nvolatile uint8_t state1 = 0, state2 = 0;\n\n// Quadrature convention inherited from original motor code.\nconst int8_t steps[16] = {\n    0, 1, -1, 0,\n    -1, 0, 0, 1,\n    1, 0, 0, -1,\n    0, -1, 1, 0\n};\n\nvoid IRAM_ATTR encoder1Isr() {\n    uint8_t next = (digitalRead(enc1A) << 1) | digitalRead(enc1B);\n\n    portENTER_CRITICAL_ISR(&encoderMux);\n    count1 += steps[(state1 << 2) | next];\n    state1 = next;\n    portEXIT_CRITICAL_ISR(&encoderMux);\n}\n\nvoid IRAM_ATTR encoder2Isr() {\n    uint8_t next = (digitalRead(enc2A) << 1) | digitalRead(enc2B);\n\n    portENTER_CRITICAL_ISR(&encoderMux);\n    count2 += steps[(state2 << 2) | next];\n    state2 = next;\n    portEXIT_CRITICAL_ISR(&encoderMux);\n}\n\nvoid getCounts(int32_t &a, int32_t &b) {\n    portENTER_CRITICAL(&encoderMux);\n    a = count1;\n    b = count2;\n    portEXIT_CRITICAL(&encoderMux);\n}\n\nenum Mode { IDLE, ARMED, RUN, TEST };\nMode mode = IDLE;\n\nfloat requested1 = 0, requested2 = 0;\nfloat target1 = 0, target2 = 0;\nfloat rpm1 = 0, rpm2 = 0;\nfloat integral1 = 0, integral2 = 0;\n\nint duty1 = 0, duty2 = 0;\nint testMotor = 0, testPwm = 0;\nint32_t testStartCount = 0;\n\nunsigned long lastCommandMs = 0;\nunsigned long testStartMs = 0;\nunsigned long lastControlMs = 0;\nunsigned long stall1At = 0, stall2At = 0;\n\nvoid drive(int pwmPin, int inA, int inB, int direction, int duty) {\n    analogWrite(pwmPin, 0);\n\n    if (direction == 0 || duty <= 0) {\n        digitalWrite(inA, LOW);\n        digitalWrite(inB, LOW);\n        return;\n    }\n\n    digitalWrite(inA, direction > 0 ? HIGH : LOW);\n    digitalWrite(inB, direction < 0 ? HIGH : LOW);\n    analogWrite(pwmPin, constrain(duty, 0, maxPwm));\n}\n\nvoid stopRobot() {\n    drive(pwm1Pin, in11, in12, 0, 0);\n    drive(pwm2Pin, in21, in22, 0, 0);\n\n    mode = IDLE;\n    requested1 = requested2 = target1 = target2 = 0;\n    integral1 = integral2 = 0;\n    duty1 = duty2 = testMotor = testPwm = 0;\n    stall1At = stall2At = 0;\n}\n\nvoid status() {\n    int32_t a, b;\n    getCounts(a, b);\n\n    Serial.printf(\n        "STATE,mode=%d,count1=%ld,count2=%ld,"\n        "rpm1=%.2f,rpm2=%.2f,pwm1=%d,pwm2=%d\\n",\n        (int)mode, (long)a, (long)b,\n        rpm1, rpm2, duty1, duty2\n    );\n}\n\nvoid finishTest() {\n    int motor = testMotor;\n    int pwm = testPwm;\n\n    int32_t a, b;\n    getCounts(a, b);\n\n    long delta = (long)((motor == 1 ? a : b) - testStartCount);\n\n    stopRobot();\n\n    Serial.printf(\n        "RESULT TEST%d pwm=%d deltaCount=%ld STOPPED\\n",\n        motor, pwm, delta\n    );\n}\n\nvoid startTest(int motor, int pwm) {\n    if (mode != IDLE) {\n        Serial.println("ERR BUSY");\n        return;\n    }\n\n    if (pwm < minTestPwm || pwm > maxTestPwm) {\n        Serial.println("ERR PWM_RANGE_20_TO_60");\n        return;\n    }\n\n    int32_t a, b;\n    getCounts(a, b);\n\n    testStartCount = motor == 1 ? a : b;\n    testMotor = motor;\n    testPwm = pwm;\n    testStartMs = millis();\n    mode = TEST;\n\n    duty1 = motor == 1 ? pwm : 0;\n    duty2 = motor == 2 ? pwm : 0;\n\n    drive(pwm1Pin, in11, in12, motor == 1 ? motorSign1 : 0, duty1);\n    drive(pwm2Pin, in21, in22, motor == 2 ? motorSign2 : 0, duty2);\n\n    Serial.printf("OK TEST%d PWM=%d DURATION=650ms\\n", motor, pwm);\n}\n\nfloat approach(float current, float goal, float step) {\n    if (current < goal - step) return current + step;\n    if (current > goal + step) return current - step;\n    return goal;\n}\n\nint wheelPI(\n    float speed, float measured,\n    float kp, float ki,\n    float offset, float slope,\n    float &integral, float dt, bool allowAssist\n) {\n    if (fabsf(speed) < 0.002f) {\n        integral = 0;\n        return 0;\n    }\n\n    int direction = speed > 0 ? 1 : -1;\n\n    if (direction * measured < -8.0f) {\n        integral = 0;\n        return 0;\n    }\n\n    float targetRpm = fabsf(speed) * 60.0f / (PI * wheelDiameter);\n    float error = targetRpm - direction * measured;\n\n    float ff = offset * fminf(targetRpm / 3.0f, 1.0f)\n               + slope * targetRpm;\n\n    // Extra proportional load compensation; zero at or above target speed.\n    // Fade in at low target RPM and include it in anti-windup.\n    float deficit = constrain(error / targetRpm, 0.0f, 1.0f);\n    float loadAssist = allowAssist ? loadAssistMaxPwm * deficit * fminf(targetRpm / 3.0f, 1.0f) : 0.0f;\n    float candidate = constrain(\n        integral + ki * error * dt, -60.0f, 60.0f\n    );\n\n    float raw = ff + loadAssist + kp * error + candidate;\n\n    if (!((raw > maxPiPwm && error > 0) ||\n          (raw < 0 && error < 0))) {\n        integral = candidate;\n    }\n\n    return (int)constrain(\n        ff + loadAssist + kp * error + integral, 0.0f, (float)maxPiPwm\n    );\n}\n\nvoid updateControl() {\n    unsigned long now = millis();\n    unsigned long deltaMs = now - lastControlMs;\n\n    if (deltaMs < 20) return;\n    lastControlMs = now;\n\n    static int32_t previous1 = 0, previous2 = 0;\n\n    int32_t c1, c2;\n    getCounts(c1, c2);\n\n    int32_t d1 = c1 - previous1;\n    int32_t d2 = c2 - previous2;\n    previous1 = c1;\n    previous2 = c2;\n\n    float dt = deltaMs * 0.001f;\n\n    float sample1 = encoderSign1 * d1 * 60.0f / (countsPerRev * dt);\n    float sample2 = encoderSign2 * d2 * 60.0f / (countsPerRev * dt);\n\n    rpm1 += 0.4f * (sample1 - rpm1);\n    rpm2 += 0.4f * (sample2 - rpm2);\n\n    if (deltaMs > 250 && mode != IDLE) {\n        stopRobot();\n        Serial.println("FAULT CONTROL_DELAY");\n        return;\n    }\n\n    if (mode == TEST) {\n        if (now - testStartMs >= testDurationMs) finishTest();\n        return;\n    }\n\n    if (mode == IDLE) return;\n\n    if (now - lastCommandMs > watchdogMs) {\n        stopRobot();\n        Serial.println("WATCHDOG STOP");\n        return;\n    }\n\n    if (fabsf(rpm1) > 120 || fabsf(rpm2) > 120) {\n        stopRobot();\n        Serial.println("FAULT RPM_LIMIT");\n        return;\n    }\n\n    if (mode == ARMED) return;\n\n    float oldTarget1 = target1, oldTarget2 = target2;\n    target1 = approach(target1, requested1, maxAccel * dt);\n    target2 = approach(target2, requested2, maxAccel * dt);\n    if (oldTarget1 * target1 <= 0.0f) integral1 = 0.0f;\n    if (oldTarget2 * target2 <= 0.0f) integral2 = 0.0f;\n\n    duty1 = wheelPI(\n        target1, rpm1, kp1, ki1,\n        ffOffset1, ffSlope1, integral1, dt,\n        requested1 * target1 > 0.0f && fabsf(requested1) >= fabsf(target1)\n    );\n\n    duty2 = wheelPI(\n        target2, rpm2, kp2, ki2,\n        ffOffset2, ffSlope2, integral2, dt,\n        requested2 * target2 > 0.0f && fabsf(requested2) >= fabsf(target2)\n    );\n\n\n    int direction1 = target1 > 0 ? motorSign1 :\n                     target1 < 0 ? -motorSign1 : 0;\n\n    int direction2 = target2 > 0 ? motorSign2 :\n                     target2 < 0 ? -motorSign2 : 0;\n\n    drive(pwm1Pin, in11, in12, direction1, duty1);\n    drive(pwm2Pin, in21, in22, direction2, duty2);\n\n    bool stalled1 = fabsf(target1) >= 0.012f &&\n                    duty1 > 0 && fabsf(rpm1) < 0.7f;\n\n    bool stalled2 = fabsf(target2) >= 0.012f &&\n                    duty2 > 0 && fabsf(rpm2) < 0.7f;\n\n    if (stalled1) {\n        if (!stall1At) stall1At = now;\n    } else {\n        stall1At = 0;\n    }\n\n    if (stalled2) {\n        if (!stall2At) stall2At = now;\n    } else {\n        stall2At = 0;\n    }\n\n    if ((stall1At && now - stall1At > 700) ||\n        (stall2At && now - stall2At > 700)) {\n        stopRobot();\n        Serial.println("FAULT ENCODER_OR_STALL");\n    }\n}\n\nvoid command(const char *s) {\n    if (strcmp(s, "PING") == 0) {\n        Serial.println("PONG GPSROBOT_MANUAL_SPEED_S1");\n        return;\n    }\n\n    if (strcmp(s, "STATUS") == 0) {\n        status();\n        return;\n    }\n\n    if (strcmp(s, "STOP") == 0) {\n        stopRobot();\n        Serial.println("OK STOP");\n        return;\n    }\n\n    if (strcmp(s, "ARM") == 0) {\n        if (mode == TEST) {\n            Serial.println("ERR BUSY");\n            return;\n        }\n\n        stopRobot();\n        mode = ARMED;\n        lastCommandMs = millis();\n\n        Serial.println("OK ARM");\n        return;\n    }\n\n    if (strncmp(s, "TEST1 ", 6) == 0 ||\n        strncmp(s, "TEST2 ", 6) == 0) {\n\n        int motor = s[4] - \'0\';\n        int pwm = 0;\n        char extra = 0;\n\n        if (sscanf(s + 6, "%d %c", &pwm, &extra) != 1) {\n            Serial.println("ERR TEST_FORMAT");\n            return;\n        }\n\n        startTest(motor, pwm);\n        return;\n    }\n\n    if (strncmp(s, "V=", 2) == 0) {\n        if (mode != ARMED && mode != RUN) {\n            Serial.println("ERR NOT_ARMED");\n            return;\n        }\n\n        float v, w;\n        char extra = 0;\n\n        if (sscanf(s + 2, "%f,%f %c", &v, &w, &extra) != 2 ||\n            !isfinite(v) || !isfinite(w)) {\n            stopRobot();\n            Serial.println("ERR BAD_VELOCITY");\n            return;\n        }\n\n        if (fabsf(v) > maxBodyV || fabsf(w) > maxBodyW) {\n            stopRobot();\n            Serial.println("ERR BODY_LIMIT");\n            return;\n        }\n\n        float left = v - 0.5f * wheelTrack * w;\n        float right = v + 0.5f * wheelTrack * w;\n\n        if (fabsf(left) > maxWheelV ||\n            fabsf(right) > maxWheelV) {\n            stopRobot();\n            Serial.println("ERR WHEEL_LIMIT");\n            return;\n        }\n\n        requested1 = left;\n        requested2 = right;\n\n        lastCommandMs = millis();\n        mode = RUN;\n\n        Serial.println("OK V");\n        return;\n    }\n\n    Serial.println("ERR UNKNOWN_COMMAND");\n}\n\nvoid readCommands() {\n    static char line[64];\n    static size_t len = 0;\n    static bool overflow = false;\n\n    while (Serial.available()) {\n        char c = (char)Serial.read();\n\n        if (c == \'\\r\') continue;\n\n        if (c == \'\\n\') {\n            if (overflow) {\n                stopRobot();\n                Serial.println("ERR LONG_LINE");\n            } else if (len) {\n                line[len] = 0;\n                command(line);\n            }\n\n            len = 0;\n            overflow = false;\n        } else if (!overflow) {\n            if (len < sizeof(line) - 1) {\n                line[len++] = c;\n            } else {\n                overflow = true;\n            }\n        }\n    }\n}\n\nvoid setup() {\n    pinMode(pwm1Pin, OUTPUT);\n    pinMode(in11, OUTPUT);\n    pinMode(in12, OUTPUT);\n\n    pinMode(pwm2Pin, OUTPUT);\n    pinMode(in21, OUTPUT);\n    pinMode(in22, OUTPUT);\n\n    stopRobot();\n\n    pinMode(enc1A, INPUT_PULLUP);\n    pinMode(enc1B, INPUT_PULLUP);\n    pinMode(enc2A, INPUT_PULLUP);\n    pinMode(enc2B, INPUT_PULLUP);\n\n    state1 = (digitalRead(enc1A) << 1) | digitalRead(enc1B);\n    state2 = (digitalRead(enc2A) << 1) | digitalRead(enc2B);\n\n    attachInterrupt(digitalPinToInterrupt(enc1A), encoder1Isr, CHANGE);\n    attachInterrupt(digitalPinToInterrupt(enc1B), encoder1Isr, CHANGE);\n    attachInterrupt(digitalPinToInterrupt(enc2A), encoder2Isr, CHANGE);\n    attachInterrupt(digitalPinToInterrupt(enc2B), encoder2Isr, CHANGE);\n\n    Serial.begin(115200);\n    lastControlMs = millis();\n\n    Serial.println("GPSROBOT_USB_V2 READY STOPPED");\n    Serial.println("MANUAL_SPEED_S1 V_MAX=0.25 W_MAX=0.40 PI_MAX=40 ASSIST_MAX=12");\n}\n\nvoid loop() {\n    readCommands();\n    updateControl();\n}\n'

def prepare(home):
    home=Path(home)
    os.umask(0o077)
    for name,digest in EXPECTED.items():
        p=home/name
        if not p.is_file() or hashlib.sha256(p.read_bytes()).hexdigest()!=digest:
            raise RuntimeError('Version mismatch; no changes made: '+str(p))
    for name,s in FILES.items():
        p=home/name
        if p.exists(): raise RuntimeError('Profile already exists; no changes made: '+str(p))
        if p.suffix=='.py': compile(s,str(p),'exec')
        if p.suffix=='.sh': subprocess.run(['bash','-n'],input=s,text=True,check=True)
    cli=shutil.which('arduino-cli')
    if not cli: raise RuntimeError('arduino-cli not found')
    root=home/'GPSRobot_Backups'/('MANUAL_SPEED_S1_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    root.mkdir(parents=True,mode=0o700)
    sketch=root/'GPSRobot_USB_V2'; sketch.mkdir()
    (sketch/'GPSRobot_USB_V2.ino').write_text(FIRMWARE,encoding='utf-8')
    print('Candidate:',sketch,flush=True)
    subprocess.run([cli,'compile','--fqbn','esp32:esp32:esp32',str(sketch)],check=True)
    written=[]
    try:
        for name,s in FILES.items():
            p=home/name
            with p.open('x',encoding='utf-8') as f:
                written.append(p); f.write(s)
            if p.read_text(encoding='utf-8')!=s: raise RuntimeError('Write verification failed: '+str(p))
    except BaseException:
        for p in reversed(written): p.unlink(missing_ok=True)
        raise
    print('===== MANUAL SPEED S1 COMPILE AND PREPARE SUCCESS =====')
    print('Candidate:',sketch)
    print('Original MANUAL files untouched. NO UPLOAD. Keep motor power OFF.')
    print('New profile: bash ~/GPSRobot_Project/launch/gpsrobot_manual_speed.sh live GROUND')
    print('DRY profile: bash ~/GPSRobot_Project/launch/gpsrobot_manual_speed.sh dry')

if __name__=='__main__':
    try: prepare(Path.home())
    except Exception as e: sys.exit('ERROR: '+str(e))
