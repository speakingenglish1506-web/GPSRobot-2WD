from pathlib import Path
from datetime import datetime
import shutil
import py_compile

home = Path.home()
root = home / 'GPSRobot_Project'
launch = root / 'launch/gpsrobot_real_all.launch.py'
receiver = root / 'firebase/gpsrobot_firebase_bench_dry.py'
android = home / 'AndroidStudioProjects/GPSRobot/app/src/main/java/com/example/gpsrobot'
sender = android / 'FirebaseCommandSender.kt'
activity = android / 'MainActivity.kt'
code = '''#!/usr/bin/env python3
"""Dry-run only: never publishes real motor commands."""
import time
import math
import rclpy
from geometry_msgs.msg import TwistStamped
from gpsrobot_firebase_waypoints_real import (
    RealWaypointReceiver, validate_route, Firebase, load_firebase_credentials,
    COMMAND_PATH, RESULT_PATH,
)


def fresh(command):
    t = command.get('created_at')
    return (type(t) in (int, float) and math.isfinite(t)
            and -1000 <= time.time()*1000-t <= 5000)


def main():
    key, email, password = load_firebase_credentials()
    try:
        fb = Firebase(key, email, password)
    finally:
        del password
    initial = fb.get(COMMAND_PATH)
    seen = {initial.get('id')} if isinstance(initial, dict) and isinstance(initial.get('id'), str) else set()
    rclpy.init()
    node = RealWaypointReceiver()
    pub = node.create_publisher(TwistStamped, '/gpsrobot/bench/motor_dry_run', 10)
    ready = False
    deadline = 0.0
    lastRead = 0.0
    node.get_logger().info('BENCH DRY RUN: no real motor output')
    def output(v):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'bench_robot'
        msg.twist.linear.x = v
        pub.publish(msg)
    try:
        while rclpy.ok():
            if deadline and (time.monotonic() >= deadline or time.monotonic()-lastRead > 0.6):
                deadline = 0.0
                output(0.0)
                node.get_logger().info('BENCH DRY STOP: timeout or polling gap')
            try:
                cmd = fb.get(COMMAND_PATH)
            except Exception as exc:
                deadline = 0.0
                ready = False
                output(0.0)
                node.get_logger().warning('Firebase read failed: ' + type(exc).__name__)
                time.sleep(.25)
                continue
            now = time.monotonic()
            if deadline and (now >= deadline or now-lastRead > .6):
                deadline = 0.0
                output(0.0)
                node.get_logger().info('BENCH DRY STOP: timeout or polling gap')
            lastRead = now
            if isinstance(cmd, dict):
                ident = cmd.get('id')
                if isinstance(ident, str) and ident and ident not in seen:
                    seen.add(ident)
                    action = cmd.get('action')
                    deadline = 0.0
                    output(0.0)
                    accepted = False
                    outcome = 'REJECTED_BENCH_COMMAND'
                    if action == 'STOP':
                        ready = False
                        outcome = 'BENCH_DRY_STOPPED'
                        accepted = True
                    elif not fresh(cmd):
                        ready = False
                        outcome = 'REJECTED_STALE_COMMAND'
                    elif action == 'WAYPOINTS':
                        outcome, coords = validate_route(cmd)
                        ready = outcome == 'ROUTE_RECEIVED_REAL'
                        if ready:
                            node.publish_route(coords)
                            outcome = 'BENCH_ROUTE_RECEIVED'
                            accepted = True
                    elif action == 'START':
                        if ready:
                            deadline = time.monotonic() + 3.0
                            outcome = 'BENCH_DRY_START_ACCEPTED'
                            accepted = True
                        else:
                            outcome = 'REJECTED_NO_NEW_BENCH_ROUTE'
                        ready = False
                    else:
                        ready = False
                    node.get_logger().info(str(action) + ': ' + outcome)
                    try:
                        fb.put(RESULT_PATH, {'id': ident, 'action': action,
                            'validation': 'VALID' if accepted else 'REJECTED',
                            'outcome': outcome, 'executed': False,
                            'received': accepted, 'updated_at': {'.sv': 'timestamp'}})
                    except Exception:
                        deadline = 0.0
                        ready = False
                        output(0.0)
            output(.08 if deadline and time.monotonic() < deadline and time.monotonic()-lastRead <= .6 else 0.0)
            time.sleep(.1)
    finally:
        output(0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
'''

def replace_once(s, old, new):
    if s.count(old) != 1:
        raise SystemExit('Unexpected source; no changes: ' + old[:90])
    return s.replace(old, new, 1)

if receiver.exists():
    raise SystemExit('Dry-run receiver already exists; no changes.')
l = replace_once(launch.read_text(), "_python('firebase-real-waypoints', FIREBASE / 'gpsrobot_firebase_waypoints_real.py')", "_python('firebase-real-waypoints', FIREBASE / 'gpsrobot_firebase_bench_dry.py')")
s = sender.read_text()
s = replace_once(s, 'valid && executed && outcome == expectedOutcome,', '''valid && ((executed && outcome == expectedOutcome) ||
                         (action == "WAYPOINTS" && outcome == "BENCH_ROUTE_RECEIVED") ||
                         (action == "START" && outcome == "BENCH_DRY_START_ACCEPTED") ||
                         (action == "STOP" && outcome == "BENCH_DRY_STOPPED")),''')
a = activity.read_text()
a = replace_once(a, '"ROS 2 đã xác nhận ${newRoute.size} waypoint. Có thể nhấn START."', '"BENCH: đã nhận ${newRoute.size} waypoint. START kiểm thử ảo."')
a = replace_once(a, '"ROS 2 xác nhận RUNNING (mô phỏng)"', '"BENCH DRY: đã nhận START, tối đa 3 giây, không chạy động cơ"')
if a.count('"ROS 2 xác nhận STOPPED"') != 2:
    raise SystemExit('Unexpected STOP UI; no changes')
a = a.replace('"ROS 2 xác nhận STOPPED"', '"BENCH DRY: đã nhận STOP"')
compile(code, str(receiver), 'exec')
compile(l, str(launch), 'exec')
tag = datetime.now().strftime('%Y%m%d_%H%M%S')
for p in (launch, sender, activity):
    shutil.copy2(p, p.with_name(p.name + '.bak_bench_' + tag))
receiver.write_text(code)
for p, data in ((launch,l),(sender,s),(activity,a)):
    p.write_text(data)
print('Installed BENCH DRY only. Motors remain locked. Backups suffix:', tag)
