#!/usr/bin/env python3
from pathlib import Path
import datetime
import shutil
import sys

CODE = '''#!/usr/bin/env python3
"""Bounded stand test, virtual pose only; never outdoor navigation."""
import os, sys, time, math
from pathlib import Path
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Path as RosPath
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from gpsrobot_firebase_waypoints_real import (RealWaypointReceiver, validate_route,
    Firebase, load_firebase_credentials, COMMAND_PATH, RESULT_PATH)
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'navigation/real'))
from rpp_bench_test import Bench
from rpp_real_preview import CFG

LIVE = os.environ.get('GPSROBOT_BENCH_MOTORS') == '1'
CFG.update(max_linear_velocity=.08, max_angular_velocity=.20, max_wheel_velocity=.12)

def fresh(cmd):
    t = cmd.get('created_at')
    return type(t) in (int,float) and math.isfinite(t) and -1000 <= time.time()*1000-t <= 5000

def main():
    key,email,password = load_firebase_credentials()
    try: fb = Firebase(key,email,password)
    finally: del password
    initial = fb.get(COMMAND_PATH)
    seen = {initial.get('id')} if isinstance(initial,dict) else set()
    rclpy.init()
    node = RealWaypointReceiver()
    pub = node.create_publisher(TwistStamped, '/gpsrobot/real/cmd_vel' if LIVE else '/gpsrobot/bench/motor_dry_run', 1)
    plan = None
    routeStamp = None
    ready = False
    deadline = 0.
    lastRead = 0.
    lastStep = 0.
    def onPath(msg):
        nonlocal plan,ready,deadline
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        if routeStamp is None or stamp < routeStamp: return
        if deadline: # Any path update while moving cancels authorization.
            deadline = 0.; ready = False; plan = None
            return
        if not ready: return
        if msg.header.frame_id != 'map' or any(p.header.frame_id not in ('','map') for p in msg.poses):
            ready = False; plan = None; return
        try: plan = Bench([(p.pose.position.x,p.pose.position.y) for p in msg.poses])
        except (ValueError,IndexError,ArithmeticError):
            plan = None; ready = False
    qos = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
    sub = node.create_subscription(RosPath,'/gpsrobot/real/processed_path',onPath,qos)
    def output(v,w):
        msg = TwistStamped(); msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link' if LIVE else 'bench_robot'
        msg.twist.linear.x = float(v); msg.twist.angular.z = float(w)
        pub.publish(msg)
    def stop():
        nonlocal ready,deadline,plan
        ready=False; deadline=0.; plan=None
        # Cease publishing after zero: existing bridge stops on stale command.
        output(0.,0.)
    node.get_logger().warning('BENCH RPP: '+('MOTOR OUTPUT ENABLED' if LIVE else 'DRY ONLY'))
    try:
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=0.)
            try: cmd=fb.get(COMMAND_PATH)
            except Exception:
                stop(); time.sleep(.1); continue
            now=time.monotonic()
            if deadline and (now >= deadline or now-lastRead > .25): stop()
            lastRead=now
            if not isinstance(cmd,dict): stop(); time.sleep(.05); continue
            ident=cmd.get('id')
            if isinstance(ident,str) and ident and ident not in seen:
                seen.add(ident)
                action=cmd.get('action'); accepted=False
                if action=='START' and fresh(cmd) and ready and plan is not None and not deadline:
                    ready=False; deadline=now+3.; lastStep=now
                    outcome='BENCH_DRY_START_ACCEPTED'; accepted=True
                else:
                    stop(); outcome='REJECTED_BENCH_COMMAND'
                    if action=='STOP': outcome='BENCH_DRY_STOPPED'; accepted=True
                    elif action=='WAYPOINTS' and fresh(cmd):
                        outcome,coords=validate_route(cmd)
                        if outcome=='ROUTE_RECEIVED_REAL':
                            routeStamp=node.get_clock().now().nanoseconds
                            ready=True; node.publish_route(coords)
                            outcome='BENCH_ROUTE_RECEIVED'; accepted=True
                    elif action=='START': outcome='REJECTED_NO_NEW_BENCH_PATH'
                node.get_logger().info(str(action)+': '+outcome)
                try: fb.put(RESULT_PATH,dict(id=ident,action=action,validation='VALID' if accepted else 'REJECTED',outcome=outcome,executed=False,received=accepted,updated_at={'.sv':'timestamp'}))
                except Exception: stop()
            rclpy.spin_once(node,timeout_sec=0.)
            now=time.monotonic()
            if deadline:
                if now>=deadline or now-lastRead>.25 or plan is None: stop()
                else:
                    plan.step(min(.1,max(0.,now-lastStep))); lastStep=now
                    v,w=plan.v,plan.w
                    if plan.done or not all(math.isfinite(x) for x in (v,w)) or abs(v)>.080001 or abs(w)>.200001 or max(abs(v-.1945*w),abs(v+.1945*w))>.120001:
                        stop()
                    else:
                        output(v,w)
                        node.get_logger().info(f'BENCH RPP v={v:.4f} w={w:.4f}')
            time.sleep(.05)
    finally:
        try: stop()
        finally:
            node.destroy_node()
            if rclpy.ok(): rclpy.shutdown()
if __name__=='__main__': main()
'''

def main():
    root=Path.home()/'GPSRobot_Project'
    launch=root/'launch/gpsrobot_real_all.launch.py'
    target=root/'firebase/gpsrobot_firebase_bench_dry.py'
    activity=Path.home()/'AndroidStudioProjects/GPSRobot/app/src/main/java/com/example/gpsrobot/MainActivity.kt'
    a=activity.read_text()
    oldLabel='BENCH DRY: đã nhận START, tối đa 3 giây, không chạy động cơ'
    assert a.count(oldLabel)==1, 'Unexpected Android label; no changes'
    a=a.replace(oldLabel,'BENCH: đã nhận START (tối đa 3 giây). Kiểm tra chế độ động cơ trên laptop.')
    a=a.replace('START kiểm thử ảo.','START kiểm thử BENCH; kiểm tra chế độ trên laptop.')
    old=target.read_text(); l=launch.read_text()
    assert 'BENCH DRY RUN: no real motor output' in old, 'Expected installed V2; no changes'
    assert l.count("'enable_motors:=false'")==1, 'Unexpected launcher; no changes'
    assert "FIREBASE / 'gpsrobot_firebase_bench_dry.py'" in l
    new=l.replace("'enable_motors:=false'", "'enable_motors:=' + ('true' if os.environ.get('GPSROBOT_BENCH_MOTORS') == '1' else 'false')")
    new=new.replace("LogInfo(msg='MOTORS LOCKED: enable_motors=false; Global EKF TF disabled.'),", "LogInfo(msg='BENCH MOTORS=' + os.environ.get('GPSROBOT_BENCH_MOTORS', '0') + '; Global EKF TF disabled.'),")
    # Keep the Android acknowledgment honest; it acknowledges receipt only.
    compile(CODE,str(target),'exec'); compile(new,str(launch),'exec')
    tag=datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    for p in (launch,target,activity): shutil.copy2(p,p.with_name(p.name+'.bak_rpp_'+tag))
    target.write_text(CODE); launch.write_text(new); activity.write_text(a)
    print('BENCH RPP installed; default DRY. Backup suffix:',tag)
if __name__=='__main__': main()
