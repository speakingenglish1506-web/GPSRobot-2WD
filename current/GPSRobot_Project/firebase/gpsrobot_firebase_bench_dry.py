#!/usr/bin/env python3
"""Bounded stand test, virtual pose only; never outdoor navigation."""
import os, sys, time, math, threading, queue
from pathlib import Path
import rclpy
from geometry_msgs.msg import TwistStamped, PoseWithCovarianceStamped
from std_msgs.msg import String
from nav_msgs.msg import Path as RosPath, Odometry
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from gpsrobot_firebase_waypoints_real import (RealWaypointReceiver, validate_route,
    Firebase, load_firebase_credentials, COMMAND_PATH, RESULT_PATH)
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'navigation/real'))
from rpp_bench_test import Bench
from rpp_real_preview import CFG, candidate, wrap

LIVE = os.environ.get('GPSROBOT_BENCH_MOTORS') == '1'
CFG.update(max_linear_velocity=.08, max_angular_velocity=.20, max_wheel_velocity=.12)
# Explicit stand test only. Never use with wheels on the ground.
if LIVE and os.environ.get('GPSROBOT_HEADING_STAND_TEST') != '1':
    raise SystemExit('Motor output requires explicit HEADING_STAND_TEST authorization')
STAND_SECONDS = 60.0
FIREBASE_LEASE_SECONDS = 2.0 if LIVE else 1.0
MODE = 'STAND MOTORS' if LIVE else 'DRY ONLY' 
HEADING = True
if os.environ.get('GPSROBOT_BENCH_HEADING_DEG') is not None:
    raise SystemExit('Remove obsolete manual heading environment variable')

class HeadingTest:
    def __init__(self, bench, yawAtStart):
        self.bench = bench
        self.yawAtStart = yawAtStart
        a,b = bench.plan.p[:2]
        self.pathYaw = math.atan2(b[1]-a[1],b[0]-a[0])
        self.aligning = False

    def step(self, yaw):
        delta = wrap(yaw-self.yawAtStart)
        heading = wrap(yaw)
        err = wrap(self.pathYaw-heading)
        if self.bench.plan.corners:
            return 0.,0.,err,delta,'SHARP_CORNER_ROUTE_NOT_SUPPORTED'
        if self.aligning:
            self.aligning = abs(err)>math.radians(8.)
        else:
            self.aligning = abs(err)>math.radians(20.)
        if self.aligning:
            return 0.,max(-.20,min(.20,.8*err)),err,delta,'ALIGN'
        v,w,status = candidate(self.bench.plan,(self.bench.x,self.bench.y),heading,0.)
        return v,w,err,delta,status


def fresh(cmd):
    t = cmd.get('created_at')
    return type(t) in (int,float) and math.isfinite(t) and -1000 <= time.time()*1000-t <= 5000

def main():
    key,email,password = load_firebase_credentials()
    try:
        fb = Firebase(key,email,password)
        ackFb = Firebase(key,email,password)
    finally: del password
    initial = fb.get(COMMAND_PATH)
    seen = {initial.get('id')} if isinstance(initial,dict) else set()
    rclpy.init()
    node = RealWaypointReceiver()
    pub = node.create_publisher(TwistStamped, '/gpsrobot/real/cmd_vel' if LIVE else '/gpsrobot/bench/motor_dry_run', 1)
    stopPub = node.create_publisher(String, '/gpsrobot/control/stop_request', 10)
    plan = None
    routeStamp = None
    routeReceivedAt = 0.
    ready = False
    deadline = 0.
    lastRead = time.monotonic()
    lastStep = 0.
    yawSample = None
    yawReceived = 0.
    headingTest = None
    lastHeadingLog = 0.
    lastMotorState = 0.
    motorMode = None
    motorFault = False
    def onMotorStatus(msg):
        nonlocal lastMotorState,motorMode,motorFault
        text = msg.data.strip()
        if text.startswith(('FAULT','WATCHDOG','ERR')):
            motorFault = True
            node.get_logger().error('STAND MOTOR FAULT: '+text)
        elif text.startswith('STATE,'):
            fields = dict(part.split('=',1) for part in text.split(',')[1:] if '=' in part)
            try:
                motorMode = int(fields['mode'])
                lastMotorState = time.monotonic()
            except (KeyError,ValueError):
                motorFault = True
    if LIVE:
        motorSub = node.create_subscription(String,'/gpsrobot/real/esp32_status',onMotorStatus,10)
    def onHeading(msg):
        nonlocal yawSample,yawReceived
        yawSample = None
        if msg.header.frame_id != 'map': return
        q = msg.pose.pose.orientation
        n = math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
        if not math.isfinite(n) or not .99 <= n <= 1.01: return
        stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        age = (node.get_clock().now().nanoseconds-stamp)/1e9
        if not -.1 <= age <= .5: return
        yawSample = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        yawReceived = time.monotonic()
    if HEADING:
        odomQos = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        headingSub = node.create_subscription(PoseWithCovarianceStamped,'/gpsrobot/real/heading_enu_preview',onHeading,odomQos)
        node.get_logger().warning('HEADING TEST '+MODE+': automatic IMU ENU yaw; fixed virtual XY')
    def onPath(msg):
        nonlocal plan,ready,deadline
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        if routeStamp is None or stamp < routeStamp: return
        if deadline: # Any path update while moving cancels authorization.
            stop()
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
        nonlocal ready,deadline,plan,headingTest
        wasActive = bool(deadline)
        ready=False; deadline=0.; plan=None; headingTest=None
        # Do not arm the motor bridge by sending idle zero messages.
        if wasActive or not LIVE:
            output(0.,0.)
    node.get_logger().warning('BENCH RPP: '+('MOTOR OUTPUT ENABLED' if LIVE else 'DRY ONLY'))
    inbox = queue.Queue(maxsize=16)
    replies = queue.Queue(maxsize=16)
    quitEvent = threading.Event()
    networkFault = threading.Event()
    def network():
        previousRead = time.monotonic()
        while not quitEvent.is_set():
            started = time.monotonic()
            try:
                cmd = fb.get(COMMAND_PATH)
                received = time.monotonic()
                gap = received - previousRead
                previousRead = received
                if gap > .8:
                    print(f'BENCH GET gap={gap:.3f}s HTTP={received-started:.3f}s', flush=True)
                inbox.put_nowait((received, cmd))
            except Exception as exc:
                networkFault.set()
                print('BENCH GET failed:', type(exc).__name__, flush=True)
                return
            quitEvent.wait(.05)
    def acknowledge():
        while not quitEvent.is_set():
            try:
                reply = replies.get(timeout=.1)
            except queue.Empty:
                continue
            started = time.monotonic()
            try:
                ackFb.put(RESULT_PATH, reply)
                print(f'BENCH ACK {reply["action"]}: {time.monotonic()-started:.3f}s', flush=True)
            except Exception as exc:
                networkFault.set()
                print('BENCH ACK failed:', type(exc).__name__, flush=True)
                return
    worker = threading.Thread(target=network, daemon=True)
    writer = threading.Thread(target=acknowledge, daemon=True)
    worker.start(); writer.start()
    try:
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=0.)
            now = time.monotonic()
            if networkFault.is_set():
                stop()
                node.get_logger().error("BENCH network fault; restart required")
                break
            cmd = {}
            try:
                receivedAt, cmd = inbox.get_nowait()
                if receivedAt == 0. or not isinstance(cmd,dict) or now-receivedAt > .5:
                    stop(); cmd = {}
                    node.get_logger().warning('BENCH STOP: network invalid or stale')
                else:
                    lastRead = receivedAt
            except queue.Empty:
                pass
            if now-lastRead > FIREBASE_LEASE_SECONDS and deadline:
                stop(); node.get_logger().warning('BENCH STOP: Firebase lease expired')
            ident=cmd.get('id')
            if isinstance(ident,str) and ident and ident not in seen:
                seen.add(ident)
                action=cmd.get('action'); accepted=False
                if action=='STOP':
                    event=String(); event.data='FIREBASE STOP'
                    stopPub.publish(event)
                if action=='START' and fresh(cmd) and ready and plan is not None and not deadline and now-lastRead <= 1.0 and now-routeReceivedAt <= 60.0 and (not HEADING or (yawSample is not None and now-yawReceived <= .5)) and (not LIVE or (not motorFault and motorMode == 0 and now-lastMotorState <= 2.5)):
                    ready=False; deadline=now+STAND_SECONDS if LIVE else float('inf'); lastStep=now
                    if HEADING:
                        headingTest=HeadingTest(plan,yawSample)
                    outcome='BENCH_DRY_START_ACCEPTED'; accepted=True
                else:
                    stop(); outcome='REJECTED_BENCH_COMMAND'
                    if action=='STOP': outcome='BENCH_DRY_STOPPED'; accepted=True
                    elif action=='WAYPOINTS' and fresh(cmd):
                        outcome,coords=validate_route(cmd)
                        if outcome=='ROUTE_RECEIVED_REAL':
                            routeReceivedAt=now
                            routeStamp=node.get_clock().now().nanoseconds
                            ready=True; node.publish_route(coords)
                            outcome='BENCH_ROUTE_RECEIVED'; accepted=True
                    elif action=='START': outcome='REJECTED_HEADING_IMU' if HEADING and (yawSample is None or now-yawReceived>.5) else 'REJECTED_NO_NEW_BENCH_PATH'
                node.get_logger().info(str(action)+': '+outcome)
                try: replies.put_nowait(dict(id=ident,action=action,validation='VALID' if accepted else 'REJECTED',outcome=outcome,executed=False,received=accepted,updated_at={'.sv':'timestamp'}))
                except Exception: stop()
            rclpy.spin_once(node,timeout_sec=0.)
            now=time.monotonic()
            if deadline:
                if LIVE and (motorFault or now-lastMotorState>2.5):
                    node.get_logger().warning('STAND STOP: motor fault or stale feedback')
                    stop()
                elif now>=deadline:
                    node.get_logger().warning('STAND STOP: backup time limit')
                    stop()
                elif networkFault.is_set() or plan is None:
                    stop()
                elif now-lastRead>FIREBASE_LEASE_SECONDS:
                    stop(); node.get_logger().warning('BENCH STOP: Firebase lease expired')
                elif HEADING:
                    if headingTest is None or yawSample is None or now-yawReceived>.5:
                        node.get_logger().warning('HEADING TEST STOP: stale or invalid IMU heading')
                        stop()
                    else:
                        v,w,err,delta,status=headingTest.step(yawSample)
                        left,right=v-.1945*w,v+.1945*w
                        valid=all(math.isfinite(x) for x in (v,w,left,right)) and abs(v)<=.080001 and abs(w)<=.200001 and max(abs(left),abs(right))<=.120001
                        if not valid or not (status=='ALIGN' or status.startswith('PREVIEW ')):
                            node.get_logger().warning('HEADING TEST STOP: '+status)
                            stop()
                        else:
                            output(v,w)
                            if now-lastHeadingLog>=.2:
                                lastHeadingLog=now
                                node.get_logger().info(f'HEADING TEST {status} | yaw={math.degrees(yawSample):+.1f} target={math.degrees(headingTest.pathYaw):+.1f} | err={math.degrees(err):+.1f} deg delta={math.degrees(delta):+.1f} deg | v={v:.3f} w={w:.3f} | L={left:+.3f} R={right:+.3f} m/s | {MODE}')
                else:
                    plan.step(min(.1,max(0.,now-lastStep))); lastStep=now
                    v,w=plan.v,plan.w
                    if plan.done or not all(math.isfinite(x) for x in (v,w)) or abs(v)>.080001 or abs(w)>.200001 or max(abs(v-.1945*w),abs(v+.1945*w))>.120001:
                        node.get_logger().warning('BENCH STOP: '+str(plan.status))
                        stop()
                    else:
                        output(v,w)
                        node.get_logger().info(f'BENCH RPP v={v:.4f} w={w:.4f}')
            time.sleep(.05)
    finally:
        quitEvent.set()
        try:
            if rclpy.ok(): stop()
        except Exception:
            pass
        finally:
            node.destroy_node()
            if rclpy.ok(): rclpy.shutdown()
if __name__=='__main__': main()
