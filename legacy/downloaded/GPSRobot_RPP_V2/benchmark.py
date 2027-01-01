#!/usr/bin/env python3
"""SIM ONLY. Repeatable 6 m L-path benchmark; independent gz-sim world pose.
No changes to the controller, EKF, launch, or Android. Run from a fresh simulation.
"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import re
import statistics
import subprocess
import threading
import time
from collections import deque
from datetime import datetime
from zipfile import ZipFile, ZIP_DEFLATED

from path_geometry import route, CASES, arclength
ROUTE = route("sharp")
TRUTH_TOPIC = '/world/default/dynamic_pose/info'
MODEL = 'gpsrobot_diff'


def angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw(x, y, z, w):
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def deviation(x, y):
    d = []
    for (ax, ay), (bx, by) in zip(ROUTE, ROUTE[1:]):
        dx, dy = bx-ax, by-ay
        u = max(0., min(1., ((x-ax)*dx+(y-ay)*dy)/(dx*dx+dy*dy)))
        d.append(math.hypot(x-ax-u*dx, y-ay-u*dy))
    return min(d)


def nested(text, name):
    m = re.search(r'\b'+name+r'\s*\{([^{}]*)\}', text, re.S)
    return m.group(1) if m else None


def number(text, name, default=0.):
    m = re.search(r'\b'+name+r'\s*:\s*([-+0-9.eE]+)', text)
    return float(m.group(1)) if m else default


def parse_truth(lines):
    # gz topic echo prints protobuf text; Pose_V header carries sim time in gz-sim8.
    kind, depth, parts, stamp = None, 0, [], None
    for line in lines:
        if depth == 0:
            m = re.match(r'^\s*(header|pose)\s*\{', line)
            if not m:
                continue
            kind, parts = m.group(1), []
        parts.append(line)
        depth += line.count('{') - line.count('}')
        if depth > 0:
            continue
        text = ''.join(parts)
        depth = 0
        if kind == 'header':
            h = nested(text, 'stamp')
            stamp = None if h is None else number(h, 'sec')+1e-9*number(h, 'nsec')
        elif kind == 'pose' and stamp is not None and re.search(r'\bname\s*:\s*"'+MODEL+r'"', text):
            p, q = nested(text, 'position'), nested(text, 'orientation')
            if p is None or q is None:
                continue
            vals = [number(q, k) for k in ('x','y','z','w')]
            if not all(math.isfinite(v) for v in vals) or math.hypot(*vals)<0.5:
                continue
            row = (stamp, number(p,'x'), number(p,'y'), yaw(*vals))
            if all(math.isfinite(v) for v in row) and stamp > 0:
                yield row


def nearest(history, t, tolerance=.06):
    if not history:
        return None
    p = min(history, key=lambda p: abs(p[0]-t))
    return p if abs(p[0]-t) <= tolerance else None


def summarize(rows, key):
    a = [abs(float(r[key])) for r in rows if r[key] != '']
    if not a:
        return None
    return {'n':len(a), 'mean':statistics.fmean(a), 'rmse':math.sqrt(statistics.fmean(v*v for v in a)), 'max':max(a)}


def self_test():
    sample = '''header {
  stamp {
    sec: 3
    nsec: 200000000
  }
}
pose {
  name: "other"
  position { x: 50 }
  orientation { w: 1 }
}
pose {
  name: "gpsrobot_diff"
  id: 10
  position {
    x: 2.5
    y: -0.2
  }
  orientation {
    z: 0.7071067811865476
    w: 0.7071067811865476
  }
}
header {
  stamp { sec: 4 }
}
pose {
  name: "gpsrobot_diff"
  position {}
  orientation { w: 1 }
}
'''
    a=list(parse_truth(sample.splitlines(True)))
    assert len(a)==2 and math.isclose(a[0][0],3.2) and math.isclose(a[0][3],math.pi/2)
    assert a[1]==(4.,0.,0.,0.)
    assert deviation(1,0)==0 and math.isclose(deviation(2.9,1),.1)
    assert nearest(a,3.21)==a[0] and nearest(a,3.5) is None
    print('SELF TEST OK: parser, coordinates, path error, timestamp matching (synthetic data only).')


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--self-test',action='store_true')
    ap.add_argument("--case",choices=CASES,default="mixed")
    ap.add_argument("--controller",choices=("pp","rpp","rpp_v2"),default="pp")
    args=ap.parse_args()
    global ROUTE
    if args.self_test:
        self_test(); return 0
    ROUTE=route(args.case)
    import sys
    sys.path.insert(0, str(Path.home()/'gpsrobot_system_wgs84'))
    from gpsrobot_local_wgs84 import xy_to_gps
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
    from rclpy.parameter import Parameter
    from rclpy.signals import SignalHandlerOptions
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Float64MultiArray, Bool, String
    from geometry_msgs.msg import TwistStamped
    os.environ.setdefault('GZ_IP','127.0.0.1')
    # Verify installed controller variant is the existing WGS84 baseline before sending commands.
    expected=Path.home()/({'pp':'gpsrobot_system_wgs84/pure_pursuit.py','rpp':'gpsrobot_system_adaptive/regulated_pp.py','rpp_v2':'gpsrobot_system_rpp_v2/regulated_pp_v2.py'}[args.controller])
    runtime=json.loads(expected.with_name('runtime_params.json').read_text()) if args.controller=='rpp_v2' else None
    processes=subprocess.check_output(['ps','-eo','args'],text=True).splitlines()
    if sum(str(expected) in line.split() for line in processes)!=1:
        print(f'ERROR: expected controller {expected} is not running. No commands sent.'); return 2
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n=Node('gpsrobot_benchmark',parameter_overrides=[Parameter('use_sim_time',value=True)])
    qos=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.VOLATILE)
    statusq=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    wp=n.create_publisher(Float64MultiArray,'/gpsrobot/nav/waypoints',qos)
    start=n.create_publisher(Bool,'/gpsrobot/nav/start',qos)
    hist={k:deque(maxlen=250) for k in ('ekf','wheel','cmd')}
    rx={k:0. for k in hist}
    state={'value':'UNKNOWN','rx':0.,'sim':0.}
    def ts(m): return m.header.stamp.sec+1e-9*m.header.stamp.nanosec
    def odom(m,key):
        p,q=m.pose.pose.position,m.pose.pose.orientation
        a=(ts(m),p.x,p.y,yaw(q.x,q.y,q.z,q.w),m.twist.twist.linear.x,m.twist.twist.angular.z)
        if m.header.frame_id=='odom' and a[0]>0 and all(math.isfinite(x) for x in a):
            hist[key].append(a); rx[key]=time.monotonic()
    def cmd(m):
        a=(ts(m),m.twist.linear.x,m.twist.angular.z)
        if a[0]>0 and all(math.isfinite(x) for x in a): hist['cmd'].append(a); rx['cmd']=time.monotonic()
    def status(m):
        if m.data!=state['value']:
            state['sim']=n.get_clock().now().nanoseconds/1e9
            print('NAV:',m.data,flush=True)
        state['value']=m.data; state['rx']=time.monotonic()
    n.create_subscription(Odometry,'/gpsrobot/localization/odometry',lambda m:odom(m,'ekf'),qos_profile_sensor_data)
    n.create_subscription(Odometry,'/diff_drive_controller/odom',lambda m:odom(m,'wheel'),qos_profile_sensor_data)
    n.create_subscription(TwistStamped,'/diff_drive_controller/cmd_vel',cmd,qos_profile_sensor_data)
    n.create_subscription(String,'/gpsrobot/nav/status',status,statusq)
    # Dedicated gz stream, not the ROS GPS or EKF. Read in a thread to keep ROS callbacks responsive.
    proc=None; lock=threading.Lock(); truth=deque(maxlen=500); truth_wall=[0.]
    def reader():
        for row in parse_truth(proc.stdout):
            with lock:
                if not truth or row[0]>truth[-1][0]:
                    truth.append(row); truth_wall[0]=time.monotonic()
    def send(v):
        m=Bool(); m.data=v; start.publish(m)
    def spin(s):
        until=time.monotonic()+s
        while rclpy.ok() and time.monotonic()<until:
            rclpy.spin_once(n,timeout_sec=.03)
    def latest_truth():
        with lock: return truth[-1] if truth else None
    def is_ready():
        now=time.monotonic()
        return latest_truth() is not None and now-truth_wall[0]<1.5 and all(now-rx[k]<1.5 for k in ('ekf','wheel')) and now-state['rx']<1.5 and n.get_clock().now().nanoseconds>0 and wp.get_subscription_count()==1 and start.get_subscription_count()==1 and n.count_publishers('/diff_drive_controller/cmd_vel')==1
    rows=[]; missing=0; armed=False; result='NOT_STARTED'; t0=None; t1=None; last=-math.inf; report=-math.inf
    fields=['t_sim_s','gz_stamp_s','ekf_dt_s','wheel_dt_s','truth_x_m','truth_y_m','truth_yaw_rad','ekf_x_m','ekf_y_m','ekf_yaw_rad','wheel_x_m','wheel_y_m','wheel_yaw_rad','truth_cross_track_m','ekf_cross_track_m','ekf_position_error_m','ekf_yaw_error_rad','wheel_position_error_m','wheel_yaw_error_rad','goal_distance_truth_m','cmd_v_mps','cmd_w_radps','truth_speed_mps']
    def collect(end=math.inf):
        nonlocal last,missing
        # Allow 0.15 s for EKF/wheel messages to arrive, then match by sim timestamps.
        with lock: items=list(truth)
        if not items: return
        limit=items[-1][0]-.15
        for g in items:
            t,x,y,h=g
            if t<t0 or t>min(limit,end) or t-last<.098: continue
            last=t
            e=nearest(hist['ekf'],t); w=nearest(hist['wheel'],t)
            if e is None or w is None:
                missing+=1; continue
            c=nearest(hist['cmd'],t,.12)
            speed='' if not rows else math.dist((x,y),(rows[-1]['truth_x_m'],rows[-1]['truth_y_m']))/(t-rows[-1]['gz_stamp_s'])
            rows.append(dict(zip(fields,[t-t0,t,e[0]-t,w[0]-t,x,y,h,e[1],e[2],e[3],w[1],w[2],w[3],deviation(x,y),deviation(e[1],e[2]),math.dist((x,y),e[1:3]),angle(e[3]-h),math.dist((x,y),w[1:3]),angle(w[3]-h),math.dist((x,y),ROUTE[-1]),c[1] if c else '',c[2] if c else '',speed])))
    try:
        proc=subprocess.Popen(['stdbuf','-oL','gz','topic','-e','-t',TRUTH_TOPIC],stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,text=True,bufsize=1)
        threading.Thread(target=reader,daemon=True).start()
        print('Waiting for Gazebo ground truth, EKF, wheel and controller (max 15 s)...',flush=True)
        deadline=time.monotonic()+15
        while not is_ready() and time.monotonic()<deadline: spin(.1)
        if not is_ready():
            print(f'NOT READY: truth={latest_truth() is not None}, EKF={bool(hist["ekf"])}, wheel={bool(hist["wheel"])}, status={state["value"]}, waypoint subscribers={wp.get_subscription_count()}, cmd publishers={n.count_publishers("/diff_drive_controller/cmd_vel")}. No motion commands sent.'); return 2
        g=latest_truth(); e=hist['ekf'][-1]
        if state['value'] not in ('STOPPED','ARRIVED') or math.hypot(g[1],g[2])>.05 or abs(angle(g[3]))>.05 or math.hypot(e[1],e[2])>.05 or abs(angle(e[3]))>.05:
            print(f'NOT READY: need fresh start at (0,0,0); Gazebo x={g[1]:.3f}, y={g[2]:.3f}, yaw={g[3]:.3f}. No motion commands sent.'); return 2
        if runtime: print(f'RPP V2 test speed cap: {runtime["max_linear_velocity"]:.2f} m/s',flush=True)
        print(f'GROUND TRUTH READY. {args.controller.upper()} {args.case}: {arclength(ROUTE)[-1]:.2f} m, {len(ROUTE)} original waypoints.',flush=True)
        send(False); armed=True; spin(.6)
        m=Float64MultiArray(); m.data=[v for x,y in ROUTE for v in xy_to_gps(x,y)]
        wp.publish(m); spin(.8)
        t0=n.get_clock().now().nanoseconds/1e9; start_wall=time.monotonic(); send(True)
        running=False; result='TIMEOUT'
        while rclpy.ok() and time.monotonic()-start_wall<max(150, arclength(ROUTE)[-1]/.035+60):
            spin(.1); collect()
            now=time.monotonic(); sim=n.get_clock().now().nanoseconds/1e9
            if state['value']=='RUNNING': running=True
            if running and state['value']=='ARRIVED':
                result='ARRIVED'; t1=state['sim']; spin(.5); collect(t1); break
            if state['value'].startswith('ERROR:') or (running and state['value']=='STOPPED'):
                result=state['value']; break
            if (not running and now-start_wall>6) or now-truth_wall[0]>2 or any(now-rx[k]>2 for k in ('ekf','wheel')) or now-state['rx']>2:
                result='DATA_OR_START_TIMEOUT'; break
            if sim-report>=5:
                report=sim; g=latest_truth(); print(f'{sim-t0:.1f}s | truth cross-track={deviation(g[1],g[2]):.3f} m | {state["value"]}',flush=True)
    except KeyboardInterrupt:
        result='INTERRUPTED'
    finally:
        if armed and rclpy.ok():
            try:
                for _ in range(3): send(False); spin(.1)
            except (KeyboardInterrupt, Exception): pass
        if proc is not None:
            proc.terminate()
            try: proc.wait(timeout=2)
            except subprocess.TimeoutExpired: proc.kill(); proc.wait()
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
    if t0 is None: return 2
    if t1 is not None: rows=[r for r in rows if r['gz_stamp_s']<=t1]
    download=Path(subprocess.check_output(['xdg-user-dir','DOWNLOAD'],text=True).strip())
    base=download/(f'GPSRobot_{args.controller}_{args.case}_'+datetime.now().strftime('%Y%m%d_%H%M%S'))
    metadata={'result':result,'controller':args.controller,'runtime_params':runtime,'case':args.case,'path_length_m':arclength(ROUTE)[-1],'path_xy_m':ROUTE,'truth_source':TRUTH_TOPIC,'model':MODEL,'sampling':'~10 Hz, nearest EKF and wheel by sim stamp <=60 ms; commands <=120 ms','sample_count':len(rows),'unmatched_samples':missing,'duration_sim_s':None if t1 is None else t1-t0,'last_sample_goal_distance_truth_m':rows[-1]['goal_distance_truth_m'] if rows else None,'final_stopped_truth_pose':latest_truth(),'goal_distance_final_truth_m':math.dist(latest_truth()[1:3],ROUTE[-1]) if latest_truth() is not None else None,'note':'Ground truth is model pose in simulated world. Last sample goal error is not a post-stop measurement; final pose is additionally recorded. No real-world or repeated-run claim.'}
    for k in ('truth_cross_track_m','ekf_cross_track_m','ekf_position_error_m','wheel_position_error_m','ekf_yaw_error_rad','wheel_yaw_error_rad'):
        metadata[k]=summarize(rows,k)
    csvp=base.with_suffix('.csv'); jsp=base.with_suffix('.json'); zp=base.with_suffix('.zip')
    with csvp.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=fields); writer.writeheader(); writer.writerows(rows)
    jsp.write_text(json.dumps(metadata,indent=2))
    with ZipFile(zp,'w',ZIP_DEFLATED) as z:
        z.write(csvp,csvp.name); z.write(jsp,jsp.name)
    print(f'RESULT: {result}; paired samples={len(rows)}; unmatched={missing}\nSEND THIS FILE: {zp}',flush=True)
    return 0 if result=='ARRIVED' and len(rows)>0 else 3

if __name__=='__main__':
    raise SystemExit(main())
