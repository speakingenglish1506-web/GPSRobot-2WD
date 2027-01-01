#!/usr/bin/env python3
"""GPSRobot standalone installer, diagnostics only; no hardware commands."""
from pathlib import Path
CORE = '"""Diagnostic-only RPP: pure math, no ROS or motor output."""\nimport math\nimport sys\nfrom pathlib import Path\nsys.path.insert(0, str(Path(__file__).resolve().parents[1]/\'gpsrobot_system_rpp_v2\'))\nfrom path_geometry import arclength, project, at, clamp, wrap\nfrom speed_plan import SpeedPlan\n\nCFG = dict(max_linear_velocity=.25, max_angular_velocity=.5,\n           max_acceleration=.2, max_deceleration=.2,\n           max_lateral_acceleration=.15, max_wheel_velocity=.4,\n           wheel_separation=.389, lookahead_min=.45,\n           lookahead_max=1.5, lookahead_time=2.,\n           preview_distance=5., brake_margin_factor=.7)\nMAX_OFF_ROUTE=3.\nGOAL_TOL=1.0\nCORNER_TOL=.25\nSTOP_V=.025\nSTOP_W=.07\n\ndef build_plan(points):\n    clean=[]\n    for x,y in points:\n        if not all(map(math.isfinite,(x,y))): raise ValueError(\'Nonfinite route\')\n        if not clean or math.dist(clean[-1], (x,y))>.01:\n            clean.append((x,y))\n    if not 2<=len(clean)<=1000: raise ValueError(\'Invalid route size\')\n    if not .3<=arclength(clean)[-1]<=2000.: raise ValueError(\'Invalid route length\')\n    return SpeedPlan(clean,CFG)\n\nclass Controller:\n    def __init__(self):\n        self.reset()\n    def reset(self):\n        self.v=self.w=self.progress=self.settle=0.\n        self.corner_index=0\n        self.phase=\'ALIGN\'\n        self.started=False\n        self.latched=None\n        self.remaining=None\n        self.deviation=None\n    def halt(self,why):\n        self.latched=why\n        self.v=self.w=0.\n        return 0.,0.,why\n    def unavailable(self):\n        if self.started and self.latched is None:\n            return self.halt(\'REARM_NEW_ROUTE\')\n        self.v=self.w=0.\n        return self.v,self.w,self.latched\n    def move(self,v,w,dt,state,curv=None):\n        self.v=clamp(v,max(0.,self.v-CFG[\'max_deceleration\']*dt),\n                     min(CFG[\'max_linear_velocity\'],self.v+CFG[\'max_acceleration\']*dt))\n        if curv is not None: w=self.v*curv\n        bound=min(CFG[\'max_angular_velocity\'],\n                  2*max(0.,CFG[\'max_wheel_velocity\']-self.v)/CFG[\'wheel_separation\'],\n                  CFG[\'max_lateral_acceleration\']/max(.001,self.v))\n        self.w=clamp(clamp(w,self.w-1.*dt,self.w+1.*dt),-bound,bound)\n        return self.v,self.w,state\n    def stopped(self,vm,wm):\n        return abs(vm)<=STOP_V and abs(wm)<=STOP_W and self.v<.005 and abs(self.w)<.01\n    def step(self,plan,xy,yaw,vm,wm,dt):\n        if self.latched is not None: return 0.,0.,self.latched\n        if not all(map(math.isfinite,(*xy,yaw,vm,wm,dt))) or not 0<dt<=.25:\n            return self.halt(\'INVALID_OR_STALE\')\n        if not self.started:\n            if math.dist(xy,plan.p[0])>MAX_OFF_ROUTE: return self.halt(\'OFF_ROUTE_START\')\n            if abs(vm)>STOP_V or abs(wm)>STOP_W: return 0.,0.,\'WAIT_STOP\'\n            self.started=True\n        corner=plan.corners[self.corner_index] if self.corner_index<len(plan.corners) else None\n        end=corner[0] if corner else plan.s[-1]\n        target=corner[1] if corner else plan.p[-1]\n        begin=plan.corners[self.corner_index-1][0] if self.corner_index else 0.\n        # Remain on the current segment, limit progress across intersections.\n        d,s=project(plan.p,plan.s,xy,max(begin,self.progress-.5),\n                    min(end,self.progress+max(.45,2*abs(vm)*dt)))\n        self.deviation=d\n        if d>MAX_OFF_ROUTE: return self.halt(\'OFF_ROUTE\')\n        self.progress=max(self.progress,s)\n        rem=max(0.,end-self.progress)\n        self.remaining=max(0.,plan.s[-1]-self.progress)\n        dist=math.dist(xy,target)\n        tol=CORNER_TOL if corner else GOAL_TOL\n        if self.phase==\'TURN\':\n            if dist>tol+.1: return self.halt(\'CORNER_POSITION_LOST\')\n            err=wrap(corner[2]-yaw)\n            w=clamp(1.4*err,-.4,.4) if abs(err)>math.radians(4) else 0.\n            if abs(vm)>STOP_V: w=0.\n            out=self.move(0.,w,dt,\'TURN_CORNER\')\n            self.settle=self.settle+dt if abs(err)<=math.radians(4) and self.stopped(vm,wm) else 0.\n            if self.settle>=.4:\n                self.corner_index+=1; self.progress=end\n                self.phase=\'ALIGN\'; self.settle=0.\n            return out\n        if self.phase==\'BRAKE\':\n            if dist>tol+.1: return self.halt(\'STOP_POSITION_LOST\')\n            out=self.move(0.,0.,dt,\'BRAKE_CORNER\' if corner else \'BRAKE_GOAL\')\n            self.settle=self.settle+dt if self.stopped(vm,wm) else 0.\n            if self.settle>=.4:\n                if corner: self.phase=\'TURN\'; self.settle=0.\n                else: return self.halt(\'ARRIVED\')\n            return out\n        if rem<=tol and dist<=tol*.8:\n            self.phase=\'BRAKE\'; self.settle=0.\n            return self.move(0.,0.,dt,\'BRAKE_CORNER\' if corner else \'BRAKE_GOAL\')\n        L=clamp(max(abs(vm),self.v)*CFG[\'lookahead_time\'],CFG[\'lookahead_min\'],CFG[\'lookahead_max\'])\n        k=plan.preview(self.progress,end,min(CFG[\'preview_distance\'],max(.6,L)))\n        L=clamp(L/(1+.65*k),CFG[\'lookahead_min\'],CFG[\'lookahead_max\'])\n        if corner and rem<.7: L=min(L,.30)\n        x,y=at(plan.p,plan.s,min(end,self.progress+L))\n        length=math.hypot(x-xy[0],y-xy[1])\n        if length<.04: return self.halt(\'TARGET_TOO_CLOSE\')\n        err=wrap(math.atan2(y-xy[1],x-xy[0])-yaw)\n        if self.phase==\'TRACK\' and abs(err)>math.radians(55):\n            self.phase=\'ALIGN\'; self.settle=0.\n        if self.phase==\'ALIGN\':\n            if abs(vm)>STOP_V or self.v>=.005:\n                self.settle=0.\n                return self.move(0.,0.,dt,\'ALIGN_WAIT_STOP\')\n            w=clamp(1.4*err,-.4,.4) if abs(err)>math.radians(5) else 0.\n            out=self.move(0.,w,dt,\'ALIGN\')\n            self.settle=self.settle+dt if abs(err)<=math.radians(5) and self.stopped(vm,wm) else 0.\n            if self.settle>=.4: self.phase=\'TRACK\'; self.settle=0.\n            return out\n        curv=2*math.sin(err)/max(.06,length)\n        envelope=plan.speed(self.progress)\n        # SpeedPlan is zero exactly at a completed corner: use next segment\'s forward envelope.\n        if self.corner_index and self.progress-begin<.10 and rem>.15:\n            envelope=max(envelope,min(.10,plan.speed(min(end,begin+.10))))\n        if rem<.10 and dist>tol*.8:\n            envelope=max(envelope,min(.07,dist*.5))\n        a=CFG[\'max_deceleration\']*CFG[\'brake_margin_factor\']\n        brake=math.sqrt(2*a*max(0.,dist-tol*.5))\n        v=min(CFG[\'max_linear_velocity\'],envelope,brake)\n        if abs(curv)>1e-6:\n            v=min(v,math.sqrt(CFG[\'max_lateral_acceleration\']/abs(curv)),\n                  CFG[\'max_angular_velocity\']/abs(curv),\n                  CFG[\'max_wheel_velocity\']/(1+.5*CFG[\'wheel_separation\']*abs(curv)))\n        return self.move(v,0.,dt,\'TRACK\',curv)\n\ndef self_test():\n    arc=[(2+1.2*math.sin(i*math.pi/24),1.2*(1-math.cos(i*math.pi/24))) for i in range(13)]\n    cases=[\n        (\'straight\',[(0.,0.),(4.,0.)],0.),\n        (\'initial_reverse_heading\',[(0.,0.),(4.,0.)],math.pi),\n        (\'left_90\',[(0.,0.),(3.,0.),(3.,3.)],0.),\n        (\'right_90\',[(0.,0.),(3.,0.),(3.,-3.)],0.),\n        (\'rounded\',[(0.,0.)]+arc+[(3.2,4.)],0.),\n        (\'two_sharp\',[(0.,0.),(3.,0.),(3.,3.),(6.,3.)],0.),\n        (\'short\',[(0.,0.),(.8,0.)],0.)\n    ]\n    for name,pts,yaw in cases:\n        p=build_plan(pts); c=Controller(); x=y=v=w=0.\n        states=set()\n        for i in range(12000):\n            v,w,state=c.step(p,(x,y),yaw,v,w,.1)\n            states.add(state)\n            assert 0<=v<=.2500001 and abs(w)<=.5000001,(name,v,w)\n            assert max(abs(v-w*.389/2),abs(v+w*.389/2))<=.4000001\n            if state==\'ARRIVED\': break\n            if c.latched: raise AssertionError((name,state,x,y,c.progress))\n            x+=v*math.cos(yaw+w*.05)*.1; y+=v*math.sin(yaw+w*.05)*.1\n            yaw=wrap(yaw+w*.1)\n        assert state==\'ARRIVED\',(name,state,x,y,c.progress)\n        assert math.dist((x,y),pts[-1])<=GOAL_TOL+.1 and v==w==0.\n        if p.corners: assert \'TURN_CORNER\' in states and c.corner_index==len(p.corners)\n        print(f\'PASS {name}: {i+1} ticks, final distance={math.dist((x,y),pts[-1]):.3f} m\')\n    p=build_plan([(0,0),(5,0)])\n    c=Controller()\n    assert c.step(p,(0,4),0,0,0,.1)==(0.,0.,\'OFF_ROUTE_START\')\n    c.reset(); c.step(p,(0,0),0,0,0,.1); c.unavailable()\n    assert c.step(p,(0,0),0,0,0,.1)==(0.,0.,\'REARM_NEW_ROUTE\')\n    c.reset(); assert c.step(p,(0,0),0,0,0,.1)[2]==\'ALIGN\'\n    c.reset(); assert c.step(p,(float(\'nan\'),0),0,0,0,.1)[2]==\'INVALID_OR_STALE\'\n    print(\'PASS off-route, invalid pose, fault latch and new route\')\nif __name__==\'__main__\': self_test()\n'

def patch_wrapper(s):
    """Keep existing ENU, GNSS/IMU/heading guard and diagnostic topics."""
    import ast
    if 'from rpp_core_v4 import build_plan, Controller' in s:
        return s
    def replace(old,new):
        nonlocal s
        if s.count(old)!=1:
            raise RuntimeError('Source mismatch; no installation: '+old[:90])
        s=s.replace(old,new,1)
    replace('from rpp_align_preview import build_plan, candidate, Align',
            'from rpp_core_v4 import build_plan, Controller')
    replace('        self.align = Align()',
            '        self.controller = Controller()\n        self.last_tick = None')
    replace('        self.plan = None\n        self.align.reset()',
            '        self.plan = None\n        self.controller.reset()\n        self.last_tick = None')
    replace('            nums = list(msg.data)\n            if not 4 <= len(nums) <= 20000:',
            '            nums = list(msg.data)\n            if not nums:\n                self.get_logger().info("ROUTE CLEARED")\n                return\n            if not 4 <= len(nums) <= 2000:')
    replace('        vx = msg.twist.twist.linear.x',
            '        vx = msg.twist.twist.linear.x\n        vy = msg.twist.twist.linear.y\n        wz = msg.twist.twist.angular.z')
    replace('            p.x,p.y,q.x,q.y,q.z,q.w,vx',
            '            p.x,p.y,q.x,q.y,q.z,q.w,vx,vy,wz')
    replace('        self.pose = ((p.x,p.y),yaw,vx)',
            '        self.pose = ((p.x,p.y),yaw,math.hypot(vx,vy),wz)')
    replace('''        if state == "PREVIEW_READY":
            v,w,state = candidate(
                self.plan,*self.pose,self.align
            )

            if not all(map(math.isfinite,(v,w))):
                v = w = 0.
                state = "INVALID_RPP"
        else:
            self.align.reset()''',
            '''        now = time.monotonic()
        dt = .1 if self.last_tick is None else now-self.last_tick
        self.last_tick = now
        if state == "PREVIEW_READY":
            try:
                v,w,state = self.controller.step(self.plan,*self.pose,dt)
            except (ValueError, TypeError, ArithmeticError) as exc:
                v,w,state = self.controller.halt("INVALID_RPP")
                self.get_logger().error(str(exc))
        else:
            self.controller.unavailable()
        if self.controller.latched is not None:
            v=w=0.
            if state == "PREVIEW_READY":
                state=self.controller.latched''')
    replace('            "preview_w": w',
            '''            "preview_w": w,
            "controller": "RPP_V2_STATEFUL_V4",
            "rearm_required": self.controller.latched is not None,
            "corner_index": self.controller.corner_index,
            "corners_total": len(self.plan.corners) if self.plan else 0,
            "remaining_m": self.controller.remaining,
            "deviation_m": self.controller.deviation''')
    assert 'self.align' not in s
    ast.parse(s)
    return s

def validate_wrapper(s):
    import ast
    tree=ast.parse(s)
    pubs=[]
    for n in ast.walk(tree):
        if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and n.func.attr=='create_publisher':
            pubs.append(ast.literal_eval(n.args[1]))
    assert sorted(pubs)==sorted([
        '/gpsrobot/diagnostics/rpp_real_candidate_v4',
        '/gpsrobot/diagnostics/rpp_real_status_v4'
    ]), f'Unexpected publishers: {pubs}'
    assert 'self.controller.step' in s and 'self.controller.reset()' in s
    compile(s,'gpsrobot_rpp_real_v4.py','exec')

def matching_processes(path):
    # Stop exactly this user's Python preview instance; no broad pkill.
    import os
    matches=[]
    for p in Path('/proc').iterdir():
        if not p.name.isdecimal(): continue
        try:
            if p.stat().st_uid!=os.getuid(): continue
            args=(p/'cmdline').read_bytes().split(b'\0')
            if not args or b'python' not in Path(os.fsdecode(args[0])).name.encode(): continue
            for a in args[1:]:
                if not a: continue
                q=Path(os.fsdecode(a))
                if q.is_absolute() and q.resolve()==path.resolve():
                    matches.append(int(p.name)); break
        except (OSError, ValueError): pass
    return matches

def main():
    import argparse, ast, importlib.util, os, shutil, signal, subprocess, sys, tempfile, time
    from datetime import datetime
    ap=argparse.ArgumentParser(description='GPSRobot RPP REAL diagnostic-only upgrade')
    ap.add_argument('--root',type=Path,default=Path.home()/'GPSRobot_Project')
    ap.add_argument('--restart',action='store_true',help='Restart ONLY RPP preview after passing tests')
    ap.add_argument('--check',action='store_true',help='Test only; do not install')
    args=ap.parse_args()
    nav=args.root/'navigation'; real=nav/'real'
    target=real/'gpsrobot_rpp_real_v4.py'; core=real/'rpp_core_v4.py'
    for f in (target,nav/'gpsrobot_system_rpp_v2/path_geometry.py',
              nav/'gpsrobot_system_rpp_v2/speed_plan.py'):
        if not f.is_file(): raise SystemExit('Missing dependency: '+str(f))
    old=target.read_text(encoding='utf-8')
    new=patch_wrapper(old)
    validate_wrapper(new)
    compile(CORE,'rpp_core_v4.py','exec')
    with tempfile.TemporaryDirectory(prefix='rpp_test_',dir=nav) as td:
        candidate=Path(td)/'rpp_core_v4.py'
        candidate.write_text(CORE,encoding='utf-8')
        subprocess.run([sys.executable,str(candidate)],check=True)
    print('WRAPPER SYNTAX + DIAGNOSTIC PUBLISHERS: PASS',flush=True)
    if args.check: return
    if args.restart:
        if os.environ.get('ROS_DOMAIN_ID')!='77':
            raise SystemExit('Set ROS_DOMAIN_ID=77 first')
        if not shutil.which('ros2'):
            raise SystemExit('Source ROS Jazzy first')
        subprocess.run(['ros2','node','list'],check=True,stdout=subprocess.DEVNULL,timeout=15)
        pids=matching_processes(target)
        # Refuse unexpected process state instead of starting a duplicate.
        nodes=subprocess.check_output(['ros2','node','list'],text=True,timeout=15).splitlines()
        if '/gpsrobot_rpp_real_v4' in nodes and not pids:
            raise SystemExit('Existing preview process not identified; installation stopped.')
    backup=args.root/'backups'/('RPP_PREVIEW_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    backup.mkdir(parents=True)
    shutil.copy2(target,backup/target.name)
    if core.exists(): shutil.copy2(core,backup/core.name)
    for p,content in ((core,CORE),(target,new)):
        temp=p.with_suffix('.install_tmp')
        temp.write_text(content,encoding='utf-8')
        temp.replace(p)
    print('RPP PREVIEW INSTALLED | backup:',backup,flush=True)
    if not args.restart: return
    for pid in pids:
        try: os.kill(pid,signal.SIGTERM)
        except ProcessLookupError: pass
    deadline=time.monotonic()+12
    while matching_processes(target) and time.monotonic()<deadline:
        time.sleep(.2)
    if matching_processes(target):
        raise SystemExit('Old RPP still running; no duplicate started.')
    deadline=time.monotonic()+15
    while True:
        nodes=subprocess.check_output(['ros2','node','list'],text=True,timeout=15).splitlines()
        if '/gpsrobot_rpp_real_v4' not in nodes: break
        if time.monotonic()>deadline: raise SystemExit('Old ROS node still visible; no duplicate started.')
        time.sleep(.4)
    logs=args.root/'logs'; logs.mkdir(exist_ok=True)
    with (logs/'rpp_real_v4.log').open('a') as log:
        proc=subprocess.Popen([sys.executable,'-u',str(target)],stdout=log,stderr=log,
                              start_new_session=True)
    deadline=time.monotonic()+15
    while time.monotonic()<deadline:
        if proc.poll() is not None:
            raise SystemExit('RPP preview exited; see '+str(logs/'rpp_real_v4.log'))
        nodes=subprocess.check_output(['ros2','node','list'],text=True,timeout=15).splitlines()
        if '/gpsrobot_rpp_real_v4' in nodes:
            print('RPP PREVIEW NODE: STARTED | PID:',proc.pid,flush=True)
            break
        time.sleep(.3)
    else: raise SystemExit('RPP process started but ROS discovery not confirmed; see log.')
    try:
        subprocess.run(['ros2','topic','echo','/gpsrobot/diagnostics/rpp_real_status_v4','--once','--full-length'],timeout=8,check=True)
    except (subprocess.TimeoutExpired,subprocess.CalledProcessError):
        print('Status message not confirmed; see RPP log.',flush=True)
    print('NO MOTOR TOPICS CREATED. AUTO REMAINS DISABLED.',flush=True)

if __name__=='__main__':
    main()
