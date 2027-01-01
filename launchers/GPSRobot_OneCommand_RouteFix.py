#!/usr/bin/env python3
"""GPSRobot V5 route timing repair and one-command launch. No motor/firmware/APK changes."""
import argparse, ast, datetime, importlib.util, os, runpy, shutil, subprocess, tempfile
from pathlib import Path
TTL=1800
MARK='ROUTE_TIMING_V5_2'

def rep(s,a,b):
    if s.count(a)!=1: raise ValueError('Unexpected source anchor: '+a[:100])
    return s.replace(a,b,1)

def receiver(s):
    if MARK in s:return s
    s=rep(s,'from route_binding import valid_id # MAP_START_V5','from route_binding import valid_id, ROUTE_TTL_SEC # MAP_START_V5 '+MARK)
    s=rep(s,'-2<=now-ts/1000<=120','-2<=now-ts/1000<=ROUTE_TTL_SEC')
    s=rep(s,'def main():','''def rejection_reason(d, now):
    if not isinstance(d,dict):return 'NO_ROUTE'
    if d.get('active') is not True:return 'ROUTE_INACTIVE'
    if d.get('mode')!='PREVIEW_ONLY' or not valid_id(d.get('route_id')):return 'ROUTE_ID_OR_MODE_INVALID'
    ts=d.get('updated_at')
    if type(ts) not in (float,int) or not math.isfinite(ts):return 'ROUTE_TIMESTAMP_INVALID'
    if now-ts/1000 < -2:return 'ROUTE_TIMESTAMP_FUTURE'
    if now-ts/1000 > ROUTE_TTL_SEC:return 'ROUTE_EXPIRED'
    return 'ROUTE_COORDINATES_INVALID'

def main():''')
    s=rep(s,'self.published_ns=None; self.timer','self.published_ns=None; self.last_reason=None; self.timer')
    s=rep(s,"            try:a=validated(fb.get('robot/route_preview_v1'),time.time())\n            except Exception:a=None",'''            try:
                d=fb.get('robot/route_preview_v1'); now=time.time(); a=validated(d,now)
                reason='ROUTE_OK' if a else rejection_reason(d,now)
            except Exception as e:
                a=None; reason='FIREBASE_READ_ERROR_'+type(e).__name__
            if reason!=self.last_reason:
                self.get_logger().info(reason);self.last_reason=reason''')
    s=rep(s,'dict(valid=a is not None,route_id=','dict(valid=a is not None,reason=reason,route_id=')
    return s

def binding(s):
    if MARK in s:return s
    s=rep(s,'import re','import re\nROUTE_TTL_SEC = 1800 # '+MARK)
    s=rep(s,'0<=stamp-pub<120*10**9','0<=stamp-pub<ROUTE_TTL_SEC*10**9')
    s=rep(s,'now_ns-path_ns>=120*10**9','now_ns-path_ns>=ROUTE_TTL_SEC*10**9')
    return s

def manager(s):
    if MARK in s:return s
    if 'self.route_health=None; self.path_ns=None' not in s:raise ValueError('Expected V5 manager')
    s=rep(s,'from mode_lease import ModeLease','from mode_lease import ModeLease\nfrom route_binding import ROUTE_TTL_SEC # '+MARK)
    for a,b in [('0<=age<120','0<=age<ROUTE_TTL_SEC'),('0<=now-self.route[0]<120','0<=now-self.route[0]<ROUTE_TTL_SEC'),('now-self.route[0]>=120','now-self.route[0]>=ROUTE_TTL_SEC')]:s=rep(s,a,b)
    return s

def fusion(s):
    if MARK in s:return s
    s=rep(s,'            return {s:d for s,(r,d) in self.cache.get(k,{}).items() if t-r<.5 and 0<=(n-s[0]*10**9-s[1])/1e9<.5}', '''            # Route health is a 1 Hz Firebase poll. Keep high-rate sensor/control data at 0.5 s.
            limit=2.5 if k=='route_health' else .5 # ROUTE_TIMING_V5_2
            return {s:d for s,(r,d) in self.cache.get(k,{}).items() if 0<=t-r<limit and 0<=(n-s[0]*10**9-s[1])/1e9<limit}''')
    s=rep(s,"            if self.route_mode=='preview-route' and not (self.latest('route_health') or {}).get('valid'):return stop('WAIT_PREVIEW_ROUTE')",'''            if self.route_mode=='preview-route':
                health=self.latest('route_health')
                if not (health or {}).get('valid'):return stop('WAIT_PREVIEW_ROUTE',route_reason=(health or {}).get('reason','ROUTE_HEALTH_STALE'))''')
    return s

def fixture(s,old):
    if MARK in s:return s
    s=old['updated_test'](s)
    s=rep(s,'assert validated(route,221) is None','assert validated(route,221) is not None # '+MARK)
    s=rep(s,'assert validated(route,2000) is None','assert validated(route,1899) is not None\nassert validated(route,1901) is None\nassert validated(route,2000) is None')
    return s

def tests(full, live):
    # Load installed candidate modules without starting ROS or accessing Firebase.
    import sys
    sys.path.insert(0,str(full))
    try:
        r=runpy.run_path(str(full/'preview_route.py')); b=runpy.run_path(str(full/'route_binding.py'))
        rid='0123456789abcdef'*2; d=dict(mode='PREVIEW_ONLY',active=True,route_id=rid,updated_at=100000,waypoints=[18,105,18.1,105.1])
        assert r['validated'](d,100) and r['validated'](d,400) and r['validated'](d,1899)
        assert r['validated'](d,1901) is None and r['rejection_reason'](d,1901)=='ROUTE_EXPIRED'
        assert r['validated'](dict(d,active=False),400) is None
        assert r['validated'](dict(d,route_id='bad'),400) is None
        assert r['validated'](d,97) is None
        h=dict(valid=True,route_id=rid,stamp_sec=400,stamp_nanosec=0,published_ns=100*10**9,goal=[18.1,105.1])
        assert b['bound_id']((10.,h),101*10**9,11.,401*10**9)==rid
        assert b['bound_id']((10.,h),101*10**9,14.,404*10**9) is None
        assert b['bound_id']((10.,h),99*10**9,11.,401*10**9) is None
        assert not b['health_ok'](dict(h,valid=False),401*10**9)
        # Execute actual Fusion.fresh method in isolation with deterministic clocks.
        tree=ast.parse((live/'fusion_preview.py').read_text()); f=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='fresh')
        import types
        env={'time':types.SimpleNamespace(monotonic=lambda:10.)}; exec(compile(ast.Module(body=[f],type_ignores=[]),'fusion.fresh','exec'),env)
        obj=types.SimpleNamespace(get_clock=lambda:types.SimpleNamespace(now=lambda:types.SimpleNamespace(nanoseconds=100*10**9)),cache={})
        obj.cache={'route_health':{(99,0):(9.,h)},'road':{(99,0):(9.,h)}}
        assert env['fresh'](obj,'route_health') and not env['fresh'](obj,'road')
        obj.cache['route_health']={(97,0):(7.,h)};assert not env['fresh'](obj,'route_health')
        print('PASS route 30 min, inactive/invalid/future rejection, binding, stale health, sensor freshness',flush=True)
    finally:sys.path.pop(0)

def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--verified-trial',action='store_true');ap.add_argument('--install-only',action='store_true');args=ap.parse_args()
    dl=Path(subprocess.check_output(['xdg-user-dir','DOWNLOAD'],text=True).strip()); live=dl/'GPSRobot_Integrated_S2_V2';full=dl/'GPSRobot_FULL_INTEGRATION_V1'
    old=runpy.run_path(str(dl/'GPSRobot_OneCommand_V5_1.py'))
    content=old['transform']((live/'start_integrated_live.sh').read_text())
    plan={full/'preview_route.py':receiver,full/'route_binding.py':binding,live/'route_binding.py':binding,live/'live_manager_v3.py':manager,live/'fusion_preview.py':fusion,full/'test_core.py':lambda s:fixture(s,old)}
    changes={}; originals={}
    for p,fn in plan.items():
        raw=p.read_text();new=fn(raw);ast.parse(new);originals[p]=raw
        if new!=raw:changes[p]=new
    if (changes.get(full/'route_binding.py',originals[full/'route_binding.py'])!=changes.get(live/'route_binding.py',originals[live/'route_binding.py'])):raise ValueError('Route binding copies differ')
    backup=Path.home()/'GPSRobot_Backups'/('ROUTE_TIMING_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'));backup.mkdir(parents=True,exist_ok=False)
    for i,p in enumerate(changes):shutil.copy2(p,backup/(str(i)+'_'+p.name))
    def write(p,s):
        fd,tmp=tempfile.mkstemp(dir=p.parent,prefix='.route_timing_')
        try:
            with os.fdopen(fd,'w') as f:f.write(s)
            if p.exists():shutil.copymode(p,tmp)
            os.replace(tmp,p)
        finally:
            if os.path.exists(tmp):os.unlink(tmp)
    done=[]
    try:
        for p,s in changes.items():write(p,s);done.append(p)
        tests(full,live)
        # Actual full self-test must pass on the robot's installed dependencies.
        subprocess.run([str(Path.home()/'GPSRobot_AI/.venv-road/bin/python'),str(full/'test_core.py')],cwd=full,check=True)
        target=live/'start_one_command.sh';write(target,content);subprocess.run(['bash','-n',str(target)],check=True)
    except BaseException:
        for p in done:write(p,originals[p])
        raise
    print('ROUTE TIMING PATCH OK | backup:',backup,flush=True)
    if not args.install_only:
        cmd=['bash',str(target),'4']+(['--verified-trial'] if args.verified_trial else [])
        os.execvp('bash',cmd)
if __name__=='__main__':
    try:main()
    except (OSError,ValueError,AssertionError,subprocess.SubprocessError) as e:raise SystemExit('ROUTE TIMING STOP: '+repr(e))
