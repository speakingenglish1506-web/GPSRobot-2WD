import ast, time, math
from pathlib import Path
from manual_gate import ManualGate
from fallback_core import Fallback, gps_health
tree=ast.parse(Path(__file__).with_name("live_manager.py").read_text())
fn=next(x for x in tree.body if isinstance(x,ast.FunctionDef) and x.name=="permitted")
ns={};exec(compile(ast.Module(body=[fn],type_ignores=[]),"<guard>","exec"),ns)
allow=ns["permitted"]
assert allow("MANUAL",False,10.,10.,10.1)
for args in [("AUTO",False,10.,10.,10.1),("STOP",False,10.,10.,10.1),("MANUAL",True,10.,10.,10.1),("MANUAL",False,9.,10.,10.1),("MANUAL",False,10.,7.,10.1),("MANUAL",False,None,10.,10.1)]:
    assert not allow(*args)
g=ManualGate(); session="a"*32
def send(seq,press,direction,t,release=False,speed=8,turn=40):
    g.accept(dict(session=session,seq=seq,press=press,dir=direction,stamp_ns=t,released=release,speed=speed,turn=turn),t)
send(1,1,"FORWARD",1000000000)
assert g.output(1000000000)==(0.,0.)
send(2,1,"STOP",1010000000,True)
send(3,2,"FORWARD",1020000000)
assert g.output(1020000000)==(.08,0.)
assert g.output(1300000000)==(0.,0.)
send(4,2,"FORWARD",1310000000)
assert g.output(1310000000)==(0.,0.)
send(5,2,"STOP",1320000000,True)
send(6,3,"LEFT",1330000000)
assert g.output(1330000000)==(0.,.4)
g.stop(True);assert g.output(1340000000)==(0.,0.)
f=Fallback()
f.update("STOP",True,"GPS_OK",0.)
f.update("AUTO",True,"GPS_OK",3.)
assert f.mode=="AUTO"
f.update("AUTO",False,"GPS_FIX_LOST",3.1)
assert f.mode=="MANUAL" and f.latched
f.update("AUTO",True,"GPS_OK",6.)
assert f.mode=="MANUAL"
print("PASS manual axis limits, release, watchdog, video/ESP interlocks, AUTO denied, GPS fallback latch")
