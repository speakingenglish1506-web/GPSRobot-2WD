from mode_lease import ModeLease
m=ModeLease();a='a'*32;b='b'*32;n=10**9
def msg(mode,seq,now,session=a,age=0):return m.receive(dict(mode=mode,seq=seq,session=session,stamp_ns=now-age),now)
assert msg('HEARTBEAT',1,n) is None and not m.fresh(n)
assert msg('AUTO',2,n)=='AUTO' and m.fresh(n)
assert msg('HEARTBEAT',3,n+100_000_000) is None and m.fresh(n+700_000_000)
assert not m.fresh(n+800_000_000)
assert msg('HEARTBEAT',4,n+900_000_000) is None and not m.fresh(n+900_000_000)
assert msg('STOP',5,n+950_000_000)=='STOP' and not m.fresh(n+950_000_000)
assert msg('AUTO',4,n+960_000_000) is None
assert msg('AUTO',6,n+970_000_000,age=300_000_000) is None
assert msg('MANUAL',1,n+980_000_000,b)=='MANUAL'
assert msg('AUTO',8,n+990_000_000) is None
assert msg('AUTO',2,n+1_000_000_000,b)=='AUTO'
print('PASS mode lease: stale, expiry, STOP, retired peer, no heartbeat rearm')
