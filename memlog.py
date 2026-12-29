"""What filled the memory on the last drives. Reads logs only."""
import sys,time
from tools.ev6.turn_check import find_logs,events
err="";L=find_logs(sys.argv[1] if len(sys.argv)>1 else "/data/media/0/realdata")[-20:];S=[];off=0
name=lambda p:(next((a for a in list(p.cmdline)[:4] if "openpilot" in a or a.endswith(".py")),"") or p.name).replace("openpilot.","")[-34:]
for j,(_,f) in enumerate(L):
  u=None
  try:
    for e in events(f):
      k=e.which();t=e.logMonoTime/1e9
      if k=="clocks" and e.clocks.wallTimeNanos>1.7e18:off=e.clocks.wallTimeNanos/1e9-t
      elif k=="deviceState":u=e.deviceState.memoryUsagePercent
      elif k=="procLog" and (not S or not 0<=t+off-S[-1][0]<5):
        P={}
        for p in e.procLog.procs:P[name(p)]=P.get(name(p),0)+(p.memPss or p.memRss)/1048576
        m=e.procLog.mem;S.append((t+off,u,m.total/1048576,m.available/1048576,m.shared/1048576,P))
  except Exception as x:err=repr(x)[:90]
  print(f"\r{j+1}/{len(L)}",end="",flush=True)
print("\nMEMLOG",len(S),err)
if S:
  h=lambda t:time.strftime("%m/%d %H:%M:%S",time.gmtime(t+28800));w=min(S,key=lambda s:s[3]);same=[s for s in S if s[0]<=w[0] and w[0]-s[0]<7200];a=same[0]
  for n,s in(("early",a),("worst",w),("last",S[-1])):print(n,h(s[0]),f"used {s[1]}% total {s[2]:.0f} free {s[3]:.0f} shared {s[4]:.0f} MB")
  for k in sorted(w[5],key=lambda k:-w[5][k])[:14]:print(f"{w[5][k]:6.0f} MB  early {a[5].get(k,0):5.0f}  {k}")
