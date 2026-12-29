"""Automatic overtaking, step 0: how far back do the corner radars see on this car, and what would have happened? Reads logs only."""
import sys,time
from collections import Counter
from tools.ev6.turn_check import find_logs,events
from opendbc.can import CANParser
from opendbc.car.hyundai import rear_scan as rs
rs.SURROUND_BEHIND=(-130.,-1.)  # the display stops at 60 m, here all that the radar says
ADDR={a for b in rs.SURROUND_BANKS for a in b}
lane=lambda y,s:1.9<y*s<5.4
class Look:
  """near: any car within 60 m. calm: besides, none that would reach us within 10 s"""
  def __init__(s):s.since=None;s.new=False;s.t=0;s.wait=-99;s.open=[];s.out=Counter();s.worst=[]
  def step(s,t,ok,cars):
    left=[(x,v) for x,y,v in cars if lane(y,1)]
    free=not any(-60<x<12 for x,_ in left);calm=free and not any(x<0 and v>0 and -x<max(30,10*v) for x,v in left)
    for o in s.open:
      for x,v in left:
        if -10<x<8 and v>0 and o[2] is None:o[2]=(t-o[0],v)
    for o in [o for o in s.open if t-o[0]>8]:
      s.open.remove(o)
      if o[2]:
        s.out["hit"]+=1;s.out["hitcalm"]+=o[1];s.worst.append((round(o[2][0],1),round(o[2][1]*3.6)))
    if not ok or not 0<=t-s.t<1:s.since=None
    s.t=t
    if not ok:return
    if s.since is None:s.since=t;s.new=True
    if t-s.since<5:return
    if s.new:s.out["want"]+=1;s.out["blocked"]+=not free;s.new=False
    if free and t>s.wait:s.wait=t+20;s.out["go"]+=1;s.out["gocalm"]+=calm;s.open.append([t,calm,None])
def main():
  L=find_logs(sys.argv[1] if len(sys.argv)>1 else "/data/media/0/realdata")[-int(sys.argv[2] if len(sys.argv)>2 else 150):]
  P=[];K=Look();km=fast=0;err="";seen=Counter();n=0
  for j,(_,f) in enumerate(L):
    st=ld=md=None;ctl=False;bus=None;par=None;S=rs.SurroundObjects();T={};q=[];tl=tv=0.;t0=None
    try:
      for e in events(f):
        k=e.which();t=e.logMonoTime/1e9
        if k=="carState":
          st=e.carState;v=st.vEgo
          if 0<t-tv<.5:km+=v*(t-tv)/1000;fast+=(v>16.6)*(t-tv)/60
          tv=t
        elif k=="radarState":ld=e.radarState.leadOne
        elif k=="modelV2":md=e.modelV2
        elif k=="carControl":ctl=e.carControl.latActive
        elif k=="can" and st and st.vEgo>16.6:
          c=[(m.address,m.dat,m.src) for m in e.can if m.address in ADDR and m.src<128 and len(m.dat)==24]
          if not c:continue
          if bus is None:bus=c[0][2];par=CANParser("hyundai_canfd_rear_scan",[(a,20) for a in ADDR],bus)
          q.append((e.logMonoTime,c))
          if t-tl<.05:continue
          tl=t;t0=t0 or t;par.update(q);q=[];C=[]
          for i,x,y,vr in S.points(par,t):
            C.append((x,y,vr));a=T.get(i)
            if a is None:a=T[i]=[t,x,0,0.,t-t0<1]
            a[2]+=1;a[3]+=vr
            for s,w in((1,"L"),(-1,"R")):
              if lane(y,s) and x>-5 and a[1]<-8 and not a[4] and a[3]/a[2]>1.5:a[4]=True;P.append((w,-a[1],a[3]/a[2]*3.6,t-a[0]))
          set_=st.vCruise/3.6 if st.vCruise<200 else 0;v=st.vEgo
          want=bool(ld and md and ld.present and ctl and v>19.4 and ld.vLead<=.9*set_ and set_-ld.vLead>2.7 and ld.dRel<4*v
                    and len(md.laneLineProbs)==4 and md.laneLineProbs[0]>.5 and not(st.leftBlinker or st.rightBlinker))
          K.step(t,want,C)
    except Exception as x:err=repr(x)[:90];n+=1
    seen[bus]+=1
    print(f"\r{j+1}/{len(L)}",end="",flush=True)
  print(f"\nOVERTAKE logs {len(L)} cut {n} {err} km {km:.0f} fast(>60) {fast:.0f} min bus {dict(seen)}")
  for w in"LR":
    for lo,hi in((5,20),(20,40),(40,200)):
      p=sorted((d,s) for a,d,c,s in P if a==w and lo<=c<hi)
      if p:
        d=[x for x,_ in p];s=sorted(x for _,x in p);m=len(p)
        print(f"{w} faster {lo}-{hi}km/h n{m} first seen m: worst {d[0]:.0f} 10% {d[m//10]:.0f} mid {d[m//2]:.0f} best {d[-1]:.0f} | s before beside: 10% {s[m//10]:.1f} mid {s[m//2]:.1f}")
  o=K.out;print(f"want {o['want']} blocked {o['blocked']} | rule 60m: go {o['go']} car beside within 8s {o['hit']} | rule 60m+10s: go {o['gocalm']} car beside {o['hitcalm']}",K.worst[:8])
if __name__=="__main__":main()
