"""How the wheel followed the model into and out of the turns of the last drives. Reads logs only."""
import sys,time
import numpy as np
from tools.ev6.turn_check import find_logs,events,turns
TW=28800
def lag(w,x,m):
  i=np.flatnonzero(m);e=[(np.mean((w[np.maximum(i-n,0)]-x[i])**2),n) for n in range(0,130,2)];return min(e)[1]/100
def main(first="13:30",last="24:00",limit=60):
  L=find_logs("/data/media/0/realdata" if len(sys.argv)<4 else sys.argv[3])[-limit:]
  R=[];off=None;S={};cut=0
  for j,(_,p) in enumerate(L):
    st=ct=pr=nav=None;turn="none";own=False;tq=0.;tl=0;tn=-9
    try:
      for e in events(p):
        k=e.which();t=e.logMonoTime/1e9
        if k=="clocks" and e.clocks.wallTimeNanos>1.7e18:off=e.clocks.wallTimeNanos/1e9-t
        elif k=="carState":st=e.carState
        elif k=="carControl":ct=e.carControl
        elif k=="carOutput":tq=e.carOutput.actuatorsOutput.torque
        elif k=="vehicleParameters":pr=e.vehicleParameters
        elif k=="lateralDelay":S["delay"]=round(e.lateralDelay.lateralDelay,2)
        elif k=="modelDataV2SP":turn=str(e.modelDataV2SP.laneTurnDirection)
        elif k=="customReservedRawData1":own=len(bytes(e.customReservedRawData1))>0
        elif k=="navInstruction":nav=e.navInstruction.maneuverDistance if e.valid and e.navInstruction.maneuverType else None;tn=t
        elif k=="controlsState" and st and ct and pr and t-tl>.018:
          tl=t;c=e.controlsState;a=st.steeringAngleDeg-pr.angleOffsetDeg
          d=nav-st.vEgo*(t-tn) if nav is not None and t-tn<2.5 else np.nan
          R.append((t+(off or 0),st.vEgo,a,0,a+(c.desiredCurvature-c.curvature)*-2534*(1+.00085*st.vEgo**2),tq,ct.latActive,st.steeringPressed,
                    turn!="none",d,st.leftBlinker or st.rightBlinker,st.gasPressed,st.brakePressed,st.steeringTorque,own))
    except Exception:cut+=1
    print(f"\r{j+1}/{len(L)}",end="",flush=True)
  print()
  try:
    from openpilot.common.params import Params
    P=Params();S.update({k:P.get(k) for k in("Ev6AngleServo","Ev6CityDelay","Ev6GoogleGuide","LaneTurnValue")})
  except Exception:pass
  print("TURNRETURN segments",len(L),"cut",cut,S)
  A=np.array(R,float)
  if len(A)<300:print("no data");return
  A=A[np.argsort(A[:,0],kind="stable")];sec=(A[:,0]+TW)%86400
  h=lambda s:int(s[:2])*3600+int(s[3:])*60
  A=A[(sec>=h(first))&(sec<=h(last))&(A[:,0]>A[-1,0]-43200)]
  if len(A)<300:print("no data in that time");return
  I=[[],[]];n=0;out=[]
  for a,b in turns(A):
    t0=A[a,0];q=A[(A[:,0]>t0-9)&(A[:,0]<A[b,0]+3)]
    if len(q)<100 or np.diff(q[:,0]).max()>.6:continue
    t=np.arange(max(t0-2,q[0,0]),q[-1,0],.01);f=lambda k:np.interp(t,q[:,0],q[:,k])
    v,x,w,tq,on,hand,sens=f(1),f(2),f(4),f(5),f(6),f(7),f(13);z=np.sign(x[abs(x).argmax()]);x,w,sens=x*z,w*z,sens*z
    if x.max()<50:continue
    n+=1;head=f"[{time.strftime('%H:%M:%S',time.gmtime(t0+TW))}] {'左' if z>0 else '右'} {v.min()*3.6:.0f}-{v.max()*3.6:.0f}km/h"
    if on.mean()<.5:out.append(head+f" 實際{x.max():.0f}° OP沒在轉");continue
    W=w.max();k=len(w)-1-int(np.argmax(w[::-1]>=W*.95));i=np.arange(len(w));N=(w>.15*W)&(i<=k);O=(i>k)&(i<k+260)
    end=w[-1]>.4*W;g=w-x;hi,ho=(hand*(i<=k)).sum()/100,(hand*O).sum()/100
    line=head+f" 要{W:.0f}° 實{x.max():.0f}° 力{abs(tq).max()*100:.0f}%"
    if on.mean()<.95:line+=f" OP{on.mean()*100:.0f}%"
    if N.sum()>30:
      l=lag(w,x,N);line+=f"\n  入彎 慢{l:.2f}s 差{abs(g[N]).mean():.0f}°/最多{g[N].max():.0f}° 手{hi:.1f}s"
      if on[N].min()>.5 and hi<.3:I[0].append((l,abs(g[N]).mean(),g[N].max()))
    if O.sum()>100 and not end:
      l=lag(w,x,O);line+=f"\n  回正 慢{l:.2f}s 差{abs(g[O]).mean():.0f}°/最多{-g[O].min():.0f}° 過頭{max(0,-x[O].min()):.0f}° 最快{-np.diff(x[O]).min()*100:.0f}°/s 手{ho:.1f}s"
      if on[O].min()>.5 and ho<.3:I[1].append((l,abs(g[O]).mean(),-g[O].min()))
    else:line+="\n  回正 沒錄完或OP已解除"
    pre=q[q[:,0]<A[b,0]];s=pre[pre[:,8]>0];u=pre[pre[:,10]>0]
    line+="\n  轉彎指令"+(f" 彎前{s[0,0]-t0:+.1f}s {s[0,1]*3.6:.0f}km/h"+(f" 導航剩{s[0,9]:.0f}m" if s[0,9]==s[0,9] else "") if len(s) else " 沒有")+(" 燈:它打的" if (pre[:,14]>0).any() else "")+(" 燈:你打的" if len(u) else "")
    if pre[:,11].any():line+=" 踩油門"
    if pre[:,12].any():line+=" 踩煞車"
    out.append(line)
  print("\n".join(out[-16:]) or "no turns");print("turns",n)
  for name,d in zip(("入彎","回正"),I):
    if d:m=np.median(np.array(d),0);print(f"{name} 沒碰方向盤的{len(d)}個 中位: 慢{m[0]:.2f}s 差{m[1]:.0f}° 最多{m[2]:.0f}°")
main(*sys.argv[1:3])
