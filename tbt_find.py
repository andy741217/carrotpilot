"""Looks in the CAN frames of a drive for the distance to the next turn that Google Maps showed. Reads logs only."""
import os,sys
import numpy as np
from tools.ev6.turn_check import find_logs,events
T0=1798523013508/1e3
P=np.array([[float(x) for x in p.split(",")] for p in "0,20 5,19 14,18 20,18 30,17 39,16 54,15 65,14 79,13 90,12 105,11 119,10 134,9 150,8 155,8 170,7 185,6 199,5 671,18 672,17 681,16 691,15 701,14 711,13 721,12 724,12 731,11 742,10 752,9 755,9 762,8 772,7 782,7 784,6 802,5 953,30 993,29 1003,28 1013,27 1023,26 1025,25 1032,24 1043,23 1053,22 1063,21 1073,20 1083,19 1085,18 1093,17 1104,16 1113,15 1123,14 1133,13 1143,12 1163,11 1164,10 1175,9 1183,8 1195,7 1204,6 1213,5 1293,45 1314,40 1354,40 1363,35 1393,35 1404,30 1424,29 1434,27 1443,26 1453,25 1464,23 1475,22 1483,21 1493,20 1504,18 1514,17 1524,16 1534,15 1543,14 1554,13 1564,12 1574,11 1585,10 1595,8 1605,7 1615,6 1625,5 1625,5 1705,9 1714,8 1724,7 1744,6".split()])
T,D=T0+P[:,0]/10,P[:,1]*10
LAGS=(-1.,-.5,0.,.5,1.,1.5,2.,3.)
KNOWN=(0x4CC,0x63E,0x640,0x4E8,0x6E7)
def scan(M,y):
  """best (|r|, order, start bit, width) of all bit fields"""
  n,b=M.shape;y=y/np.sqrt((y*y).sum());best=(0,)
  for name in("LE","BE"):
    B=np.unpackbits(M,axis=1,bitorder="little" if name=="LE" else "big").astype(np.float64);live=np.r_[0,np.cumsum(B.std(0)>0)]
    for w in(6,7,8,9,10,11,12,14,16,20,24):
      m=b*8-w+1
      if m<1:continue
      X=np.zeros((n,m))
      for k in range(w):X+=B[:,k:k+m]*2.**(k if name=="LE" else w-1-k)
      X-=X.mean(0);q=np.sqrt((X*X).sum(0));r=np.where(live[w:]-live[:-w]>=4,abs(y@X)/np.maximum(q,1e-9),0)
      s=int(r.argmax())
      if r[s]>best[0]+1e-6:best=(float(r[s]),name,s,w)
  return best
def main(root="/data/media/0/realdata"):
  S={};wall=[];lo,hi=T[0]-10,T[-1]+10;used=0;near=[]
  for _,p in find_logs(root):
    m=os.path.getmtime(p)
    if not lo-7200<m<hi+7200:continue
    off=None;hold=[];first=last=None
    try:
      for e in events(p):
        k=e.which();t=e.logMonoTime/1e9
        if k=="clocks" and e.clocks.wallTimeNanos>17e17:off=e.clocks.wallTimeNanos/1e9-t
        elif k=="initData" and off is None and e.initData.wallTimeNanos>17e17:off=e.initData.wallTimeNanos/1e9-t
        elif k=="can":hold.append((t,[(c.src,c.address,bytes(c.dat)) for c in e.can]))
    except Exception as x:print("cut",os.path.basename(os.path.dirname(p)),type(x).__name__)
    if off is None or not hold:continue
    near.append((hold[0][0]+off,hold[-1][0]+off))
    if hold[-1][0]+off<lo or hold[0][0]+off>hi:continue
    used+=1
    for t,fs in hold:
      t+=off
      if lo<=t<=hi:
        for s,a,d in fs:
          if s<128:
            L=S.setdefault((s,a,len(d)),[[],[]])
            if not L[1] or L[1][-1]!=d or t-L[0][-1]>1:L[0].append(t);L[1].append(d)
    print("segment",used,"messages",len(S),flush=True)
  print("TBTFIND segments",used,"messages",len(S),"buses",sorted({k[0] for k in S}))
  if not used:
    import datetime
    for a,b in near[-8:]:print("log",datetime.datetime.fromtimestamp(a),b-a)
    print("want",datetime.datetime.fromtimestamp(lo));return
  print("known",[f"{k[0]}:{k[1]:X}" for k in S if k[1] in KNOWN] or "NONE")
  R=[]
  for (s,a,n),(t,d) in S.items():
    if n==0 or len(set(d))<5:continue
    t=np.array(t);A=np.frombuffer(b"".join(d),np.uint8).reshape(-1,n);best=(0,)
    for l in LAGS:
      q=T+l;i=np.searchsorted(t,q,side="right")-1;ok=(i>=0)&(q<t[-1]+3)&(q-t[np.maximum(i,0)]<3)
      if ok.sum()<40:continue
      r=scan(A[i[ok]],D[ok]-D[ok].mean())
      if r[0]>best[0]+1e-6:best=(*r,l,int(ok.sum()))
    if best[0]:R.append((best,s,a,n))
  R.sort(reverse=True)
  for b,s,a,n in R[:10]:print(f"{b[0]:.3f} bus{s} 0x{a:X} len{n} {b[1]} bit{b[2]}+{b[3]} lag{b[4]} n{b[5]}")
  print("RESULT","FOUND" if R and R[0][0][0]>.9 else "NOT FOUND")
main(*sys.argv[1:])
