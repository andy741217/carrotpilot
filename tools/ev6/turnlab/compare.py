"""Offline experiment only. No vehicle interfaces. Right positive."""
if __package__:
    from . import scenarios
else:
    import scenarios
from collections import deque
import math
import csv
from pathlib import Path
import numpy as np
if __package__:
    from . import baseline as stock
else:
    import baseline as stock

ROOT=Path(__file__).resolve().parent
DT=.01
SCALE=2590.
def simulate(profile,feedback,delay=6,load=1.,bias=0.):
    speed,curve=profile
    v=np.pad(speed,(100,300),mode='edge')
    k=np.pad(curve,(100,300))
    ds=v*DT
    psi=np.cumsum(k*ds)
    road=np.cumsum(ds*np.exp(1j*(psi-k*ds/2)))
    servo=stock.AngleServo()
    fifo=deque([0.]*delay)
    pos=complex(0,bias)
    yaw=angle=rate=cmd=0.
    log=[]
    for j,s in enumerate(v):
        # Both use the same future curvature and the same actuator.
        refpsi=psi[j-1] if j else 0.
        refpos=road[j-1] if j else 0j
        e=((pos-refpos)*np.exp(-1j*refpsi)).imag
        dh=yaw-refpsi
        target=k[min(j+30,len(k)-1)]
        if feedback==1:
            # Damped path error in a virtual road frame. No stored peak angle.
            target-=.012*e+.18*dh
        elif feedback==2:
            # Smooth deadband as the car settles, with heading damping.
            correction=.009*e+.15*dh
            target-=correction*min(1.,abs(correction)/.0015)
        servo.feed(-target*SCALE)
        raw,_=servo.update(-angle,s,0.,21,s<4)
        cmd+=max(-.026,min(.026,-raw-cmd))
        fifo.append(cmd)
        torque=fifo.popleft()
        # Synthetic first-order wheel-rate dynamics with friction and restoring load.
        visc=stock.interp(s,stock.SPEEDS,stock.VISCOUS)
        stiff=stock.interp(s,stock.SPEEDS,stock.STIFFNESS)
        residual=torque-load*stiff*angle
        drag=stock.interp(s,stock.SPEEDS,stock.FRICTION)
        wanted=math.copysign(max(0.,abs(residual)-drag),residual)/(load*visc)
        rate+=(wanted-rate)*DT/.08
        angle+=rate*DT
        turn=angle/SCALE*ds[j]
        pos+=ds[j]*np.exp(1j*(yaw+turn/2))
        yaw+=turn
        diff=((pos-road[j])*np.exp(-1j*psi[j])).imag
        log.append((road[j],pos,diff,yaw-psi[j],angle,cmd))
    return np.array(log).T

def scores(trace,sign):
    ref,path,e,dh,a,cmd=trace
    e=e.real*sign
    return np.array([np.sqrt(np.mean(e**2)),max(0,-min(e)),max(0,max(e)),abs(e[-1]),abs(np.degrees(dh.real[-1])),max(abs(a[-100:])),sum(abs(cmd.real)>.999)*DT])

def main():
    profiles=scenarios.profiles()
    results=[]
    names=['rms_m','outside_m','inside_m','exit_m','exit_deg','last_wheel_peak_deg','saturation_s']
    for name,profile in profiles.items():
        for delay in [3,6,10]:
            for load in [.85,1.,1.2]:
                for bias in [0.,-.25,.25]:
                    pair=[scores(simulate(profile,f,delay,load,bias),np.sign(profile[1].sum())) for f in (0,1,2)]
                    results.append([name,delay,load,bias,*pair[0],*pair[1],*pair[2]])
                    if (delay,load,bias)==(6,1.,0.):print(name,np.round(pair,3))
    with open(ROOT/'results.csv','w',newline='') as out:
        w=csv.writer(out)
        w.writerow(['case','delay_steps','load','initial_offset_m']+[f+'_'+n for f in ['base','first','candidate'] for n in names])
        w.writerows(results)
    z=np.array([r[4:] for r in results])
    print('medians',np.round(np.median(z,axis=0),3),'improved',sum(z[:,14:]<z[:,:7]),'max',np.round(z.max(axis=0),2))
if __name__=='__main__':main()
