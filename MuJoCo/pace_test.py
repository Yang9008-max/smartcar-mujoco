"""Assess straight acceleration under rear torque limits and a conditional centre-line pace estimate."""
from pathlib import Path
from math import sqrt,pi
import argparse
import numpy as np
from engine import Vehicle
from wheel_control import WheelSpeed,Setting
from board_port import NativePort
from pid_run import ContactMeter,record_physics,full_metrics,save_physics,NAMES
from measure import write_json
from dataclasses import asdict

def estimate(v,fan=0,linear=None,lateral=None):
    """Time for a point constrained to follow the centre of this reference path.
    Optimistic within that assumption: independent longitudinal/lateral limits, no delay,
    instantaneous curvature changes, no drag, grade, tyre transients or ramp restrictions.
    NOT a proof about all possible racing lines.
    """
    t=v.t; mass=float(v.m.body_subtreemass[v.ch]);g=9.81
    mu=float(v.d.contact[0].friction[0])
    h=float(v.d.subtree_com[v.ch][2]);x=float(v.d.subtree_com[v.ch][0]-v.d.qpos[0])
    tread=abs(float(v.m.body('left').pos[1]));base=float(v.m.body('front_fork').pos[0])
    geometric=g*tread*(1.-x/base)/h
    ay=(g+fan/mass)*mu if lateral is None else lateral
    ax=.108*2/(.0315*mass) if linear is None else linear
    s=t.s; ds=np.diff(s)
    k=np.diff(np.unwrap(t.yaw))/ds
    speed=np.sqrt(ay/np.maximum(abs(k),1e-8))
    sq=np.minimum(speed,np.roll(speed,1))**2
    for unused in range(2):
        for i in range(len(sq)):
            j=(i+1)%len(sq)
            sq[j]=min(sq[j],sq[i]+2*ax*ds[i])
        for i in reversed(range(len(sq))):
            sq[i]=min(sq[i],sq[(i+1)%len(sq)]+2*ax*ds[i])
    u=np.sqrt(sq)
    seconds=float(np.sum(2*ds/(u+np.roll(u,-1))))
    return dict(mass=mass,mu=mu,fan_N=fan,ax=ax,ay=ay,static_tip_no_fan_mps2=geometric,h=h,x=x,base=base,track=2*tread,
        metres=t.length,lap_s=seconds,mean_mps=t.length/seconds,peak_mps=float(u.max()),
        circle56_mps=sqrt(.56*ay),circle56_at_four=4**2/.56,required_two_s=2*t.length/4.)

def sprint(base):
    # A 5.4 m straight on the last stretch. Set steering to zero. This is NOT a lap.
    cfg=Setting();rows=[]
    with Vehicle() as v:
        x0=v.t.road_length-5.40
        v.reset(s=x0)
        if abs(np.sin(v.yaw))>.01:raise RuntimeError('not on a straight')
        p=NativePort();w=WheelSpeed(v,p,cfg);m=ContactMeter(v)
        for i in range(1600):
            t=i*.002
            target=min(4.24,max(0.,t-.1)*4.5,max(0.,2.11-t)*3.9)
            rows.append(record_physics(v,w,m,(target,target,0.),-1,-1,0,1500))
        a=np.array(rows);x=dict(zip(NAMES,a.T));truth=x['body_mps']
        if max(np.abs(x['y_m']-x['y_m'][0]))>.05 or max(abs(x['x_m']-x['x_m'][0]))>5.40:
            raise RuntimeError('straight too short')
        metrics,events=full_metrics(a)
        metrics.update(backend='PC straight only',surface_override=None,gains=asdict(cfg),
                       span_m=float(np.sum(truth)*.002),at_least_4_s=round(np.sum(truth>=4)*.002,4),
                       max_ref_mps=float(x['ref_mps'].max()),end_speed=float(truth[-1]),obstacles=sorted(v.contacts))
        print('sprint',metrics['speed']['body'],metrics['span_m'],metrics['at_least_4_s'],metrics['slip']['sustained_count'])
        folder=base/'straight_4';folder.mkdir(parents=True,exist_ok=True)
        save_physics(folder,a,metrics,events)
        return metrics

def main(base):
    base.mkdir(exist_ok=True,parents=True)
    with Vehicle() as v:
        q=[estimate(v),estimate(v,3.)]
        for a in (15,20,25,30,35,40):
            q.append(estimate(v,linear=a*.5,lateral=a))
        print('centre line',q[0],q[1]['mean_mps'])
        write_json(base/'pace_estimate.json',q)
    sprint(base)
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=Path('reports/transfer'))
    main(p.parse_args().out)

