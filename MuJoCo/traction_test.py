"""Repeat one acceleration/braking pulse on two floors. No camera or trajectory feedback."""
from dataclasses import asdict
import argparse
from pathlib import Path
import mujoco as mj
import numpy as np
from engine import Vehicle
from pid_run import record_physics,full_metrics,save_physics,NAMES
from wheel_control import Setting,WheelSpeed
from wheel_slip import ContactMeter
from board_port import NativePort
from measure import write_json

def check_point(meter):
    """Compare contact Jacobian × qvel with world velocity from the body's CoM and angular velocity."""
    car=meter.car;d=car.d;m=car.m
    spatial=np.zeros(6);peak=0.;count=0
    for c in d.contact:
        geoms=(c.geom1,c.geom2)
        if not any(g in car.ground for g in geoms):continue
        for g in geoms:
            if g not in car.tires:continue
            body=m.geom_bodyid[g]
            mj.mj_objectVelocity(m,d,mj.mjtObj.mjOBJ_BODY,body,spatial,0)
            via_com=spatial[3:]+np.cross(spatial[:3],c.pos-d.xipos[body])
            mj.mj_jac(m,d,meter.jac,None,c.pos,body)
            peak=max(peak,float(np.linalg.norm(via_com-meter.jac@meter.qd)));count+=1
    return peak,count

def trial(base,port,mu):
    folder=base/('normal_floor' if mu is None else 'low_grip')
    folder.mkdir(parents=True,exist_ok=True)
    cfg=Setting();rows=[];err=0.;count=0
    with Vehicle() as v:
        v.reset(s=-1.12)
        if mu is not None:v.m.geom_friction[list(v.tires)+list(v.ground),0]=mu
        port.reset();w=WheelSpeed(v,port,cfg);m=ContactMeter(v)
        for i in range(1000):
            t=i*.002
            target=min(.59,max(0.,t-.15)*1.4,max(0.,1.45-t)*1.4)
            rows.append(record_physics(v,w,m,(target,target,0.),-1,-1,0,1500))
            if i%7==0:
                e,c=check_point(m);err=max(e,err);count+=c
        friction={v.m.geom(g).name:float(v.m.geom_friction[g,0]) for g in sorted([*v.tires,*v.ground])}
        if count<200 or err>=1.e-8:raise AssertionError((err,count))
    a=np.array(rows);x=dict(zip(NAMES,a.T))
    metrics,events=full_metrics(a)
    i=int(np.argmax(abs(x['enc_mps']-x['body_mps'])))
    metrics.update(backend='PC straight-line test',surface_override=mu,gains=asdict(cfg),friction=friction,
                   check=dict(count=count,error_mps=err),
                   worst_encoder_error=dict(t_s=round(x['t_s'][i],4),encoder_mps=x['enc_mps'][i],body_mps=x['body_mps'][i]))
    save_physics(folder,a,metrics,events)
    q=metrics['slip']
    print(folder.name,q['sustained_count'],[q['wheels'][w]['long_longest_ms'] for w in ('left','right','front')],
          metrics['worst_encoder_error'],metrics['check'])
    return metrics

def main(base):
    port=NativePort()
    a=trial(base,port,None)
    b=trial(base,port,.06)
    if a['slip']['sustained_count'] or not all(b['slip']['wheels'][w]['long_sustained'] for w in ('left','right')):
        raise AssertionError('positive or negative control failed')
    write_json(base/'traction.json',dict(normal_floor=a,low_grip=b))
    return a,b

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=Path('reports/transfer'))
    main(p.parse_args().out)

