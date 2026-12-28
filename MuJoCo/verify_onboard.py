"""Same-input numerical test for the reference 2S controller, PID and duty computation.
No timing, interrupt or peripheral claims are made by this instruction test.
"""
from pathlib import Path
import argparse,json,csv,ctypes as C
import numpy as np
from engine import Vehicle,RADIUS
from replay import clips
from board_port import NativePort,ArmPort,build,test_cal,PCB,OUT
from wheel_control import WheelSpeed,Setting
from vehicle_io import Bridge,Plant,Spec
from measure import write_json

def compare(folder,out):
    r=json.loads((folder/'summary.json').read_text('utf8'))
    if r['source']!=PCB or r['run']['save_every']!=1:raise ValueError('need a 2S controller full-rate replay')
    out.mkdir(exist_ok=True,parents=True)
    c=test_cal();c.wheel_limit_mps=4.7
    native=NativePort(build(name=PCB),c)
    arm=ArmPort(build(True,name=PCB,dest=OUT/'verify_pcb'),c)
    maxdiff={};cases={};count=0
    def check(k,a,b):
        diff=abs(float(a)-float(b))
        if not np.isfinite(diff):raise AssertionError(k)
        maxdiff[k]=max(maxdiff.get(k,0.),diff);cases[k]=cases.get(k,0)+int(diff!=0.)
    with (folder/'telemetry.csv').open(encoding='utf-8-sig') as f:
        logs=csv.DictReader(f)
        for (rgb,g,_,s,_),log in zip(clips(folder/'replay.npz'),logs,strict=True):
            a=native.invoke(g,None,s);b=arm.invoke(g,None,s)
            if a.fault or b.fault:raise AssertionError('fault')
            for k in ('valid','flags','look_y','threshold','error_px','confidence'):
                check(k,getattr(a.vision,k),getattr(b.vision,k))
            for k in ('left','right','mid2'):
                check(k,getattr(a.vision,k)[:]!=getattr(b.vision,k)[:],0)
            for k in ('servo_us','steer_rad','left_mps','right_mps','brake','limited'):
                check(k,getattr(a.target,k),getattr(b.target,k))
            check('native_vs_saved_pulse',a.target.servo_us,int(log['servo_us']))
            count+=1
            if count%1000==0:print('image',count,flush=True)
    def load(name):
        with np.load(folder/name,allow_pickle=False) as z:return dict(zip(z['columns'].tolist(),z['data'].T))
    motor=load('motor_log.npz');power=load('power_log.npz')
    with Vehicle() as v:
        cfg=Setting(**r['pid']['gains'])
        ports=[WheelSpeed(v,p,cfg,r['run']['wheel_scale']) for p in (native,arm)]
        nom=Plant()
        bridges=[Bridge(p,Spec(RADIUS,nom.gear,nom.efficiency,nom.motor_kt,nom.motor_ohm,nom.current_a,nom.duty)) for p in ports]
        # Signed counter deltas originate in the physical simulation. Inject only the
        # same encoder counts and sensor voltages, never world coordinates or body speed.
        sample=[0,0]
        for p in ports:
            p.offset=(0,0);p.prev=p.offset;p.counts=lambda:tuple(sample)
        steps=len(motor['t_s'])
        for i in range(steps):
            sample[0]=int(motor['left_ticks'][i]);sample[1]=int(motor['right_ticks'][i])
            a,b=(p.read(motor['left_ref_mps'][i],motor['right_ref_mps'][i]) for p in ports)
            for s in ('left','right'):
                w,z=getattr(a,s),getattr(b,s)
                for key in ('raw','mps','error','p','i','d','torque','limited'):
                    check('pid_'+key,getattr(w,key),getattr(z,key))
                check('native_vs_saved_tau',w.torque,motor[s+'_tau_Nm'][i])
            q,h=(j.step(w,power['adc_V'][i]) for j,w in zip(bridges,(a,b)))
            check('duty_flag',q.limited,h.limited)
            check('duty_left',q.left,h.left);check('duty_right',q.right,h.right)
            if i%10000==9999:print('PID and PWM',i+1,flush=True)
    exact=('valid','flags','look_y','threshold','left','right','mid2','servo_us','brake','limited',
           'native_vs_saved_pulse','pid_limited','duty_flag')
    ok=all(v==0. if k in exact else v<=1.e-4 for k,v in maxdiff.items())
    data=dict(images=count,pid_cycles=steps,pwm_cycles=steps,sections=arm.sections,
              maximum_difference=maxdiff,non_identical_count=cases,exact_fields=exact,within_tolerance=ok)
    write_json(out/'audit.json',data);print('compared',count,steps,ok)
    if not ok:raise AssertionError(data)
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('input',nargs='?',type=Path,default=Path('reports/transfer/pcb_native'))
    p.add_argument('--out',type=Path,default=Path('reports/transfer/pcb_compare'))
    a=p.parse_args();compare(a.input,a.out)

