"""Drive MuJoCo with the actual wheel targets and rounded servo pulse from portable C."""
from dataclasses import dataclass,asdict
from collections import deque
from datetime import datetime
from pathlib import Path
from math import radians,exp,pi
import argparse, json, sys
from board_port import NativePort,ArmPort,build,ENTRY,test_cal,Cal
from engine import RADIUS,Drive
from simulate import Trial,parse,run
from measure import write_json
from track import HERE

@dataclass
class Rig:
    # These describe the simulated rig, not the values believed by C.
    center_us:int=1500
    left_us:int=1900
    right_us:int=1100
    left_rad:float=.59
    right_rad:float=.59
    zero_deg:float=0.
    steering_gain:float=1.
    left_gain:float=1.
    right_gain:float=1.
    lag_ms:int=0
    wheel_tau_ms:float=0.
    servo_tau_ms:float=0.
    counts_rev:int=0
    def check(self):
        if not (min(self.left_us,self.right_us)<self.center_us<max(self.left_us,self.right_us)
                and 0<min(self.left_us,self.right_us) and max(self.left_us,self.right_us)<5001
                and .01<self.left_rad<=.60 and .01<self.right_rad<=.60 and abs(self.zero_deg)<=15
                and .2<=self.steering_gain<=2. and .1<=self.left_gain<=1.5 and .1<=self.right_gain<=1.5
                and 0<=self.lag_ms<=300 and self.lag_ms%2==0 and 0<=self.wheel_tau_ms<=500
                and 0<=self.servo_tau_ms<=500 and 0<=self.counts_rev<=1000000
                and isinstance(self.counts_rev,int) and isinstance(self.lag_ms,int)):
            raise ValueError('模拟执行器参数越界。延时用 2 ms 的整数倍。')
    def angle(self,pulse):
        if not pulse:return 0.
        d=pulse-self.center_us
        if d*(self.left_us-self.center_us)>=0:u=d*self.left_rad/(self.left_us-self.center_us)
        else:u=-d*self.right_rad/(self.right_us-self.center_us)
        return min(.59,max(-.59,radians(self.zero_deg)+self.steering_gain*u))

class Capture:
    def __init__(self,base,sim,rig):
        self.base=base;self.sim=sim;self.n=rig.counts_rev
        self.prev=self.ticks() if self.n else None
    def ticks(self):
        return [round(float(self.sim.vehicle.d.joint(k+'_spin').qpos[0])*self.n/(2*pi))
                for k in ('left','right')]
    def apply(self,raw):
        # Timestamped pulse increments over the previous cycle. No true velocity or servo readback.
        raw=raw.copy()
        if self.n:
            now=self.ticks()
            for i,k in enumerate(('left_mps','right_mps')):
                raw[k]=(now[i]-self.prev[i])*(2*pi*RADIUS)/(self.n*self.sim.dt)
            self.prev=now
        raw.update(steer_rad=0.,beacon_valid=0,beacon_rad=0.)
        return self.base.apply(raw)

class BoardTrial(Trial):
    def __init__(self,args,port,rig):
        rig.check();self.rig=rig
        self.current=(0.,0.,0.);self.queue=deque([self.current]*(rig.lag_ms//2))
        self.mix=[1.-exp(-2./ms) if ms else 1. for ms in (rig.wheel_tau_ms,rig.wheel_tau_ms,rig.servo_tau_ms)]
        super().__init__(args,controller=port)
        self.instruments=Capture(self.instruments,self,rig)
    def tick(self):
        rec=super().tick()
        r=self.rig;t=self.controller.last.target
        stopped=(self.applied.stop or t.brake)
        if not self.controller.last.fault and not self.end:angle=r.angle(t.servo_us)
        else:angle=0.
        left,right=(0.,0.) if stopped else (t.left_mps,t.right_mps)
        self.target=(left*r.left_gain,right*r.right_gain,angle)
        self.applied=Drive(.5*(left+right),angle,bool(stopped))
        rec.update(command_mps=self.applied.speed,command_rad=angle,command_stop=int(stopped),
            board_left_mps=t.left_mps,board_right_mps=t.right_mps,servo_us=t.servo_us,
            port_fault=int(self.controller.last.fault),saturated=t.limited,
            actuator_left_mps=self.current[0],actuator_right_mps=self.current[1],actuator_rad=self.current[2],
            physical_steer_rad=float(self.vehicle.d.sensor('steer_angle').data[0]))
        # Physical readback is for the report only. Capture supplied neither angle nor beacon to C.
        rec['steer_deg']=round(rec['physical_steer_rad']*180/pi,3)
        return rec
    def advance(self):
        # Downstream of qj_mix. Keep the three commands independent all the way to MuJoCo.
        n=next(self.frames);dt=self.vehicle.m.opt.timestep
        if abs(dt-.002)>1e-9:raise ValueError('Rig timing requires 2 ms physics')
        if not self.rig.lag_ms and min(self.mix)==1.:
            self.current=self.target
            self.vehicle.advance_axles(*self.current,n)
        else:
            for i in range(n):
                self.queue.append(self.target);delayed=self.queue.popleft()
                self.current=tuple(old+(new-old)*k for old,new,k in zip(self.current,delayed,self.mix))
                self.vehicle.advance_axles(*self.current,1,refresh=i+1==n)
        self.dt=n*dt
    def finish(self):
        r=super().finish()
        c=self.controller
        m=dict(backend='ARM instruction emulation' if isinstance(c,ArmPort) else 'native C',
               gray_only=c.gray,rig=asdict(self.rig),calibration={k:getattr(c.cal,k) for k,_ in c.cal._fields_},
               first_fault=c.faults,limited_samples=sum(x['saturated'] for x in self.records),
               step_count=len(self.records),readback_in_c=False)
        r['port']=m
        write_json(self.dir/'summary.json',r)
        from review import report
        report(self.dir,r,self.records)
        return r

def drive(argv,rig=None,cal=None,arm=False,driver=None,defines=()):
    a=parse(['--mode','user','--source',ENTRY,'--start','garage','--duration','420',*argv])
    if a.mode!='user' or a.lib:raise ValueError('移植测试只接受用户 C 源码')
    if a.start=='garage':a.driver_stop=True
    if not a.out:a.out=str(HERE/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_board'))
    gray=(a.source==ENTRY)
    if driver is None:
        driver=(ArmPort if arm else NativePort)(build(arm,a.source,a.extra,gray,defines),cal,gray)
    else:driver.reset(cal)
    return run(a,lambda a:BoardTrial(a,driver,rig or Rig()))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    p.add_argument('--arm',action='store_true',help='run compiled Cortex-M7 instructions in software')
    p.add_argument('--rig',type=Path,help='JSON with optional physical and calibration groups')
    p.add_argument('--pitch-c',type=float,help='override C pitch in degrees independently of the simulated camera')
    args,rest=p.parse_known_args()
    config=json.loads(args.rig.read_text('utf-8-sig')) if args.rig else {}
    if set(config)-{'physical','calibration'}:p.error('only physical / calibration are recognized')
    rig=Rig(**config.get('physical',{}));cal=test_cal()
    for k,v in config.get('calibration',{}).items():
        if k not in dict(Cal._fields_):p.error('unknown calibration field '+k)
        setattr(cal,k,v)
    defines=[]
    if args.pitch_c is not None:
        if not 5<=args.pitch_c<=65:p.error('invalid --pitch-c')
        defines=[f'PV_PITCH={args.pitch_c:.6f}f']
    drive(rest,rig,cal,args.arm,defines=defines)

