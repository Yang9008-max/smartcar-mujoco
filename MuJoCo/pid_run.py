"""Run actual per-wheel torque PID under the portable controller and record contact motion."""
from pathlib import Path
import argparse,csv,json,sys,time
from dataclasses import asdict
from datetime import datetime
import numpy as np
import mujoco as mj
from transfer_drive import BoardTrial,Rig
from board_port import ArmPort,NativePort,ENTRY,SPORT,FIELD,PCB,EXPLORE,PACE,build,HERE,test_cal
from vehicle_io import ElectricDrive,Plant
from wheel_control import WheelSpeed,Setting
from wheel_slip import WHEELS,FIELDS,ContactMeter,stats,LONG_LIMIT,SIDE_LIMIT,MIN_MS
from measure import write_json,write_csv
from simulate import parse,run

BASE=['t_s','sample','frame_id','lap','x_m','y_m','body_mps','enc_mps','ref_mps',
      'servo_us','steer_ref_rad','steer_rad','gyro_x','gyro_y','gyro_z','accel_x','accel_y','accel_z']
MOTOR=('ticks','delta','ref_mps','raw_mps','filt_mps','err_mps','p_Nm','i_Nm','d_Nm','tau_Nm','saturated')
NAMES=BASE+[wheel+'_'+name for wheel in WHEELS[:2] for name in MOTOR]+[wheel+'_'+name for wheel in WHEELS for name in FIELDS]
def wheel_row(s,n,delta,ref):
    return [n,delta,ref,s.raw,s.mps,s.error,s.p,s.i,s.d,s.torque,s.limited]
def record_physics(car,w,contact,reference,sample,frame_id,lap,servo_us):
    left,right,steer=reference;d=car.d
    duty=w.actuate(left,right,steer)
    x=float(d.qpos[0]);y=float(d.qpos[1]);t=car.now
    contact.before()
    mj.mj_step(car.m,d);car._record_contacts()
    # These sensors, actuator forces and xmat all refer to the just-computed instant t.
    gyro_acc=d.sensordata[:6].tolist()
    if w.electrics:gyro_acc=w.electrics.record(t,gyro_acc)
    body=float(contact.qd[:3]@d.xmat[car.ch,::3])
    if abs(float(d.actuator_force[0])-w.applied[0])>1e-6 or abs(float(d.actuator_force[1])-w.applied[1])>1e-6:
        raise RuntimeError('wheel torque mismatch')
    return [t,sample,frame_id,lap,x,y,body,(duty.left.mps+duty.right.mps)*.5,
            (left+right)*.5,servo_us,steer,float(d.sensordata[9]),*gyro_acc,
            *wheel_row(duty.left,w.absolute[0],w.inputs.left_delta,left),
            *wheel_row(duty.right,w.absolute[1],w.inputs.right_delta,right),
            *contact.sample()]

def full_metrics(a):
    x=dict(zip(NAMES,a.T));t=x['t_s']
    active=np.abs(x['ref_mps'])>.15
    def desc(q):
        return dict(mean=round(float(np.mean(q)),6),peak_abs=round(float(np.max(abs(q))),6),
                    rms=round(float(np.mean(q*q)**.5),6),p95_abs=round(float(np.quantile(abs(q),.95)),6))
    slip,events=stats(t,x)
    speed=dict(body=desc(x['body_mps']),encoder=desc(x['enc_mps']),encoder_minus_body=desc(x['enc_mps']-x['body_mps']),
               body_minus_ref=desc(x['body_mps']-x['ref_mps']))
    motors={}
    for k in WHEELS[:2]:
        err=x[k+'_err_mps']
        motors[k]=dict(end_ticks=int(x[k+'_ticks'][-1]),error=desc(err),
            error_moving=desc(err[active]) if active.any() else None,
            torque=desc(x[k+'_tau_Nm']),saturated_ms=int(x[k+'_saturated'].sum()*2))
    return dict(count=len(t),step_us=2000,speed=speed,wheels=motors,slip=slip,
           imu={k:desc(x[k]) for k in BASE[12:18]}),events

def save_physics(folder,ar,metrics,events):
    write_json(folder/'instrument.json',metrics)
    with (folder/'slip_events.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=['wheel','axis','start_s','duration_ms','sustained','peak','peak_time_s'])
        w.writeheader();w.writerows(events)
    with (folder/'physics_500hz.csv').open('w',encoding='utf-8-sig',newline='') as f:
        f.write(','.join(NAMES)+'\n')
        forms=['%.6f' if k=='t_s' else '%d' if k in ('sample','frame_id','lap','servo_us') or
               k.endswith(('_ticks','_delta','_saturated')) else '%.8g' for k in NAMES]
        np.savetxt(f,ar,fmt=forms,delimiter=',')
    np.savez_compressed(folder/'motor_log.npz',columns=np.array(NAMES),data=ar)

class PIDTrial(BoardTrial):
    def __init__(self,args,port,setting,friction=None):
        super().__init__(args,port,Rig(counts_rev=setting.counts_rev))
        self.pid_setting=setting;self.surface=friction
        self.realistic=getattr(args,'realistic',False)
        self.tire_profile=getattr(args,'tire_profile','cylinder')
        plant=Plant.load(getattr(args,'plant_file',None)) if self.realistic else None
        if plant and plant.mass_scale!=1.:
            v=self.vehicle
            v.m.body_mass[v.ch]*=plant.mass_scale;v.m.body_inertia[v.ch]*=plant.mass_scale
            mj.mj_setConst(v.m,v.d)
        if self.tire_profile=='rounded':
            # Retain the wheel centres, outside dimensions, masses and moments of inertia.
            # The contact surface is a spheroid approximation of a rounded tread.
            v=self.vehicle
            for i in v.tires:
                r,h,_=v.m.geom_size[i]
                v.m.geom_type[i]=mj.mjtGeom.mjGEOM_ELLIPSOID
                v.m.geom_size[i]=[r,r,h]
        if self.tire_profile=='rounded' or self.realistic:
            v=self.vehicle
            v.reset(args.start,lateral=args.offset,angle=args.angle)
            self.prev_xy=v.xy
            self.instruments.prev=self.instruments.ticks()
        if friction is not None:
            if not .02<=friction<=2.0:raise ValueError('friction must be in .02..2.0')
            self.vehicle.m.geom_friction[list(self.vehicle.tires)+list(self.vehicle.ground),0]=friction
        self.speed_loop=WheelSpeed(self.vehicle,port,setting,args.wheel_scale if self.realistic else 1.)
        if getattr(args,'pcb',False):
            from power_board import BoardDrive
            self.speed_loop.electrics=BoardDrive(self,self.speed_loop,plant,args.circuit_file)
        elif self.realistic:self.speed_loop.electrics=ElectricDrive(self,self.speed_loop,plant)
        self.cm=ContactMeter(self.vehicle)
        self.arr=np.empty((max(64,min(135000,int(args.duration/.002)+2)),len(NAMES)))
        self.n=0;self.last_enc=(0,0)
        self.camera_log=None
        if args.save_every==1 and port.gray:
            from camera_strip import CameraLog
            self.camera_log=CameraLog(self.dir)
        self.map_index={name:k for k,name in enumerate(NAMES)}
        self.alert_lengths=[0]*6
        self.alerts=0;self.slip_peak=0.
        self.sum_v=0.;self.n_v=0;self.peak_v=None
        self.period=0
    def tick(self):
        r=super().tick();s=self.inputs
        for k in ('gyro_x','gyro_y','gyro_z','accel_x','accel_y','accel_z'):
            r[k]=float(getattr(s,k))
        n=self.speed_loop.counts()
        for i,k in enumerate(WHEELS[:2]):
            count=n[i]-self.speed_loop.offset[i]
            r[k+'_ticks']=count
            r[k+'_delta_ticks']=count-self.last_enc[i]
            r[k+'_target_mps']=self.target[i]
        self.last_enc=(r['left_ticks'],r['right_ticks'])
        r['encoder_mps']=.5*(s.left_mps+s.right_mps)
        if self.realistic:
            e=self.speed_loop.electrics
            r.update(bus_V=e.vbus,left_actual_Nm=e.applied[0],right_actual_Nm=e.applied[1],
                     left_amp=e.prev[0],right_amp=e.prev[1])
            if getattr(self.args,'pcb',False):
                for k in ('battery_A','pack_V','rail5_V','rail33_V','servo_A','fan_A','camera_V','mcu_A','board_C','copper_W'):
                    r[k]=e.latest.get(k)
        t=self.judge.stripes
        r['time_from_first_s']=float((t[-1] if len(t)>self.args.laps else self.vehicle.now)-t[0]) if t else None
        if self.period and t:
            a=self.arr[self.n-self.period:self.n]
            ok=a[:,0]>=t[0]
            if len(t)>self.args.laps:ok &= a[:,0]<t[-1]
            v=a[ok,self.map_index['body_mps']]
            if len(v):
                self.sum_v+=float(v.sum());self.n_v+=len(v)
                self.peak_v=max(self.peak_v if self.peak_v is not None else -np.inf,float(v.max()))
        r['race_mean_mps']=self.sum_v/self.n_v if self.n_v else None
        r['race_peak_mps']=self.peak_v
        for i in (1,2):
            r['lap'+str(i)+'_s']=round(t[i]-t[i-1],5) if len(t)>i else None
        for key in ('left_tau_Nm','right_tau_Nm','left_filt_mps','right_filt_mps','left_err_mps','right_err_mps'):
            r[key]=float(self.arr[self.n-1,self.map_index[key]]) if self.n else 0.
        for wi,k in enumerate(WHEELS):
            for suffix in ('slip_ratio','slip_mps','side_mps','load_N'):
                key=k+'_'+suffix
                q=self.arr[self.n-self.period:self.n,self.map_index[key]]
                r[key]=float(q[-1]) if len(q) and np.isfinite(q[-1]) else None
                if suffix in ('slip_ratio','side_mps'):
                    j=2*wi+int(suffix=='side_mps')
                    for over in (np.abs(q)>=(SIDE_LIMIT if j%2 else LONG_LIMIT)):
                        self.alert_lengths[j]=self.alert_lengths[j]+2 if over else 0
                        if self.alert_lengths[j]==MIN_MS:self.alerts+=1
                q=q[np.isfinite(q)]
                if suffix in ('slip_ratio','side_mps'):
                    r[key+'_peak']=float(q[np.argmax(abs(q))]) if len(q) else None
                    if suffix=='slip_ratio' and len(q):self.slip_peak=max(self.slip_peak,abs(r[key+'_peak']))
        r['slip_alerts']=self.alerts
        r['slip_peak_so_far']=self.slip_peak if self.slip_peak else None
        r['slipping_now']=int(max(self.alert_lengths)>=MIN_MS)
        if self.camera_log:self.camera_log.push(self.photo.gray,self.vision,r)
        return r
    def advance(self):
        car=self.vehicle;n=next(self.frames);self.period=n
        if self.n+n>len(self.arr):
            self.arr=np.concatenate([self.arr,np.empty((max(len(self.arr)//2,2048),len(NAMES)))])
        for j in range(n):
            self.arr[self.n]=record_physics(car,self.speed_loop,self.cm,self.target,self.num-1,
                              self.inputs.frame_id,self.judge.completed,self.controller.last.target.servo_us)
            self.n+=1
        car.refresh();self.dt=n*car.m.opt.timestep;self.current=self.target
    def finish(self):
        r=super().finish()
        if self.n==0:return r
        a=self.arr[:self.n]
        metrics,events=full_metrics(a)
        if self.realistic:metrics['electrics']=self.speed_loop.electrics.save(self.dir)
        metrics.update(gains=asdict(self.pid_setting),surface_override=self.surface,
                  backend=r['port']['backend'],timing={k:r[k] for k in ('stripe_s','splits_s','elapsed_s','penalty_s','training_score_s')})
        add_splits(metrics,a)
        if self.alerts!=metrics['slip']['sustained_count']:raise AssertionError('live vs. offline slip')
        # The live average includes a final unfinished lap. add_splits describes
        # complete laps only. Compare both on exactly the live timing interval.
        gates=self.judge.stripes
        if gates:
            mask=a[:,0]>=gates[0]
            if len(gates)>self.args.laps:mask &= a[:,0]<gates[-1]
            observed=a[mask,self.map_index['body_mps']]
            if len(observed)!=self.n_v or (self.n_v and abs(observed.mean()-self.sum_v/self.n_v)>1.e-7):
                raise AssertionError('live vs. offline speed')
            if self.n_v and len(gates)<=self.args.laps:
                metrics['partial_timed_speed']=dict(samples=self.n_v,mean_mps=float(observed.mean()))
            elif 'timed_speed' in metrics and abs(metrics['timed_speed']['mean_mps']-observed.mean())>1.e-7:
                raise AssertionError('complete laps vs. live timing window')
        r['pid']=metrics
        r['tire_profile']=self.tire_profile
        save_physics(self.dir,a,metrics,events);write_json(self.dir/'summary.json',r)
        from review import report
        report(self.dir,r,self.records)
        from dashboard import dashboard
        if self.camera_log:self.camera_log.finish()
        if getattr(self.args,'spice',False):
            from spice_check import test
            test(self.dir)
        dashboard(self.dir)
        return r

def add_splits(metrics,a):
    u=metrics['timing']['stripe_s']
    def slice_summary(t0,t1):
        y=a[(a[:,0]>=t0)&(a[:,0]<t1)]
        v,yaw=y[:,6],y[:,14]
        return dict(mean_mps=float(v.mean()),max_mps=float(v.max()),min_mps=float(v.min()),
                    peak_yaw_rad_s=float(abs(yaw).max()),distance_m=float(v.sum()*.002),samples=len(v))
    metrics['per_lap']=[dict(lap=i+1,**slice_summary(a0,a1)) for i,(a0,a1) in enumerate(zip(u,u[1:]))]
    if len(u)>=2:metrics['timed_speed']=slice_summary(u[0],u[-1])

REAL_DEFAULT=['--latency','1','--noise','3','--blur','.5','--gain','.94','--k1','-.009',
              '--gyro-bias-dps','.65','--gyro-noise-dps','.25','--wheel-noise','.002','--wheel-scale','1.002']
def race(args,params,arm=False,friction=None,port=None,sport=False,tire=None,realistic=False,plant_file=None,pcb=False,circuit=None,spice=False,explore=False,pace=False):
    if sum((explore,sport,pace))>1:raise ValueError('choose one of --explore, --pace or --sport')
    explore=explore or pace
    if explore:pcb=True
    if pcb or circuit or spice:pcb=True;realistic=True
    if spice:
        from spice_check import binary
        binary()
    driver=PACE if pace else EXPLORE if explore else PCB if pcb else FIELD if realistic else SPORT
    defaults=['--source',driver,'--hz','100','--fan-n','3'] if sport or explore else ['--source',ENTRY]
    if realistic:defaults.extend(REAL_DEFAULT)
    a=parse([*defaults,'--start','garage','--mode','user','--duration','420',*args])
    if (sport or explore) and a.source!=driver:raise ValueError('named driving modes reserve their own controller')
    if not sport and a.source in (SPORT,FIELD,PCB):raise ValueError('Use --sport for this controller')
    if not explore and a.source in (EXPLORE,PACE):raise ValueError('Use --explore or --pace for this controller')
    a.pcb=pcb;a.circuit_file=str(circuit) if circuit else None;a.spice=spice
    a.realistic=realistic;a.plant_file=str(plant_file) if plant_file else None
    if plant_file and not realistic:raise ValueError('--plant needs --realistic')
    a.tire_profile=tire or ('rounded' if sport or explore else 'cylinder')
    if sport and (a.exit_deg or a.exit_dx or a.layout!='standard' or a.course_seed is not None or a.start!='garage'):
        raise ValueError('--sport 的预跑表仅对应 standard 场地，从 garage 起步')
    if explore and a.start!='garage':raise ValueError('--explore 和 --pace 从 garage 起步')
    if a.mode!='user' or a.lib:raise ValueError('Need --mode user and C source')
    if a.start=='garage':a.driver_stop=True
    if not a.out:a.out=str(HERE/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_pid'))
    if a.hz<12:raise ValueError('watchdog requires at least 12 Hz')
    cal=test_cal()
    if sport or explore:cal.wheel_limit_mps=4.7
    if port is None:
        gray=a.source in (ENTRY,SPORT,FIELD,PCB,EXPLORE,PACE)
        port=(ArmPort if arm else NativePort)(build(arm,a.source,a.extra,gray),cal,gray=gray)
    else:port.reset(cal)
    return run(a,lambda options:PIDTrial(options,port,params,friction))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    p.add_argument('--arm',action='store_true')
    p.add_argument('--sport',action='store_true',help='standard course only, presurveyed distances, 100 Hz + rounded tyres + 3 N downforce')
    p.add_argument('--explore',action='store_true',help='experimental local visual speed planning, no pre-recorded speed table, 2S model')
    p.add_argument('--pace',action='store_true',help='adaptive speed on climbs and loops, local gray vision + IMU + encoders, 2S model')
    p.add_argument('--tire',choices=['cylinder','rounded'])
    p.add_argument('--realistic',action='store_true',help='include measured-voltage feedforward, electrical plant and delayed sensors')
    p.add_argument('--pcb',action='store_true',help='simulate two cells, copper paths, converters, loads and heat (implies --realistic)')
    p.add_argument('--circuit',type=Path,help='2S board JSON path, implies --pcb')
    p.add_argument('--spice',action='store_true',help='run ngspice on selected operating points after the race (implies --pcb)')
    p.add_argument('--plant',type=Path,help='JSON of measured physical parameters, see vehicle_io.py')
    p.add_argument('--mu',type=float)
    for name,value in asdict(Setting()).items():
        p.add_argument('--'+name.replace('_','-'),type=type(value),default=value)
    options,rest=p.parse_known_args()
    params=Setting(**{name:getattr(options,name) for name in asdict(Setting())})
    r=race(rest,params,options.arm,options.mu,sport=options.sport,tire=options.tire,
           realistic=options.realistic,plant_file=options.plant,pcb=options.pcb,circuit=options.circuit,spice=options.spice,explore=options.explore,pace=options.pace)
    print('PID',params,'Lap(s)',r['splits_s'])
    if 'pid' in r:print('Slip intervals > threshold for at least 50 ms:',r['pid']['slip']['sustained_count'])

