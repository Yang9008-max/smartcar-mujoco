"""CLI and live run. Example: python simulate.py --mode user --start straight --offset .04 --live"""
from pathlib import Path
from dataclasses import dataclass,asdict,replace
from collections import deque
from datetime import datetime
from math import degrees,sin,cos
import argparse,time,sys,csv
import numpy as np
import cv2
import mujoco as mj
from engine import HERE,Vehicle,Sensor,RouteMonitor,timing_steps,Drive,guide,InstrumentErrors
from track import Track,config_for,SCENES,alternate
from judge import Judge
from interface import Controller,pack,Inputs
from recording import Recorder
from measure import area,Labels,vision_row,report_rows,write_json,write_csv,save_frame,num

# Only bundled controllers with this flag layout expose internal stripe votes.
# Timing and stop checks below never depend on the flags or source name.
COUNTING={'finish.c','entry.c','calibrated.c','relock.c','grade.c','home.c','terrain.c','door.c','door_low.c','board_gray.c','race_gray.c','field_gray.c','pcb_gray.c'}
RELOCK={'relock.c','home.c','terrain.c','door.c','door_low.c','board_gray.c','race_gray.c','field_gray.c','pcb_gray.c'}

@dataclass
class Photo:
    id:int
    when:float
    rgb:np.ndarray
    gray:np.ndarray
    truth:np.ndarray
    area:str

@dataclass
class StopTest:
    """An observer only. The C program receives no finish or stripe signal."""
    crossed:float
    rest_since:float|None=None
    stopped:bool=False
    def update(self,now,speed,requested):
        idle=requested.stop or abs(requested.speed)<.015
        if not idle or abs(speed)>=.015:self.rest_since=None
        elif self.rest_since is None:self.rest_since=now
        elif now-self.rest_since>=.18:
            self.stopped=True
            return 'FINISHED'
        if now-self.crossed>=2.:return 'STOP_TIMEOUT'
        return ''

class Trial:
    def __init__(self,args,controller=None):
        self.args=args
        c=config_for(args.layout) if args.course_seed is None else alternate(args.layout,args.course_seed)
        changes={k:getattr(args,k) for k in ('height','pitch','fovy','ramp_deg','light','fan_n','bricks','brick_gap','width','gate','borders','exit_deg','exit_dx') if getattr(args,k,None) is not None}
        self.config=replace(c,**changes)
        self.config.check()
        if args.mode=='map' and (args.layout!='standard' or args.start!='garage' or changes or args.course_seed is not None or args.source or args.lib or args.extra):
            raise ValueError('map_demo.c 使用已测绘的 standard 场地和固定车库。其他场地或自写程序请用 user 或 shadow。')
        self.controller=controller if controller is not None else Controller(source=args.source or ('map_demo.c' if args.mode=='map' else 'user.c'),extra=args.extra,lib=args.lib)
        self.vehicle=Vehicle(args.layout,self.config if changes or args.course_seed is not None else None,args.gate_mm)
        self.vehicle.reset(args.start,lateral=args.offset,angle=args.angle)
        self.track=self.vehicle.t
        self.route=RouteMonitor(self.track,self.vehicle.initial_s,relocalize=args.mode!='shadow')
        self.judge=Judge(self.track,args.laps,practice=args.start!='garage')
        self.sensor=Sensor(self.vehicle,args.noise,args.gain,args.blur,args.k1,args.seed,args.shadow_band)
        self.instruments=InstrumentErrors(args.seed,args.gyro_bias_dps,args.gyro_noise_dps,args.wheel_scale,args.wheel_noise)
        self.labels=Labels(self.vehicle,self.sensor,self.route)
        self.buffer=deque(maxlen=args.latency+1)
        self.frames=timing_steps(args.hz)
        self.dt=1./args.hz;self.num=0;self.ring_count=0
        self.records=[];self.snapshots=[];self.manual=Drive();self.end=''
        self.capture_step=0;self.photo=None;self.vision=None
        self.newest=None;self.first_stop_time=None
        self.stream=None;self.end_speed=None;self.stop_test=None
        self.travelled=0.;self.prev_xy=self.vehicle.xy
        self.dir=Path(args.out) if args.out else HERE/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_'+args.mode)
        self.dir.mkdir(parents=True,exist_ok=True)
        self.recording=Recorder(self.dir/'replay.npz',args.save_every) if args.save_every else None
        self.wall=time.perf_counter()
    def __enter__(self):return self
    def __exit__(self,typ,val,tb):
        if self.stream is not None:self.stream.close()
        if self.recording is not None:self.recording.abort()
        self.vehicle.close()
        if self.args.live:cv2.destroyAllWindows()
    def tick(self):
        args=self.args;car=self.vehicle;p=self.route;j=self.judge
        n_events=len(j.events)
        p.update(car);j.sample(car)
        self.travelled+=float(np.linalg.norm(car.xy-self.prev_xy));self.prev_xy=car.xy
        self.ring_count+=sum(z['event']=='RING' for z in j.events[n_events:])
        if args.verbose:
            for item in j.events[n_events:]:
                print('%8.3f  %-18s %s'%(item['time'],item['event'],item['detail']),flush=True)
        if j.phase=='FINISHED' and args.driver_stop:
            if self.stop_test is None:self.stop_test=StopTest(j.stripes[-1])
            for name in sorted(set(car.contacts)-j.contact_seen):
                j.event(car.now,'CONTACT',name);j.contact_seen.add(name)
        elif j.phase in ('FINISHED','FAIL'):self.end=j.phase
        if car.now>=args.duration-1e-8 and not self.end:self.end='TIME_LIMIT'
        x0,x1,y0,y1=self.track.bounds
        if not (x0-.25<car.xy[0]<x1+.25 and y0-.25<car.xy[1]<y1+.25) or car.d.qpos[2]<-.07 or car.d.xmat[car.ch,8]<.05:
            j.manual(car.now,'OUTSIDE_OR_OVERTURNED')
            self.end='BOUNDARY'
        if not args.no_stall_stop and args.mode!='manual' and car.now-p.last_change>args.stall_seconds and not self.end:
            self.end='NO_PROGRESS'
        # Controlled loss: a missed exposure repeats the earlier ID and timestamp.
        if self.newest is None or not (args.drop_every and self.num%args.drop_every==0):
            rgb,g=self.sensor.capture()
            if args.blackout_at is not None and args.blackout_at<=car.now+1e-9<args.blackout_at+args.blackout_for:
                rgb.fill(0);g.fill(0)
            target=self.labels.label(p.s) if p.distance<self.track.width/2 else np.full(120,np.nan,dtype='float32')
            self.newest=Photo(self.num,car.now,rgb,g,target,area(self.track,p.s))
        self.buffer.append(self.newest);self.photo=self.buffer[0]
        ph=self.photo
        self.inputs=pack(ph.id,ph.when,car.now,self.dt,self.instruments.apply(car.sensor()))
        # The only data passed to the C side are these raw arrays and sensors.
        self.vision,requested,cost=self.controller.step(ph.gray,ph.rgb,self.inputs)
        if self.stop_test is not None and not self.end:
            self.end=self.stop_test.update(car.now,car.speed,requested)
        if args.mode=='shadow':applied=guide(car,p,args.speed)
        elif args.mode=='manual':applied=self.manual
        else:applied=requested
        if len(self.buffer)<=args.latency or self.end:applied=Drive(stop=True)
        self.applied=Drive(float(np.clip(applied.speed,-1.,2.2)) if not applied.stop else 0.,
                           float(np.clip(applied.steer,-.59,.59)),bool(applied.stop))
        if self.applied.stop and self.first_stop_time is None:self.first_stop_time=car.now
        rec=dict(t_s=num(car.now),area=ph.area,phase=j.phase,arc_m=num(p.s),
                 x_m=num(car.xy[0]),y_m=num(car.xy[1]),yaw_deg=num(degrees(car.yaw)),
                 pitch_deg=num(degrees(car.pitch)),speed_mps=num(car.speed),
                 lateral_mm=num(p.error*1000,3),heading_err_deg=num(degrees(p.yaw_error),3),
                 ref_dist_mm=num(p.distance*1000,3),support_wheels=len(car.supported_wheels()))
        rec.update(vision_row(self.inputs,self.vision,ph.truth,cost))
        rec.update(self.controller.return_trace())
        rec.update(request_mps=num(requested.speed),request_rad=num(requested.steer),request_stop=int(requested.stop),
            command_mps=num(self.applied.speed),command_rad=num(self.applied.steer),command_stop=int(self.applied.stop),
            steer_deg=num(degrees(self.inputs.steer_rad),3),stripes=len(j.stripes),rings=self.ring_count,
            contact_count=len(car.contacts),lap=j.completed)
        self.records.append(rec)
        if args.save_every>0 and self.num%args.save_every==0:
            self.recording.append(ph.rgb,ph.gray,ph.truth,self.inputs,ph.area)
        self.num+=1
        return rec
    def advance(self):
        n=next(self.frames)
        self.vehicle.advance(self.applied,n);self.dt=n*self.vehicle.m.opt.timestep
    def snap(self,tag=None,panel=None):
        label=tag or f'f{self.num-1:05d}_{self.photo.area}'
        rec=self.records[-1]
        save_frame(self.dir,label,self.photo.rgb,self.photo.gray,self.photo.truth,self.vision,rec,panel)
        if label not in self.snapshots:self.snapshots.append(label)
    def record_panel(self,panel):
        if self.stream is None:
            import imageio_ffmpeg
            self.stream=imageio_ffmpeg.write_frames(str(self.dir/'drive.mp4'),(panel.shape[1],panel.shape[0]),
                         fps=self.args.video_fps,codec='libx264',quality=8,macro_block_size=16,
                         output_params=['-movflags','+faststart','-threads','4'])
            self.stream.send(None)
        self.stream.send(np.ascontiguousarray(panel))
    def finish(self):
        if self.stream is not None:self.stream.close();self.stream=None
        car=self.vehicle;j=self.judge
        support_at_end=car.support_report()
        if self.stop_test is not None:
            passed=self.stop_test.stopped
            j.event(car.now,'DRIVER_STOP' if passed else 'DRIVER_MOVING',
                    '%.3f m/s, %.1f mm'%(car.speed,1000*(car.xy[0]-self.track.stripe_x)))
        elif self.end=='FINISHED':
            # Brake AFTER timing. Instantaneously commanding zero wheel speed
            # can unload a rear axle. Ramp down the target with a bounded slope.
            t0=car.now
            sign=-1. if car.speed<0 else 1.
            start_speed=abs(car.speed)
            for _ in range(170):
                target=max(0.,start_speed-1.7*(car.now-t0+.01))
                car.advance(Drive(sign*target,0,target==0),5)
                if abs(car.speed)<.006:break
            self.end_speed=abs(car.speed)
            j.event(car.now,'STOP_CHECK','%.3f m/s after %.3f s'%(car.speed,car.now-t0))
        if self.recording is not None:self.recording.close()
        write_csv(self.dir/'telemetry.csv',self.records)
        if j.events:write_csv(self.dir/'events.csv',j.events)
        result=j.result()
        if self.args.driver_stop:
            st=self.stop_test
            result['driver_stop']=dict(crossed=st is not None,stopped=bool(st and st.stopped),
                 after_s=num(car.now-st.crossed) if st else None,
                 offset_mm=num(1000*(car.xy[0]-self.track.stripe_x),3) if st else None,
                 speed_mps=num(abs(car.speed)))
            if Path(self.args.source or '').name in COUNTING:
                result['driver_stop']['confirmed']=[dict(frame=r['frame_id'],time=r['t_s'],
                      count=(r['flags']>>16)&3) for r in self.records if r['flags']&(1<<18)]
        errs=np.array([r['lateral_mm'] for r in self.records])
        route=dict(distance_m=num(self.travelled),reference_advance_m=num(self.route.s-car.initial_s),
               ref_changes=self.route.relocations,off_reference_frames=sum(x['ref_dist_mm']>self.track.width*500 for x in self.records),
               contact_s={k:num(v) for k,v in car.first_contact.items()},wheel_support=car.support_report(),
               support_at_end=support_at_end,
               wheels_off_samples=sum(x['support_wheels']<3 for x in self.records),
               max_abs_lateral_mm=num(np.max(abs(errs))),p95_abs_lateral_mm=num(np.quantile(abs(errs),.95)),
               rms_lateral_mm=num(np.sqrt(np.mean(errs**2))),final_lateral_mm=num(errs[-1]),
               final_speed_mps=num(abs(car.speed)),max_abs_pitch_deg=num(max(abs(x['pitch_deg']) for x in self.records)))
        result.update(end=self.end,mode=self.args.mode,track=self.args.layout,
            config=asdict(self.config),run={k:v for k,v in vars(self.args).items() if k not in ('lib','out','source','extra')},
            source=Path(self.args.source).name if self.args.source else ('custom library' if self.args.lib else 'map_demo.c' if self.args.mode=='map' else 'user.c'),
            model_version=mj.__version__,library=self.controller.file.name,
            vision=report_rows(self.records),route=route,snapshots=self.snapshots,wall_s=num(time.perf_counter()-self.wall),
            simulation_s=num(self.records[-1]['t_s']))
        write_json(self.dir/'summary.json',result)
        from review import report
        report(self.dir,result,self.records)
        return result

def parse(argv=None):
    p=argparse.ArgumentParser(description='QJTY frame-in-the-loop lab. Defaults to a camera-only assessment with a separate reference driver.')
    arg=p.add_argument
    arg('--mode',choices=('shadow','user','map','manual'),default='shadow')
    arg('--layout',choices=SCENES,default='standard')
    arg('--course-seed',type=int,help='0..4294967295, change geometry and light deterministically within a layout family')
    arg('--start',choices=('garage','entry','straight','ramp','bricks','bend','single','s_curve','cross_s','cross_e','eight','gap'))
    arg('--offset',type=float,default=0.,help='m, left positive')
    arg('--angle',type=float,default=0.,help='degrees, left positive')
    arg('--laps',type=int,choices=(1,2),default=2)
    arg('--hz',type=int,default=30)
    arg('--duration',type=float,default=300.)
    arg('--speed',type=float,default=.84,help='max speed of the shadow reference driver, m/s')
    arg('--source',help='your C99 file (absolute or relative path)')
    arg('--extra',action='append',default=[],help='additional C source; repeat option for multiple files')
    arg('--lib',help='prebuilt shared library with sc_abi/sc_start/sc_step')
    arg('--live',action='store_true')
    arg('--rate',type=float,default=1.,help='live simulation clock multiplier')
    arg('--pause',action='store_true')
    arg('--hold',action='store_true',help='keep the final live frame until space or Q')
    arg('--out',help='run directory; default is a new time-stamped folder')
    arg('--save-every',type=int,default=0,help='save sampled frames to replay.npz; 1 saves every step')
    arg('--video',action='store_true')
    arg('--video-fps',type=int,default=24)
    arg('--video-rate',type=float,default=4.)
    arg('--snapshots',action='store_true')
    arg('--pick',type=int,action='append',default=[],help='also save these zero-based control sample numbers')
    arg('--verbose',action='store_true')
    arg('--no-stall-stop',action='store_true')
    arg('--driver-stop',action='store_true',help='keep the C driver in control for up to 2 seconds after the last stripe and check the standstill')
    arg('--stall-seconds',type=float,default=3.)
    for key,default,typ in [('latency',0,int),('drop-every',0,int),('noise',0.,float),('gain',1.,float),
        ('k1',0.,float),('blur',0.,float),('seed',2207,int),('pitch',None,float),('height',None,float),
        ('fovy',None,float),('width',None,float),('ramp-deg',None,float),('fan-n',None,float),('exit-deg',None,float),('exit-dx',None,float),
        ('bricks',None,int),('brick-gap',None,float),('light',None,float)]:arg('--'+key,type=typ,default=default)
    arg('--shadow-band',action='store_true')
    arg('--gyro-bias-dps',type=float,default=0.,help='constant offset to measured yaw rate, degrees/s')
    arg('--gyro-noise-dps',type=float,default=0.,help='yaw rate white noise standard deviation, degrees/s')
    arg('--wheel-scale',type=float,default=1.,help='multiplicative error applied to both encoders only')
    arg('--wheel-noise',type=float,default=0.,help='independent wheel speed noise standard deviation, m/s')
    arg('--blackout-at',type=float,help='start of camera blackout, simulation seconds')
    arg('--blackout-for',type=float,default=.3,help='duration of camera blackout (fresh frames, all black)')
    arg('--gate',action=argparse.BooleanOptionalAction,default=None)
    arg('--gate-mm',type=int,choices=(270,360,500),help='square gate opening in mm, 160 mm base and 3 mm sill')
    arg('--borders',action=argparse.BooleanOptionalAction,default=None)
    a=p.parse_args(argv)
    if a.gate_mm is not None:
        if a.gate is False:p.error('--no-gate conflicts with --gate-mm')
        a.gate=True
    if not a.start:a.start='straight' if a.mode=='user' else 'garage'
    if a.course_seed is not None and not 0<=a.course_seed<2**32:p.error('invalid course seed')
    if not (abs(a.gyro_bias_dps)<=90 and 0<=a.gyro_noise_dps<=90 and .1<=a.wheel_scale<=3 and 0<=a.wheel_noise<=5):
        p.error('invalid inertial or encoder perturbation')
    if not 0<a.blackout_for<=3600 or (a.blackout_at is not None and not 0<=a.blackout_at<=a.duration):
        p.error('invalid blackout window')
    if a.driver_stop and (a.mode!='user' or a.start!='garage'):p.error('--driver-stop requires --mode user --start garage')
    if a.lib and (a.source or a.extra):p.error('use --lib OR --source with optional --extra')
    if any(k<0 for k in a.pick):p.error('negative sample index')
    if not 10<=a.hz<=250 or not .02<=a.duration<=3600 or not .05<=a.speed<=2.:p.error('invalid rate, duration or speed')
    if not 0<=a.latency<=50 or a.drop_every<0 or a.save_every<0:p.error('negative sampling option or too much latency')
    if not 0<=a.noise<=100 or not 0<=a.gain<=4 or not 0<=a.blur<=8 or abs(a.k1)>.4:p.error('invalid optics')
    if not 0<a.rate<=30 or not 1<=a.video_fps<=60 or not 0<a.video_rate<=30:p.error('invalid video or live rate')
    if a.mode=='manual' and not a.live:p.error('--mode manual requires --live')
    if not np.isfinite([a.noise,a.offset,a.angle,a.stall_seconds,a.k1]).all() or a.stall_seconds<=0 or a.seed<0:
        p.error('non-finite inputs, negative seed or invalid stall time')
    if (a.hold or a.pause) and not a.live:p.error('--hold and --pause require --live')
    return a

def run(args,trial_type=Trial):
    viewer=None
    with trial_type(args) as sim:
        if args.live or args.video:
            from panel import Display
            viewer=Display(sim)
        if args.live:
            cv2.namedWindow('QJTY 22 - MuJoCo',cv2.WINDOW_NORMAL)
            if hasattr(sim,'pid_setting'):
                cv2.resizeWindow('QJTY 22 - MuJoCo',1236,744 if getattr(args,'pcb',False) else 648)
            else:cv2.resizeWindow('QJTY 22 - MuJoCo',1064,756)
        targets={}
        if args.snapshots:
            start=sim.vehicle.initial_s
            t=sim.track
            targets={'00_start':start,'01_zebra':t.stripe_x-.40,'02_ramp':t.entry_arc+t.ramp_start-.35,'03_crest':t.entry_arc+t.ramp_start+.42,'04_bricks':t.entry_arc+t.bricks[0][0]-.38,
                     '05_turn':t.samples['bend']-.23,'06_single':sim.track.samples['single']-.63,
                     '07_s':sim.track.samples['s_curve']+.51,'08_cross':sim.track.samples['cross_s']-.7,
                     '09_eight':sim.track.samples['eight']-.72,'10_switch':sim.track.samples['eight']+2*np.pi*sim.config.eight_radius-.29,
                     '11_exit':sim.track.road_length-.58,'12_gap':sim.track.road_length+.68,'13_return':sim.track.length-.63}
            targets={k:x for k,x in targets.items() if x>=start-.005}
        picks=set(args.pick)
        paused=args.pause;next_video=0.;next_show=0.;clock=time.perf_counter()
        while True:
            r=sim.tick()
            shots=[k for k,goal in targets.items() if sim.route.s>=goal-.005]
            take=args.video and (sim.vehicle.now+1.e-7>=next_video or bool(sim.end))
            if args.live and args.hold and sim.end:paused=True
            show=args.live and (paused or sim.end or time.perf_counter()>=next_show)
            panel=viewer.make(r,paused) if (take or show) else None
            if take:
                sim.record_panel(panel);next_video+=args.video_rate/args.video_fps
                if sim.end and hasattr(sim,'pid_setting'):
                    for _ in range(2*args.video_fps-1):sim.record_panel(panel)
            for k in shots:sim.snap(k);targets.pop(k)
            if args.snapshots and args.driver_stop:
                if Path(args.source or '').name in COUNTING and r['flags']&(1<<18):
                    sim.snap('stripe_vote_'+str((r['flags']>>16)&3))
                if Path(args.source or '').name in RELOCK and r['flags']&(1<<23):
                    sim.snap('relock_'+str((r['flags']>>16)&3))
                if sim.stop_test is not None and 'finish_line' not in sim.snapshots:sim.snap('finish_line')
                if sim.end:sim.snap('last')
            if sim.num-1 in picks:sim.snap(f'f{sim.num-1:05d}');picks.remove(sim.num-1)
            if show:
                while True:
                    cv2.imshow('QJTY 22 - MuJoCo',cv2.cvtColor(panel,cv2.COLOR_RGB2BGR))
                    delay=max(1,int(1000*(clock+sim.vehicle.now/args.rate-time.perf_counter())))
                    key=cv2.waitKeyEx(30 if paused else min(delay,150))
                    try:visible=cv2.getWindowProperty('QJTY 22 - MuJoCo',cv2.WND_PROP_VISIBLE)>=1
                    except cv2.error:visible=False
                    if key in (ord('q'),ord('Q'),27) or not visible:
                        sim.end=sim.end or 'USER_QUIT';break
                    if key==32:
                        paused=not paused;clock=time.perf_counter()-sim.vehicle.now/args.rate
                        panel=viewer.make(r,paused)
                    if key in (ord('s'),ord('S')):sim.snap(panel=panel)
                    if key in (ord('n'),ord('N')):paused=True;break
                    if args.mode=='manual':
                        if key in (ord('w'),ord('W')):sim.manual.speed=min(1.2,sim.manual.speed+.1)
                        if key in (ord('x'),ord('X')):sim.manual.speed=max(-.4,sim.manual.speed-.1)
                        if key in (ord('a'),ord('A')):sim.manual.steer=min(.55,sim.manual.steer+.04)
                        if key in (ord('d'),ord('D')):sim.manual.steer=max(-.55,sim.manual.steer-.04)
                        if key in (ord('c'),ord('C')):sim.manual.steer=0.
                        if key in (ord('b'),ord('B')):sim.manual=Drive()
                    if not paused:break
                next_show=time.perf_counter()+.001
            if sim.end:break
            if args.live:
                # Wall-clock throttle also when rendering fast and skipping an
                # intermediate preview frame. Physics is always fixed-step.
                delay=clock+sim.vehicle.now/args.rate-time.perf_counter()
                if delay>.001:time.sleep(delay)
            sim.advance()
        result=sim.finish()
        if picks:print('Not reached:',sorted(picks))
        print('Report:',sim.dir)
        print('Mode:',args.mode,'Status:',result['status'],'End:',result['end'],'Laps:',result['completed_laps'])
        print('Stripe seconds:',result['stripe_s'],'Penalty:',result['penalty_s'],'Training score:',result['training_score_s'])
        print('Camera valid %:',result['vision']['valid_pct'],'P95 image residual (px):',result['vision']['abs_px_p95'])
        print('Rear axle P95 (mm):',result['route']['p95_abs_lateral_mm'],'Contacts:',result['contacts'])
        if 'driver_stop' in result:print('Independent stop test:',result['driver_stop'])
        return result
if __name__=='__main__':run(parse())

