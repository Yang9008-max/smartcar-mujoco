"""MuJoCo dynamics and cameras. A control call advances wheel targets, never the car pose."""
from dataclasses import dataclass,replace
from math import sin, cos, pi, atan2, atan, hypot, radians, sqrt, tan, copysign, isfinite
import time
from pathlib import Path
import numpy as np
import mujoco as mj
import cv2
from track import HERE, Track, Config, config_for, wrap
from build_scene import build, load_model

AXLE=.164
TRACK=.162
RADIUS=.0315
WIDTH=188
HEIGHT=120

@dataclass
class Drive:
    speed: float=0.             # rear axle linear speed, m/s
    steer: float=0.             # front wheel angle, rad, left positive
    stop: bool=False

class Vehicle:
    def __init__(self,layout='standard',config=None,gate_mm=None):
        if gate_mm is not None:
            config=replace(config or config_for(layout),gate=True)
        self.t=Track(config_for(layout) if config is None else config)
        self.layout=layout
        if config is not None:
            from hashlib import sha256
            slug='custom_'+sha256(repr(config).encode()).hexdigest()[:10]
        else:slug=layout
        if gate_mm is not None:
            slug='gate_'+str(gate_mm)+'_'+(layout if config==replace(config_for(layout),gate=True) else slug)
        self.path=build(self.t,HERE/'scenes'/slug,gate_mm=gate_mm)
        self.m=load_model(self.path)
        self.d=mj.MjData(self.m)
        self.views={}
        self.motor_ids=[self.m.actuator(n).id for n in ['left_motor','right_motor','steering_servo']]
        self.ch=self.m.body('chassis').id
        self.ax=self.m.body('front').id
        self.steer_id=int(self.m.joint('steer').qposadr[0])
        self.contacts=set()
        self.obstacles={i:self.m.geom(i).name for i in range(self.m.ngeom)
            if self.m.geom(i).name.startswith(('brick_','cone_','gate_'))}
        self.tires={self.m.geom(n+'_tire').id:n for n in ('left','right','front')}
        # Use the physical tire half-widths from MJCF for the gap judge.
        self.wheel_margins=tuple((self.m.body(n).id,float(self.m.geom(n+'_tire').size[1]))
                                for n in ('left','right','front'))
        self.ground={self.m.geom(n).id for n in ('arena','incline','safety_mat')}
        if gate_mm is not None:self.ground.add(self.m.geom('entry_sill').id)
        self.reset()
    def reset(self,start='garage',s=None,lateral=0.,angle=0.):
        """Initial conditions only. Positive lateral displacement and yaw point left."""
        t=self.t
        if s is None:
            if start=='garage':s=t.garage[0]
            elif start=='entry':s=.04
            elif start=='straight':s=t.stripe_x+.25
            elif start=='gap':s=t.road_length-.48
            else:s=t.samples[start]-.65
        h=t.heading(s)
        x,y=t.point(s)+lateral*np.array([-sin(h),cos(h)])
        yaw=h+radians(angle)
        mj.mj_resetData(self.m,self.d)
        self.d.qpos[:7]=[x,y,.033+t.on_height(x,y),cos(yaw/2),0,0,sin(yaw/2)]
        mj.mj_forward(self.m,self.d)
        mj.mj_step(self.m,self.d,nstep=90)
        self.d.time=0.
        self.last=Drive();self.contacts.clear()
        self.first_contact={}
        self.support_steps=0;self.missing_steps=0;self.missing_run=0
        self.longest_missing=0;self.first_missing=None
        self.absent_by_wheel={n:0 for n in self.tires.values()}
        self.initial_s=float(s)
        self.refresh()
    def refresh(self):
        # mj_step leaves some derived fields at the start of its last substep.
        mj.mj_forward(self.m,self.d)
    @property
    def xy(self):return self.d.qpos[:2].copy()
    @property
    def yaw(self):
        mat=self.d.xmat[self.ch]
        return atan2(mat[3],mat[0])
    @property
    def pitch(self):
        mat=self.d.xmat[self.ch]
        return atan2(-mat[6],hypot(mat[0],mat[3]))
    @property
    def speed(self):
        return float(self.d.qvel[:3]@self.d.xmat[self.ch][::3])
    @property
    def now(self):return self.d.time
    def sensor(self):
        d=self.d
        L=d.sensor('left_rate').data[0]*RADIUS
        R=d.sensor('right_rate').data[0]*RADIUS
        gx,gy,gz=d.sensor('gyro').data
        ax,ay,az=d.sensor('accel').data
        bearing=0.
        if self.t.cfg.gate:
            # 仅为可选理想方位传感器，不输出真值距离或车身位置。
            bearing=wrap(atan2(-self.xy[1],-self.xy[0])-self.yaw)
        return dict(left_mps=L,right_mps=R,gyro_x=gx,gyro_y=gy,gyro_z=gz,
                    accel_x=ax,accel_y=ay,accel_z=az,steer_rad=d.sensor('steer_angle').data[0],
                    beacon_valid=int(self.t.cfg.gate),beacon_rad=bearing)
    def advance(self,cmd,steps=10):
        if not np.isfinite([cmd.speed,cmd.steer]).all():
            raise ValueError('控制输出有非有限值')
        speed=max(-1.,min(2.2,float(cmd.speed))) if not cmd.stop else 0.
        steer=max(-.59,min(.59,float(cmd.steer)))
        # single steerable front wheel + independent rear motor speeds.
        delta=TRACK*.5*tan(steer)/AXLE
        self.advance_axles(speed*(1-delta),speed*(1+delta),steer,steps,cmd.stop)
        self.last=Drive(speed,steer,cmd.stop)
    def advance_axles(self,left_mps,right_mps,steer,steps,stop=False,refresh=True):
        """Accept already-mixed wheel commands. No second differential calculation."""
        if not all(map(isfinite,(left_mps,right_mps,steer))):
            raise ValueError('车轮目标有非有限值')
        if stop:left_mps=right_mps=0.
        self.d.ctrl[:]=[left_mps/RADIUS,right_mps/RADIUS,steer]
        self.last=Drive(.5*(left_mps+right_mps),steer,stop)
        self.d.xfrc_applied[self.ch,2]=-self.t.cfg.fan_n
        # A short glancing impact can start and end between camera frames.
        for _ in range(int(steps)):
            mj.mj_step(self.m,self.d)
            self._record_contacts()
        if refresh:self.refresh()
    def _record_contacts(self):
        supported=set()
        for a,b in self.d.contact.geom:
            for gid in (a,b):
                name=self.obstacles.get(gid)
                if name and name not in self.contacts:
                    self.contacts.add(name);self.first_contact[name]=self.now
            if b in self.ground and a in self.tires:supported.add(self.tires[a])
            if a in self.ground and b in self.tires:supported.add(self.tires[b])
        self.support_steps+=1
        if len(supported)==3:self.missing_run=0;return
        self.missing_steps+=1;self.missing_run+=1
        self.longest_missing=max(self.longest_missing,self.missing_run)
        if self.first_missing is None:self.first_missing=self.now-self.m.opt.timestep
        for name in self.absent_by_wheel:
            if name not in supported:self.absent_by_wheel[name]+=1
    def support_report(self):
        # Count the contact set used by each physics substep. Ignore initial
        # settling. Do not translate this diagnostic into an invented penalty.
        ms=1000*self.m.opt.timestep
        return dict(steps=self.support_steps,step_ms=ms,missing_steps=self.missing_steps,
                    total_missing_ms=round(ms*self.missing_steps,4),
                    max_contiguous_ms=round(ms*self.longest_missing,4),
                    first_missing_s=None if self.first_missing is None else round(self.first_missing,6),
                    missing_by_wheel=dict(self.absent_by_wheel))
    def supported_wheels(self):
        wheels=set()
        for a,b in self.d.contact.geom:
            if b in self.ground and a in self.tires:wheels.add(self.tires[a])
            if a in self.ground and b in self.tires:wheels.add(self.tires[b])
        return wheels
    def render(self,camera="onboard",width=WIDTH,height=HEIGHT):
        key=(int(width),int(height))
        if key not in self.views:
            self.views[key]=mj.Renderer(self.m,width=width,height=height)
        r=self.views[key];r.update_scene(self.d,camera=camera)
        return r.render()
    def close(self):
        for r in self.views.values():r.close()
        self.views.clear()
    def __enter__(self):return self
    def __exit__(self,typ,value,trace):self.close()

class Sensor:
    """Real body-mounted MuJoCo RGB camera, with optional post-capture effects."""
    def __init__(self,vehicle,noise=0.,gain=1.,blur=0.,k1=0.,seed=2207,shadow=False):
        self.car=vehicle;self.noise=noise;self.gain=gain;self.blur=blur
        self.rng=np.random.default_rng(seed);self.k1=k1;self.shadow=shadow
        f=.5*HEIGHT/tan(radians(vehicle.t.cfg.fovy)*.5)
        self.K=np.array([[f,0,(WIDTH-1)*.5],[0,f,(HEIGHT-1)*.5],[0,0,1]],float)
        self.maps=None
        if k1:
            u,v=np.meshgrid(np.arange(WIDTH),np.arange(HEIGHT))
            raw=np.stack([u,v],axis=-1).reshape(-1,1,2).astype(np.float64)
            inv=cv2.undistortPoints(raw,self.K,np.array([k1,0,0,0,0]),P=self.K)
            self.maps=inv.reshape(HEIGHT,WIDTH,2).astype('float32')
    def capture(self):
        rgb=self.car.render()
        if self.maps is not None:
            rgb=cv2.remap(rgb,self.maps,None,cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT)
        if self.blur>0:rgb=cv2.GaussianBlur(rgb,(0,0),float(self.blur))
        if self.gain!=1 or self.noise or self.shadow:
            x=rgb.astype('float32')*self.gain
            if self.shadow:
                # A controlled moving shadow in image space, separate from physical pitch.
                u=np.arange(HEIGHT)[:,None]+.08*np.arange(WIDTH)[None,:]
                mid=72+27*sin(self.car.now*2.)
                x*=(1.-.54*np.clip((19-np.abs(u-mid))*.32,0,1))[...,None]
            if self.noise:x+=self.rng.normal(0.,self.noise,(HEIGHT,WIDTH,1)).astype('float32')
            rgb=np.clip(x,0,255).astype('uint8')
        rgb=np.ascontiguousarray(rgb)
        return rgb,cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY)

class InstrumentErrors:
    """Error injection after sampling. No effect on the physics or geometric labels.
    Separate random stream from the camera, preserving paired comparisons.
    """
    def __init__(self,seed,bias_dps=0.,gyro_std_dps=0.,scale=1.,wheel_std=0.):
        self.rng=np.random.default_rng([int(seed),947])
        self.bias=radians(bias_dps);self.gyro_std=radians(gyro_std_dps)
        self.scale=scale;self.wheel_std=wheel_std
    def apply(self,raw):
        values=dict(raw)
        values['gyro_z']+=self.bias
        if self.gyro_std:values['gyro_z']+=self.rng.normal(0.,self.gyro_std)
        for axis in ('left_mps','right_mps'):
            values[axis]*=self.scale
            if self.wheel_std:values[axis]+=self.rng.normal(0.,self.wheel_std)
        return values

class RouteMonitor:
    """Ground truth only. Progress stays local so a crossing does not skip a loop."""
    def __init__(self,track,s,relocalize=False):
        self.t=track;self.s=s;self.error=0.;self.yaw_error=0.
        self.distance=0.;self.anchor=None;self.last_change=0.
        self.relocalize=relocalize;self.relocations=0
    def update(self,car):
        t=self.t;p=car.xy
        # Search a bounded arc interval, also at the loop seam.
        if self.s<-.08:
            best=min(.05,float(p[0]))
            best=max(self.s-.09,min(self.s+.11,best))
        else:
            L=t.length
            lap=int(np.floor(self.s/L));candidates=[]
            for k in range(lap-1,lap+2):
                a=self.s-k*L
                if a<-.12 or a>L+.12:continue
                lo,hi=np.searchsorted(t.s,[a-.08,a+.110])
                if hi<=lo:continue
                dist=t.route[lo:hi]-p
                i=lo+int((dist[:,0]**2+dist[:,1]**2).argmin())
                candidates.append((float((t.route[i,0]-p[0])**2+(t.route[i,1]-p[1])**2),k*L+t.s[i]))
            best=min(candidates)[1] if candidates else self.s
        if self.relocalize and best>=0 and p[0]>=0:
            # The judge uses the actual path. An independent image comparison
            # may snap to a different PVC branch if it is clearly closer.
            expected=np.linalg.norm(p-t.point(best))
            if expected>.085:
                dist,idx=t.tree.query(p)
                if dist+.063<expected and dist<t.width/2:
                    local=t.s[idx]
                    best=local+round((best-local)/t.length)*t.length
                    if best<0:best+=t.length
                    self.relocations+=1
        self.s=float(best)
        basis=t.point(self.s);a=t.heading(self.s)
        # Positive error: actual rear axle left of desired PVC center.
        self.error=-(p[0]-basis[0])*sin(a)+(p[1]-basis[1])*cos(a)
        self.yaw_error=wrap(car.yaw-a)
        self.distance=float(np.linalg.norm(p-basis))
        # A legal lap may take the two loops in the opposite order. Freeze only
        # on lack of physical movement, never on lack of guide progress.
        if self.anchor is None or float(np.linalg.norm(p-self.anchor))>.025:
            self.anchor=p.copy();self.last_change=car.now
        return self.s

def guide(car,monitor,speed=.84):
    """Pure pursuit with simulator geometry as an explicit debugging reference."""
    t=monitor.t;s=monitor.s
    a=s%t.length if s>=0 else s
    ramp=t.ramp_start-.34<a-t.entry_arc<t.ramp_end+.19
    gate=a>t.road_length-.45
    bend=abs(wrap(t.heading(s+.32)-t.heading(s)))>.18
    near_ring=any(abs(a-t.samples[x])<.45 for x in ('eight','single','after_eight','after_single'))
    look=(.205 if gate else .214 if bend or near_ring else .245)
    p=t.point(s+look,drive=True)-car.xy;heading=car.yaw
    left=-sin(heading)*p[0]+cos(heading)*p[1]
    steer=atan(2*AXLE*left/max(.001,float(p@p)))
    v=min(speed,.54 if gate else .66 if (ramp or bend or near_ring) else .83 if t.bricks[0][0]-.65<a-t.entry_arc<t.bricks[-1][0]+.47 else 1.6)
    return Drive(float(v),float(steer))

def timing_steps(hz,timestep=.002):
    """Dither substeps for e.g. 30 Hz without a cumulative integer rounding error."""
    if not 10<=hz<=250:raise ValueError('frame rate must be 10..250')
    elapsed=0;k=0
    while True:
        k+=1;target=round(k/(hz*timestep));yield target-elapsed;elapsed=target

