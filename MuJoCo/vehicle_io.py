"""Optional electrical plant. Truth is confined to this simulated hardware layer."""
import ctypes as C
import math,json
from collections import deque
from dataclasses import asdict,dataclass
from pathlib import Path
import numpy as np
from wheel_control import Pair,ArmPort,RADIUS

@dataclass(frozen=True)
class Plant:
    # Hypotheses, not manufacturer data. Replace them with bench measurements.
    open_v:float=7.65
    battery_ohm:float=.068
    controller_a:float=.28
    fan_a_per_n:float=.76
    motor_ohm:float=.44
    inductance_h:float=.00021
    motor_kt:float=.0068
    gear:float=4.8
    efficiency:float=.84
    current_a:float=3.92
    duty:float=.94
    pwm_counts:int=2000
    skew:float=.012
    servo_delay_ms:int=4
    servo_deadband_us:float=1.5
    servo_trim_us:float=0.
    gyro_xy_noise_dps:float=.18
    accel_noise_mps2:float=.05
    yaw_drift_dps:float=.035
    fan_gain:float=1.
    mass_scale:float=1.
    def check(self):
        limits=dict(open_v=(5.,12.6),battery_ohm=(0,.4),controller_a=(0,5),fan_a_per_n=(0,6),
            motor_ohm=(.02,4),inductance_h=(1.e-6,.01),motor_kt=(.0005,.05),gear=(.5,20),
            efficiency=(.3,1),current_a=(.1,15),duty=(.01,1),pwm_counts=(50,65535),skew=(0,.12),
            servo_delay_ms=(0,80),servo_deadband_us=(0,40),servo_trim_us=(-100,100),
            gyro_xy_noise_dps=(0,15),accel_noise_mps2=(0,4),yaw_drift_dps=(0,5),fan_gain=(0,1.4),
            mass_scale=(.7,1.4))
        for k,v in asdict(self).items():
            low,high=limits[k]
            if not low<=v<=high or (k in ('pwm_counts','servo_delay_ms') and type(v)!=int):
                raise ValueError('Invalid plant parameter '+k)
        if self.servo_delay_ms%2:raise ValueError('servo_delay_ms must be an even integer')
        return self
    @classmethod
    def load(cls,path):
        return cls(**(json.loads(Path(path).read_text('utf-8-sig')) if path else {})).check()
class Spec(C.Structure):
    _fields_=[(k,C.c_float) for k in ('radius','gear','efficiency','kt','resistance','limit','duty')]
class Duty(C.Structure):
    _fields_=[('left',C.c_float),('right',C.c_float),('limited',C.c_uint32)]

class Bridge:
    """Use exactly the same voltage computation in the native and Thumb implementations."""
    def __init__(self,w,spec):
        self.p=w.port;self.arm=w.arm;self.spec=spec;self.out=Duty()
        if self.arm:
            self.mem=w.mem+512
            self.p.machine.mem_write(self.mem,bytes(spec))
        else:
            self.fn=self.p.dll.qj_voltage;self.fn.restype=C.c_uint32
            self.fn.argtypes=[C.POINTER(k) for k in (Spec,Pair,C.c_float,Duty)]
    def step(self,wheels,bus):
        v=C.c_float(bus)
        if self.arm:
            p=self.p;r=p.reg;m=p.machine;a=self.mem
            m.mem_write(a+128,bytes(v))
            # QJPair is still in the mailbox last written by qj_speed_step.
            for j,x in enumerate((a,a-512+192,a+128,a+192)):m.reg_write(r.UC_ARM_REG_R0+j,x)
            m.reg_write(r.UC_ARM_REG_SP,p.STACK);m.reg_write(r.UC_ARM_REG_LR,p.RET+1)
            m.emu_start(p.addr['qj_voltage']|1,p.RET,count=30000)
            if m.reg_read(r.UC_ARM_REG_PC)!=p.RET or m.reg_read(r.UC_ARM_REG_SP)!=p.STACK:
                raise RuntimeError('voltage instruction limit')
            rc=m.reg_read(r.UC_ARM_REG_R0)
            self.out=Duty.from_buffer_copy(m.mem_read(a+192,C.sizeof(Duty)))
        else:rc=self.fn(C.byref(self.spec),C.byref(wheels),C.byref(v),C.byref(self.out))
        if rc:raise ValueError('invalid motor or bus voltage')
        return self.out

SENSOR=('gyro_x','gyro_y','gyro_z','accel_x','accel_y','accel_z')
ELECTRIC=['t_s','bus_V','adc_V','battery_A','left_duty','right_duty','left_A','right_A','left_actual_Nm',
          'right_actual_Nm','voltage_limited','current_limited','applied_steer_ref_rad','fan_N']+['true_'+k for k in SENSOR]
class RawSensors:
    """Time-indexed 16-bit samples. A camera call and 500 Hz row at the same instant see the same ADC values."""
    def __init__(self,sim,c):
        self.v=sim.vehicle;self.a=sim.args;self.c=c
        a=self.a
        self.rng=np.random.default_rng([a.seed,1029])
        self.wheel_rng=np.random.default_rng([a.seed,1030])
        self.scale=np.array([math.radians(2000)]*3+[16*9.81]*3)/32768.
        self.sig=np.array([math.radians(c.gyro_xy_noise_dps)]*2+[math.radians(a.gyro_noise_dps)]+[c.accel_noise_mps2]*3)
        self.bias=np.array([math.radians(.15),math.radians(-.10),math.radians(a.gyro_bias_dps),.018,-.017,.027])
        self.start=-1
    def measured(self,t,xyz):
        i=round(t*500)
        if self.start<0 or i>=self.start+4096:
            self.start=i;self.noise=self.rng.normal(0.,1.,(4096,6))*self.sig+self.bias
        z=np.asarray(xyz)+self.noise[i-self.start]
        z[2]+=math.radians(self.c.yaw_drift_dps)*math.sin(.37*t)
        return np.clip(np.rint(z/self.scale),-32768,32767)*self.scale
    def apply(self,raw):
        val=dict(raw);adc=self.measured(self.v.now,[raw[k] for k in SENSOR])
        val.update(zip(SENSOR,adc.tolist()))
        for k in ('left_mps','right_mps'):
            val[k]=raw[k]*self.a.wheel_scale+self.wheel_rng.normal(0,self.a.wheel_noise)
        return val

def limit(q,m):return max(-m,min(m,q))

class ElectricDrive:
    def __init__(self,sim,w,c):
        self.v=sim.vehicle;self.c=c;self.sense=RawSensors(sim,c)
        sim.instruments.base=self.sense
        # Settings believed by the velocity-to-voltage feedforward. Physical values
        # may be perturbed separately in the JSON plant file.
        nominal=Plant()
        self.b=Bridge(w,Spec(RADIUS,nominal.gear,nominal.efficiency,nominal.motor_kt,
                                 nominal.motor_ohm,nominal.current_a,nominal.duty))
        self.vbus=c.open_v
        self.fixed_current=c.controller_a+self.v.t.cfg.fan_n*c.fan_a_per_n
        self.prev=[0.,0.]
        self.j=[self.v.m.joint(x+'_spin').dofadr[0] for x in ('left','right')]
        self.delay=deque([0.]*(c.servo_delay_ms//2));self.steer=0.
        self.rows=[]
        self.entries=[]
        self.applied=[0.,0.]
        self.sides=[]
        for sign in (-1.,1.):
            kt=c.motor_kt*(1+sign*c.skew);R=c.motor_ohm*(1-sign*c.skew)
            x=.002*R/c.inductance_h;decay=math.exp(-x)
            self.sides.append((R,kt*c.gear,decay,(1.-decay)/x))
    def actuate(self,wheel,y,angle):
        c=self.c;v=self.v
        # 12-bit ADC with a 16 V measurement range, then quantised signed PWM.
        bus=round(self.vbus*4095/16)*16/4095
        output=self.b.step(y,bus)
        duty=[round(z*c.pwm_counts)/c.pwm_counts for z in (output.left,output.right)]
        currents=[];limited=0
        for i,(R,K,e,k) in enumerate(self.sides):
            # Controller never receives this angular velocity. Use it to compute back EMF in the plant.
            omega=float(v.d.qvel[self.j[i]])
            eq=(duty[i]*self.vbus-K*omega)/R
            initial=self.prev[i]
            final=eq+(initial-eq)*e
            if abs(final)>c.current_a:limited=1
            self.prev[i]=limit(final,c.current_a)
            # Average current under held voltage and speed. Driver current limiter approximated by clipping.
            mean=limit(eq+(initial-eq)*k,c.current_a)
            currents.append(mean);self.applied[i]=limit(K*c.efficiency*mean,.108)
        amps=self.fixed_current+sum(max(0.,I*u) for I,u in zip(currents,duty))
        voltage=self.vbus;self.vbus=max(1.,c.open_v-c.battery_ohm*amps)
        self.delay.append(angle)
        target=self.delay.popleft()+c.servo_trim_us*(.59/400)
        if abs(target-self.steer)>c.servo_deadband_us*(.59/400):self.steer=limit(target,.59)
        v.d.ctrl[:]=[*self.applied,self.steer]
        # Equivalent fan downforce in world -Z applied at chassis CoM, with bus-voltage sensitivity.
        down=self.v.t.cfg.fan_n*c.fan_gain*(voltage/7.45)**2
        v.d.xfrc_applied[v.ch,2]=-down
        self.entries=[v.now,voltage,bus,amps,*duty,*currents,*self.applied,output.limited,limited,self.steer,down]
    def record(self,t,raw):
        self.rows.append(self.entries+list(raw))
        return self.sense.measured(t,raw).tolist()
    def save(self,folder):
        a=np.array(self.rows,dtype='float64')
        np.savetxt(folder/'power_500hz.csv',a,delimiter=',',header=','.join(ELECTRIC),comments='',fmt='%.9g',encoding='utf-8')
        np.savez_compressed(folder/'power_log.npz',columns=np.array(ELECTRIC),data=a)
        return self.stats(a)
    def stats(self,a=None):
        if a is None:a=np.asarray(self.rows)
        z=dict(zip(ELECTRIC,a.T))
        return dict(plant=asdict(self.c),calibration=asdict(Plant()),min_bus_v=float(z['bus_V'].min()),
            peak_battery_a=float(z['battery_A'].max()),energy_wh=float((z['bus_V']*z['battery_A']).sum()*.002/3600),
            current_limited_ms=int(z['current_limited'].sum())*2,voltage_limited_ms=int(z['voltage_limited'].sum())*2,
            average_downforce_n=float(z['fan_N'].mean()),
            max_abs_nm=float(np.max(abs(a[:,8:10]))),peak_motor_a=float(np.max(abs(a[:,6:8]))))

