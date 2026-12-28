"""Dual rear-axle digital PID. Independent of the optional camera loop and ground truth."""
import ctypes as C
from math import pi,isfinite
from dataclasses import dataclass
import numpy as np
import mujoco as mj
from board_port import ArmPort
from engine import RADIUS

class Gains(C.Structure):
    _fields_=[(k,C.c_float) for k in ('kp','ki','kd','max_torque','max_integral','tau_speed','tau_d',
                                    'left_m_per_count','right_m_per_count')]
class WheelIn(C.Structure):
    _fields_=[('left_ref',C.c_float),('right_ref',C.c_float),('left_delta',C.c_int32),
              ('right_delta',C.c_int32),('elapsed_us',C.c_uint32)]
class Wheel(C.Structure):
    _fields_=[(k,C.c_float) for k in ('raw','mps','error','p','i','d','torque')]+[('limited',C.c_uint32)]
class Pair(C.Structure):_fields_=[('left',Wheel),('right',Wheel)]
class Loops(C.Structure):_fields_=[('state',C.c_float*6)]
@dataclass
class Setting:
    kp:float=.33
    ki:float=2.5
    kd:float=.0005
    max_torque:float=.108
    max_integral:float=.06
    tau_speed:float=.004
    tau_d:float=.010
    counts_rev:int=2048
    def gains(self):
        if not 1<=self.counts_rev<=1000000 or not isinstance(self.counts_rev,int):raise ValueError('encoder counts')
        if not (0<self.max_torque<=.108 and 0<=self.max_integral<=self.max_torque):raise ValueError('invalid torque limit')
        if not all(isfinite(q) and q>=0 for q in (self.kp,self.ki,self.kd,self.tau_speed,self.tau_d)):raise ValueError('invalid controller gains')
        mpc=2*pi*RADIUS/self.counts_rev
        return Gains(self.kp,self.ki,self.kd,self.max_torque,self.max_integral,self.tau_speed,self.tau_d,mpc,mpc)

class WheelSpeed:
    def __init__(self,car,port,params,wheel_scale=1.):
        self.car=car;self.port=port;self.params=params;self.gains=params.gains()
        self.electrics=None;self.applied=(0.,0.)
        self.gains.left_m_per_count*=wheel_scale
        self.gains.right_m_per_count*=wheel_scale
        self.state=Loops();self.inputs=WheelIn();self.y=Pair()
        self.dt=round(car.m.opt.timestep*1e6)
        self.factor=params.counts_rev/(2*pi)
        self.q1=car.m.joint('left_spin').qposadr[0]
        self.q2=car.m.joint('right_spin').qposadr[0]
        self.offset=self.counts()
        self.prev=self.offset
        self.absolute=(0,0)
        self.arm=isinstance(port,ArmPort)
        if self.arm:
            self.mem=port.io+2048
            port.machine.mem_write(self.mem,bytes(self.state))
            port.machine.mem_write(self.mem+64,bytes(self.gains))
        else:
            self.pid=port.dll.qj_speed_step
            self.pid.argtypes=[C.POINTER(t) for t in (Loops,Gains,WheelIn,Pair)]
            self.pid.restype=C.c_uint32
        # Replace the two velocity servos with unit-gain torque motors.
        # No velocity feedback remains within the MuJoCo actuators.
        for a in car.motor_ids[:2]:
            m=car.m
            if int(m.actuator_trntype[a])!=int(mj.mjtTrn.mjTRN_JOINT) or float(m.actuator_gear[a,0])!=1.:
                raise ValueError('wheel motors require direct joint transmission')
            m.actuator_gainprm[a,:]=0.;m.actuator_gainprm[a,0]=1.
            m.actuator_biasprm[a,:]=0.
            m.actuator_biastype[a]=mj.mjtBias.mjBIAS_NONE
            m.actuator_ctrlrange[a]=[-.108,.108]
        self.car.refresh()
    def counts(self):
        q=self.car.d.qpos
        return (round(float(q[self.q1])*self.factor),round(float(q[self.q2])*self.factor))
    def read(self,ref_left,ref_right):
        n=self.counts()
        self.absolute=n[0]-self.offset[0],n[1]-self.offset[1]
        u=self.inputs
        u.left_ref=ref_left;u.right_ref=ref_right
        u.left_delta=n[0]-self.prev[0];u.right_delta=n[1]-self.prev[1];u.elapsed_us=self.dt
        self.prev=n
        if self.arm:
            a=self.port;r=a.reg;p=self.mem;m=a.machine
            m.mem_write(p+128,bytes(u))
            for j in range(4):m.reg_write(r.UC_ARM_REG_R0+j,p+64*j)
            m.reg_write(r.UC_ARM_REG_SP,a.STACK);m.reg_write(r.UC_ARM_REG_LR,a.RET+1)
            # This fixed, bounded function does two PID updates without an OS timer thread per step.
            m.emu_start(a.addr['qj_speed_step']|1,a.RET,count=30000)
            if m.reg_read(r.UC_ARM_REG_PC)!=a.RET or m.reg_read(r.UC_ARM_REG_SP)!=a.STACK:
                raise RuntimeError('wheel PID instruction limit')
            rc=m.reg_read(r.UC_ARM_REG_R0)
            self.y=Pair.from_buffer_copy(m.mem_read(p+192,C.sizeof(Pair)))
        else:rc=self.pid(C.byref(self.state),C.byref(self.gains),C.byref(u),C.byref(self.y))
        if rc:raise ValueError('wheel PID rejected input '+str(rc))
        return self.y
    def actuate(self,ref_left,ref_right,angle):
        y=self.read(ref_left,ref_right)
        v=self.car
        if self.electrics:
            self.electrics.actuate(self,y,angle)
            self.applied=tuple(self.electrics.applied)
        else:
            self.applied=(y.left.torque,y.right.torque)
            v.d.ctrl[:]=[*self.applied,angle]
            v.d.xfrc_applied[v.ch,2]=-v.t.cfg.fan_n
        return y

