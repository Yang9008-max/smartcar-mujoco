"""Wheel/ground contact kinematics. Only the evaluator is allowed to use these quantities."""
from math import sqrt
import numpy as np
import mujoco as mj

WHEELS=('left','right','front')
V_MIN=.15
LONG_LIMIT=.10
SIDE_LIMIT=.05
MIN_MS=50
FIELDS=('load_N','hub_mps','rim_mps','slip_mps','side_mps','slip_ratio')
def cross(a,b):
    return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
def unit(x):
    u=1./max(1.e-12,sqrt(x[0]**2+x[1]**2+x[2]**2))
    return (x[0]*u,x[1]*u,x[2]*u)
def dot(a,b):return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]

class ContactMeter:
    """At each 2 ms step the model is implicitfast. Use its *pre*-integration qvel.
    mj_step leaves xpos, axes, contact frames, forces and cdof at this same instant.
    Ground contacts only. Geom centres are never used as a proxy for the contact point.
    """
    def __init__(self,car):
        self.car=car;m=car.m
        if int(m.opt.integrator)!=int(mj.mjtIntegrator.mjINT_IMPLICITFAST):raise RuntimeError('review integration sampling')
        if any(m.geom_bodyid[i] for i in car.ground):raise ValueError('moving floor requires relative velocity')
        self.index={m.geom(k+'_tire').id:i for i,k in enumerate(WHEELS)}
        self.wheels=[(m.body(k).id,m.joint(k+'_spin').id,int(m.joint(k+'_spin').dofadr[0]),
                      float(m.geom(k+'_tire').size[0])) for k in WHEELS]
        self.jac=np.empty((3,m.nv))
        self.f=np.empty(6)
        self.qd=car.d.qvel.copy()
    def before(self):
        np.copyto(self.qd,self.car.d.qvel)
    def sample(self):
        car=self.car;d=car.d;m=car.m;qd=self.qd
        patch=[[],[],[]]
        for j,c in enumerate(d.contact):
            a,b=c.geom1,c.geom2
            if a in self.index and b in car.ground:k=self.index[a];sign=-1.
            elif b in self.index and a in car.ground:k=self.index[b];sign=1.
            else:continue
            mj.mj_contactForce(m,d,j,self.f)
            if self.f[0]>1e-7:patch[k].append((float(self.f[0]),c.pos,sign*c.frame[:3]))
        row=[]
        for (body,axis,dof,r),points in zip(self.wheels,patch):
            rim=qd[dof]*r
            if not points:
                row.extend((0.,np.nan,rim,np.nan,np.nan,np.nan));continue
            weight,pos,norm=points[0]
            if len(points)>1:
                pos=pos*weight;norm=norm*weight
                for w,p,n in points[1:]:
                    weight+=w;pos+=p*w;norm+=n*w
                pos/=weight
            normal=unit(norm)
            forward=unit(cross(d.xaxis[axis],normal))
            side=unit(cross(normal,forward))
            # For a rigid wheel, evaluating this weighted centre is exact for the
            # normal-force weighted mean contact velocity in the same local frame.
            mj.mj_jac(m,d,self.jac,None,pos,body)
            vc=self.jac@qd
            mj.mj_jac(m,d,self.jac,None,d.xanchor[axis],body)
            hub=dot(self.jac@qd,forward)
            spin=-dot(vc,forward);lateral=dot(vc,side)
            scale=max(abs(hub),abs(rim))
            row.extend((weight,hub,rim,spin,lateral,spin/scale if scale>=V_MIN else np.nan))
        return row

def spans(mask):
    return np.flatnonzero(np.diff(np.r_[False,mask,False])).reshape(-1,2)
def stats(t,cols,dt=.002):
    result={};events=[]
    for k in WHEELS:
        def get(name):return cols[k+'_'+name]
        ratio=get('slip_ratio');side=get('side_mps');spin=get('slip_mps')
        load=get('load_N');moving=np.isfinite(ratio)
        marks={'long':moving&(np.abs(ratio)>=LONG_LIMIT),
               'side':(load>0)&(np.abs(side)>=SIDE_LIMIT)}
        def peak(v):
            if not np.isfinite(v).any():return dict(value=None,t_s=None,p95=None)
            i=np.nanargmax(abs(v))
            return dict(value=round(float(v[i]),7),t_s=round(float(t[i]),4),p95=round(float(np.nanquantile(abs(v),.95)),7))
        out=dict(contact_ratio=peak(ratio),spin=peak(spin),lateral=peak(side),moving_steps=int(moving.sum()),
                 unloaded_ms=round(float((load==0).sum()*1000*dt),3),any_long_or_side_ms=round(float((marks['long']|marks['side']).sum()*1000*dt),3))
        for name,mask in marks.items():
            seq=spans(mask);q=ratio if name=='long' else side
            valid=0;longest=0
            for a,b in seq:
                peakidx=int(a+np.nanargmax(abs(q[a:b])))
                ms=int(round(1000*(b-a)*dt))
                events.append(dict(wheel=k,axis=name,start_s=round(float(t[a]),4),duration_ms=ms,
                    sustained=int(ms>=MIN_MS),peak=round(float(q[peakidx]),7),peak_time_s=round(float(t[peakidx]),4)))
                longest=max(longest,ms);valid+=int(ms>=MIN_MS)
            out[name+'_total_ms']=int(round(mask.sum()*1000*dt))
            out[name+'_longest_ms']=longest
            out[name+'_sustained']=valid
        result[k]=out
    return dict(threshold=dict(min_motion_mps=V_MIN,ratio=LONG_LIMIT,side_mps=SIDE_LIMIT,hold_ms=MIN_MS),
                wheels=result,sustained_count=sum(v['sustained'] for v in events)),sorted(events,key=lambda x:x['start_s'])

