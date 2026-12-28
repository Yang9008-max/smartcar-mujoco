"""第 22 届曲径通幽练习场。所有长度单位 m，角度运算用 rad。
赛道中心取样只供建模、裁判、参考驾驶与离线对照。用户 C 接口没有这些数据。
"""
from dataclasses import dataclass, asdict
from pathlib import Path
from math import pi, sin, cos, atan2, tan, ceil
import json
import numpy as np
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
LAYOUTS=('standard','edged','mirror','compact','detour','ring_exit')
# The original six are the regression set. Hold the entrance case apart to
# show why a result on the six does not generalize to another arrangement.
SCENES=LAYOUTS+('ring_entry',)
def wrap(a):
    return (a + pi) % (2*pi) - pi

@dataclass(frozen=True)
class Config:
    compact: bool = False
    detour: bool = False
    ring_exit: bool = False
    ring_entry: bool = False
    mirror: bool = False
    borders: bool = False
    gate: bool = False
    width: float = 0.46
    edge_width: float = 0.020
    eight_radius: float = 0.56
    left_first: bool = True
    bricks: int = 5
    brick_gap: float = 0.28
    brick_offset: float = 0.167
    seed: int = 22
    height: float = 0.290
    pitch: float = 29.0
    fovy: float = 61.
    ramp_deg: float = 12.
    light: float = 1.
    fan_n: float = 0.
    shift_s: float = 0.55
    exit_deg: float = 0.    # turn of the outbound tangent from -X, before mirroring
    exit_dx: float = 0.     # portal 2 X relative to portal 1, metres

    def check(self):
        if not all(np.isfinite(v) for v in asdict(self).values()):
            raise ValueError("课程参数中不能有 NaN 或无穷值")
        if not (0.45 <= self.width <= .52 and .5 <= self.eight_radius <= .62):
            raise ValueError('路宽应在 0.45～0.52 m，八字半径在 0.50～0.62 m')
        if not (1 <= self.bricks <= 5 and .1 <= self.brick_gap <= .36):
            raise ValueError('红砖数目 1～5，前后间距 0.1～0.36 m')
        if not (.1575 <= self.brick_offset <= self.width/2-.0575+1e-8):
            raise ValueError('红砖内沿到路中心至少 10 cm，外沿不得越过本模型路边')
        if not (0 < self.ramp_deg <= 30 and .15 <= self.height <= .45 and 10 <= self.pitch <= 55 and 38 <= self.fovy <= 100):
            raise ValueError('坡角、相机高度、俯角或视场角超出建模范围')
        if not (.4 <= self.light <= 1.35 and 0 <= self.fan_n <= 3 and .23 <= self.shift_s <= .62):
            raise ValueError('环境光、负压或 S 弯幅度超出支持范围')
        if self.compact and (self.detour or self.shift_s>.30 or self.eight_radius>.50):
            raise ValueError('紧凑场地须保留独立赛道间距，八字半径取 0.50 m，S 弯幅度不大于 0.30 m')
        if self.compact and (self.bricks-1)*(.24+self.brick_gap)>2.12:
            raise ValueError('紧凑场地砖阵太长，请减少砖数或间距')
        if self.ring_exit and (self.detour or self.compact):
            raise ValueError('近出口环岛需保留其北侧的绕行空间')
        if self.ring_entry and (self.ring_exit or self.detour or self.compact):
            raise ValueError('入口环岛使用独立的外侧场地')
        if self.exit_deg or self.exit_dx:
            if self.compact or self.ring_exit or self.ring_entry or self.detour:
                raise ValueError('斜口和错位试验使用标准、镜像或黑边场地')
            if not (-22 <= self.exit_deg <= 8 and -.85 <= self.exit_dx <= .25):
                raise ValueError('当前练习场的出口转角支持 -22 至 8 度，纵向错位 -0.85 至 0.25 米')

def config_for(name):
    # 可复现的几何和光照条件。默认纯视觉场景，电磁门为可选器材。
    if name == "standard": return Config()
    if name == "edged": return Config(borders=True,gate=True,seed=21,brick_gap=.11,left_first=False,shift_s=.42,light=.86)
    if name == "mirror": return Config(mirror=True,bricks=4,seed=31,eight_radius=.53,brick_gap=.20,shift_s=.58)
    if name == "compact": return Config(compact=True,width=.45,eight_radius=.50,brick_gap=.13,seed=27,shift_s=.28,borders=True)
    if name == "detour": return Config(detour=True,brick_gap=.18,seed=23,shift_s=.46,gate=True)
    if name == "ring_exit": return Config(ring_exit=True,seed=47,shift_s=.40,bricks=4,brick_gap=.10)
    if name == "ring_entry": return Config(ring_entry=True,seed=83,shift_s=.50,bricks=5,brick_gap=.14)
    raise ValueError(name)

def alternate(name,number):
    """Vary a known family reproducibly. Equal numbers give A and B the same physical field."""
    from dataclasses import replace
    if not isinstance(number,int) or not 0<=number<2**32:
        raise ValueError('场地种子请填 0 至 4294967295 的整数')
    c=config_for(name)
    rng=np.random.default_rng([number,SCENES.index(name)])
    def mm(lo,hi):
        return int(rng.integers(lo,hi+1))*.001
    def coin():return bool(rng.integers(0,2))
    # Keep the same connector lengths, paths and exclusion limits as the seven
    # checked topologies. Narrower margins around the two tangencies need caps.
    width=mm(450,470 if c.ring_exit else 486)
    pick=replace(c,
        mirror=coin(),left_first=coin(),gate=coin(),borders=coin(),width=width,
        eight_radius=.5 if c.compact else mm(500,565),
        shift_s=mm(230,280) if c.compact else mm(320,535),
        brick_gap=mm(102,246),bricks=int(rng.integers(4,6)),
        brick_offset=mm(159,167),light=mm(770,1120),
        ramp_deg=float(rng.integers(85,166))*.1,seed=int(rng.integers(1,2**31)))
    pick.check()
    return pick

class Pen:
    def __init__(self, x, y, yaw, step=.009):
        self.step=step
        self.xy=[(float(x),float(y))]; self.angle=[float(yaw)]; self.tag=['entry']
    def add(self,xx,yy,aa,tag):
        self.xy.extend(zip(xx,yy)); self.angle.extend(aa); self.tag.extend([tag]*len(xx))
    def grid(self,d):
        return np.linspace(0.,1.,max(2,ceil(abs(d)/self.step))+1)[1:]
    def straight(self, length, tag='straight'):
        if length<=1e-8: return
        t=self.grid(length)*length; a=self.angle[-1]; x,y=self.xy[-1]
        self.add(x+t*cos(a), y+t*sin(a), np.full_like(t,a),tag)
    def arc(self, r, delta, tag='bend'):
        a=self.angle[-1]; x,y=self.xy[-1]; arc=a+delta*self.grid(r*delta)
        rr=r if delta>0 else -r
        self.add(x+rr*(np.sin(arc)-sin(a)),y-rr*(np.cos(arc)-cos(a)),arc,tag)
    def s_bend(self, length, depth):
        # 顶边向西走，过渡处斜率与曲率都为 0。
        t=self.grid(length*1.15); z=np.pi*t
        x,y=self.xy[-1]; a=self.angle[-1]
        offset=-depth*np.sin(z)**3
        deriv=-3*depth*np.pi/length*np.sin(z)**2*np.cos(z)
        self.add(x-length*t,y+offset,a-np.arctan(deriv),'s_curve')

def ramp_profile(c):
    """4 段相切圆弧 + 2 段直斜面 + 平顶。采样只发生在圆弧，返回 x,z。"""
    ang=c.ramp_deg*pi/180
    r=.24
    proj=.54
    # 斜面在 x 方向有效长度，随坡角变化仍保持梯形
    base=proj-2*r*sin(ang)
    p=Pen(1.06 if c.compact else 2.36 if c.ring_entry else 1.64,0,0,.006)
    p.arc(r,ang);p.straight(base/cos(ang));p.arc(r,-ang)
    p.straight(.44)
    p.arc(r,-ang);p.straight(base/cos(ang));p.arc(r,ang)
    return np.array(p.xy,dtype=float)

class Track:
    """同一份几何生成贴图、轨迹、地标、裁判和对照数据。"""
    def __init__(self,c=Config(),skip=()):
        c.check();self.cfg=c
        self.sign=-1 if c.mirror else 1
        if c.compact:
            # 预赛尺度。主场地外另留车库和掉头区域。
            R,far,top,one_y,one_r= .52,5.77,3.98,2.35,.52
            cross_x,cross_y,eight_x=1.48,2.58,3.30
            loop_y,west,east,finish_y=1.91,.59,3.99,.69
            spare1,spare2=.40,.42
            xmax,ymax,ymin,bricks_x=6.69,4.90,-.38,3.99
        else:
            R,far,top,one_y,one_r=.62,7.40,5.93,3.36,.56
            cross_x,cross_y,eight_x=1.93,3.45,4.04
            loop_y,west,east,finish_y=2.28,.50,5.48,.83
            spare1,spare2=.50,.55
            xmax,ymax,ymin,bricks_x=8.47,7.,-.45,5.09
        if c.ring_exit:
            # 环岛紧邻 2 号口。半径 50 cm，圆环与直道的白色并集之后仅余约 25 cm。
            # 将上半场移开，避免与环岛相邻的独立 PVC 间距过小。
            top+=.86;cross_y+=.86;loop_y+=.86;ymax+=.86;one_r=.5
        if c.ring_entry:
            # First straight: portal, zebra, right hand tangent, ramp and bricks.
            # The outside of the ring extends beyond the south end of the start line.
            ymin=-1.59;one_r=.50;bricks_x=5.60
        self.corners=((far,R),(far,top),(cross_x+R,top),(cross_x-R,loop_y),
                (west,loop_y),(west,cross_y-R),(east,cross_y-R),(east,finish_y+R))
        self.cross=(cross_x,cross_y)
        self.corner_radius=R
        xmin=-3.63 if c.detour else -1.35
        self.shifted=bool(c.exit_deg or c.exit_dx)
        if self.shifted:xmin=-2.90
        self.bounds=(xmin,xmax,-ymax,-ymin) if c.mirror else (xmin,xmax,ymin,ymax)
        self.width=c.width;self.stripe_x=.53 if c.compact else .42 if c.ring_entry else .80
        # Arc positions on the reference path must include the extra 2*pi*r
        # travelled before the slope, while the physical plane still uses X.
        self.entry_arc=2*pi*one_r if c.ring_entry and 'single' not in skip else 0.
        self.exit_x=.965 if c.detour else 0.
        self.exit_y=(4.66 if c.detour else finish_y)*self.sign
        self.exit_sign=1 if c.detour else -1
        self.exit_forward=(float(self.exit_sign),0.)
        if self.shifted:
            delta=c.exit_deg*pi/180.
            tail=1.11
            radius=.66
            self.exit_x=c.exit_dx
            self.exit_y=self.sign*(finish_y-tail*sin(delta)-(radius*(1-cos(delta)) if delta>0 else -radius*(1-cos(delta))))
            self.exit_forward=(-cos(delta),-self.sign*sin(delta))
        self.garage=(-3.38 if c.detour else -1.12,0.)
        self.junction=np.array([cross_x,self.sign*cross_y])
        self.profile=ramp_profile(c)
        self.ramp_start=self.profile[0,0];self.ramp_end=self.profile[-1,0]
        self.rings={'single':(far+R-one_r,one_y*self.sign,one_r),
                    'eight_L':(eight_x,cross_y*self.sign+c.eight_radius,c.eight_radius),
                    'eight_R':(eight_x,cross_y*self.sign-c.eight_radius,c.eight_radius)}
        self.single_touch=(far+R,one_y*self.sign)
        if c.ring_exit:
            # 保留并集之后至少 25 cm 的净直道。只有加宽到 47.5 cm 以上才需移位。
            touch=max(.94,.251+(2*one_r*c.width)**.5)
            self.single_touch=(touch,self.exit_y)
            self.rings['single']=(touch,self.exit_y+one_r*self.sign,one_r)
        if c.ring_entry:
            self.single_touch=(1.25,0.)
            self.rings['single']=(1.25,-one_r*self.sign,one_r)
        self.eight_touch=(eight_x,cross_y*self.sign)
        self.cones=[]
        for idx,degrees in [(0,-46),(1,42),(2,138),(3,-44),(4,-139),(5,135),(6,46),(7,-47)]:
            x,y=self.corners[idx];a=degrees*pi/180
            r=R+c.width/2+.05+.055
            self.cones.append((x+r*cos(a),(y+r*sin(a))*self.sign,x,y*self.sign,R))
        # 两端的直线距离留有余量。砖的内侧长边距离中线 0.1095 m。
        self.bricks=[(bricks_x+(i-(c.bricks-1)/2)*(.24+c.brick_gap),
                      self.sign*c.brick_offset*(1 if ((i+c.seed)%2==0) else -1)) for i in range(c.bricks)]
        self.mark={}
        p=Pen(0,0,0)
        mark=lambda key:self.mark.__setitem__(key,len(p.xy)-1)
        def to(x,tag='straight'):
            p.straight(x-p.xy[-1][0],tag)
        turn=pi/2
        mark('entry');to(self.stripe_x-.28,'entry');to(self.stripe_x,'stripe');mark('stripe');to(self.stripe_x+.19,'stripe')
        if c.ring_entry:
            to(self.single_touch[0]);mark('single')
            if 'single' not in skip:p.arc(one_r,-2*pi,'single')
            mark('after_single')
        to(self.ramp_start);mark('ramp');to(self.ramp_end,'ramp');to(self.bricks[0][0]-.30)
        mark('bricks');to(self.bricks[-1][0]+.30,'bricks');to(far)
        mark('bend');p.arc(R,turn)
        p.straight(one_y-R)
        if not (c.ring_exit or c.ring_entry):
            mark('single')
            if 'single' not in skip:p.arc(one_r,2*pi,'single')
            mark('after_single')
        p.straight(top-one_y);p.arc(R,turn)
        p.straight(spare1);mark('s_curve');p.s_bend(round(far-cross_x-R-spare1-spare2,5),c.shift_s);p.straight(spare2)
        p.arc(R,turn);p.straight(top-cross_y);mark('cross_s')
        p.straight(cross_y-loop_y);p.arc(R,-turn);p.straight(cross_x-R-west);p.arc(R,-turn)
        p.straight(cross_y-R-loop_y);p.arc(R,-turn);p.straight(cross_x-west);mark('cross_e')
        p.straight(eight_x-cross_x);mark('eight')
        order=['eight_L','eight_R'] if c.left_first else ['eight_R','eight_L']
        for tag in order:
            mark(tag)
            if tag not in skip:p.arc(c.eight_radius,2*pi*self.sign*(1 if tag=='eight_L' else -1),tag)
        mark('after_eight');p.straight(east-eight_x);p.arc(R,-turn)
        p.straight(cross_y-2*R-finish_y);p.arc(R,-turn)
        if c.detour:
            # 使两个断口的最短连线穿越其他 PVC，必须绕外侧蓝布。
            p.straight(east+.35,'exit_lane');p.arc(.56,-turn)
            p.straight(4.66-1.12-finish_y);p.arc(.56,-turn)
            p.straight(.35+self.exit_x,'exit_lane')
        elif c.ring_exit:
            p.straight(east-self.single_touch[0]);mark('single')
            if 'single' not in skip:p.arc(one_r,-2*pi,'single')
            mark('after_single');p.straight(self.single_touch[0],'exit_lane')
        elif self.shifted:
            p.straight(east-self.exit_x-tail*cos(delta)-radius*abs(sin(delta)),'exit_lane')
            if abs(delta)>1.e-12:p.arc(radius,delta,'bend')
            p.straight(tail,'exit_lane')
        else:p.straight(east,'exit_lane')
        mark('exit')
        assert np.linalg.norm(np.array(p.xy[-1])-[self.exit_x,self.exit_y*self.sign])<1e-6
        # 断路区的参考线仅在评分器和带路模式里，车载画面中不绘制。
        if c.detour:
            p.straight(.16,'gap');p.arc(.38,pi,'gap');p.straight(1.125+1.13,'gap')
            p.arc(.50,turn,'gap');p.straight(4.42,'gap');p.arc(.50,turn,'gap');p.straight(1.13,'gap')
        elif self.shifted:
            # A reference tangent path only for plotting / scoring, never passed to C.
            h=self.exit_y*self.sign
            ahead=max(.25,self.exit_x+.66+h*sin(delta)/(1.+cos(delta)))
            radius=(h-ahead*sin(delta))/(1.+cos(delta))
            p.straight(ahead,'gap');p.arc(radius,pi-delta,'gap')
            p.straight(-p.xy[-1][0],'gap')
        else:
            p.straight(.40,'gap');p.arc(finish_y/2,pi,'gap');p.straight(.40,'gap')
        mark('return')
        assert np.linalg.norm(np.array(p.xy[-1]))<1e-6
        self.xy=np.asarray(p.xy)*[1.,self.sign]
        self.yaw=np.asarray(p.angle)*self.sign
        self.tags=np.array(p.tag)
        self.s=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(self.xy,axis=0),axis=1))]
        self.length=self.s[-1];self.road_length=self.s[self.mark['exit']]
        self.pvc=self.xy[:self.mark['exit']+1]
        self.tree=cKDTree(self.pvc)
        if self.shifted:
            last=self.pvc[self.s[:len(self.pvc)]>self.road_length-1.50]
            other=self.pvc[self.s[:len(self.pvc)]<self.road_length-2.34]
            if cKDTree(other).query(last)[0].min()<.60:
                raise ValueError('此组合挤占相邻赛道，本练习场不支持')
        self.gates=[(0.,0.)] if c.gate else []
        self.samples={key:float(self.s[i]) for key,i in self.mark.items()}
        if self.entry_arc:self.entry_arc=self.samples['after_single']-self.samples['single']
        self.route=self.xy.copy()
        for x,y in self.bricks:
            before=self.xy[:,0]-x
            # 在路中略偏向未被占用的一侧通过砖阵。真实赛道中心仍为 y=0。
            pick=(np.abs(before)<.34)&(np.abs(self.xy[:,1])<.02)&(self.s<far+self.entry_arc)
            self.route[pick,1]-=np.sign(y)*.018*(.5+.5*np.cos(np.pi*before[pick]/.34))
        self.sanity()
    def sanity(self):
        for k,expected in [('cross_s',self.junction),('cross_e',self.junction),('eight',self.eight_touch),('single',self.single_touch)]:
            assert np.linalg.norm(self.xy[self.mark[k]]-expected)<1e-6,(k,self.xy[self.mark[k]])
        assert abs(self.profile[-1,1])<1e-8
        assert min(self.rings[k][2] for k in self.rings)>=.50
        assert self.bricks[0][0]-.12>self.ramp_end and self.bricks[-1][0]+.12<self.samples['bend']-self.entry_arc
    def point(self,s,drive=False):
        if s<0:return np.array([s,0.])
        s=s%self.length
        data=self.route if drive else self.xy
        i=int(np.searchsorted(self.s,s,side='right'))-1;i=min(i,len(data)-2)
        return data[i]+(data[i+1]-data[i])*(s-self.s[i])/(self.s[i+1]-self.s[i])
    def heading(self,s):
        return 0. if s<0 else float(wrap(np.interp(s%self.length,self.s,self.yaw)))
    def tag(self,s):
        if s<0:return 'garage'
        return str(self.tags[min(len(self.tags)-1,np.searchsorted(self.s,s%self.length))])
    def nearest(self,xy):
        return float(self.tree.query(xy)[0])
    def exit_local(self,x,y):
        a,b=self.exit_forward
        dx=x-self.exit_x;dy=y-self.exit_y
        return a*dx+b*dy,a*dy-b*dx
    def touches(self,xy,margin=0.):
        """平面 PVC 掩模。两端是方口，环岛和十字取并集。"""
        x,y=xy
        if -.36<x < -margin and abs(y)<self.width/2+margin:return False
        u,l=self.exit_local(x,y)
        if margin<u<.36 and abs(l)<self.width/2+margin:return False
        return self.nearest(xy)<=self.width/2+margin
    def on_height(self,x,y):
        if abs(y)>self.width/2:return 0.
        return float(np.interp(x,self.profile[:,0],self.profile[:,1],left=0,right=0))
    def manifest(self):
        return dict(config=asdict(self.cfg),units='m, s, rad',blue_bounds=self.bounds,
          route_length=self.length,pvc_path_length=self.road_length,marks=self.samples,
          cross=self.junction.tolist(),rings=self.rings,bricks=self.bricks,cones=self.cones,
          portal1=[0.,0.],portal2=[self.exit_x,self.exit_y],garage=self.garage,portal2_dx=self.exit_forward[0],portal2_dir=self.exit_forward,
          corner_radius=self.corner_radius,ramp_start=self.ramp_start,ramp_end=self.ramp_end,
          ramp_height=float(self.profile[:,1].max()),ramp_fillet=.24,
          zebra=dict(x=self.stripe_x,strip=[.10,.025],spacing=.025))

