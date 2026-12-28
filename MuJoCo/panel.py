"""Read-only diagnostics. Drawn AFTER the C call, not visible to the simulated camera."""
from pathlib import Path
from functools import lru_cache
import numpy as np
import cv2
from PIL import Image,ImageDraw,ImageFont
from measure import overlay
from engine import *

MINT='#a5ed93';LIGHT='#f2f6f4';DARK='#10322d';CALM='#526c65';PANE='#ffffff'
WIDTH_UI,HEIGHT_UI=1216,864
areas={'garage':'场外车库','entry':'入口','gap':'断路回转','zebra':'计时斑马线','stripe':'过线后直道','exit':'赛道出口',
       'straight':'直道','exit_lane':'返回直道','ramp':'梯形坡道','bricks':'连续红砖','single':'单侧环岛',
       'cross_ns':'十字路口 · 纵向','cross_ew':'十字路口 · 横向','eight':'八字环岛',
       'straight_lane':'直道','bend':'弯道','s_curve':'S 弯'}
areas['external']='外部相机'
modes={'shadow':'参考驾驶 · 只测视觉','user':'用户 C 闭环','map':'C 闭环 · 预存场地图','manual':'键盘驾驶 · 只测视觉'}
PILOTS={'pilot.c','mono.c','fixed_hold.c','tilted.c','finish.c','entry.c','calibrated.c','relock.c','grade.c','home.c','terrain.c','door.c','door_low.c','board_gray.c','race_gray.c','field_gray.c','pcb_gray.c','explore_gray.c','pace_gray.c'}
def pilot_stage(flags):
    if flags&(1<<30):return '砖区修正中线'
    if flags&(1<<28):return '坡道限速'
    if flags&(1<<27):return '双边校正航向'
    if flags&(1<<26):return '砖区惯导保直'
    if flags&(1<<25):return '远看入口双边'
    if flags&(1<<24):return '坡道近场判断'
    if flags&(1<<23):return '入口校正'
    if flags&(1<<21):return '静止校零'
    if flags&(1<<22):return '失效减速'
    if flags&16384:return '保护停车'
    if flags&(1<<20):return '自主停车'
    if flags&(1<<19):return '终点减速'
    if flags&(1<<18):return '第 %d 次确认条纹'%((flags>>16)&3)
    if flags&8192:return '识别入口'
    if flags&4096:return '蓝布外绕'
    if flags&32768:return '重获入口'
    if flags&256:return '短距掉头' if flags&128 else '驶离断口'
    if flags&512:return '出环保向'
    if flags&1024:return '接近八字' if flags&2048 else '接近单环'
    if flags&128:return ('八字' if flags&2048 else '单环')+('绕左' if flags&32 else '绕右')
    if flags&16:return '断口候选'
    if flags&96:return '环岛候选'
    if flags&1:return '条纹候选'
    if flags&2:return '红砖候选'
    return '路沿循迹'
@lru_cache(None)
def font(px,bold=False):
    for name in (['C:/Windows/Fonts/msyhbd.ttc'] if bold else [])+[
       'C:/Windows/Fonts/msyh.ttc','C:/Windows/Fonts/simhei.ttf',
       '/System/Library/Fonts/PingFang.ttc','/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc','DejaVuSans.ttf']:
        try:return ImageFont.truetype(name,px)
        except OSError:continue
    return ImageFont.load_default()
def text(d,x,y,value,size=16,color=DARK,bold=False,align='lm'):
    d.text((x,y),str(value),font=font(size,bold),fill=color,anchor=align)
def pill(d,rect,fill,r=12):
    d.rounded_rectangle(rect,radius=r,fill=fill)
def calc(x):return f'{x:+.2f}' if x is not None else '—'
class Display:
    def __init__(self,session):
        self.sim=session
        self.base=Image.new("RGB",(WIDTH_UI,HEIGHT_UI),LIGHT)
        dr=ImageDraw.Draw(self.base)
        dr.rectangle((0,0,1216,76),fill=DARK)
        pill(dr,(24,17,65,58),MINT,10)
        text(dr,44,37,'22',21,DARK,True,'mm')
        text(dr,82,30,'曲径通幽   /   车载视觉回放',23,'white',True)
        text(dr,83,56,'MuJoCo   ·   188 × 120    /    '+session.vehicle.layout+'    /    '+str(session.args.hz)+' Hz',13,'#accebf')
        pill(dr,(857,17,1191,58),'#214740')
        self.pilot=session.args.mode=='user' and Path(session.args.source or '').name in PILOTS
        mode=('相机 + 轮速 + IMU   /   '+Path(session.args.source).name) if self.pilot else modes[session.args.mode]
        text(dr,1024,37,mode,17,MINT,True,'mm')
        for x in [24,620]:pill(dr,(x,94,x+571,512),PANE,15)
        text(dr,39,118,'01   相机原帧',18,DARK,True)
        self.gray=bool(getattr(getattr(session,'controller',None),'gray',False))
        text(dr,579,118,'灰度   /   C 输入' if self.gray else 'RGB   /   未加标记',14,CALM,False,'rm')
        text(dr,635,118,'02   C 视觉结果',18,DARK,True)
        for x,name,col in [(825,'左边','#089dbc'),(899,'右边','#e35d46'),(974,'中线','#108d45'),(1049,'参考投影','#9651d3')]:
            dr.ellipse((x,113,x+9,122),fill=col);text(dr,x+14,117,name,14,CALM)
        for x in (24,412):pill(dr,(x,530,x+372,802),PANE,14)
        text(dr,40,553,'03   赛道定位',16,DARK,True)
        text(dr,380,553,'仅供观察',13,CALM,False,'rm')
        text(dr,428,553,'04   车后视角',16,DARK,True)
        text(dr,768,553,'三轮物理模型',13,CALM,False,'rm')
        pill(dr,(801,530,1191,802),DARK,14)
        for y,label in [(552,'当前区域'),(590,'图像偏差'),(628,'前瞻 / 阈值'),(666,'车速 / 舵角'),(704,'计时线 / 绕环'),(742,'仿真时间 / 罚时'),(780,'图像年龄 / 帧')]:
            text(dr,818,y,label,14,'#a6c6b8')
        text(dr,24,832,'空格  暂停与继续     N  单帧     S  保存本帧     Q  结束',15,CALM)
        note='W / X 加减速    A / D 转向    C 回正    B 刹车' if session.args.mode=='manual' else '训练计时    ·    紫色投影只供对照，不送入 C'
        text(dr,1191,832,note,14,CALM,False,'rm')
        t=session.vehicle.t
        self.fullmap=Image.open(session.vehicle.path.parent/'surface.png').convert("RGB")
        self.fullmap.thumbnail((354,220),Image.Resampling.LANCZOS)
        self.map_x=24+(372-self.fullmap.width)//2
        self.map_y=570
        self.box=t.bounds
        dw=ImageDraw.Draw(self.fullmap)
        for x,y in t.bricks:
            dw.rectangle((*self.top(x-.12,y+.058),*self.top(x+.12,y-.058)),fill='#c04a2e')
        for x,y,*_ in t.cones:
            i,j=self.top(x,y);dw.ellipse((i-2,j-2,i+2,j+2),fill='#2873ce',outline='#89d7ff')
        for x,z in [(t.ramp_start,.14),(t.ramp_start+.54,.22),(t.ramp_end-.54,.22),(t.ramp_end,.14)]:
            dw.line((self.top(x,-z),self.top(x,z)),fill='#a4b8bf',width=1)
        self.top_points=[]
    def top(self,x,y):
        x0,x1,y0,y1=self.box
        return (round((x-x0)/(x1-x0)*self.fullmap.width),round((y1-y)/(y1-y0)*self.fullmap.height))
    def make(self,rec,paused=False):
        sim=self.sim;car=sim.vehicle;v=sim.vision
        img=self.base.copy()
        rgb=np.repeat(sim.photo.gray[:,:,None],3,axis=2) if self.gray else sim.photo.rgb
        img.paste(Image.fromarray(rgb).resize((564,360),Image.Resampling.NEAREST),(28,143))
        img.paste(Image.fromarray(overlay(rgb,v,sim.photo.truth,3)),(624,143))
        mini=self.fullmap.copy();d=ImageDraw.Draw(mini)
        x,y=car.xy;a=car.yaw;q=self.top(x,y)
        if not self.top_points or self.top_points[-1]!=q:self.top_points.append(q)
        if len(self.top_points)>1:d.line(self.top_points,fill='#2bd194',width=2)
        tip=[(q[0]+r*cos(a+da),q[1]-r*sin(a+da)) for r,da in [(9,0),(7,2.37),(4,pi),(7,-2.37)]]
        d.polygon(tip,fill='#ffbc37',outline='#0b2828',width=1)
        img.paste(mini,(self.map_x,self.map_y))
        img.paste(Image.fromarray(car.render('chase',356,220)),(420,570))
        dr=ImageDraw.Draw(img)
        status=({'FINISHED':'已自主停稳' if sim.args.driver_stop else '已过终点',
                'STOP_TIMEOUT':'停车超时','FAIL':'判罚停止','TIME_LIMIT':'练习结束',
                'BOUNDARY':'越界停止','NO_PROGRESS':'车辆停滞'}.get(sim.end)
                or ('暂停' if paused else pilot_stage(v.flags) if self.pilot else '有视觉输出' if v.valid else '无有效偏差'))
        text(dr,763,38,status,18,MINT if v.valid else '#ffc26e',True,'mm')
        threshold=str(v.threshold) if v.threshold>=0 else 'RGB 比例' if not self.gray and self.pilot and not v.flags&16384 else '—'
        stats=[areas.get(rec['area'],rec['area']),calc(rec['error_px'])+' px',str(v.look_y)+' 行   /   '+threshold,
               f"{rec['speed_mps']:.2f} m/s   /   {rec['steer_deg']:+.1f}°",
               f"{len(sim.judge.stripes)} 次   /   {sim.ring_count} 次",
               f"{car.now:.2f} s    /    +{sim.judge.penalty:.0f} s",
               f"{rec['age_ms']:.0f} ms    /    {rec['frame_id']:05d}"]
        for i,txt in enumerate(stats):
            text(dr,1173,552+i*38,txt,17,MINT if i in (0,1) else 'white',True,'rm')
            if i!=6:dr.line((817,572+i*38,1173,572+i*38),fill='#295048',width=1)
        if hasattr(sim,'pid_setting'):
            from instrument_display import instrument
            img=instrument(img,sim,rec)
        return np.asarray(img)

