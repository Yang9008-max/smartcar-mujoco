"""把舵机和轮子分开测。读取 MuJoCo 的关节速度、执行器广义力和接触状态。
运行 wheel_test.py --out 目录 后生成每 2 ms 一行的记录、测量摘要和解释图。
"""
import argparse,csv,json
from math import degrees,pi
from pathlib import Path
import numpy as np
import mujoco as mj
from engine import Vehicle,Drive,HERE

CASES=(('只打舵',0.,.30),('直行',.60,0.),('左转',.60,.24),('右转',.60,-.24))
def clearances(v):
    """Sweep a scratch state, never teleport the simulated vehicle."""
    m=v.m
    d=mj.MjData(m)
    gaps={}
    for angle in np.linspace(*m.joint('steer').range,123):
        d.joint('steer').qpos[0]=angle
        mj.mj_forward(m,d)
        for key in ('lower_deck','servo_case','fork_bridge','crown'):
            dist=mj.mj_geomDistance(m,d,m.geom('front_tire').id,m.geom(key).id,.10,None)
            gaps[key]=min(gaps.get(key,100.),dist*1000)
    return gaps

def bench(v):
    """Each run starts from rest on the same flat road. Front rate is observer-only."""
    m=v.m;d=v.d
    joints={m.actuator(k).name:m.joint(int(m.actuator_trnid[k,0])).name for k in range(m.nu)}
    if joints!={'left_motor':'left_spin','right_motor':'right_spin','steering_servo':'steer'}:
        raise ValueError('当前实验仅用于双后驱、前轮舵机转向的模型')
    radius=m.geom('front_tire').size[0]
    stats=dict(actuators=joints,front_radius_mm=float(radius)*1000,
               min_gap_mm=clearances(v),runs=[],mujoco=mj.__version__)
    allrow=[]
    for name,speed,angle in CASES:
        v.reset(start='straight')
        origin=v.xy.copy();lo=len(allrow)
        for i in range(200):
            # 100 Hz ramp to avoid abruptly twisting a loaded tire at rest.
            req=angle*min(1.,(1+i//5)/26.)
            v.advance(Drive(speed,req),1)
            values=v.sensor()
            rate=float(d.sensor('front_rate').data[0])
            def torque(j):return float(d.joint(j).qfrc_actuator[0])
            allrow.append(dict(case=name,t_ms=round(v.now*1000,4),requested_mps=speed,requested_rad=req,
                 left_target_rad_s=float(d.ctrl[0]),right_target_rad_s=float(d.ctrl[1]),
                 left_mps=float(values['left_mps']),right_mps=float(values['right_mps']),
                 front_rad_s=rate,front_rpm=rate*30/pi,front_mps=rate*float(radius),
                 steer_deg=degrees(values['steer_rad']),yaw_deg=degrees(v.yaw),
                 chassis_mps=v.speed,rear_displacement_mm=float(np.linalg.norm(v.xy-origin)*1000),
                 left_motor_Nm=torque('left_spin'),right_motor_Nm=torque('right_spin'),
                 yaw_servo_Nm=torque('steer'),front_motor_Nm=torque('front_spin'),
                 wheels=len(v.supported_wheels())))
        stats['runs'].append(dict(allrow[-1],lost_steps=v.missing_steps,
              peak_front_motor_Nm=max(abs(x['front_motor_Nm']) for x in allrow[lo:])))
    return stats,allrow

def closeup(v):
    # Separate diagnostic camera. All motion comes from the same physical joints.
    v.reset(start='straight')
    for k in range(40):v.advance(Drive(0.,.42*min(1.,(k+1)/26)),5)
    m=v.m;m.light_castshadow[0]=1;m.light_dir[0]=[-.5,.6,-1.]
    m.vis.headlight.ambient[:]=.64;m.vis.headlight.diffuse[:]=.09
    m.light_diffuse[0]=[.36]*3;m.light_diffuse[1]=[.04]*3
    m.vis.map.shadowclip=.30;m.light_pos[0]=[*v.xy,0.]-m.light_dir[0]
    cam=m.camera('showcase')
    eye=np.array([.430,-.205,.286]);cam.pos[:]=eye
    target=np.array([.071,0,.019])
    look=target-eye;look/=np.linalg.norm(look)
    x=np.cross(look,[0,0,1]);x/=np.linalg.norm(x);y=np.cross(x,look)
    mat=np.stack((x,y,-look),axis=1)
    mj.mju_mat2Quat(cam.quat,mat.ravel());cam.fovy[0]=30.
    v.refresh()
    w,h=1200,900
    arr=v.render('showcase',w,h)
    def point(name):
        center=(v.d.xpos[m.body(name).id]-v.d.xpos[v.ch])@v.d.xmat[v.ch].reshape(3,3)
        dx,dy,z=(center-eye)@mat
        return tuple(np.rint([w/2,h/2]+np.array([dx,-dy])*h/(-2*z*np.tan(np.deg2rad(15)))).astype(int))
    return arr,{k:point(k) for k in ('left','right','front','front_fork')}

def save(folder,fig=True):
    folder=Path(folder)
    folder.mkdir(exist_ok=True,parents=True)
    with Vehicle() as v:
        stats,rows=bench(v)
        if fig:
            arr,points=closeup(v)
            draw(folder/'前轮动力与转向.png',stats,arr,points)
    (folder/'wheel_test.json').write_text(json.dumps(stats,ensure_ascii=False,indent=2),encoding='utf8')
    with (folder/'wheel_test.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader();writer.writerows(rows)
    print('测试        左后轮    右后轮    前轮轮缘     舵角     后轴位移    前轮驱动矩峰值')
    for r in stats['runs']:
        print('{case:4s}    {left_mps:6.3f}    {right_mps:6.3f}    {front_mps:6.3f}   {steer_deg:+7.2f}°  {rear_displacement_mm:7.2f} mm      {peak_front_motor_Nm:.4f} N·m'.format(**r))
    print('轮缘速度单位均为 m/s，最后一次采样在 400 ms。输出目录',folder)
    return stats

def draw(path,stats,arr,points):
    from PIL import Image,ImageDraw
    from panel import font
    ink='#0e342e';dark='#123a34';soft='#537169';lime='#b7f791'
    green='#08654d';blue='#135795';orange='#a74a17';white='#ffffff'
    im=Image.new('RGB',(1540,1260),'#f3f7f4')
    d=ImageDraw.Draw(im)
    def txt(x,y,s,z=24,c=ink,b=False,anchor='lm'):
        d.text((x,y),s,font=font(z,b),fill=c,anchor=anchor)
    d.rectangle([0,0,1540,118],fill=ink)
    txt(42,58,'谁在推车，谁在转向？',48,white,True)
    txt(1496,61,'曲径通幽    /    双后驱三轮车    ·    MuJoCo',26,lime,True,'rm')
    im.paste(Image.fromarray(arr).resize((800,600),Image.Resampling.LANCZOS),(38,150))
    def label(key,caption,x,y,color,shift=(0,0),w=163):
        px,py=points[key];px=int(38+px*2/3)+shift[0];py=int(150+py*2/3)+shift[1]
        edge=x+w//2
        d.line((px,py,edge,y),fill=white,width=8)
        d.line((px,py,edge,y),fill=color,width=4)
        d.ellipse((px-8,py-8,px+8,py+8),fill=color,outline=white,width=3)
        d.rounded_rectangle((x,y-24,x+w,y+24),radius=9,fill=color)
        txt(edge,y,caption,22,white,True,'mm')
    label('left','左后轮驱动',614,263,green,(12,-21))
    label('right','右后轮驱动',72,582,green,(-10,5))
    label('front_fork','前叉转向',657,435,orange,(7,-35),150)
    label('front','前轮随动',667,668,blue,(4,9),140)
    txt(884,183,'01    两台后电机提供牵引',30,green,True)
    txt(884,234,'电机带动后轮。地面给后轮向前的摩擦力，')
    txt(884,272,'车架随之向前，前叉也带着前轮轴一起走。')
    txt(884,350,'02    一个舵机控制方向',30,orange,True)
    txt(884,401,'舵机绕竖轴摆前叉，决定轮子朝哪边走。')
    txt(884,439,'只打方向时，后轮的速度目标仍可以为零。')
    txt(884,517,'03    前轮靠接地滚动',30,blue,True)
    txt(884,568,'轮轴被带向前，接触处的摩擦力使轮子转动。')
    txt(884,606,'前轮横轴上没有驱动电机。')
    r=stats['runs'][1]
    d.rounded_rectangle((879,654,1498,750),radius=13,fill=dark)
    txt(907,702,'直行时前轮',24,white)
    txt(1086,700,f"{r['front_rpm']:.0f} rpm",34,lime,True)
    txt(1456,701,'驱动矩 0 N·m',26,white,True,'rm')
    txt(40,813,'从同一处静止起步，观察 0.40 秒时的读数',31,ink,True)
    txt(1496,813,'三个轮子都用轮缘速度比较，单位 m/s',23,soft,False,'rm')
    xs=(130,328,518,699,887,1110,1380)
    def row(y,fields,bg,sz=24,b=False):
        d.rectangle((39,y-28,1501,y+27),fill=bg)
        for j,(x,value) in enumerate(zip(xs,fields)):
            color=(white if b else green if j in (1,2) else blue if j in (3,6) else ink)
            txt(x,y,value,sz,color,b or j==0,'mm')
    row(880,('工况','左后轮','右后轮','前轮','前叉角','后轴位移 / mm','前轮驱动矩 / N·m'),dark,22,True)
    for k,r in enumerate(stats['runs']):
        yaw=r['steer_deg']
        row(938+57*k,(r['case'],*(f'{r[n]:.3f}' for n in ('left_mps','right_mps','front_mps')),
                     f'{yaw:+.2f}°' if abs(yaw)>.005 else '0.00°',f"{r['rear_displacement_mm']:.2f}",
                     f"{r['peak_front_motor_Nm']:.0f}"),white if k%2==0 else '#e7efea')
    txt(42,1172,'后轴速度目标为 0 或 0.60 m/s。前叉角向左为正。位移取起终点的直线距离。驱动矩取全部 200 个物理步的绝对峰值。',21,soft)
    txt(42,1212,'转向方案依据第 22 届分组答疑 11 月第 37 问、12 月第 37 和 43 问。也可选被动万向轮。这些测量只对应图中的仿真车。',21,soft)
    im.save(path)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description='检查前轮随动、舵角和两后轮驱动')
    parser.add_argument('--out',type=Path,default=HERE/'runs'/'wheel_test')
    parser.add_argument('--no-image',action='store_true')
    args=parser.parse_args()
    save(args.out,not args.no_image)

