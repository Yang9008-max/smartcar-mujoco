"""生成可由 MuJoCo 直接加载的 MJCF 和配套纹理，不使用场外路线作为相机标记。"""
from pathlib import Path
from math import sin, cos, pi, radians, atan2, hypot
import xml.etree.ElementTree as ET
import json, argparse, os
import numpy as np
from PIL import Image
import cv2
from track import HERE, Track, Config, config_for, SCENES

def fmt(x):
    if isinstance(x,str):return x
    if isinstance(x,(list,tuple,np.ndarray)):return " ".join(fmt(v) for v in x)
    if isinstance(x,(int,np.integer)):return str(x)
    return f'{float(x):.9g}'
def add(where,tag,**attrs):
    return ET.SubElement(where,tag,{k:fmt(v) for k,v in attrs.items() if v is not None})

def road_texture(t,dst):
    # 2.5 mm/px。先画蓝布，再画整幅 PVC 并集，交叉区没有穿过内部的黑色边界。
    x0,x1,y0,y1=t.bounds
    scale=400;w=round((x1-x0)*scale);h=round((y1-y0)*scale)
    def xy(p):
        a=np.asarray(p)
        return np.rint((a-[x0,y1])*[scale,-scale]).astype(np.int32)
    mask=np.zeros((h,w),np.uint8)
    cv2.polylines(mask,[xy(t.pvc)],False,255,int(round(t.width*scale)),cv2.LINE_AA)
    def trim(portions):
        for xx,yy,side in [(0.,0.,-1),(t.exit_x,t.exit_y,t.exit_sign)]:
            if t.cfg.exit_deg and yy==t.exit_y:
                a,b=t.exit_forward
                q=np.array([xx,yy])
                normal=np.array([-b,a])*(.04+t.width/2.)
                fwd=np.array([a,b])*.34
                cv2.fillConvexPoly(portions,xy([q-normal,q+normal,q+normal+fwd,q-normal+fwd]),0)
                continue
            low,high=sorted([xy((xx,yy-t.width/2-.04))[1],xy((xx,yy+t.width/2+.04))[1]])
            left,right=sorted([xy((xx,yy))[0],xy((xx+.34*side,yy))[0]])
            portions[low:high,left:right]=0
    trim(mask)
    img=np.empty((h,w,3),np.uint8)
    img[:]=[26,66,131]
    # 在外部起跑位贴四段低对比度蓝色角标。车库到入口之间没有引导线。
    for dx in (-1,1):
        for dy in (-1,1):
            corner=np.array(t.garage)+[.074+.193*dx,.170*dy]
            for delta in [(-.066*dx,0.),(0.,-.063*dy)]:
                cv2.line(img,xy(corner),xy(corner+delta),(44,111,176),5,cv2.LINE_AA)
    if t.cfg.borders:
        k=round(t.cfg.edge_width*scale)
        border=cv2.dilate(mask,cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(2*k+1,2*k+1)))
        trim(border)
        img[border>128]=[17,19,22]
    inside=mask>128
    img[inside]=[230,230,222]
    # 胶带沿行驶方向长 100 mm、横向宽 25 mm，间隔 25 mm，居中排列。
    for i in range(-4,5):
        a=xy((t.stripe_x-.05,i*.050+.0125))
        img[a[1]:a[1]+10,a[0]:a[0]+40]=[15,17,20]
    # 场地仅有低幅度面料纹理和照度变化，不标出真实中心线、赛点或通行方向。
    rng=np.random.default_rng(t.cfg.seed)
    light=cv2.resize(rng.standard_normal((7,9)).astype('float32'),(w,h),interpolation=cv2.INTER_CUBIC)
    for y in range(0,h,150):
        band=img[y:y+150]
        noise=rng.standard_normal(band.shape[:2]).astype('float32')
        fabric=np.where(inside[y:y+150],1.15,2.4)
        change=(light[y:y+150]*2.2+noise*fabric).astype(np.int16)
        band[:]=np.clip(band.astype(np.int16)+change[:,:,None],0,255)
    Image.fromarray(img).save(dst,compress_level=2)

def build(t,folder,force=False,gate_mm=None):
    c=t.cfg
    folder=Path(folder);folder.mkdir(parents=True,exist_ok=True)
    xml=folder/'track.xml';meta=folder/'track.json';png=folder/'surface.png'
    ver=11
    spec=t.manifest();spec['builder']=ver
    if gate_mm is not None:
        if gate_mm not in (270,360,500) or not t.cfg.gate:
            raise ValueError('标准尺寸门需要启用入口门架，并选择 270、360 或 500 mm')
        spec['entry_gate']=dict(clear_mm=gate_mm,depth_mm=160,section_mm=[24,14],mount_contact=True,
                                sill_mm=3,base_height_mm=30,site_m=[0.,0.])
    if (not force and xml.exists() and png.exists() and meta.exists() and
        meta.read_text('utf8')==json.dumps(spec,ensure_ascii=False,indent=2)):return xml
    road_texture(t,png)
    m=ET.Element('mujoco',model='QJTY22 PVC circuit')
    add(m,'compiler',angle='radian',autolimits='true',inertiafromgeom='auto',balanceinertia='true')
    add(m,'option',timestep=.002,integrator='implicitfast',gravity=[0,0,-9.81],cone='elliptic',impratio=6,iterations=35,tolerance=1e-8)
    x0,x1,y0,y1=t.bounds;cx=(x0+x1)/2;cy=(y0+y1)/2
    add(m,'statistic',center=[cx,cy,.12],extent=max(10.1,x1-x0),meansize=.065)
    v=add(m,'visual')
    add(v,'global',offwidth=1600,offheight=1200,azimuth=90,elevation=-70)
    add(v,'quality',offsamples=2,shadowsize=2048,numslices=36,numstacks=16)
    add(v,'map',znear=.0009,zfar=7,shadowscale=1)
    add(v,'headlight',ambient=[.44*c.light]*3,diffuse=[.04]*3,specular=[0,0,0],active=1)
    a=add(m,'asset');world=add(m,'worldbody')
    add(a,'texture',type='2d',name='printed_pvc',file=png.name)
    add(a,'material',name='carpet',texture='printed_pvc',texuniform='false',texrepeat=[1,1],specular=.01,shininess=.03)
    palette={'white':(.905,.905,.875),'black':(.04,.053,.068),'pvc_edge':(.064,.072,.080),
      'brick':(.68,.185,.108),'cap':(.77,.241,.155),'cone':(.04,.24,.65),'cone_base':(.025,.145,.48),
      'steel':(.56,.63,.65),'graphite':(.092,.119,.134),'pcb':(.033,.235,.196),'copper':(.82,.49,.134),
      'lime':(.70,.92,.218),'rubber':(.09,.095,.105),'motor':(.185,.223,.24),'sticker':(.84,.875,.80),
      'glass':(.023,.081,.125),'door':(.12,.14,.16),'amber':(.98,.51,.08),'room':(.113,.142,.167)}
    for k,color in palette.items():
        shiny=k in ('steel','copper','glass','motor')
        add(a,'material',name=k,rgba=[*color,1],specular=.45 if shiny else .012,shininess=.55 if shiny else .02)
    add(world,'light',name='softbox',type='directional',pos=[3.0,1.0,6.5],dir=[.19,.08,-1],
        diffuse=[.48*c.light]*3,specular=[.16]*3,castshadow='false')
    add(world,'light',name='fill',type='directional',pos=[4.,5.,6.],dir=[-.4,-.34,-.88],diffuse=[.10*c.light]*3,specular=[0]*3,castshadow='false')
    # 接触位掩码把世界、车身和视觉附件分开。显示附件质量为零，车身惯量单独给出。
    def geom(parent,name,shape,pos,size,mat,phys=0,**kw):
        typ,aff={0:(0,0),1:(1,2),2:(2,1)}[phys]
        arg=dict(name=name,type=shape,pos=pos,size=size,material=mat,contype=typ,conaffinity=aff,
                 density=0,group=0,condim=4 if phys else 3)
        if phys:arg.update(friction=[1.05,.001,.0001],solref=[.006,1],solimp=[.95,.99,.001])
        arg.update(kw)
        return add(parent,'geom',**arg)
    geom(world,'arena','box',[cx,cy,-.035],[(x1-x0)/2,(y1-y0)/2,.035],'carpet',1)
    geom(world,'safety_mat','box',[cx,cy,-.11],[10,10,.06],'room',1)
    # 圆弧过渡的坡体。碰撞采用同截面采样的高度场，渲染用窄片，不让凸包填平坡脚。
    pr=t.profile;r0=pr[0,0];r1=pr[-1,0];hi=pr[:,1].max()
    zs=np.interp(np.linspace(r0,r1,305),pr[:,0],pr[:,1])/hi
    add(a,'hfield',name='ramp_solid',nrow=5,ncol=len(zs),size=[(r1-r0)/2,t.width/2,hi,.008],
        elevation=np.tile(zs,5))
    geom(world,'incline','hfield',[(r0+r1)/2,0,.0002],None,None,1,hfield='ramp_solid',rgba=[0,0,0,0],group=3)
    # 精简共线点。每块薄板上表面与高度场对齐，侧板补齐可见的垂直立面。
    angles=np.arctan2(np.diff(pr[:,1]),np.diff(pr[:,0]))
    keep=np.r_[True,np.abs(np.diff(angles))>1e-5,True];s=pr[keep]
    for i,((x,z),(xx,zz)) in enumerate(zip(s[:-1],s[1:])):
        theta=atan2(zz-z,xx-x);length=hypot(xx-x,zz-z)
        xmid=(x+xx)*.5;zmid=(z+zz)*.5
        off=.001
        geom(world,'ramp_surface_'+str(i),'box',[xmid+sin(theta)*off,0,zmid-cos(theta)*off+.00055],
           [length/2+.00006,t.width/2,off],'white',euler=[0,-theta,0])
        if c.borders:
            for side in (-1,1):
                geom(world,f'ramp_edge_{side}_{i}','box',[xmid+sin(theta)*off,side*(t.width+c.edge_width)/2,zmid-cos(theta)*off+.00056],
                   [length/2+.00006,c.edge_width/2,off],'pvc_edge',euler=[0,-theta,0])
    def prism_mesh(name,xs,top,half):
        # 不显示底部和碰撞，几何顶点按世界尺寸创建。
        pts=[]
        for x,z in zip(xs,top):
            pts.extend(((x,-half,-.004),(x,half,-.004),(x,half,max(.00005,z)),(x,-half,max(.00005,z))))
        faces=[]
        for j in range(len(xs)-1):
            for k in range(4):
                u=j*4+k;q=j*4+(k+1)%4
                faces.extend(((u,q,q+4),(u,q+4,u+4)))
        k=len(pts)-4
        faces.extend(((0,2,1),(0,3,2),(k,k+1,k+2),(k,k+2,k+3)))
        add(a,'mesh',name=name,vertex=np.array(pts).ravel(),face=np.array(faces).ravel(),inertia='shell')
    prism_mesh('ramp_sides',s[:,0],s[:,1]-.001,t.width/2-.0001)
    geom(world,'ramp_wall','mesh',[0,0,0],None,'white',mesh='ramp_sides')
    for i,(x,y) in enumerate(t.bricks):
        geom(world,'brick_'+str(i+1),'box',[x,y,.0265],[.120,.0575,.0265],'brick',1)
        # 顶面只调明暗，不改变碰撞尺寸。
        geom(world,'brick_top_'+str(i+1),'box',[x,y,.05302],[.117,.055,.00004],'cap')
    pts=[]
    for r,z in [(.049,.010),(.008,.164)]:
        pts.extend((r*cos(i*pi/18),r*sin(i*pi/18),z) for i in range(36))
    add(a,'mesh',name='blue_pylon',vertex=np.array(pts).ravel())
    for i,(x,y,*_) in enumerate(t.cones):
        geom(world,f'cone_{i+1}','mesh',[x,y,0],None,'cone',1,mesh='blue_pylon')
        geom(world,f'cone_foot_{i+1}','cylinder',[x,y,.006],[.055,.006],'cone_base',1)
        geom(world,f'cone_tip_{i+1}','sphere',[x,y,.164],[.008],'cone')
    for x,y in t.gates:
        if gate_mm is not None:
            # Electromagnetic gate specification, section 3.1. The race does
            # not specify one compulsory size. Foot shape and sill profile are
            # local training choices. Dimensions use the free inner opening.
            edge=.001*gate_mm
            for j in (-1,1):
                geom(world,f'gate_post_{j}','box',[x,y+j*(edge/2+.007),edge/2],[.012,.007,edge/2],'white',1)
                geom(world,f'gate_base_{j}','box',[x,y+j*(edge/2+.017),.015],[.080,.017,.015],'cone',1)
                geom(world,f'gate_cap_{j}','box',[x,y+j*(edge/2+.007),edge+.007],[.013,.007,.008],'cone')
            geom(world,'gate_bar','box',[x,y,edge+.007],[.012,edge/2+.014,.007],'white',1)
            # 160 mm front to back, a shallow ramp, maximum 3 mm (limit 4).
            profile=np.minimum(1.,(1.-np.abs(np.linspace(-1.,1.,81)))*2.)
            add(a,'hfield',name='entry_lip',nrow=5,ncol=81,
                size=[.08,edge/2,.003,.001],elevation=np.tile(profile,5))
            geom(world,'entry_sill','hfield',[x,y,0],None,'cone',1,hfield='entry_lip')
            continue
        # 教学门架。仅对启用门的练习开放，常开信标另由接口给出相对方向。
        for j in (-1,1):
            geom(world,f'gate_post_{j}','cylinder',[x,y+j*.36,.315],[.013,.315],'door',1)
            geom(world,f'gate_base_{j}','box',[x,y+j*.36,.009],[.08,.045,.009],'door',1)
        geom(world,'gate_bar','box',[x,y,.63],[.012,.374,.015],'door',1)
    add(world,'camera',name='map',pos=[cx,cy,max((y1-y0)*1.425,(x1-x0)*1.074)],xyaxes=[1,0,0,0,1,0],fovy=40.8)
    add(world,'camera',name='arena_view',pos=[cx-1.1,cy-6.65,9.0],xyaxes=[.986,-.163,0,.13,.79,.61],fovy=49)
    # 后轴中点是车体参考点。车头 +X，左方 +Y，上方 +Z。
    car=add(world,'body',name='chassis',pos=[t.garage[0],t.garage[1],.033])
    add(car,'freejoint',name='pose')
    add(car,'inertial',pos=[.055,0,.032],mass=.75,diaginertia=[.0035,.0041,.0046])
    # Terminate the lower plate at x=130 mm. The fork's rotating tire can
    # reach back to 164-hypot(29,9)=133.64 mm, so no plate crosses the tire.
    geom(car,'lower_deck','box',[.0475,0,.001],[.0825,.054,.004],'graphite',2)
    geom(car,'servo_case','box',[.108,0,.020],[.020,.021,.016],'motor',2)
    # The raised support is fixed to the deck. Its bearing holds the yaw
    # spindle above the fork crown. The position actuator abstracts the linkage.
    for side in (-1,1):
        geom(car,None,'box',[.117,.024*side,.025],[.011,.003,.020],'graphite')
    geom(car,'fork_bridge','box',[.142,0,.047],[.035,.027,.002],'graphite',2)
    geom(car,'yaw_bearing','cylinder',[.164,0,.045],[.009,.003],'steel')
    geom(car,'bearing_cap','cylinder',[.164,0,.050],[.006,.001],'lime')
    geom(car,'cell','box',[.036,0,.019],[.040,.042,.013],'black',2)
    geom(car,'cell_wrap','box',[.038,0,.0324],[.012,.042,.0012],'lime')
    for y in (-.038,.038):
        geom(car,None,'cylinder',[.027,y,.037],[.0026,.015],'copper')
    geom(car,'control_board','box',[.025,0,.054],[.048,.046,.002],'pcb')
    geom(car,'mcu','box',[.024,0,.058],[.014,.014,.002],'black')
    for k in range(6):
        geom(car,None,'box',[.049,-.030+k*.011,.059],[.004,.002,.003],'steel')
    for i in (-1,1):
        geom(car,None,'box',[.016,i*.041,.058],[.029,.002,.003],'black')
        for j in range(7):
            geom(car,None,'box',[-.008+.008*j,i*.041,.062],[.001,.001,.002],'copper')
        geom(car,None,'cylinder',[0,i*.036,.002],[.014,.019],'motor',euler=[pi/2,0,0])
        geom(car,None,'box',[.060,i*.051,.004],[.070,.003,.003],'lime')
        geom(car,None,'cylinder',[0,i*.062,.0],[.003,.010],'steel',euler=[pi/2,0,0])
    # 评价相机使用动态 body 绑定，畸变、采样延时与亮度扰动由传感器层提供。
    cam_z=c.height-.0315
    ang=radians(c.pitch)
    # Align the visible lens and the camera's ideal optical axis at any pitch.
    def optic(back):
        return [.092-back*cos(ang),0,cam_z+back*sin(ang)]
    bx,_,bz=optic(.027)
    # A low crossbar can hit the uprights even when the entire camera lies
    # above it. Include every camera support and the lens in clearance trials.
    test_mount=2 if gate_mm is not None else 0
    for j in (-1,1):
        mount=[bx-.011*sin(ang),.010*j,bz-.011*cos(ang)]
        geom(car,f'stay_{j}','cylinder',None,[.0031],'graphite',test_mount,fromto=[.075,.021*j,.008,*mount])
        geom(car,None,'cylinder',None,[.0022],'steel',test_mount,fromto=[-.018,.037*j,.007,*mount])
    geom(car,'cam_pcb','box',[bx,0,bz],[.005,.021,.016],'pcb',2,euler=[0,ang,0])
    geom(car,'barrel','cylinder',optic(.012),[.012,.010],'black',test_mount,euler=[0,pi/2+ang,0])
    geom(car,'lens','cylinder',optic(.0015),[.009,.001],'glass',test_mount,euler=[0,pi/2+ang,0])
    add(car,'camera',name='onboard',pos=[.092,0,cam_z],
        xyaxes=[0,-1,0,sin(ang),0,cos(ang)],fovy=c.fovy)
    add(car,'camera',name='chase',mode='fixed',pos=[-.73,0,.58],xyaxes=[0,-1,0,.52,0,.854],fovy=51)
    add(car,'camera',name='showcase',mode='fixed',pos=[.42,-.52,.34],xyaxes=[.815,.578,0,-.213,.302,.93],fovy=35)
    add(car,'site',name='imu_site',type='sphere',pos=[.025,0,.060],size=[.002],rgba=[0,0,0,0])
    if c.fan_n>0:
        geom(car,'duct_cover','cylinder',[.102,0,.066],[.033,.009],'graphite',2)
        for j in range(-2,3):
            geom(car,None,'box',[.102,.008*j,.076],[.025,.0012,.001],'steel')
    def wheel(parent,key,pos,driven):
        r=.0315 if driven else .029
        wid=.021 if driven else .018
        b=add(parent,'body',name=key,pos=pos)
        mass=.056 if driven else .036
        add(b,'inertial',pos=[0,0,0],mass=mass,diaginertia=[mass*(3*r*r+wid*wid)/12,mass*r*r*.5,mass*(3*r*r+wid*wid)/12])
        add(b,'joint',name=key+'_spin',type='hinge',axis=[0,1,0],damping=.00014 if driven else .00002,armature=.000013 if driven else .000002)
        geom(b,key+'_tire','cylinder',[0,0,0],[r,wid/2],'rubber',2,euler=[pi/2,0,0],priority=2,
             friction=[1.28,.0006,.00006],solref=[.010,1.],solimp=[.48,.92,.0015],condim=4)
        for side in (-1,1):
            geom(b,None,'cylinder',[0,side*(wid/2+.00015),0],[.021,.00042],'graphite',euler=[pi/2,0,0])
            geom(b,None,'cylinder',[0,side*(wid/2+.00075),0],[.008,.0008],'steel',euler=[pi/2,0,0])
            for i in range(5):
                phi=i*2*pi/5
                geom(b,None,'box',[.013*cos(phi),side*(wid/2+.00078),.013*sin(phi)],
                     [.0063,.0005,.00145],'lime' if i==0 else 'steel',euler=[0,-phi,0])
    wheel(car,'left',[0,.081,0],True)
    wheel(car,'right',[0,-.081,0],True)
    fork=add(car,'body',name='front_fork',pos=[.164,0,.029])
    add(fork,'inertial',pos=[0,0,-.004],mass=.040,diaginertia=[.000021,.000022,.000020])
    add(fork,'joint',name='steer',type='hinge',axis=[0,0,1],range=[-.61,.61],damping=.022,armature=.00013)
    geom(fork,'crown','box',[0,0,.006],[.011,.019,.0035],'graphite')
    geom(fork,'steer_spindle','cylinder',[0,0,.0115],[.004,.003],'copper')
    geom(fork,'front_axle','cylinder',[0,0,-.0315],[.0025,.018],'steel',euler=[pi/2,0,0])
    for j in (-1,1):
        geom(fork,None,'box',[0,j*.015,-.012],[.005,.002,.018],'steel')
    wheel(fork,'front',[0,0,-.0315],False)
    act=add(m,'actuator')
    for key in ['left','right']:
        add(act,'velocity',name=key+'_motor',joint=key+'_spin',kv=.016,ctrlrange=[-100,100],forcerange=[-.108,.108])
    add(act,'position',name='steering_servo',joint='steer',kp=2.2,kv=.034,ctrlrange=[-.60,.60],forcerange=[-.35,.35])
    se=add(m,'sensor')
    add(se,'gyro',name='gyro',site='imu_site');add(se,'accelerometer',name='accel',site='imu_site')
    for key in ['left','right','front']:add(se,'jointvel',name=key+'_rate',joint=key+'_spin')
    add(se,'jointpos',name='steer_angle',joint='steer')
    ET.indent(m)
    ET.ElementTree(m).write(xml,encoding='utf-8',xml_declaration=False)
    meta.write_text(json.dumps(spec,ensure_ascii=False,indent=2),encoding='utf8')
    return xml

def load_model(file):
    """避免部分 Windows MuJoCo 版本对含中文的绝对路径打不开。"""
    import mujoco as mj
    xml=Path(file)
    return mj.MjModel.from_xml_string(xml.read_text('utf8'),assets={'surface.png':(xml.parent/'surface.png').read_bytes()})

if __name__=='__main__':
    import mujoco as mj
    parser=argparse.ArgumentParser()
    parser.add_argument('--layout',choices=(*SCENES,'all'),default='standard')
    args=parser.parse_args()
    for key in (SCENES if args.layout=='all' else [args.layout]):
        path=build(Track(config_for(key)),HERE/'scenes'/key,True)
        model=load_model(path)
        print(key,model.ngeom,'geoms',model.ncam,'cameras',path)

