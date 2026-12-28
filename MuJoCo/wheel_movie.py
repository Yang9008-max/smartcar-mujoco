"""Render the four W tests at one tenth speed, using the original MJCF motion."""
from pathlib import Path
import argparse
import imageio_ffmpeg
from PIL import Image,ImageDraw
from wheel_test import HERE,CASES,bench,closeup,Vehicle,Drive,mj,np
from panel import font

W,H=1440,896
INK='#0d342e';MINT='#b1f397';PALE='#eff5f0';SOFT='#4e6b64';WHITE='#ffffff'
TITLES=('前叉转过去，轮胎几乎没有滚动','两后轮推车，前轮被带着向前滚','向左转，右后轮走得更快','向右转，左后轮走得更快')
def cameras(v):
    closeup(v)
    # Two presentation cameras only. The model-mounted input camera stays unchanged.
    cam=v.m.camera('chase');eye=np.array([.240,-.215,.069])
    look=np.array([.164,0,.008])-eye;look/=np.linalg.norm(look)
    x=np.cross(look,[0,0,1]);x/=np.linalg.norm(x);y=np.cross(x,look)
    cam.pos[:]=eye;cam.fovy[0]=29.
    mj.mju_mat2Quat(cam.quat,np.stack((x,y,-look),axis=1).ravel());v.refresh()

def frame(v,case,r):
    im=Image.new('RGB',(W,H),PALE)
    d=ImageDraw.Draw(im)
    def t(x,y,s,z=25,c=INK,b=False,an='lm'):
        d.text((x,y),s,font=font(z,b),fill=c,anchor=an)
    d.rectangle((0,0,W,122),fill=INK)
    t(36,38,'曲径通幽   /   驱动与转向    ·    MuJoCo    ·    0.1 倍慢放',21,MINT,True)
    t(35,85,TITLES[case],35,WHITE,True)
    for j,(name,_,_) in enumerate(CASES):
        x=843+j*145
        if case==j:d.rounded_rectangle((x,39,x+128,86),radius=13,fill=MINT)
        t(x+64,62,f'0{j+1}  {name}',21,INK if case==j else WHITE,True,'mm')
    im.paste(Image.fromarray(v.render('showcase',816,612)),(32,151))
    im.paste(Image.fromarray(v.render('chase',534,356)),(874,151))
    d.rounded_rectangle((48,166,246,207),fill=INK,radius=8)
    t(147,187,'车架与两后轮',21,WHITE,True,'mm')
    d.rounded_rectangle((889,166,1067,207),fill=INK,radius=8)
    t(978,187,'前叉与轮轴',21,WHITE,True,'mm')
    t(882,545,'当前轮缘速度',23,SOFT,True)
    t(1404,545,'m/s',22,SOFT,False,'rm')
    for j,(title,key) in enumerate((('左后轮','left_mps'),('右后轮','right_mps'),('前轮','front_mps'))):
        value=r[key]
        if abs(value)<.0005:value=0
        y=587+43*j;c='#136849' if j<2 else '#1c598c'
        t(882,y,title,23,c,True)
        d.rounded_rectangle((984,y-7,1278,y+8),radius=7,fill='#d3dfd8')
        length=min(294,max(0,int(round(value/.72*294))))
        if length>2:d.rounded_rectangle((984,y-7,984+length,y+8),radius=min(7,length//2),fill=c)
        t(1403,y,f'{value:.3f}',25,c,True,'rm')
    d.rectangle((874,710,1408,763),fill=INK)
    a=r['steer_deg'];a=0 if abs(a)<.005 else a
    t(896,737,f'舵角 {a:+.2f}°',23,WHITE,True)
    t(1387,737,'前轮驱动矩 0 N·m',23,MINT,True,'rm')
    t(34,810,'看前轮上的浅绿色轮辐，轮辐绕横轴转动时，舵机仍只控制前叉朝向。',24,INK,True)
    t(1405,810,'后轴位移  %.2f mm   /   %.0f ms'%(r['rear_displacement_mm'],r['t_ms']),22,INK,True,'rm')
    d.rounded_rectangle((32,853,1408,865),radius=6,fill='#d4e4db')
    x=32+round(1376*r['t_ms']/400)
    d.rounded_rectangle((32,853,x,865),radius=6,fill='#137453')
    return np.asarray(im)

def movie(path):
    path=Path(path);path.parent.mkdir(exist_ok=True,parents=True)
    video=imageio_ffmpeg.write_frames(str(path),(W,H),fps=25,codec='libx264',quality=8,
             macro_block_size=16,output_params=['-movflags','+faststart','-threads','3'])
    video.send(None)
    try:
        with Vehicle() as v:
            stats,rows=bench(v);cameras(v)
            for k,(name,_,_) in enumerate(CASES):
                v.reset(start='straight')
                for i,r in enumerate(rows[k*200:(k+1)*200],1):
                    v.advance(Drive(r['requested_mps'],r['requested_rad']),1)
                    if abs(v.d.sensor('front_rate').data[0]-r['front_rad_s'])>1e-9 or v.d.joint('front_spin').qfrc_actuator[0]!=0:
                        raise RuntimeError('展示与实测数据不一致')
                    if i%2==0:video.send(np.ascontiguousarray(frame(v,k,r)))
                print(name,'100 帧',flush=True)
    finally:video.close()

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--out',type=Path,default=HERE/'runs/wheel_test/前轮随动慢放.mp4')
    movie(parser.parse_args().out)

