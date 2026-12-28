"""Render the actual MJCF models. Route graphics are applied to exported copies only."""
from pathlib import Path
import csv, json, math
import cv2,numpy as np
from PIL import Image, ImageDraw
import mujoco as mj
from engine import Vehicle,HERE
from panel import font
from track import LAYOUTS
ROOT=HERE/'reports'
MEDIA=ROOT/'media'
def jpg(image,name):
    if not isinstance(image,Image.Image):image=Image.fromarray(image)
    image.save(MEDIA/name,quality=94,subsampling=0)
def board(name,rows,postfix=''):
    with Vehicle(name) as car:
        w,h=1440,1080
        frame=car.render('map',w,h)
        idx=car.m.camera('map').id
        focal=h*.5/math.tan(math.radians(car.m.cam_fovy[idx])*.5)
        x0,y0,z0=car.d.cam_xpos[idx]
        def project(x,y):
            f=focal/(z0-car.t.on_height(x,y))
            return (round(w*.5+(x-x0)*f),round(h*.5-(y-y0)*f))
        if not postfix:jpg(frame,name+'.jpg')
        pts=np.array([project(float(r['x_m']),float(r['y_m'])) for r in rows if r['lap']=='0'],np.int32)
        # Measured wheel centre trajectory for the first lap. No artificial
        # branches are drawn into the renderer or controller input.
        drawn=frame.copy()
        def ink(p,color,width):cv2.polylines(drawn,[p],False,color,width,cv2.LINE_AA)
        if name=='detour':
            a,b=np.array(project(car.t.exit_x,car.t.exit_y)),np.array(project(0.,0.))
            for i in range(0,42,2):
                q=np.rint([a+(b-a)*k/42 for k in (i,i+1)]).astype('int32')
                ink(q,(90,26,16),7);ink(q,(255,122,62),4)
        ink(pts,(8,82,75),8);ink(pts,(105,242,170),4)
        distance=0
        for k in range(3,len(pts)-3):
            distance+=np.linalg.norm(pts[k]-pts[k-1])
            if distance<222:continue
            delta=pts[k+3]-pts[k-3];l=np.linalg.norm(delta)
            if l<3:continue
            tangent=delta/l;normal=np.array((-tangent[1],tangent[0]))
            arrow=[pts[k]+tangent*13,pts[k]-tangent*9+normal*9,pts[k]-tangent*9-normal*9]
            poly=np.rint(arrow).astype('int32')
            cv2.fillConvexPoly(drawn,poly,(4,81,66),cv2.LINE_AA)
            cv2.fillConvexPoly(drawn,np.rint(pts[k]+(poly-pts[k])*.64).astype('int32'),(193,255,121),cv2.LINE_AA)
            distance=0
        for x,y in ((car.t.exit_x,car.t.exit_y),(0,0)):
            cv2.circle(drawn,project(x,y),13,(8,45,40),-1,cv2.LINE_AA)
            cv2.circle(drawn,project(x,y),9,(255,199,62),-1,cv2.LINE_AA)
        jpg(drawn,name+postfix+'_path.jpg')
def model():
    with Vehicle() as v:
        v.reset(start='bend')
        # Presentation light and camera only. The onboard, saved RGB and scoring are unchanged.
        v.m.light_castshadow[0]=1
        v.m.light_dir[0]=[-.5,.6,-1.]
        v.m.vis.headlight.ambient[:]=.58;v.m.vis.headlight.diffuse[:]=.09
        v.m.light_diffuse[0]=[.40]*3;v.m.light_diffuse[1]=[.03]*3
        v.m.vis.map.shadowclip=.30
        v.m.light_pos[0]=[*v.xy,0.]-v.m.light_dir[0]
        eye=np.array([.37,-.50,.45])
        f=np.array([.07,0,.127])-eye;f/=np.linalg.norm(f)
        x=np.cross(f,[0,0,1]);x/=np.linalg.norm(x);y=np.cross(x,f)
        a=v.m.camera('showcase');a.pos[:]=eye
        mj.mju_mat2Quat(a.quat,np.stack((x,y,-f),axis=1).ravel());v.refresh()
        jpg(v.render('showcase',1440,1080),'car.jpg')
    for key,frame in [('map_30',98),('pilot_30',64),('pilot_detour',414),('entry',6)]:
        cap=cv2.VideoCapture(str(ROOT/key/'drive.mp4'))
        if not cap.isOpened():raise RuntimeError('Video not decodable')
        cap.set(cv2.CAP_PROP_POS_FRAMES,frame)
        ok,bgr=cap.read();cap.release()
        if not ok:raise RuntimeError('Video seek failed')
        jpg(cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB),'movie_'+key+'.jpg')
def poster():
    """A static alternative for viewers which block HTML."""
    bg='#eff4f0';ink='#102f2a';sub='#44645a';mint='#b2f59f'
    image=Image.new('RGB',(1800,1344),bg)
    d=ImageDraw.Draw(image)
    def txt(x,y,body,size,col=ink,bold=False,anchor='lm'):
        d.text((x,y),body,font=font(size,bold),fill=col,anchor=anchor)
    def paste(file,xy,size):
        im=Image.open(file).convert('RGB').resize(size,Image.Resampling.LANCZOS)
        image.paste(im,xy)
    d.rectangle((0,0,1800,133),fill=ink)
    txt(50,50,'曲径通幽   /   三轮车与全元素练习场',44,'white',True)
    txt(51,100,'MuJoCo   ·   车载相机 188 × 120   ·   物理步长 2 ms   ·   摄像头与 C 程序 30 Hz',24,'#cae4da')
    txt(1750,65,'第 22 届    /    视觉与循迹',27,mint,True,'rm')
    paste(MEDIA/'standard_path.jpg',(48,172),(1000,750))
    paste(MEDIA/'car.jpg',(1082,172),(668,501))
    txt(1085,716,'后轮驱动，前轮由舵机转向并自由滚动',29,ink,True)
    txt(1085,756,'可选方案  ·  也允许被动万向轮，见 12 月第 37、43 问',22,sub)
    txt(1085,800,'轴距 164 mm　两胎净距 141 mm　整车 0.938 kg',24,sub)
    txt(1085,844,'相机高 290 mm　俯角 29°　垂直视场 61°',24,sub)
    txt(1085,892,'可读 RGB、灰度、后轮编码器、IMU、舵角',25,ink,True)
    txt(48,960,'绿色为 pilot.c 的第一圈轨迹，黄点是两个断口。车载相机看不到这些标记。',24,sub)
    for i,(stem,title) in enumerate([('04_bricks','01　连续红砖'),('08_cross','02　十字直行'),('09_eight','03　八字环岛'),('12_gap','04　断路回转')]):
        x=48+432*i
        raw=Image.open(ROOT/'shadow_30'/'frames'/(stem+'.png')).resize((408,260),Image.Resampling.NEAREST)
        image.paste(raw,(x,996))
        txt(x+204,1294,title,24,ink,True,'mm')
    jpg(image,'场地与三轮车.jpg')
def main():
    MEDIA.mkdir(parents=True,exist_ok=True)
    for layout in LAYOUTS:
        source='pilot_30' if layout=='standard' else 'pilot_'+layout
        with (ROOT/source/'telemetry.csv').open(encoding='utf-8-sig') as f:board(layout,list(csv.DictReader(f)))
    for source,postfix in [('entry',''),('entry_original','_skip')]:
        with (ROOT/source/'telemetry.csv').open(encoding='utf-8-sig') as f:board('ring_entry',list(csv.DictReader(f)),postfix)
    model();poster()
    print(MEDIA)
if __name__=='__main__':main()

