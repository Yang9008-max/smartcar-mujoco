"""Slow motion of the measured oblique-gap return. All samples are from the recorded 100 Hz run.
The rotated overhead drawing is a diagnostic view, never passed to the C driver.
"""
from pathlib import Path
from dataclasses import replace
import math,json,csv,argparse
import numpy as np
from PIL import Image,ImageDraw
import cv2
import imageio_ffmpeg
from track import Track,config_for
from panel import font
from gap_figure import D,W,G,M,P,L
from measure import write_json
HERE=Path(__file__).resolve().parent
WIDTH,HEIGHT=1536,912
BLUE='#15385b';LIME='#aef58b';GOLD='#ffc755';TEAL='#25e3a2'
def label(im,pos,text,size,color=D,bold=False,anchor='lm'):
    ImageDraw.Draw(im).text(pos,text,font=font(size,bold),fill=color,anchor=anchor)
def point(x,y):
    return round(356-262*x),round(179+262*y)
def track_view(q):
    tile=Image.new('RGB',(880,595),BLUE)
    p=ImageDraw.Draw(tile)
    for x in range(94,879,131):p.line((x,0,x,595),'#194163',1)
    for y in range(48,594,131):p.line((0,y,879,y),'#194163',1)
    # Apply a square cut at both portals, instead of leaving a round line cap.
    mask=np.zeros((595,880),np.uint8)
    pts=np.array([point(*p) for p in q.pvc],np.int32)
    cv2.polylines(mask,[pts],False,255,round(q.width*262),cv2.LINE_AA)
    for o,d in [((0,0),(-1,0)),((q.exit_x,q.exit_y),q.exit_forward)]:
        o=np.array(o);d=np.array(d)*.36;n=np.array([-d[1],d[0]])*.85
        cv2.fillConvexPoly(mask,np.array([point(*p) for p in (o-n,o+n,o+n+d,o-n+d)],np.int32),0)
    tile.paste('#f2f6f6',(0,0,*tile.size),Image.fromarray(mask))
    p.line((*point(0,-q.width/2),*point(0,q.width/2)),GOLD,4)
    a,b=q.exit_forward
    mid=np.array([q.exit_x,q.exit_y]);n=np.array([-b,a])*q.width/2
    p.line((*point(*(mid+n)),*point(*(mid-n))),GOLD,4)
    for origin,vec in [((0,0),(-1,0)),(mid,(a,b))]:
        v=np.array(vec);o=np.array(origin)
        for i in range(-12,32,2):
            p.line((*point(*(o+.025*i*v)),*point(*(o+.025*(i+1)*v))),'#7999b4',2)
    label(tile,(20,141),'←  1 号入口',23,BLUE,True)
    label(tile,(20,363),'2 号出口  →',23,BLUE,True)
    label(tile,(24,34),'俯视复盘   /   1 号口方向朝左',20,W,True)
    label(tile,(855,34),'黄色空心点为车载推算位置',19,GOLD,True,'rm')
    p.line((36,273,167,273),W,3);p.line((36,268,36,278),W,2);p.line((167,268,167,278),W,2)
    label(tile,(101,293),'0.5 m',16,W,False,'mm')
    label(tile,(854,568),'绿线来自仿真后轴轨迹，只用于核对',18,W,False,'rm')
    return tile
def paint_car(tile,row):
    p=ImageDraw.Draw(tile)
    yaw=math.radians(row['true_yaw_deg'])
    rear=np.array(point(row['true_x_m'],row['true_y_m']))
    f=262*np.array([-math.cos(yaw),math.sin(yaw)])
    l=262*np.array([math.sin(yaw),math.cos(yaw)])
    front=rear+.164*f
    def rect(origin,w,h,angle,colour):
        u=w*(math.cos(angle)*f+math.sin(angle)*l)*.5
        v=h*(-math.sin(angle)*f+math.cos(angle)*l)*.5
        p.polygon([tuple(np.round(x).astype(int)) for x in (origin-u-v,origin-u+v,origin+u+v,origin+u-v)],colour,outline='#183535')
    rect(rear+.066*f,.192,.137,0,'#1aa67a')
    for side in (-1,1):rect(rear+side*.081*l,.065,.024,0,'#0c1824')
    rect(front,.069,.026,row['steer_rad'],'#081722')
    p.polygon([tuple(x) for x in (rear+.146*f,rear+.045*f+.039*l,rear+.045*f-.039*l)],LIME)
    p.ellipse((*tuple(rear-4),*tuple(rear+4)),W,outline=BLUE,width=1)
    wx,wy=point(row['estimated_x_from_entry_m'],row['odom_y_m'])
    for r,col,k in [(12,'#684a00',5),(12,GOLD,3)]:
        p.ellipse((wx-r,wy-r,wx+r,wy+r),outline=col,width=k)
def read_log(folder):
    with (folder/'gap_trace.csv').open(encoding='utf-8-sig') as f:
        rows=[{k:float(v) if k!='mode' else v for k,v in r.items()} for r in csv.DictReader(f)]
    transitions=json.loads((folder/'gap_events.json').read_text('utf8'))
    events=transitions['events']
    a,b,c=events[:3]
    if not (a['mode']=='OUTSIDE' and b['dock'] and c['mode']=='TRACK_ROAD'):raise ValueError('need adjacent, oblique trial')
    if len(rows)!=transitions['compared_frames']:raise ValueError('replay length')
    return rows,a,b,c
def movie(folder,preview=False):
    cfg=json.loads((folder/'summary.json').read_text('utf8'))['run']
    q=Track(replace(config_for(cfg['layout']),exit_deg=cfg['exit_deg'],exit_dx=cfg['exit_dx']))
    if q.sign!=1 or cfg['exit_deg']!=-15 or cfg['exit_dx']!=-.45:raise ValueError('use the 15 degree exercise')
    rows,a,b,c=read_log(folder)
    first=a['index']-38;last=c['index']+44
    start_arc=next(k for k in range(a['index'],b['index']) if rows[k]['steer_rad']>.08)
    cp=folder/'camera'
    cams=json.loads((cp/'frames.json').read_text('utf8'))['rows']
    scene=track_view(q)
    base=Image.new('RGB',(WIDTH,HEIGHT),P);p=ImageDraw.Draw(base)
    p.rectangle((0,0,WIDTH,116),D)
    label(base,(35,30),'曲径通幽   /   断口夹角 15°   ·   纵向错位 45 cm   ·   MuJoCo 自建练习场',20,LIME,True)
    label(base,(1498,34),'0.25 倍慢放    /    灰度相机 100 Hz',20,W,True,'rm')
    p.rounded_rectangle((928,138,1508,733),16,W)
    p.rounded_rectangle((28,750,1508,891),16,W)
    label(base,(947,166),'车载灰度原帧   /   188 × 120',19,D,True)
    headings=['观察白路末端','确认出口和方向','沿圆弧转弯','拟合入口白路','恢复循迹']
    breakpoints=[first,a['index'],start_arc,b['index'],c['index']]
    messages=[
        '前方白路消失只是候选。检查多列的暗区，再比较连续四帧算出的断口位置。',
        '把 1 号入口当作目标，结合本圈推算的位置和航向，决定直行多远、往哪边转。',
        '蓝布上没有连续白路。后轮编码器提供里程，Z 轴陀螺提供方向，车追踪规划的圆弧。',
        '入口白路重新进入视野。用多行边界拟合方向和横向偏移，再修正推算位置。',
        '近场白路和车身朝向都已合适，交还普通循迹。看到白色的第一帧不会立即切回。']
    frames=last-first+1
    positions=[point(r['true_x_m'],r['true_y_m']) for r in rows[first:last+1]]
    def render(j,tile):
        r=rows[j];f=cams[j];im=base.copy();p=ImageDraw.Draw(im)
        assert r['frame_id']==f[0] and abs(r['t_s']-.01*j)<.0001
        stage=max(i for i,s in enumerate(breakpoints) if j>=s)
        label(im,(32,78),f'0{stage+1}    '+headings[stage],34,W,True)
        label(im,(1497,79),'第 1 圈    /    %.2f s'%r['t_s'],29,W,True,'rm')
        view=scene.copy();d=ImageDraw.Draw(view)
        pts=positions[:j-first+1]
        if len(pts)>=2:
            d.line(pts,'#11634f',9,joint='curve');d.line(pts,TEAL,5,joint='curve')
        paint_car(view,r)
        im.paste(view,(28,138))
        x,y=j%8*188,j%64//8*120
        gray=tile.crop((x,y,x+188,y+120))
        im.paste(gray.resize((564,360),Image.Resampling.NEAREST),(936,190))
        label(im,(1489,166),f'帧 {f[0]}   延迟 {f[1]:.0f} ms',18,M,False,'rm')
        channels=(('左轮 m/s',r['left_mps'],2),('右轮 m/s',r['right_mps'],2),('Z 轴 °/s',math.degrees(r['corrected_z_rad_s']),1),
                  ('车身 m/s',r['true_v_mps'],2),('前轮指令 °',math.degrees(r['steer_rad']),1),('舵机 μs',r['servo_us'],0))
        for i,(title,num,precision) in enumerate(channels):
            x=958+i%3*187;y=575+i//3*79
            label(im,(x,y),title,18,M)
            label(im,(x,y+34),f'{num:.{precision}f}',25,D,True)
        desc=(f"出口确认  {int(r['votes'])}  /  4" if stage==0 else
              f"规划半径  {a['radius_m']*100:.1f} cm" if stage<3 else
              '视觉接入' if stage==3 else '回到 1 号入口')
        label(im,(49,783),desc,23,G,True)
        label(im,(1483,783),'传感器与指令均取自同一拍，车身速度与俯视图为复盘真值。',18,M,False,'rm')
        label(im,(48,826),messages[stage],24,D,True)
        p.rounded_rectangle((51,864,1483,874),5,L)
        t=round(1432*(j-first)/(last-first));p.rounded_rectangle((51,864,51+max(t,9),874),5,G)
        for k in breakpoints:
            cx=51+round(1432*(k-first)/(last-first));p.ellipse((cx-7,862,cx+7,876),D if j>=k else M)
        return im
    if preview:
        return [render(j,Image.open(cp/f'{j//64:04d}.png')) for j in (first+20,a['index'],(start_arc+b['index'])//2,b['index'],c['index'])]
    path=folder/'断口慢放.mp4'
    enc=imageio_ffmpeg.write_frames(str(path),(WIDTH,HEIGHT),fps=25,codec='libx264',quality=8,
           macro_block_size=16,output_params=['-movflags','+faststart','-threads','2'])
    enc.send(None);tile=None
    try:
        for j in range(first,last+1):
            if tile is None or j%64==0:
                with Image.open(cp/f'{j//64:04d}.png') as z:tile=z.copy()
            frame=render(j,tile);enc.send(np.ascontiguousarray(frame))
            if j==(start_arc+b['index'])//2:frame.save(folder/'斜口回程.png')
    finally:enc.close()
    reader=cv2.VideoCapture(str(path));n=0
    while True:
        ok,image=reader.read()
        if not ok:break
        assert image.shape==(HEIGHT,WIDTH,3)
        n+=1
    fps=reader.get(cv2.CAP_PROP_FPS);reader.release()
    assert n==frames and fps==25
    info=dict(frames=frames,fps=fps,from_s=rows[first]['t_s'],to_s=rows[last]['t_s'],
        rate=.25,stages=[dict(stage=h,sim_s=rows[j]['t_s'],video_s=(j-first)/fps) for h,j in zip(headings,breakpoints)])
    write_json(folder/'slow_motion.json',info);print(info)
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path,nargs='?',default=HERE/'reports/transfer/slant_native')
    movie(p.parse_args().folder)

