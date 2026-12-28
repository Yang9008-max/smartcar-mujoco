"""Read selected camera tiles from the 2S reference run and check every labelled measurement."""
import json,csv,math
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
from gap_figure import D,G,W,P,A,B,M,L
from panel import font

def draw(folder):
    c=folder/'camera'
    a=json.loads((c/'frames.json').read_text('utf8'))['rows']
    def still(i):
        b=Image.open(c/f'{i//64:04d}.png');x=i%8*188;y=i%64//8*120
        return np.array(b.crop((x,y,x+188,y+120)))
    with (folder/'gap_trace.csv').open(encoding='utf-8-sig') as file:
        r=list(csv.DictReader(file))
    im=Image.new('RGB',(1560,1190),P);d=ImageDraw.Draw(im)
    def text(x,y,t,n=21,c=D,b=False,anchor='lm'):
        d.text((x,y),t,font=font(n,b),fill=c,anchor=anchor)
    def ln(points,c,n=3):d.line(points,c,width=n,joint='curve')
    def circ(x,y,c,s=6):d.ellipse((x-s,y-s,x+s,y+s),fill=c,outline=D,width=2)
    def box(x,y,w,h,c=W):d.rounded_rectangle((x,y,x+w,y+h),15,c)
    def mini(x,y,t,n=17):
        box(x-10,y-18,int(d.textlength(t,font=font(n)))+22,36,D);text(x,y,t,n,W)
    fg='#aff785';yellow='#ffe068';red='#ff7c61'
    d.rectangle((0,0,1560,130),D)
    text(42,34,'短断路    /    相机到底量了什么',20,fg,True)
    text(40,85,'两次看白路，算出一个掉头动作',39,W,True)
    text(1515,66,'同一辆车   ·   188 × 120 灰度原图   ·   第一圈',20,'#d2e9df',False,'rm')
    def begin(i,top,num,caption):
        box(30,top,1500,325)
        text(52,top+33,num+'    '+caption,24,D,True)
        text(705,top+33,f"{float(r[i]['t_s']):.2f} s   /   帧 {a[i][0]}",18,M,False,'rm')
        return still(i),a[i][3]
    def item(top,label,first,second,third,equal):
        x=750
        text(x,top+35,label,24,G,True)
        for k,t in enumerate([first,second,third]):text(x,top+92+49*k,t,21)
        box(x-5,top+228,743,70,'#eaf5ef');text(x+11,top+263,equal,23,G,True)
    f=60/math.tan(math.radians(30.5));p=math.radians(29)
    def scale(y):return .28955/(f*math.sin(p)+(y-59.5)*math.cos(p))
    def forward(y):return .092+(f*math.cos(p)-(y-59.5)*math.sin(p))*scale(y)
    # Fixed labels checked against the exported camera rather than a generated diagram.
    i=108;h=150;g,th=begin(i,h,'01','出库时横着扫')
    row=30
    edge=np.flatnonzero(np.diff(np.r_[False,g[row]>th,False]))
    assert list(edge)==[9,48,76,115]
    half=[(edge[j]+edge[j+1]-1)*.5 for j in (0,2)]
    assert a[i][0]==107 and half==[28,95]
    x=53;y=h+67
    im.paste(Image.fromarray(g[10:60,:132]).resize((660,250),Image.Resampling.NEAREST),(x,y))
    px=lambda v:x+int((v+.5)*5)
    ys=y+102
    for j in (0,2):ln([(px(edge[j]),ys),(px(edge[j+1]-1),ys)],fg,6)
    ln([(px(28),ys),(px(95),ys)],yellow,2)
    for k,v in enumerate(half):
        xx=px(v);ln([(xx,ys-30),(xx,ys+32)],yellow,3);circ(xx,ys,yellow)
        mini(xx-52,ys-47,['旁路  x=28','本路  x=95'][k])
    mini(px(61)-40,ys+51,'差 67 像素')
    mini(x+16,y+223,'原图第 30 行，局部放大',16)
    item(h,'量左右间距，确定转弯半径','第 30 行的两段白路分别占第 9～47、76～114 列。',
         '两段中心在第 28、95 列。按这一行的标定换算，',
         f'67 像素 × {scale(30)*1000:.2f} mm/像素 ≈ {67*scale(30)*100:.2f} cm。',
         '多行、多帧合并后间距 82.74 cm，半径取 41.37 cm。')
    h=491;i=2707;g,th=begin(i,h,'02','回程时竖着扫')
    x=54;y=h+65
    im.paste(Image.fromarray(g[31:98,6:182]).resize((660,251),Image.Resampling.NEAREST),(x,y))
    for j in range(70,119,8):
        v=np.flatnonzero(g[:115,j]<=th)[-1];assert v==48 and np.count_nonzero(g[v-15:v+1,j]<=th)>=15
        xx=x+int((j-6+.5)*3.75);yy=y+int((v-31+.5)*251/67)
        ln([(xx,y+226),(xx,yy+4)],G,4);ln([(xx-6,yy+19),(xx,yy+9),(xx+6,yy+19)],G,3)
        circ(xx,yy,yellow)
    mini(x+193,y+27,'7 个交界点都落在第 48 行')
    mini(x+16,y+222,'从图底向上',16)
    assert abs(forward(48)-float(r[i]['end_m']))<1.e-5 and int(float(r[i]['votes']))==4
    item(h,'量前方剩余距离，确定何时打舵','7 列从下向上找白路尽头，检查边界上方是否连续变暗。',
         '至少 6 列有效，高度差不超过 4 行，再做跨帧确认。',
         '本帧第 48 行对应后轴前方 78.9 cm。','再走约 105 cm 开始打舵，已计入舵机提前量。')
    h=832;i=2827;g,th=begin(i,h,'03','没有白路时看陀螺和编码器')
    x=54;y=h+67
    im.paste(Image.fromarray(g).resize((391,250),Image.Resampling.NEAREST),(x,y))
    mini(x+19,y+219,'灰度图中没有连续白带')
    v=r[i];s0=r[2774];arc=float(v['path_m'])-float(v['turn_at_m'])
    pred=math.degrees(arc/float(v['radius_m']))
    real=math.degrees(float(v['yaw_rad'])-float(s0['yaw_rad']))
    assert 93<pred<94 and 93<real<94
    text(478,y+32,'左后轮',19,M);text(478,y+77,f"{float(v['left_mps']):.3f} m/s",27,B,True)
    text(478,y+147,'右后轮',19,M);text(478,y+193,f"{float(v['right_mps']):.3f} m/s",27,G,True)
    item(h,'比较应转角和已转角，调整前轮',
         f'从半圆起点算，编码器累计弧长约 {arc*100:.2f} cm。',
         f'弧长除以半径，得到应转角 {pred:.2f}°。',
         f'陀螺积分得到已转角 {real:.2f}°，还差约 {pred-real:.2f}°。',
         f'基础轮角 21.62°，这次发出 {math.degrees(float(v["steer_rad"])):.2f}° 的左转指令。')
    text(780,1174,'坐标从 0 开始。画面为本次仿真原图的放大或裁剪，标线仅用于解释。',16,M,False,'mm')
    im.save(folder/'断口怎么量.png')
if __name__=='__main__':draw(Path('reports/transfer/pcb_native'))

