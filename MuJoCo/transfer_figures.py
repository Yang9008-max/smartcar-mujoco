"""Static companion sheets for readers whose HTML preview disables scripting."""
from pathlib import Path
import json,csv,math
import numpy as np
from PIL import Image,ImageDraw
from gap_figure import D,G,W,P,A,B,M,L
from panel import font
from track import Track,config_for
from dataclasses import replace
from measure import write_json
ROOT=Path('reports/transfer')
def page(w,h,title,subtitle):
    im=Image.new('RGB',(w,h),P);d=ImageDraw.Draw(im)
    def text(x,y,t,n=21,c=D,b=False,anchor='lm'):
        d.text((x,y),str(t),font=font(n,b),fill=c,anchor=anchor)
    def box(x,y,w,h,c=W):d.rounded_rectangle((x,y,x+w,y+h),16,c)
    d.rectangle((0,0,w,129),D)
    text(42,34,'曲径通幽    /    MUJOCO    /    2S 参考电路',18,'#baf69b',True)
    text(40,84,title,36,W,True);text(w-41,84,subtitle,20,'#e0eee2',False,'rm')
    return im,d,text,box

def compare():
    base=ROOT/'angled_exits'
    data=json.loads((base/'results.json').read_text('utf8'))
    test={(a['method'],a['case']):a for a in data}
    im,d,text,box=page(1610,1170,'断口不对齐时，半圆还能用吗？','自建场地    /    同一车模、相机与电路')
    text(41,168,'蓝底为场外，白色为 PVC。绿色实线是启用新分支后的第一圈实跑轨迹，黄色虚线是只用原分支时的轨迹。',20,D,True)
    for j,(name,title) in enumerate([('control','对齐的平行口'),('offset','错开的平行口'),('slant','斜向且错开的断口')]):
        x=32+520*j;y=205;box(x,y,504,483)
        row=test['pose',name]
        a,dx=row['angle_deg'],row['offset_m']
        t=Track(replace(config_for(row['layout']),exit_deg=a,exit_dx=dx))
        text(x+17,y+30,str(j+1).zfill(2)+'   '+title,23,D,True)
        reach='端点前后对齐' if not dx else f'2 号口多伸出 {-dx*100:.0f} cm'
        text(x+17,y+67,f'夹角 {abs(a)}°     {reach}',19,M)
        tile=Image.new('RGB',(474,323),'#163c67');p=ImageDraw.Draw(tile)
        # 旋转 180°，对应规则示意图中 1 号口在上、2 号口在下的读法。
        def world(pt):return (int(161-132*pt[0]),int(80+132*pt[1]))
        import cv2
        mask=np.zeros((323,474),dtype=np.uint8)
        line=np.array([world(z) for z in t.pvc],np.int32)
        cv2.polylines(mask,[line],False,255,round(132*t.width),cv2.LINE_AA)
        for origin,direction in [((0.,0.),(-1.,0.)),((t.exit_x,t.exit_y),t.exit_forward)]:
            a,b=direction;v=np.array([a,b])*.34;n=np.array([-b,a])*.27;o=np.array(origin)
            cv2.fillConvexPoly(mask,np.array([world(u) for u in (o-n,o+n,o+n+v,o-n+v)],np.int32),0)
        tile.paste('#f7f9f4',(0,0,474,323),Image.fromarray(mask))
        p.text((9,60),'← 1 号入口',font=font(16,True),fill=D,anchor='lm')
        p.text((9,206),'2 号出口 →',font=font(16,True),fill=D,anchor='lm')
        for key,col in [('pose','#30d493'),('parallel','#ffd472')]:
            path=base/(key+'_'+name+'.csv')
            with path.open(encoding='utf-8-sig') as stream:
                r=[(float(a['x_m']),float(a['y_m'])) for a in csv.DictReader(stream) if 24<float(a['t_s'])<34]
            points=[world(z) for z in r if z[0]<1.1]
            if len(points)<5:raise ValueError(name)
            if key=='pose':
                p.line(points,'#073328',width=9,joint='curve');p.line(points,col,width=6,joint='curve')

                for k in range(6,len(points)-6,47):
                    u,v=points[k];q=math.atan2(points[k+5][1]-points[k-5][1],points[k+5][0]-points[k-5][0])
                    p.polygon([(u+10*math.cos(q),v+10*math.sin(q)),(u+9*math.cos(q+2.25),v+9*math.sin(q+2.25)),(u+9*math.cos(q-2.25),v+9*math.sin(q-2.25))],fill=col,outline='#064832')
            else:
                for k in range(0,len(points)-1,9):
                    p.line(points[k:k+4],fill='#755922',width=5);p.line(points[k:k+4],fill=col,width=3)
                if test[key,name]['end']!='FINISHED':
                    xx,yy=points[-1];p.ellipse((xx-6,yy-6,xx+6,yy+6),fill='#ffd472',outline='#755922',width=2)
        im.paste(tile,(x+15,y+95))
        text(x+18,y+449,'两圈 %.3f s   ·   均速 %.3f m/s'%(row['time_s'],row['mean_mps']),21,G,True)
    box(32,706,1544,389)
    titles=['场地','出口偏角','偏移 m','原分支','新增分支','第 1 圈 m/s','第 2 圈 m/s','失载 ms','综合检查']
    loc=[58,301,455,614,797,1000,1189,1366,1529]
    names=dict(control='对齐',offset='平行错位',slant='斜口',mirror='斜口镜像',shallow='短错位',opposite='反向倾斜',wide='大错位',black='黑边与门架')
    for j,(label,x) in enumerate(zip(titles,loc)):text(x,739,label,19,M,True,'lm' if not j else 'rm')
    for i,k in enumerate(names):
        r=test['pose',k];a=test['parallel',k]
        def status(z):return '完赛' if z['end']=='FINISHED' else '停住' if z['end']=='NO_PROGRESS' else '未完赛'
        def val(z):return '—' if z is None else '%.3f'%z
        v=[names[k],f"{r['angle_deg']:+}°",'%+.2f'%r['offset_m'],status(a),status(r),val(r['lap1_mps']),val(r['lap2_mps']),int(r['unloaded_wheel_ms']),'通过' if r['passed_all'] else '未通过']
        for j,(label,x) in enumerate(zip(v,loc)):
            y=780+i*39
            if not j:d.line([(58,y-20),(1540,y-20)],L,1)
            color=(G if label in ('完赛','通过') else A) if j in (3,4,8) else D
            text(x,y,label,19,color,j==8,'lm' if not j else 'rm')
    text(39,1131,'综合检查针对新增分支，要求两圈各 ≥ 2 m/s、无碰撞和罚时、无失载和持续滑移、停车偏差小于 5 cm、无电气与接口告警。',18,M)
    im.save(base/'断口对照.png')

def overview():
    folder=ROOT/'pcb_native'
    def read(name):return json.loads((folder/(name+'.json')).read_text('utf8'))
    m=read('instrument');s=read('electrical');a=s['metrics']
    im,d,text,box=page(1610,1115,'标准练习场   /   两圈数据','100 Hz 视觉    ·    500 Hz 轮速环    ·    已预跑距离')
    for j,(title,v,note) in enumerate([('计时段车身均速','%.4f m/s'%m['timed_speed']['mean_mps'],'峰值 %.3f m/s'%m['timed_speed']['max_mps']),
                    ('两圈计时','%.3f s'%m['timing']['elapsed_s'],'%.3f + %.3f s'%tuple(m['timing']['splits_s'])),
                    ('电池电流峰值','%.3f A'%a['battery_A']['max'],'2 ms 样本  ·  RMS %.3f A'%a['battery_A']['rms']),
                    ('母线最低电压','%.3f V'%a['bus_V']['min'],'相机端最低 %.3f V'%a['camera_V']['min'])]):
        x=32+j*389;box(x,151,376,154);text(x+18,179,title,20,M)
        text(x+18,226,v,35,G,True);text(x+18,275,note,18,M)
    def matrix(name):
        with np.load(folder/(name+'_log.npz')) as z:return dict(zip(z['columns'],z['data'].T))
    u=matrix('motor');u.update(matrix('board'))
    box(32,325,975,678);box(1025,325,553,678)
    t=u['t_s'];w=828
    def graph(y,label,keys,low,high):
        text(59,y,label,21,D,True)
        for j,((k,name),c) in enumerate(zip(keys,(G,A,B))):
            x=548+j*145;d.line([(x,y),(x+24,y)],c,4);text(x+30,y,name,17,M)
        def py(a):return int(y+142-108*(a-low)/(high-low))
        def px(q):return 129+round(q/t[-1]*w)
        for a in (low,(low+high)/2,high):
            d.line([(129,py(a)),(957,py(a))],L,1);text(115,py(a),'%g'%a,16,M,False,'rm')
        for q in m['timing']['stripe_s']:
            d.line([(px(q),y+34),(px(q),y+142)],'#a1bcaf',2)
        for (k,_),c in reversed(list(zip(keys,(G,A,B)))):
            v=u[k];pt=[]
            for arr in np.array_split(np.arange(len(t)),w):
                ii=arr[np.argmin(v[arr])];jj=arr[np.argmax(v[arr])]
                for n in sorted((ii,jj)):pt.append((px(t[n]),py(v[n])))
            d.line(pt,fill=c,width=2)
    graph(363,'纵向速度   m/s',[('body_mps','车身'),('ref_mps','目标')],0,4.6)
    graph(523,'陀螺 Z   rad/s',[('gyro_z','测量')],-4.2,4.2)
    graph(683,'电流   A',[('battery_A','电池'),('fan_A','风机')],0,9)
    graph(843,'供电   V',[('bus_V','母线'),('pack_V','电池端')],7.2,7.9)
    for tm in [0,10,20,30,40,50,57.4]:text(129+round(tm/t[-1]*w),989,f'{tm} s',15,M,False,'mm')
    text(1055,362,'两后轮与前轮接地',23,D,True)
    data=[('轮速环 P / I / D','0.33  /  2.5  /  0.0005'),('前轮驱动','无，舵机只负责转向'),('纵向滑移比绝对峰值','3.56%'),('前轮横滑超阈值','10、4、10 ms'),('持续滑移 / 轮胎失载','0 段  /  0 ms'),('三次过线','2.579 / 29.556 / 56.815 s'),('末次过线至停车','0.625 s  /  +5.75 mm'),
    ('电池净消耗','%.2f mAh  /  %.4f Wh'%(s['net_mah'],s['net_wh'])),('风机平均电流','%.3f A'%a['fan_A']['mean']),('铜箔平均损耗','%.3f W'%a['copper_W']['mean']),('板温 / LDO 估计峰值','%.1f  /  %.1f °C'%(a['board_C']['max'],a['ldo_C']['max'])),('电气阈值筛查','未触发')]
    for i,(k,v) in enumerate(data):
        y=416+i*48;d.line([(1055,y-24),(1548,y-24)],L,1)
        text(1055,y,k,18,M);text(1550,y,v,19,D,True,'rm')
    text(37,1043,'竖线为裁判过线时刻。均速只统计两圈，电气量覆盖启动和制动。持续滑移按同一轮同一方向连续超阈值 50 ms 计。',19,D,True)
    text(37,1084,'三轮车与 2S 参考板仿真。参数尚未实测，时间、温升和电流不可用作实物验收或选型依据。',18,M)
    im.save(folder/'两圈总览.png')
if __name__=='__main__':
    overview();compare()

