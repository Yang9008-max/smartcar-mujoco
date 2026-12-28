"""Draw the first short return using measured images, C states and post-run truth."""
import math
import numpy as np
from PIL import Image,ImageDraw
from panel import font
from measure import write_json
D='#10372f';G='#0d8064';W='#ffffff';P='#edf4ef';A='#c65b23';B='#425db2';M='#526d65';L='#dbe6e1'
def make(folder,rows,events,images):
    ev=events[:4]
    assert [r['mode'] for r in ev]==['EXIT_LINE','TURN_BACK','REACQUIRE','TRACK_ROAD']
    first,start,back,lock=[q['index'] for q in ev]
    step=lock-first+1;part=rows[first:lock+1]
    times=[r['t_s'] for r in part]
    mid=(start+back)//2
    im=Image.new('RGB',(1600,1242),P);d=ImageDraw.Draw(im)
    def text(x,y,s,n=20,c=D,b=False,a='lm'):
        d.text((x,y),str(s),font=font(n,b),fill=c,anchor=a)
    def box(x,y,w,h,c=W,r=15):
        d.rounded_rectangle((x,y,x+w,y+h),r,c)
    def line(c,points,w=2):d.line(points,fill=c,width=w,joint='curve')
    def dot(x,y,t,c=D,r=13):
        d.ellipse((x-r,y-r,x+r,y+r),c,outline=W,width=2);text(x,y-1,t,15,W,True,'mm')
    def key(x,y,s,c):
        line(c,[(x,y),(x+29,y)],4);text(x+38,y,s,17,M)
    def s(i):return f"{rows[i]['t_s']:.2f} s"
    def mm(i):return (rows[i]['odom_y_m']-rows[i]['true_y_m'])*1000
    def heading(q):return abs(q['error_deg'])
    d.rectangle((0,0,1600,128),D)
    text(41,31,'曲径通幽    /    标准练习场    /    第一圈短断路',19,'#baf69b',True)
    text(38,83,'白线消失以后，车怎么找回入口？',39,W,True)
    text(1550,40,'2S 参考板   ·   100 Hz 灰度相机   ·   500 Hz 轮速环',18,'#c8e4d5',False,'rm')
    text(1550,83,s(first)+'   →   '+s(lock)+'    /    控制器状态复算',23,W,True,'rm')
    box(32,149,705,613);box(756,149,812,613)
    text(59,188,'01    后轴中点轨迹',25,D,True)
    key(358,188,'航位推算',A);key(514,188,'仿真真值',G)
    text(59,230,'以入口断面中点为原点，横纵轴单位均为 m',18,M)
    ox=405;oy=632;scale=307
    def world(x,y):return (int(ox+scale*x),int(oy-scale*y))
    d.rectangle((57,264,712,730),'#f5f8f9')
    for yy in (0,.83):
        d.rectangle((*world(0,yy+.235),704,world(0,yy-.235)[1]),'#e0ece9')
        line('#729e97',[world(0,yy+.235),world(0,yy-.235)],3)
        for i in range(0,90,6):line('#a6beb7',[world(i/100,yy),world((i+3)/100,yy)],2)
    for yy in (0,.4,.83):
        x,y=world(-1.045,yy)
        text(x,y,('%g'%yy),16,M,False)
    for xx in (-.8,-.4,0,.4,.8):
        x,y=world(xx,-.276)
        text(x,y,('%g'%xx),16,M,False,'mm')
    text(691,333,'出口  ←',19,D,True,'rm');text(689,673,'入口  →',19,D,True,'rm')
    for field1,field2,color in [('true_x_m','true_y_m',G),('estimated_x_from_entry_m','odom_y_m',A)]:
        a=[world(q[field1],q[field2]) for q in part]
        line(color,a[:-1],4);line(color,a[-2:],2)
    for i,t in [(first,1),(start,2),(mid,3),(lock,4)]:
        q=rows[i];dot(*world(q['true_x_m'],q['true_y_m']),t)
    text(465,489,'相机估计断口中心距',17,M,False,'mm')
    text(465,527,f"{ev[0]['spacing_m']*1000:.1f} mm",31,D,True,'mm')
    text(465,563,f"掉头半径 {ev[0]['radius_m']*1000:.1f} mm",18,M,False,'mm')
    text(785,188,'02    离开白路后的反馈',25,D,True)
    text(1532,188,'C 控制周期 10 ms',18,M,False,'rm')
    t0=times[0];t1=times[-1]
    def xcoord(t):return int(852+654*(t-t0)/(t1-t0))
    def chart(y,h,low,high,graphs,ticks,prec):
        def py(v):return int(y+h*(1-(v-low)/(high-low)))
        for a in ticks:
            line(L,[(852,py(a)),(1506,py(a))],1)
            text(837,py(a),f'{a:.{prec}f}',16,M,False,'rm')
        for q in [rows[first],rows[start],rows[mid],rows[lock]]:
            x=xcoord(q['t_s']);line('#d2dbd7',[(x,y),(x,y+h)],1)
        for data,color in graphs:
            line(color,[(xcoord(t),py(v)) for t,v in zip(times,data)],3)
    text(793,240,'轮速  m/s',18,D,True);key(1050,240,'左后轮',B);key(1216,240,'右后轮',G)
    chart(270,123,1,2.15,[([r[k+'_mps'] for r in part],c) for k,c in [('left',B),('right',G)]],[1,1.5,2],1)
    text(793,438,'航向变化  °',18,D,True);key(1050,438,'陀螺积分与纠偏',A);key(1295,438,'仿真真值',G)
    def delta(k):
        u=np.unwrap(np.radians([r[k] for r in part]));return np.degrees(u-u[0])
    chart(467,121,-10,194,[(delta('true_yaw_deg'),G),(delta('estimated_heading_deg'),A)],[0,90,180],0)
    for index,num in zip([first,start,mid,lock],[1,2,3,4]):
        x=xcoord(rows[index]['t_s']);dot(x,614,num);text(x,648,s(index),16,M,False,'mm')
    box(782,678,759,64,'#edf6ed',10)
    text(803,709,f'入口校正前后，横向估计误差从 {abs(mm(lock-1)):.1f} mm 降至 {abs(mm(lock)):.1f} mm。',21,D,True)
    titles=['白路尽头通过多帧确认','到达提前转向点','无连续白带，按航向转弯','重获双边，校正位置']
    for j,i in enumerate((first,start,mid,lock)):
        x=32+j*389;box(x,780,370,350)
        dot(x+30,814,j+1);text(x+54,814,titles[j],18,D,True)
        q=rows[i];img=Image.fromarray(images[i]).resize((338,216),Image.Resampling.NEAREST)
        im.paste(img,(x+16,845))
        text(x+16,1084,s(i)+'   ·   帧 '+str(q['frame_id']),17,D,True)
        text(x+16,1110,f"陀螺 Z {q['gyro_z']:+.2f} rad/s    舵机 {q['servo_us']} μs",16,M)
    text(40,1166,'读图提示   橙线末端的跳变是入口视觉修正，车身没有瞬移。绿色真值只在仿真结束后参与对照。',19,D,True)
    text(40,1204,f"共复算 {len(rows):,} 帧，逐帧检查标志位、舵机脉宽和双轮目标。短断路段最大绝对航向误差 {max(map(heading,part)):.2f}°。示意底色只标识相邻直道。",18,M)
    im.save(folder/'断路复盘.png')
    write_json(folder/'gap_metrics.json',dict(first_sec=t0,relocked_sec=t1,samples=step,before_mm=mm(lock-1),after_mm=mm(lock),max_heading_error_deg=max(map(heading,part)),indices=[first,start,mid,lock]))

