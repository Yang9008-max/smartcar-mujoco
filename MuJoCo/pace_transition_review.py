"""在固定的原始观测上，解释计时线与右环、坡尾与砖块的两次交接。"""
from pathlib import Path
import argparse,base64,csv,math
from PIL import Image
import numpy as np
import cv2
from gap_figure import D,G,W,A,B,M,L
from transfer_figures import page
from measure import write_csv,write_json
from pace_window import ROOT as WINDOW,signature
from pace_mass_suite import OUT
from pace_transition_driver import ROOT
from pace_transition_tests import test_key
from pace_suite import read

def rows(path):
    with path.open(encoding='utf-8-sig') as src:return list(csv.DictReader(src))

def first_change(a,b):
    found=[]
    for what in ('motor','board','power'):
        name=what+'_log.npz'
        with np.load(a/name) as aa,np.load(b/name) as bb:
            assert np.array_equal(aa['columns'],bb['columns'])
            count=min(len(aa['data']),len(bb['data']))
            x=aa['data'][:count];y=bb['data'][:count]
            not_equal=(x!=y) & ~(np.isnan(x)&np.isnan(y))
            i=int(np.flatnonzero(not_equal.any(axis=1))[0])
            found.append(dict(log=what,equal_samples=i,first_s=round(float(x[i,list(aa['columns']).index('t_s')]),4),
                              channels=aa['columns'][not_equal[i]].tolist()))
    return found

def test_row(name):
    state=read(ROOT/'results.json')
    assert state['test']==test_key()
    return next(r for r in state['rows'] if r['id']==name)

def ring():
    info=read(WINDOW/'results.json')
    assert info['build']==signature()
    pre,mid=info['rows'][:2]
    assert not pre['extend'] and mid['extend'] and pre['id']==mid['id']
    last=test_row(pre['id'])
    assert pre['args']==mid['args']==last['args']
    a,b=WINDOW/'before',WINDOW/'after'
    first=first_change(a,b)
    assert {r['first_s'] for r in first}=={25.88}
    before,after=[rows(d/'vision.csv') for d in (a,b)]
    assert before[:2586]==after[:2586]
    assert all(abs(float(r['gyro_z_rad_s']))>=.25 for r in before[2582:2585])
    pics=[];data=[]
    for j in range(2584,2588):
        i=j+1
        x=before[i];y=after[i]
        assert all(x[k]==y[k] for k in ('t_s','frame_id','gyro_z_rad_s','path_m','stripe_rows','visits','armed','line_m'))
        assert int(y['frame_id'])==j and round(float(y['t_s'])*100)==i
        assert float(y['fresh'])==1 and float(y['armed'])==0 and float(y['visits'])==2
        assert 0<=float(y['confirmed_m'])<.18 and float(y['line_m'])>.25 and abs(float(y['gyro_z_rad_s']))<.25
        assert float(x['right_n'])==1 and float(y['right_n'])==j-2583
        assert float(x['mode'])==1 and float(y['mode'])==1+(j==2587)
        fname=f'gray_{j}.png'
        ga,gb=[np.asarray(Image.open(d/fname)) for d in (a,b)]
        assert ga.shape==(120,188) and np.array_equal(ga,gb)
        # 仅作离线标注，控制器用的距离、票数和状态直接读取 C 的记录。
        _,bw=cv2.threshold(ga,0,255,cv2.THRESH_BINARY_INV+cv2.THRESH_OTSU)
        x0,y0,w,h,_area=max((r for r in cv2.connectedComponentsWithStats(bw)[2][1:]
                            if 100<r[0]<170 and 10<r[1]<49 and r[0]+r[2]<187),key=lambda r:r[-1])
        pics.append((ga,tuple(int(n) for n in (x0,y0,w,h))))
        data.append(dict(t_s=y['t_s'],frame_id=j,identical_pixels=int(ga.size),gyro_z_rad_s=float(y['gyro_z_rad_s']),
                         stripe_rows=int(float(y['stripe_rows'])),line_m=float(y['line_m']),
                         since_confirm_mm=round(float(y['confirmed_m'])*1000,2),candidate_x_m=float(y['right_x']),
                         old_votes=int(float(x['right_n'])),new_votes=int(float(y['right_n'])),
                         old_mode=int(float(x['mode'])),new_mode=int(float(y['mode'])),
                         old_request_mps=float(x['request_mps']),new_request_mps=float(y['request_mps'])))
    write_csv(WINDOW/'four_frames.csv',data)
    write_json(WINDOW/'compared.json',dict(before_after=first,frames=data,build=info['build'],full_build=test_key()))
    im,d,text,box=page(1700,1088,'同样的四帧图，为什么只认出一次环岛？','入口接环   /   第二次计时线   /   100 Hz')
    text(40,171,'前三帧偏航角速度的绝对值都超过 0.25 rad/s。到 25.85 秒终于能搜环，计时线也在这一帧确认。',23,D,True)
    text(40,210,'绿色框标出右侧暗区，横向黑白条纹是计时线。每幅图都逐像素对过，两次试验在这里看到的画面完全相同。',20,M)
    for i,(row,(gray,(x,y,w,h))) in enumerate(zip(data,pics)):
        left=29+414*i;cx=left+201;box(left,245,402,465)
        text(left+15,278,row['t_s']+' s',24,D,True)
        text(left+384,278,f"帧 {row['frame_id']}",17,M,False,'rm')
        im.paste(Image.fromarray(gray).resize((376,240),Image.Resampling.NEAREST),(left+13,306))
        d.rounded_rectangle((left+13+2*x-6,306+2*y-6,left+13+2*(x+w)+6,306+2*(y+h)+6),7,outline='#45ff9d',width=3)
        text(cx,574,f"右环候选在前方 {row['candidate_x_m']:.2f} m",19,M,False,'mm')
        for j,(s,n,c) in enumerate((('原先',row['old_votes'],A),('延长后',row['new_votes'],G))):
            ty=626+47*j
            text(left+24,ty,s,20,c,True)
            for k in range(4):
                dx=left+122+44*k
                d.rounded_rectangle((dx,ty-10,dx+34,ty+10),5,fill=c if k<n else L)
            text(left+374,ty,f'{n} / 4',21,c,True,'rm')
    box(29,731,798,317);box(845,731,826,317)
    text(55,772,'计时线确认后，继续检查已有候选',25,D,True)
    text(55,820,'原先立即关掉搜环分支，右环票数一直停在 1。',20,A)
    text(55,860,'现在仍要求新图、条纹、低角速度和同一个位置的连续证据。',20,M)
    text(55,900,'限于非终点，且里程增加不超过 18 cm、距线还大于 25 cm。',20,M)
    text(55,946,f"第 4 票到来时，里程仅增加 {data[-1]['since_confirm_mm']:.1f} mm。",22,G,True)
    text(55,996,'从第一票到第四票用时 30 ms，随后进入环岛接近状态。',20,D)
    text(874,772,'把漏环的罚时也计入成绩',25,D,True)
    for x,t in ((876,'同一场地'),(1151,'两圈用时'),(1320,'罚时'),(1431,'计罚后'),(1550,'零轮载')):
        text(x,821,t,18,M,True)
    for n,(label,r,c) in enumerate((('原版漏环',pre,A),('只延长搜环',mid,B),('再调整衔接',last,G))):
        secs=r['time_s'];pen=r['penalty_s']
        for x,s in ((876,label),(1151,f'{secs:.3f} s'),(1320,f'{pen:g} s'),(1431,f'{secs+pen:.3f} s'),(1550,f"{r['unloaded_wheel_ms']:g} ms")):
            text(x,862+45*n,s,20,c,True)
    text(876,1006,'零轮载按三轮累计，采样周期为 2 ms。',18,M)
    im.save(WINDOW/'四帧看漏环.png')
    print('ring',first[0]['first_s'],data[-1]['since_confirm_mm'],'mm',flush=True)

PROBE=r"""
void qj_read_edge_trial(float *out) {
 out[0]=explore.stage;out[1]=slope.nose;out[2]=obs.transverse;
 out[3]=obs.end_m;out[4]=obs.stripe;out[5]=explore.brick_votes;
 out[6]=explore.wall;out[7]=cal.corrected.gyro_z;out[8]=explore.wall_corr;
 out[9]=explore.road_width;out[10]=metres[87];out[11]=forward_x[87];
}
"""

def side_probe(folder,current):
    """把旧版保存的输入直接送给新版，只比到两者输出第一次分叉的那帧。"""
    import ctypes as C
    from board_port import NativePort,clean_input,test_cal
    from replay import clips
    from pace_transition_driver import compile_port
    cal=test_cal();cal.wheel_limit_mps=4.7
    port=NativePort(compile_port('balance',extra_source=PROBE),cal)
    get=port.dll.qj_read_edge_trial;get.argtypes=[C.POINTER(C.c_float)];get.restype=None
    fields='stage pitch_rad cross end_m stripe_rows votes hold_m gyro_z_rad_s correction_rad width_m scale_m forward_m'.split()
    out=(C.c_float*len(fields))()
    diag=[]
    for i,(_,g,_,inp,_) in enumerate(clips(folder/'replay.npz')):
        r=port.invoke(g,None,clean_input(inp));z=current[i]
        assert not r.fault and r.vision.flags==int(z['flags']) and r.target.servo_us==int(z['servo_us'])
        assert abs(r.request.steer_rad-float(z['request_rad']))<1e-5 and abs(r.request.speed_mps-float(z['request_mps']))<1e-5
        if i>=474:
            get(out)
            diag.append(dict(t_s=z['t_s'],frame_id=inp.frame_id,**dict(zip(fields,out))))
        if i==481:return diag,g.copy()
    raise ValueError('录像长度不足')

def bricks():
    p=OUT/'replay/compact';b=ROOT/'fresh_compact_balance_20'
    ref=read(p/'summary.json')
    assert read(p/'verified.json')['run_id']==b.name
    now=test_row(b.name);assert now['passed_all']==1
    assert any(e['event']=='CONTACT' and e['detail']=='brick_4' and e['time']==5.69 for e in ref['events'])
    a=rows(p/'telemetry.csv');z=rows(b/'log.csv')
    first=first_change(p,b)
    assert {r['first_s'] for r in first}=={4.81}
    assert next(i for i,(r,q) in enumerate(zip(a,z)) if r['request_rad']!=q['request_rad'])==481
    diag,gray=side_probe(p,z)
    assert [r['votes'] for r in diag[-2:]]==[1,2] and diag[-1]['stage']==2
    assert not int(a[481]['flags'])&(1<<30) and int(z[481]['flags'])&(1<<30)
    assert abs(float(a[486]['gyro_z']))>.44
    check=ROOT/'replay/bricks/replay.npz'
    same=None
    if check.is_file():
        from replay import clips
        from itertools import islice
        same=0
        for old,new in islice(zip(clips(p/'replay.npz'),clips(check)),482):
            assert np.array_equal(old[1],new[1]) and bytes(old[3])==bytes(new[3])
            same+=1
        assert same==482
    e=np.frombuffer(base64.b64decode(read(p/'camera/frames.json')['edges']),dtype='<i2').reshape((-1,3,120))
    row=87;lo,hi,twice=map(int,e[481,:,row]);visible=twice/2
    assert (lo,hi,twice)==(67,151,218)
    d=diag[-1];side=hi+.5-d['width_m']/(2*d['scale_m'])
    assert 93.3<side<93.5
    def val(v,i,k):return float(v[i][k])
    out=[]
    for i in range(475,570):
        r=dict(t_s=float(a[i]['t_s']))
        for x,name in ((a,'before'),(z,'transition')):
            assert r['t_s']==val(x,i,'t_s')
            for k in ('request_rad','gyro_z','speed_mps','lateral_mm','servo_us'):
                r[name+'_'+k]=val(x,i,k)
            r[name+'_side_active']=int(bool(int(x[i]['flags'])&(1<<30)))
        out.append(r)
    maxima=[max(abs(val(v,i,'lateral_mm')) for i in range(481,569)) for v in (a,z)]
    assert maxima[0]>45 and maxima[1]<3
    write_csv(ROOT/'edge_votes.csv',diag);write_csv(ROOT/'edge_compare.csv',out)
    write_json(ROOT/'edge_verified.json',dict(build=test_key(),first_change=first,closed_loop_inputs_compared=same,
        probe_from_old_inputs=482,column=visible,restored=side,abs_offset_mm=maxima,peak_interval_s=[4.81,5.68],
        failed_contact_s=5.69,corrected_time_s=now['time_s']))
    im,dr,text,box=page(1690,1240,'砖块挡住一边，车为什么会往另一边扭？','紧凑场 36110   /   第一圈   /   4.81 秒')
    text(38,168,'同一帧图，车身横向偏差只有 1.8 mm。左边的砖挡住了白路，把可见白带的中点推向右侧。',23,D,True)
    for i,(label,color,col,s1,s2) in enumerate((
          ('01    用可见白带的中点',A,visible,'左边界 67、右边界 151，平均为 109。','假中点比标定中心 94 向右偏了 15 个像素。'),
          ('02    用完整右边线恢复中心',G,side,'第 87 行每像素约 3.94 mm，半个路宽约 58 像素。',f'从右侧白路外沿左移，估计中线列约为 {side:.1f}。'))):
        left=30+613*i;box(left,205,595,532)
        text(left+18,239,label,23,color,True)
        x=left+15;y=276
        im.paste(Image.fromarray(gray).resize((564,360),Image.Resampling.NEAREST),(x,y))
        yy=y+3*row+1
        for j in range(14,357,11):dr.line((x+283,y+j,x+283,y+j+5),'#71b1ff',width=2)
        dr.line((x+1+3*(lo if not i else col),yy,x+1+3*hi,yy),fill=color,width=4)
        for point in ((lo,hi) if not i else (hi,)):
            xx=x+1+point*3
            dr.ellipse((xx-5,yy-5,xx+5,yy+5),fill=W,outline=D,width=2)
        xx=x+1+col*3
        dr.ellipse((xx-9,yy-9,xx+9,yy+9),fill=color,outline=W,width=3)
        dr.line((xx,yy-9,xx,yy-45),fill=color,width=3)
        dr.rounded_rectangle((xx-39,yy-75,xx+39,yy-43),8,fill=color)
        text(xx,yy-60,f'{col:g}' if i==0 else f'{col:.1f}',18,W,True,'mm')
        text(left+17,670,s1,19,D);text(left+17,707,s2,19,color,True)
    box(1256,205,403,532)
    text(1278,239,'这 10 毫秒发生了什么',23,D,True)
    text(1278,297,'4.80 秒    单侧遮挡第 1 票',20,G,True)
    text(1278,336,'下坡接近平地，车身俯仰约 −0.7°。',18,M)
    text(1278,396,'4.81 秒    连续两帧确认',20,G,True)
    text(1278,436,'旧版还在下坡状态，继续往右打舵。',18,M)
    text(1278,470,'新版开始回正，并保留转角变化限幅。',18,M)
    text(1278,529,'当帧转角指令',19,D,True)
    for j,(v,c) in enumerate(((a,A),(z,G))):
        x=1279+j*180
        text(x,580,f"{val(v,481,'request_rad'):+.3f} rad",23,c,True)
        text(x,622,f"舵机 {int(v[481]['servo_us'])} μs",17,M)
    text(1278,675,'蓝色虚线为标定中心列。',17,B)
    text(1278,706,'示意只画一行，实际控制综合多行。',17,M)
    box(30,759,1629,434)
    text(55,797,'同一段时间内，车身怎样偏离道路中心',24,D,True)
    text(1138,797,'原控制',20,A,True);text(1282,797,'路段衔接版',20,G,True);text(1624,797,'横向偏差  /  mm',19,M,False,'rm')
    def xy(i,v):return 123+(i-481)*16.9,959-2.32*v
    for tick in (-40,-20,0,20,40):
        _,py=xy(481,tick)
        text(105,py,str(tick),17,M,False,'rm')
        dr.line((123,py,1612,py),fill=L if tick else '#82958e',width=2)
    for i in (481,495,510,525,540,555,569):
        xx,_=xy(i,0);text(xx,1090,f'{i/100:.2f} s',17,M,False,'mm')
    for v,c in ((a,A),(z,G)):
        dr.line([xy(i,val(v,i,'lateral_mm')) for i in range(481,570)],fill=c,width=4,joint='curve')
    text(1608,838,'5.69 秒   原车碰到第 4 号砖',18,A,True,'rm')
    xx,yy=xy(569,val(a,569,'lateral_mm'))
    dr.ellipse((xx-6,yy-6,xx+6,yy+6),fill=A)
    text(57,1147,f'4.81 至 5.68 秒最大绝对偏差由 {maxima[0]:.1f} 降至 {maxima[1]:.1f} mm。原版随后触发终止，衔接版两圈 {now["time_s"]:.3f} 秒，无碰撞。',21,D,True)
    text(1622,1147,'偏差真值只在赛后统计。',18,M,False,'rm')
    im.save(ROOT/'坡后遇砖.png')
    print('bricks',same,maxima,side,flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--case',choices=('ring','bricks','all'),default='all')
    case=p.parse_args().case
    if case in ('ring','all'):ring()
    if case in ('bricks','all'):bricks()

