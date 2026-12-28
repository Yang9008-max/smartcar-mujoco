"""单行条纹漏检复盘。--extract 提取两次真实仿真记录，默认用提取出的原帧重画。"""
import argparse
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
from pace_suite import ROOT,read
from pace_report import telemetry
from transfer_figures import page
from gap_figure import D,B,W,G,M,A,L
from measure import write_csv,write_json
from replay import clips

OUT=ROOT/'exit_example'
def extract(before,after):
    import csv
    def votes(path):
        with (path/'pace_trace.csv').open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
    OUT.mkdir(exist_ok=True,parents=True)
    aa,bb=map(telemetry,(before,after));va,vb=map(votes,(before,after))
    j=next(i for i,x in enumerate(vb) if x['mode']=='OUTSIDE')
    frames=[];rows=[]
    for i,(a,b) in enumerate(zip(clips(before/'replay.npz'),clips(after/'replay.npz'))):
        if i<j-4:continue
        if i>j:break
        assert np.array_equal(a[1],b[1]) and bytes(a[3])==bytes(b[3])
        assert aa[i]['threshold']==bb[i]['threshold']
        frames.append(a[1].copy())
        rows.append(dict(time_s=va[i]['t_s'],frame_id=a[3].frame_id,threshold=int(aa[i]['threshold']),
                        age_ms=float(aa[i]['age_ms']),speed_mps=float(aa[i]['speed_mps']),
                        end_m=float(va[i]['end_m']),before=int(va[i]['votes']),after=int(vb[i]['votes']),
                        mode_before=va[i]['mode'],mode_after=vb[i]['mode']))
    np.savez_compressed(OUT/'frames.npz',gray=np.array(frames))
    write_csv(OUT/'votes.csv',rows)
    def result(k):
        r=read(k/'summary.json');m=read(k/'instrument.json')
        return dict(end=r['end'],elapsed_s=r['elapsed_s'],lap_count=r['completed_laps'],
                    loss_ms=sum(x['unloaded_ms'] for x in m['slip']['wheels'].values()))
    write_json(OUT/'comparison.json',dict(rows=rows,before=result(before),after=result(after)))
def draw():
    meta=read(OUT/'comparison.json');rows=meta['rows']
    with np.load(OUT/'frames.npz') as f:g=f['gray']
    assert g.shape==(5,120,188)
    im,d,text,box=page(1630,1140,'车速 2.74 m/s 时，一行像素怎样影响断口判断','黑边练习场    /    22192    /    斜出口 −9°')
    text(35,166,'两次仿真在这五次计算中收到了逐字节相同的灰度图和传感器数据。图上时间为处理时刻，相邻两帧间隔 10 毫秒。',21,M)
    box(32,204,1565,417)
    ybad=-1
    for i,r in enumerate(rows):
        mask=g[i,35:115]>r['threshold']
        flips=np.count_nonzero(mask[:,1:]!=mask[:,:-1],axis=1)+mask[:,0]
        y=int(35+np.argmax(flips));abnormal=np.count_nonzero(flips>9)
        x=57+308*i;c=A if abnormal else D
        text(x,238,f"{float(r['time_s']):.2f} s    /    帧 {r['frame_id']}",20,c,True)
        shot=Image.fromarray(g[i]).convert('RGB').resize((282,180),Image.Resampling.NEAREST)
        if abnormal:
            ybad=y;bad=i
            pen=ImageDraw.Draw(shot)
            pen.line((0,1.5*y,281,1.5*y),fill='#ff6a2e',width=2)
        im.paste(shot,(x,264))
        label=f"候选距离 {r['end_m']:.2f} m" if r['end_m'] else '没有有效的断口距离'
        text(x,475,label,20,c,True)
        text(x,516,f"单行最多跳变 {int(flips.max())} 次",19,M)
        text(x,554,f"修正前    {r['before']} 票",20,A,True)
        text(x,591,f"修正后    {r['after']} 票"+('   →   接管' if r['mode_after']=='OUTSIDE' else ''),20,G,True)
    assert ybad==48 and bad==2
    box(32,647,921,447);box(977,647,620,447)
    text(57,690,f'第 {ybad} 行的原始灰度',25,D,True)
    values=g[bad,ybad];thr=rows[bad]['threshold']
    trans=(np.flatnonzero((values[1:]>thr)!=(values[:-1]>thr))+1).tolist()
    if values[0]>thr:trans.insert(0,0)
    text(55,736,f'0 起始行号   /   二值化阈值 {thr}   /   橙点是 {len(trans)} 次明暗跳变',19,M)
    x=lambda j:round(90+j*4.36)
    y=lambda a:round(1026-float(a)*.95)
    for a in (0,64,128,192,255):
        d.line((90,y(a),x(187),y(a)),fill=L,width=2)
        text(78,y(a),a,16,M,False,'rm')
    d.line((90,y(thr),x(187),y(thr)),fill=A,width=2)
    d.line([(x(j),y(a)) for j,a in enumerate(values)],fill=B,width=3)
    for j in trans:
        xx=x(j);yy=y(thr);d.ellipse((xx-4,yy-4,xx+4,yy+4),fill=A)
    for j in (0,47,94,141,187):text(x(j),1050,j,16,M,False,'mm')
    text(492,1077,'列号',16,M,False,'mm')
    text(1003,690,'同一帧里要数两种东西',25,D,True)
    for i,(lab,first,second) in enumerate([
        ('一行里的跳变数','这一行跳了 10 次，超过单行门限 9 次。','这一帧不提供新的断口观测。'),
        ('一帧里的异常行数','整张图只有 1 行异常。达到 3 行才认定','有条纹，之前的两票可以保留。'),
        ('最后一帧的处理','5 帧里有 4 次实测指向同一断口，车头','已回正，于是切到轮速和航向控制。')]):
        yy=744+115*i
        text(1004,yy,lab,21,G,True)
        text(1004,yy+36,first,20,D);text(1004,yy+67,second,20,D)
    q=meta['after']
    text(39,1118,f"原程序第一圈越界。修正后跑完两圈，用时 {q['elapsed_s']:.2f} 秒，累计失载 {q['loss_ms']:.0f} 毫秒。这组仍未通过全部检查。",18,M)
    im.save(OUT/'五帧看懂断口漏判.png')
if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('--extract',nargs=2,type=Path,metavar=('BEFORE','AFTER'))
    args=a.parse_args()
    if args.extract:extract(*args.extract)
    draw()

