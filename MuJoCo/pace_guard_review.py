"""从两次闭环的原始灰度记录还原引起第二次断口动作分歧的九帧。"""
import csv
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
from pace_suite import ROOT,read
from measure import write_csv,write_json
from replay import clips
from transfer_figures import page
from gap_figure import D,G,A,M,W,B
from track import Config,Track
from panel import font

def table(file):
    with file.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def extract(root):
    before,after=[root/k for k in ('old_confirm','reserve')]
    runs=[read(d/'summary.json') for d in (before,after)]
    a,b=[table(d/'pace_trace.csv') for d in (before,after)]
    pose=table(after/'gap_trace.csv')
    data=table(after/'telemetry.csv')
    assert runs[0]['end']=='BOUNDARY' and runs[0]['completed_laps']==1
    assert runs[1]['end']=='FINISHED' and runs[1]['completed_laps']==2
    assert runs[0]['config']==runs[1]['config']
    assert runs[0]['run']==runs[1]['run']
    at=next(i for i,r in enumerate(b) if int(r['extra_confirm']) and r['mode']=='OUTSIDE' and a[i]['mode']=='TRACK_ROAD')
    assert all(l['mode']==r['mode'] and l['request_mps']==r['request_mps'] and l['steer_us']==r['steer_us']
               for l,r in zip(a[:at],b[:at]))
    pics=[];rows=[]
    for i,(x,y) in enumerate(zip(clips(before/'replay.npz'),clips(after/'replay.npz'))):
        if i>at:break
        assert np.array_equal(x[1],y[1]) and bytes(x[3])==bytes(y[3]),i
        if i<at-8:continue
        fr=b[i];g=y[1];cut=int(data[i]['threshold'])
        binary=g>cut
        flips=np.diff(binary,axis=1,prepend=np.zeros((120,1),dtype=bool)).sum(axis=1)
        bad=(np.flatnonzero(flips[35:115]>9)+35).tolist()
        dist=float(fr['end_m'])
        rows.append(dict(t_s=float(fr['t_s']),frame_id=int(fr['frame_id']),threshold=cut,
                         abnormal_rows=' '.join(map(str,bad)),max_flips=int(max(flips[35:115])),
                         end_m=dist or None,path_m=float(pose[i]['path_m']),
                         edge_at_m=float(pose[i]['path_m'])+dist if dist else None,
                         v_mps=float(fr['true_speed_mps']),gyro_z_rad_s=float(fr['gyro_z_rad_s']),
                         votes5=int(a[i]['votes']),votes9=int(fr['votes9']),
                         before=a[i]['mode'],after=fr['mode']))
        pics.append(g.copy())
    edges=[q['edge_at_m'] for q in rows if q['end_m']]
    assert len(rows)==9 and len(edges)==5 and rows[-1]['votes5']==2 and rows[-1]['votes9']==5
    assert all(r['end_m'] or r['abnormal_rows'] for r in rows)
    old=table(before/'telemetry.csv')
    result=dict(equal_inputs=at+1,decision_s=rows[-1]['t_s'],edge_spread_mm=round((max(edges)-min(edges))*1000,3),
                exit_s=[x['time'] for x in runs[1]['events'] if x['event']=='EXIT'][-1],
                before=runs[0]['end'],after=runs[1]['end'],time_s=runs[1]['elapsed_s'],
                lap_s=runs[1]['splits_s'],stop_mm=runs[1]['driver_stop']['offset_mm'],
                original_partial_mps=runs[0]['pid']['partial_timed_speed']['mean_mps'])
    write_json(root/'comparison.json',result);write_csv(root/'votes.csv',rows)
    np.savez_compressed(root/'frames.npz',gray=np.array(pics))
    print(result)
    sheet(root,rows,pics,result,old,data,Track(Config(**runs[1]['config'])))
    return result

def sheet(root,rows,pics,meta,old,new,track):
    im,d,text,box=page(1620,1590,'同一处断口，看见五次为什么还会错过？','第二圈   /   斜口与错位   /   100 Hz 原始灰度图')
    text(40,166,'从左到右、从上到下，每张相隔 10 ms。绿点指向白路尽头。橙线标出黑白跳变超过 9 次的行，这一帧不给出口加票。',20,M)
    for i,(r,g) in enumerate(zip(rows,pics)):
        x=32+524*(i%3);y=200+323*(i//3)
        box(x,y,507,307)
        text(x+20,y+31,f"{r['t_s']:.2f} s     第 {r['frame_id']} 帧",21,D,True)
        text(x+488,y+31,'估距 %.3f m'%r['end_m'] if r['end_m'] else '跳变过多',20,G if r['end_m'] else A,True,'rm')
        crop=Image.fromarray(g[18:109]).convert('RGB').resize((470,228),Image.Resampling.NEAREST)
        c=ImageDraw.Draw(crop)
        if r['abnormal_rows']:
            for row in map(int,r['abnormal_rows'].split()):
                yc=(row+.5-18)*228/91;c.line((0,yc,469,yc),fill='#f68235',width=3)
        else:
            for col in range(70,119,8):
                row=114
                while row>39 and g[row,col]>r['threshold']:row-=1
                u=(col+.5)*2.5;v=(row+.5-18)*228/91
                c.ellipse((u-5,v-5,u+5,v+5),fill='#14f5a8',outline=D,width=1)
        # Leave enough space for both counters below a cropped image.
        im.paste(crop.resize((423,205),Image.Resampling.NEAREST),(x+42,y+52))
        text(x+26,y+281,f"最近五帧  {r['votes5']} 票",19,D,True)
        text(x+483,y+281,f"最近九帧  {r['votes9']} 票",19,G if i==8 else M,True,'rm')
    box(32,1180,965,326)
    tile=Image.new('RGB',(929,277),'#143864');td=ImageDraw.Draw(tile)
    # Actual physical geometry, shown in a rotated plan view with travel to the right.
    def xy(x,y):return round((1.07-x)*211),round((y+.25)*211)
    pavement=[xy(x,y) for x,y in track.pvc]
    td.line(pavement,fill='#edf1f2',width=round(track.cfg.width*211),joint='curve')
    def route(table,color):
        pts=[xy(float(q['x_m']),float(q['y_m'])) for q in table if 50.89<=float(q['t_s'])<=53.40]
        td.line(pts,fill='#153b45',width=9,joint='curve')
        td.line(pts,fill=color,width=5,joint='curve')
    route(old,'#ff985e');route(new,'#38e3be')
    q=next(r for r in new if float(r['t_s'])==meta['decision_s'])
    x,y=xy(float(q['x_m']),float(q['y_m']))
    td.ellipse((x-7,y-7,x+7,y+7),fill='#ffe487',outline=D,width=2)
    for xp,yp,t,color in [(566,42,'绿色    补充确认后回到入口','#63ffcf'),(566,81,'橙色    原判据未接管','#ffb780'),
                           (566,120,'黄点    同一帧首次分歧','#ffe487')]:
        td.text((xp,yp),t,font=font(20,True),fill=color,anchor='lm')
    im.paste(tile,(50,1204))
    box(1011,1180,576,326)
    text(1037,1215,'五次都指向同一个位置吗？',24,D,True)
    text(1037,1264,'把轮速里程和相机估距相加，五次估计的',20,D)
    text(1037,1301,f"最大差值为 {meta['edge_spread_mm']:.1f} mm。末两帧都有实测，",20,D)
    text(1037,1338,'车身已回正，程序允许接管。',20,D)
    text(1037,1393,'原判据    第二圈驶出模拟场地',21,A,True)
    text(1037,1441,f"修正后    两圈 {meta['time_s']:.3f} 秒",22,G,True)
    text(40,1549,'两次闭环在黄点及以前的灰度图、IMU 和编码器输入一致。图像裁去上下边缘，轨迹来自赛后坐标。车载 C 程序看不到裁判位置。',19,M)
    im.save(root/'九帧复盘.png')
if __name__=='__main__':extract(ROOT/'reacquire')

