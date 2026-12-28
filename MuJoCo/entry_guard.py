"""Check how a spurious stripe on the crossing changed the later gap decision.
The two runs must use the same seed and camera settings. Raw input logs can be
archived after collection. Rendering needs only the small recorded evidence.
"""
import argparse,csv,json
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
from transfer_figures import page,D,W,M,G,A,B,L,font,ROOT
from measure import write_json,write_csv
HERE=Path(__file__).resolve().parent
OUT=HERE/ROOT/'entry_guard'
FRAMES=(184,1721,2570)
def read(path):
    with path.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def collect(before,after):
    OUT.mkdir(exist_ok=True,parents=True)
    evidence=[];images={}
    for name,f in [('before',before),('after',after)]:
        v=read(f/'telemetry.csv');u=read(f/'gap_trace.csv')
        inst=json.loads((f/'instrument.json').read_text('utf8'))
        cfg=json.loads((f/'summary.json').read_text('utf8'))
        a=json.loads((f/'camera/frames.json').read_text('utf8'))['rows']
        info=dict(status=cfg['status'],timing=inst['timing'],speed=inst.get('timed_speed'),
                  unloaded_ms={k:w['unloaded_ms'] for k,w in inst['slip']['wheels'].items()})
        for j in FRAMES:
            x,y=j%8*188,j%64//8*120
            with Image.open(f/'camera'/f'{j//64:04d}.png') as tile:
                g=np.array(tile.crop((x,y,x+188,y+120)))
            if j not in images:images[j]=g
            if not np.array_equal(g,images[j]):raise ValueError('different example images')
            if int(v[j]['threshold'])!=a[j][3] or int(v[j]['frame_id'])!=a[j][0]:raise ValueError('time alignment')
            flips=np.abs(np.diff(np.pad((g>a[j][3]).astype(int),((0,0),(1,0))),axis=1)).sum(axis=1)
            hot=[int(k) for k in range(35,115) if flips[k]>=10]
            if bool(int(v[j]['flags'])&1)!=(len(hot)>=3):raise ValueError('stripe flag mismatch')
            info[str(j)]=dict(rows=hot,flips=[int(flips[k]) for k in hot],threshold=a[j][3],
                frame=a[j][0],t=float(u[j]['t_s']),zone=v[j]['area'],mode=u[j]['mode'],
                anchor=bool(int(v[j]['flags'])&(1<<27)),votes=int(float(u[j]['votes'])),
                estimate=float(u[j]['odom_y_m']),actual=float(u[j]['true_y_m']))
        if name=='before':old=v
        else:
            for k in ('x_m','y_m','yaw_deg','speed_mps'):
                if any(m[k]!=n[k] for m,n in zip(old[:2571],v[:2571])):raise ValueError('trajectories already differ')
            for k in ('request_rad','request_mps'):
                if any(m[k]!=n[k] for m,n in zip(old[:2570],v[:2570])):raise ValueError('control outputs already differ')
        evidence.append(info)
        errors=[float(r['odom_y_m'])-float(r['true_y_m']) for r in u]
        if name=='before':prev=errors
        else:write_csv(OUT/'error.csv',[dict(t_s=u[i]['t_s'],before_m=prev[i],after_m=errors[i]) for i in range(1600,2571)])
        def sample(array):
            return [array[i] for i in (list(range(1717,1725))+list(range(2565,2574)))]
        write_csv(OUT/(name+'_trace.csv'),sample(u));write_csv(OUT/(name+'_vision.csv'),sample(v))
    for i,g in images.items():Image.fromarray(g).save(OUT/f'camera_{i}.png')
    write_json(OUT/'compare.json',dict(before=evidence[0],after=evidence[1]))
def render():
    meta=json.loads((OUT/'compare.json').read_text('utf8'))
    u,v=meta['before'],meta['after']
    rows=read(OUT/'error.csv')
    if not u['1721']['anchor'] or v['1721']['anchor'] or u['2570']['votes']!=4 or v['2570']['votes']!=4:
        raise ValueError('Expected same detections, different update permissions')
    im,p,txt,box=page(1630,1130,'看见了断口，为什么还会停车？','入口紧接环岛    /    场地种子 22189')
    txt(40,168,'三帧来自修正前后完全相同的相机画面。黄色短线标出一行内亮暗变化达到 10 次的位置。',21,D,True)
    notes=[
        ('发车后的真斑马线','第 53～60 行连续命中','此时正在寻找起点，可以校正。'),
        ('十字路口的假条纹','第 37、61、62 行分散命中','被判为条纹候选，不能据此重定位。'),
        ('两次都看到同一处断口','向上扫 7 列，连续 4 帧确认','车头位置相同，程序记住的位置不同。')]
    for j,i in enumerate(FRAMES):
        x=32+j*526;top=205;z=v[str(i)]
        box(x,top,512,477)
        txt(x+20,top+34,notes[j][0],23,D,True)
        txt(x+485,top+34,f"{z['t']:.2f} s",20,M,False,'rm')
        with Image.open(OUT/f'camera_{i}.png') as src:
            tile=src.convert('RGB').resize((470,300),Image.Resampling.NEAREST)
        im.paste(tile,(x+21,top+64))
        for r in z['rows']:
            y=top+64+round((r+.5)*2.5)
            for l,h in [(x+12,x+53),(x+459,x+500)]:
                p.line((l,y,h,y),'#855300',4);p.line((l,y,h,y),'#ffda64',2)
        txt(x+20,top+397,notes[j][1],22,A if j==1 else G,True)
        txt(x+20,top+439,notes[j][2],20,D)
    box(32,700,948,354)
    txt(55,737,'推算横坐标减去实际横坐标    /    cm',22,D,True)
    txt(683,737,'橙色  修正前',18,A,True)
    txt(823,737,'绿色  修正后',18,G,True)
    def xy(t,err):return 115+int((t-16)*84),815-round(2.2*err)
    for y in (0,-20,-40,-60,-80):
        h=xy(16,y)[1];p.line((114,h,935,h),L,2)
        txt(98,h,str(y),18,M,False,'rm')
    for t in (16,18,20,22,24,25.7):
        x=xy(t,0)[0]
        txt(x,1020,str(t)+' s',17,M,False,'mm')
    for k,col in [('before_m',A),('after_m',G)]:
        pts=[xy(float(r['t_s']),100*float(r[k])) for r in rows]
        p.line(pts,col,5,joint='curve')
        a,b=pts[-1];p.ellipse((a-6,b-6,a+6,b+6),col)
    x=xy(17.21,0)[0]
    for y in range(790,984,10):p.line((x,y,x,y+4),'#556660',2)
    txt(x+16,781,'17.21 s  交叉口误校正',18,A,True)
    txt(356,899,'程序把车往入口轴线方向挪了约 70 cm',20,A,True)
    box(1000,700,596,354)
    txt(1024,737,'25.70 s    /    断口确认时的横向位置',22,D,True)
    for j,(desc,value,col,action) in enumerate([
        ('物理真值',v['2570']['actual'],M,'只用于复盘'),
        ('修正前',u['2570']['estimate'],A,'拒绝掉头'),
        ('修正后',v['2570']['estimate'],G,'进入掉头准备')]):
        cy=798+j*54
        txt(1025,cy,desc,20,D)
        txt(1201,cy,f'{100*value:.1f} cm',24,col,True)
        txt(1547,cy,action,20,col,True,'rm')
    txt(1024,964,'只在出库或从断路回来时，才用条纹修正位置。',19,D)
    txt(1024,1008,f"修正后跑完两圈，计时 {v['timing']['elapsed_s']:.3f} s。",20,G,True)
    txt(38,1092,'位置为相对 1 号入口轴线的横向坐标。修正后的记录仍有短时车轮失载。车身真值不输入 C 控制器。',19,M)
    im.save(OUT/'误判复盘.png')
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--collect',type=Path,nargs=2,metavar=('BEFORE','AFTER'))
    args=p.parse_args()
    if args.collect:collect(*args.collect)
    render()

