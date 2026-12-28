"""同一批传感器输入的双程序逐帧检查。默认载入 4,686 个采样。
python view_frames.py --a user.c --b edges.c --frame 488
python view_frames.py runs/.../replay.npz --a edges.c --b mine.c --frame 0
"""
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
import argparse, time, ctypes
import cv2, numpy as np
from PIL import Image, ImageDraw
from panel import text,pill,areas,MINT,DARK,CALM,LIGHT,PILOTS,pilot_stage
from interface import Controller,Inputs,Vision,HERE
from recording import CHUNK,KEYS,import_info
from replay import clips
from measure import overlay,vision_row,save_frame,save_image
from engine import Drive

DEFAULT=HERE/'reports/shadow_30/replay.npz'
WIN='QJTY22 - camera replay'
class Capture:
    """随机访问同一份无损 NPZ。最多在内存中保留一个原图块。"""
    def __init__(self,path):
        self.z=np.load(path,allow_pickle=False)
        meta=self.z['schema'];self.part=-1
        if meta.shape==(2,) and meta[0]==1:self.parts=1;self.split=False
        elif meta.shape==(3,) and meta[0]==2 and 0<meta[2]<100000:
            self.parts=int(meta[2]);self.split=True
        else:
            self.z.close();raise ValueError('Unrecognized replay schema')
        self.stride=int(meta[1])
    def read(self,i):
        part=i//CHUNK if self.split else 0
        if part!=self.part:
            prefix=f'part{part:05d}_' if self.split else ''
            self.arr=[self.z[prefix+key] for key in KEYS]
            self.part=part
        return tuple(a[i-part*CHUNK] for a in self.arr)
    def close(self):self.z.close()

@dataclass
class Prediction:
    v:Vision
    d:Drive
    rec:dict

class Comparison:
    """每份程序从第 0 帧复位并按原时间顺序运行。倒拖滑块不会篡改状态机。"""
    def __init__(self,path,a,b,extra_a=(),extra_b=()):
        self.path=Path(path)
        self.info=import_info(self.path)
        self.names=[Path(c).name for c in (a,b)]
        self.posts=self.path.parent.name=='gate360_base' or any(n in ('door.c','door_low.c') for n in self.names)
        self.preds=[]
        for filename,extra in [(a,extra_a),(b,extra_b)]:
            print('Processing',filename,flush=True)
            c=Controller(filename,extra);values=[]
            for rgb,g,target,inp,area in clips(self.path):
                v,d,cost=c.step(g,rgb,inp)
                rec=vision_row(inp,v,target,cost)
                if self.posts:rec.update(c.return_trace())
                rec.update(area=area,request_mps=d.speed,request_rad=d.steer,request_stop=int(d.stop))
                values.append(Prediction(v,d,rec))
            self.preds.append(values)
        self.n=len(self.preds[0])
        if not self.n or self.n!=len(self.preds[1]):raise ValueError('Empty or inconsistent recording')
        self.camera=Capture(self.path)
        self.boundaries=[0]+[k for k in range(1,self.n)
            if values[k].rec['area']!=values[k-1].rec['area']]
        self.worst=[max((k for k,x in enumerate(seq) if x.rec['residual_px'] is not None),
                  key=lambda k:abs(seq[k].rec['residual_px']),default=None) for seq in self.preds]
        self.diff=[k for k,(x,y) in enumerate(zip(*self.preds)) if x.v.valid!=y.v.valid or
                  (x.v.valid and abs(x.v.error_px-y.v.error_px)>4) or
                  (self.posts and 'portal_spacing_m' in x.rec and 'portal_spacing_m' in y.rec
                   and abs(x.rec['portal_spacing_m']-y.rec['portal_spacing_m'])>.05)]
    def close(self):self.camera.close()
    def __enter__(self):return self
    def __exit__(self,*exc):self.close()

    def draw(self,i,row=None,mono=False,show_ref=True):
        if not 0<=i<self.n:raise IndexError(f'sample outside 0..{self.n-1}')
        rgb,g,truth,sensors,zone=self.camera.read(i)
        inp=Inputs.from_buffer_copy(sensors)
        views=[self.preds[k][i] for k in (0,1)]
        if inp.frame_id!=views[0].rec['frame_id']:raise ValueError('Image and prediction order differ')
        if row is None:row=views[1].v.look_y
        page=Image.new('RGB',(1248,834),LIGHT);d=ImageDraw.Draw(page)
        def txt(x,y,s,n=15,col=DARK,bold=False,align='lm'):text(d,x,y,s,n,col,bold,align)
        def f(x):return '—' if x is None else f'{x:+.2f}'
        d.rectangle((0,0,1248,72),fill=DARK)
        pill(d,(22,16,71,56),MINT,10);txt(46,36,'A/B',19,DARK,True,'mm')
        txt(91,26,'同帧对照   /   '+areas.get(str(zone),str(zone)),22,'white',True)
        note='抽帧回放   ·   状态机时序与原运行不同' if self.camera.stride!=1 else '固定输入   ·   两份 C 各自从第 0 帧顺序计算'
        if self.info and not self.info.get('recorded_sensors'):
            note='仅图像   ·   合成时钟，轮速与惯导置零'
        txt(91,53,note,13,'#c1ded3')
        txt(1223,25,f'样本  {i} / {self.n-1}      画面编号  {inp.frame_id}',18,MINT,True,'rm')
        age=((inp.now_us-inp.capture_us)&0xffffffff)*.001
        txt(1223,53,f'控制时刻  {inp.now_us/1e6:.3f} s      帧龄  {age:.1f} ms',14,'#c1ded3',False,'rm')
        base=np.repeat(g[:,:,None],3,axis=2) if mono else rgb
        for k,x in enumerate((18,426,834)):
            pill(d,(x,88,x+396,499),'white')
            if not k:
                gray_log=self.info and self.info.get('gray_samples')==self.n
                txt(x+13,113,('灰度图' if mono or gray_log else '原始 RGB')+'   /   188 × 120',17,DARK,True)
                im=Image.fromarray(base).resize((376,240),Image.Resampling.NEAREST)
                page.paste(im,(x+10,137))
                txt(x+14,402,f'左右轮速      {inp.left_mps:+.2f}  /  {inp.right_mps:+.2f}  m/s')
                txt(x+14,434,f'偏航角速度   {inp.gyro_z:+.3f} rad/s')
                txt(x+14,466,f'实测前轮角   {np.degrees(inp.steer_rad):+.2f}°')
            else:
                q=views[k-1];r=q.rec;name=self.names[k-1];v=q.v
                txt(x+13,113,('A    ' if k==1 else 'B    ')+(name if len(name)<24 else name[:20]+'…'),17,DARK,True)
                txt(x+379,113,f'第 {v.look_y} 行',14,CALM,False,'rm')
                im=overlay(base,v,truth if show_ref else None,2)
                page.paste(Image.fromarray(im),(x+10,137))
                residual=f(r['residual_px']) if show_ref else '隐藏'
                txt(x+13,402,'图像偏差  '+f(r['error_px'])+' px    残差  '+residual,15,'#00644a' if v.valid else '#a24f16',True)
                cmd='请求制动' if q.d.stop else f'请求  {q.d.speed:.2f} m/s   {np.degrees(q.d.steer):+.2f}°'
                txt(x+13,434,cmd)
                stage=pilot_stage(v.flags) if name in PILOTS else '输出有效' if v.valid else '偏差不可用'
                if self.posts and 'portal_spacing_m' in r:
                    gap=r['portal_spacing_m']
                    txt(x+13,466,f'{stage}   两路中心距  '+(f'{abs(gap):.3f} m' if gap else '未估出'),15,CALM)
                else:txt(x+13,466,f'{stage}     置信度  {v.confidence:.2f}',15,CALM)
            # 只在图像外用三角形指出下方灰度曲线所在行。
            yy=137+2*row+1
            d.polygon([(x+1,yy-4),(x+1,yy+4),(x+9,yy)],fill='#a9540f')
            d.polygon([(x+395,yy-4),(x+395,yy+4),(x+387,yy)],fill='#a9540f')
        pill(d,(18,515,1230,754),'white')
        txt(32,540,f'第 {row} 行   /   从左到右的灰度值',17,DARK,True)
        legend='　紫色外部标注' if self.info else '　紫色参考投影'
        label='下方色条按 RGB 取候选路面　·　橙色为 1～2 列的细段' if self.posts else '青色左沿　红色右沿　绿色中点　黄色前瞻行'+(legend if show_ref and np.isfinite(truth).any() else '')
        txt(1214,540,label,14,CALM,False,'rm')
        x0,x1,y0,y1=80,1200,564,678
        px=lambda x:round(x0+x*(x1-x0)/187)
        py=lambda y:round(y1-y*(y1-y0)/255)
        for level in (0,128,255):
            yy=py(level);d.line((x0,yy,x1,yy),fill='#e4ece7')
            txt(x0-13,yy,str(level),12,CALM,False,'rm')
        for col in (0,47,94,141,187):
            x=px(col);d.line((x,y0,x,y1),fill='#e4ece7')
            txt(x,y1+13,str(col),12,CALM,False,'mm')
        if show_ref and np.isfinite(truth[row]):
            x=px(float(truth[row]));d.line((x,y0,x,y1),fill='#9c57d3',width=2)
        d.line([(px(x),py(int(y))) for x,y in enumerate(g[row])],fill=DARK,width=2)
        if self.posts:
            line=rgb[row].astype(np.int32)
            white=(line[:,0]>64)&(10*line[:,0]>=8*line[:,2])
            bounds=np.flatnonzero(np.diff(np.r_[False,white,False])).reshape(-1,2)
            for a,b in bounds:
                d.rectangle((px(a)-2,y1-7,px(b-1)+2,y1-1),fill='#be591e' if b-a<=2 else '#028066')
            spans='     '.join(str(a) if a==b-1 else f'{a}～{b-1}' for a,b in bounds[:8]) or '无'
            if len(bounds)>8:spans+='   …'
            txt(34,725,'候选列    '+spans,16,DARK,True)
            txt(1214,725,'从 94 列向外搜索，先比较可见宽度',14,CALM,False,'rm')
        for k,q in enumerate(views):
            if self.posts:break
            level=q.v.threshold
            col=('#007559','#b2601b')[k]
            if level>=0:
                for x in range(x0+k*8,x1,16):d.line((x,py(level),x+6,py(level)),fill=col,width=2)
            def value(x):return str(x) if x>=0 else '—'
            mid=q.v.mid2[row];mid='—' if mid<0 else f'{.5*mid:.1f}'
            th=value(level)
            txt(34+604*k,725,f'{"AB"[k]}   阈值 {th}     左 {value(q.v.left[row])}     右 {value(q.v.right[row])}     中点 {mid}',15,col,True)
        txt(22,784,'空格  播放或暂停     A / D  逐帧     [ / ]  切换路段     W / X  上下选行     C  跟随 B 的前瞻行     J  下一处分歧',15,DARK,True)
        errkeys='1 / 2  最高残差' if any(v is not None for v in self.worst) else '没有可比参考点'
        txt(22,812,errkeys+'    G  灰度或彩色显示    R  显隐参考    S  保存当前样本    Q  退出',14,CALM)
        txt(1224,811,'正偏差向右   ·   正舵角向左',14,CALM,False,'rm')
        return np.asarray(page)
    def save(self,folder,i,panel):
        folder=Path(folder);folder.mkdir(exist_ok=True,parents=True)
        rgb,g,truth,*_=self.camera.read(i)
        tag=f'f{i:05d}'
        for k in range(2):
            q=self.preds[k][i];save_frame(folder,tag+'_'+'AB'[k],rgb,g,truth,q.v,q.rec)
        save_image(folder/(tag+'_compare.png'),panel)
        print('Saved',folder/(tag+'_compare.png'),flush=True)

def live(comp,i,folder,row=None):
    mono=False;ref=True;go=False;last=None;panel=None
    cv2.namedWindow(WIN,cv2.WINDOW_NORMAL);cv2.resizeWindow(WIN,1120,800)
    cv2.createTrackbar('Sample',WIN,i,max(1,comp.n-1),lambda value:None)
    def seek(k):
        cv2.setTrackbarPos('Sample',WIN,max(0,min(comp.n-1,k)))
    def jump(ids,sign):
        if not ids:return
        dest=next((q for q in (ids if sign>0 else reversed(ids)) if (q-i)*sign>0),
                  ids[0] if sign>0 else ids[-1])
        seek(dest)
    try:
        while True:
            now=time.perf_counter()
            i=min(comp.n-1,cv2.getTrackbarPos('Sample',WIN))
            state=(i,row,mono,ref)
            if state!=last:
                panel=comp.draw(i,row,mono,ref)
                cv2.imshow(WIN,cv2.cvtColor(panel,cv2.COLOR_RGB2BGR));last=state
            t=comp.preds[0][i].rec['now_us']
            dt=max(1,min(200,round(((comp.preds[0][min(i+1,comp.n-1)].rec['now_us']-t)&0xffffffff)*.001)))
            k=cv2.waitKeyEx(max(1,dt-round(1000*(time.perf_counter()-now))) if go else 30)
            if k in (ord('Q'),ord('q'),27) or cv2.getWindowProperty(WIN,cv2.WND_PROP_VISIBLE)<1:break
            if k<0:
                if go and i<comp.n-1:seek(i+1)
                elif i==comp.n-1:go=False
                continue
            key=chr(k).lower() if 0<=k<128 else ''
            if key==' ':
                if i==comp.n-1:seek(0)
                go=not go;continue
            go=False
            if key=='a' or k==2424832:seek(i-1)
            if key=='d' or k==2555904:seek(i+1)
            if key=='[':jump(comp.boundaries,-1)
            if key==']':jump(comp.boundaries,1)
            if key=='j':jump(comp.diff,1)
            if key=='g':mono=not mono
            if key=='r':ref=not ref
            if key in ('1','2') and comp.worst[int(key)-1] is not None:seek(comp.worst[int(key)-1])
            if key in ('w','x'):
                y=row if row is not None else comp.preds[1][i].v.look_y
                row=max(0,min(119,y+(-1 if key=='w' else 1)))
            if key=='c':row=None
            if key=='s':comp.save(folder,i,panel)
    finally:cv2.destroyAllWindows()

def main():
    ap=argparse.ArgumentParser(description='Replay camera frames, two C99 drivers and one raw scan line')
    ap.add_argument('input',nargs='?',type=Path,default=DEFAULT)
    for side,source in [('a','user.c'),('b','edges.c')]:
        ap.add_argument('--'+side,default=source)
        ap.add_argument('--'+side+'-extra',action='append',default=[])
    ap.add_argument('--frame',type=int,help='zero-based sample index, default 488 on the supplied input')
    ap.add_argument('--row',type=int,help='initial row for the scan line plot, zero-based')
    ap.add_argument('--export',action='store_true',help='save one comparison and exit without opening a window')
    ap.add_argument('--out',type=Path,default=HERE/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_frames'))
    args=ap.parse_args()
    if args.row is not None and not 0<=args.row<120:ap.error('Row must be in 0..119')
    with Comparison(args.input,args.a,args.b,args.a_extra,args.b_extra) as comp:
        i=args.frame if args.frame is not None else (488 if args.input.resolve()==DEFAULT.resolve() else 0)
        if not 0<=i<comp.n:ap.error(f'Sample must be in 0..{comp.n-1}')
        print(comp.n,'samples |',len(comp.diff),'disagreements | largest residuals',comp.worst,flush=True)
        if args.export:comp.save(args.out,i,comp.draw(i,row=args.row))
        else:live(comp,i,args.out,row=args.row)
if __name__=='__main__':main()

