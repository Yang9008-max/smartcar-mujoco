"""在原始 NPZ 上先独立标中点，再用相同帧测 C。图像和原来的标签均不改动。

A/D 上下帧，W/X 换行。左键点两条边或右键直标中心。U 撤销，空格下一未标帧。
S 保存副本，Q 保存并回放。--load 可接着标，--evaluate 无窗口地复查现成标注。
"""
import argparse,csv,hashlib,os
from datetime import datetime
from pathlib import Path
import numpy as np
import cv2
from PIL import Image,ImageDraw
from interface import Inputs,HERE
from recording import CHUNK
from replay import compare
from view_frames import Capture
from import_log import labels
from panel import text,pill,MINT,LIGHT,DARK,CALM
from measure import save_image

DEMO=HERE/'reports/import_example/replay.npz'
WIN='QJTY22 - reference rows'
AREA=(20,82,752,480)
ZOOM=(20,582,752,32)
FIELDS=('sample','row','center_px','left_px','right_px','frame_id','capture_us','frame_check')

class Marks:
    def __init__(self,path,frame=0,row=87):
        self.camera=Capture(Path(path))
        try:
            last=self.camera.parts-1
            key=f'part{last:05d}_inputs' if self.camera.split else 'inputs'
            self.n=last*CHUNK+len(self.camera.z[key])
            if not 0<=frame<self.n or not 0<=row<120:
                raise ValueError('采样或行号越界')
        except Exception:
            self.camera.close();raise
        self.index=frame;self.row=row
        self.data={};self.undo=[];self.pending=None
        self.cursor=None;self.gray=False;self.version=0
        self.message='在选中行点击两侧白路的最外像素。'
        self.dirty=False
    def close(self):self.camera.close()
    def __enter__(self):return self
    def __exit__(self,*args):self.close()
    @property
    def key(self):return (self.index,self.row)
    def identify(self,index):
        rgb,g,_,sensors,_=self.camera.read(index)
        inp=Inputs.from_buffer_copy(sensors)
        digest=hashlib.sha256(rgb.tobytes()+g.tobytes()+bytes(sensors)).hexdigest()[:20]
        return (int(inp.frame_id),int(inp.capture_us),digest)
    def targets(self):
        table={}
        for (i,row),q in self.data.items():table.setdefault(i,{})[row]=q[0]
        return table
    def load(self,file):
        values=labels(file)
        if max(values,default=-1)>=self.n:raise ValueError('标注采样超过这段回放的长度')
        data={}
        with Path(file).open(encoding='utf-8-sig',newline='') as f:
            for v in csv.DictReader(f):
                i,y=int(v['sample']),int(v['row']);mid=values[i][y]
                fid,us,digest=self.identify(i)
                if v.get('frame_check') and v['frame_check']!=digest:
                    raise ValueError(f'第 {i} 个采样与标注记录的原图或传感器不同')
                l,r=(v.get(k,'') for k in ('left_px','right_px'))
                if l or r:
                    if not l or not r or not 0<=int(l)<int(r)<188 or abs((int(l)+int(r))/2-mid)>.001:
                        raise ValueError('标注的左右沿和中点不一致')
                    l,r=int(l),int(r)
                data[i,y]=(mid,l,r,fid,us,digest)
        self.data=data;self.pending=None;self.undo.clear();self.dirty=False
        self.message='已读入标注。接下来的修改另存到新目录。'
    def save(self,path):
        path=Path(path)
        tmp=path.with_name(path.name+f'.{os.getpid()}.part')
        with tmp.open('w',encoding='utf-8-sig',newline='') as f:
            writer=csv.writer(f,lineterminator='\n');writer.writerow(FIELDS)
            for (i,y),q in sorted(self.data.items()):writer.writerow((i,y,*q))
        os.replace(tmp,path);self.dirty=False
        self.message='已保存 labels.csv。只存完整的标注。'
    def seek(self,index=None,row=None):
        if index is not None:self.index=max(0,min(self.n-1,index))
        if row is not None:self.row=max(0,min(119,row))
        self.pending=None;self.cursor=None
        self.message='本行已有标注，可重标或按 Del 删除。' if self.key in self.data else '不确定走哪支时请保留空白。'
    def write(self,mid,l='',r=''):
        if not 0<=mid<=187:raise ValueError('中点必须在画面内')
        self.undo.append((self.key,self.data.get(self.key)))
        self.data[self.key]=(mid,l,r,*self.identify(self.index))
        self.pending=None;self.dirty=True;self.version+=1
        self.message='已记录本行。按空格移到下一未标帧。'
    def erase(self):
        self.pending=None
        if self.key in self.data:
            self.undo.append((self.key,self.data.pop(self.key)));self.dirty=True;self.version+=1
            self.message='已删除本行。按 U 撤销。'
    def restore(self):
        if self.pending is not None:
            self.pending=None;self.message='已取消第一个端点。';return
        if not self.undo:return
        key,before=self.undo.pop();self.seek(*key)
        if before is None:self.data.pop(key,None)
        else:self.data[key]=before
        self.version+=1;self.dirty=True;self.message='已撤销上一处更改。'
    def next_blank(self):
        for step in range(1,self.n+1):
            idx=(self.index+step)%self.n
            if (idx,self.row) not in self.data:
                self.seek(idx);return
        self.message='这一行的全部采样都已标过。'
    def mouse(self,event,x,y,*_):
        self.cursor=None
        for x0,y0,w,h in (AREA,ZOOM):
            if x0<=x<x0+w and y0<=y<y0+h:
                self.cursor=(x-x0)//4;break
        if self.cursor is None:return
        col=self.cursor
        if event==cv2.EVENT_RBUTTONDOWN:
            self.write(float(col))
        elif event==cv2.EVENT_LBUTTONDOWN:
            if self.pending is None:
                self.pending=col;self.message='第一点已选，再点另一侧。U 取消。'
            elif self.pending==col:self.message='两点重合。请选择另一侧或按 U。'
            else:
                l,r=sorted((self.pending,col))
                self.write(.5*(l+r),l,r)
    def draw(self):
        raw,g,_,sensors,_=self.camera.read(self.index)
        inp=Inputs.from_buffer_copy(sensors)
        page=Image.new('RGB',(1092,681),LIGHT);d=ImageDraw.Draw(page)
        def tx(x,y,s,z=15,c=DARK,b=False,a='lm'):text(d,x,y,s,z,c,b,a)
        d.rectangle((0,0,1092,63),fill=DARK)
        pill(d,(19,13,63,50),MINT,8);tx(41,31,'L',19,DARK,True,'mm')
        tx(79,31,'先标中点，再测程序',22,'white',True)
        tx(369,32,'只显示原图，不显示算法和原有标签',15,'#c4dcd3')
        tx(1070,31,f'采样 {self.index} / {self.n-1}     画面 {inp.frame_id}',18,MINT,True,'rm')
        src=Image.fromarray(g).convert('RGB') if self.gray else Image.fromarray(raw)
        ox,oy,w,h=AREA;yy=oy+4*self.row+2
        page.paste(src.resize((w,h),Image.Resampling.NEAREST),(ox,oy))
        for left in (True,False):
            tip=ox-2 if left else ox+w+2
            tail=tip-10 if left else tip+10
            d.polygon([(tip,yy),(tail,yy-6),(tail,yy+6)],fill='#bd4a16')
        for x in range(ox,ox+w-8,14):
            d.line((x,yy+2,x+6,yy+2),fill='#f6c850',width=1)
        page.paste(src.crop((0,self.row,188,self.row+1)).resize((752,32),Image.Resampling.NEAREST),(ZOOM[0],ZOOM[1]))
        for x in (0,47,94,141,187):tx(ox+4*x+2,627,str(x),12,CALM,False,'mm')
        def draw_point(x,col):
            xx=round(ox+4*x+1.5)
            for y in (yy,598):
                d.line((xx,y-11,xx,y+11),fill='#0a2729',width=5)
                d.line((xx,y-11,xx,y+11),fill=col,width=3)
        mark=self.data.get(self.key)
        if mark:
            mid,l,r=mark[:3]
            if l!='':draw_point(l,'#27d6ff');draw_point(r,'#ff6c52')
            draw_point(mid,'#52f499')
        if self.pending is not None:draw_point(self.pending,'#ffca52')
        cursor='移动到原图查看灰度'
        if self.cursor is not None:
            xx=ox+4*self.cursor+2
            d.line((xx,oy,xx,oy+h-1),fill='#ffc958')
            d.line((xx,581,xx,615),fill='#ffc958')
            cursor=f'列 {self.cursor}     灰度 {g[self.row,self.cursor]}'
        pill(d,(792,82,1072,307),'white')
        tx(810,110,f'锁定第 {self.row} 行',19,DARK,True)
        tx(810,144,cursor,15,CALM)
        tx(810,178,'已标 '+str(len(self.data))+' 行'+('　待保存' if self.dirty else ''),15,CALM)
        d.line((809,202,1054,202),fill='#c6d9d1')
        tx(810,229,'本行中点',14,CALM)
        tx(1054,229,('—' if not mark else f'{mark[0]:.2f} px'),21,'#07674f',True,'rm')
        tx(810,274,('首点  '+str(self.pending) if self.pending is not None else
            f'左沿  {mark[1]}      右沿  {mark[2]}' if mark and mark[1]!='' else
            '直接指定中点' if mark else '等待选择'),15)
        pill(d,(792,321,1072,635),'white')
        for j,(k,n) in enumerate([('左键 × 2','点本行的两侧边线'),('右键','直接指定中点'),('W / X','上移、下移一行'),('A / D','前一帧、后一帧'),('空格','下一未标帧'),('U / Del','撤销、删除本行'),('G / S','灰度、保存进度'),('Q / Esc','保存并运行 C')]):
            tx(810,348+j*37,k,15,'#07674f',True);tx(913,348+j*37,n,14)
        tx(20,655,'黄线沿所选行的下缘绘制。下方色带是这一行的放大图。',13,CALM)
        tx(1072,655,self.message,14,'#934518' if self.pending is not None else '#07674f',True,'rm')
        return np.asarray(page)

def edit(m,output):
    csvfile=output/'labels.csv'
    cv2.namedWindow(WIN,cv2.WINDOW_AUTOSIZE)
    if m.n>1:
        cv2.createTrackbar('Sample',WIN,m.index,m.n-1,lambda n:None)
    cv2.setMouseCallback(WIN,m.mouse)
    old=None
    try:
        while True:
            j=cv2.getTrackbarPos('Sample',WIN) if m.n>1 else 0
            if j!=m.index:m.seek(j)
            state=(m.index,m.row,m.version,m.pending,m.cursor,m.gray,m.message,m.dirty)
            if state!=old:
                cv2.imshow(WIN,cv2.cvtColor(m.draw(),cv2.COLOR_RGB2BGR));old=state
            key=cv2.waitKeyEx(25)
            if key in (27,ord('q'),ord('Q')) or cv2.getWindowProperty(WIN,cv2.WND_PROP_VISIBLE)<1:break
            if key<0:continue
            s=chr(key).lower() if key<128 else ''
            if s=='a' or key==2424832:m.seek(m.index-1)
            elif s=='d' or key==2555904:m.seek(m.index+1)
            elif s=='w':m.seek(row=m.row-1)
            elif s=='x':m.seek(row=m.row+1)
            elif s==' ':m.next_blank()
            elif s=='g':m.gray=not m.gray
            elif s=='u':m.restore()
            elif s=='s':m.save(csvfile)
            elif key in (8,127,3014656):m.erase()
            if j!=m.index:cv2.setTrackbarPos('Sample',WIN,m.index)
    finally:
        cv2.destroyAllWindows()
        m.save(csvfile)

def main():
    ap=argparse.ArgumentParser(description='独立标注回放的某一行，再运行 C')
    ap.add_argument('input',type=Path,nargs='?',default=DEMO)
    ap.add_argument('--row',type=int,default=87)
    ap.add_argument('--frame',type=int,default=0,help='zero-based sample, not frame_id')
    ap.add_argument('--load',type=Path,help='先前保存的 labels.csv')
    ap.add_argument('--evaluate',action='store_true',help='直接运行已有标注，不开窗口')
    ap.add_argument('--source',default='user.c')
    ap.add_argument('--extra',action='append',default=[])
    ap.add_argument('--out',type=Path,default=HERE/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_labels'))
    args=ap.parse_args()
    if args.evaluate and not args.load:ap.error('--evaluate 要求 --load')
    if args.out.exists() and any(args.out.iterdir()):ap.error('需要新的或空的输出文件夹')
    args.out.mkdir(parents=True,exist_ok=True)
    with Marks(args.input,args.frame,args.row) as m:
        if args.load:m.load(args.load)
        if args.evaluate:m.save(args.out/'labels.csv')
        else:edit(m,args.out)
        if not m.data:
            print('尚未标注任何行，跳过评分。');return
        targets=m.targets()
        if m.key not in m.data:m.seek(*min(m.data))
        m.pending=None;m.cursor=None;m.message='标注已保存。原来的录像未修改。'
        save_image(args.out/'marked.png',m.draw())
    compare(args.input,args.source,args.out,args.extra,pick=sorted(targets)[:16],targets=targets)
    print('标注与报告保存在',args.out)
if __name__=='__main__':main()
