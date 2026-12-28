"""把 188×120 的连续字节、原始图像序列和可选车载 CSV 转成可重复的 C 输入。
示例见 实拍回放.md。不会改动源文件、自动缩放图像或从模型生成标签。
"""
from __future__ import annotations
from pathlib import Path
from datetime import datetime
import argparse,csv,math,re
import numpy as np
import cv2
from engine import HERE,WIDTH,HEIGHT
from interface import Inputs,pack
from recording import Recorder

MASK=(1<<32)-1
HALF=1<<31
IMAGES={'.png','.pgm','.bmp','.jpg','.jpeg'}
NAMES=('frame_id','capture_us','now_us')
VALUES=('left_mps','right_mps','gyro_z','gyro_x','gyro_y','accel_x','accel_y','accel_z','steer_rad','beacon_rad')
REQUIRED=(*NAMES,*VALUES[:3])
ALIASES={'yaw_rate':'gyro_z','measured_steer':'steer_rad'}

def _number(text,key):
    try:x=float(text)
    except (TypeError,ValueError) as e:raise ValueError(f'{key} 缺少数值') from e
    if not math.isfinite(x) or abs(x)>np.finfo(np.float32).max:raise ValueError(f'{key} 数值超出范围')
    return x
def _integer(text,key,hi=MASK):
    if not isinstance(text,str) or not text.strip().isdecimal() or not 0<=int(text)<=hi:
        raise ValueError(f'{key} 需要 0～{hi} 范围内的十进制整数')
    return int(text)
def _rows(path,needed,aliases=None):
    with Path(path).open('r',encoding='utf-8-sig',newline='') as handle:
        it=csv.DictReader(handle)
        keys=[(aliases or {}).get(k.strip(),k.strip()) for k in it.fieldnames or ()]
        if len(keys)!=len(set(keys)) or '' in keys:raise ValueError('CSV 有重复列名或空列名')
        missing=set(needed)-set(keys)
        if missing:raise ValueError('CSV 缺少列 '+', '.join(sorted(missing)))
        it.fieldnames=keys
        for r in it:
            if None in r or any(v is None for v in r.values()):raise ValueError(f'CSV 第 {it.line_num} 行列数不符')
            yield it.line_num,r

def sensors(path,hz):
    prev=None
    for line,r in _rows(path,REQUIRED,ALIASES):
        try:
            k={key:_integer(r[key],key) for key in NAMES}
            a,b,c=(k[key] for key in NAMES)
            if ((c-b)&MASK)>=HALF:raise ValueError('拍照时间晚于控制时间或两者不在同一时钟')
            dt=1./hz
            if prev is not None:
                step=(c-prev.now_us)&MASK
                if step==0 or step>=HALF:raise ValueError('控制时间没有向前推进')
                dt=step/1e6
                seq,elapsed=(a-prev.frame_id)&MASK,(b-prev.capture_us)&MASK
                if seq>=HALF or elapsed>=HALF or (seq==0)!=(elapsed==0):
                    raise ValueError('画面编号和曝光时刻不一致，重复帧需同时保留旧编号与曝光时刻')
            if 'dt' in r:
                given=_number(r['dt'],'dt')
                if given<=0 or (prev is not None and abs(given-dt)>max(.000005,.001*dt)):
                    raise ValueError('dt 应为相邻控制时间之差，单位秒')
                dt=given
            k.update({key:_number(r[key],key) for key in VALUES if key in r})
            if 'beacon_valid' in r:
                k['beacon_valid']=_integer(r['beacon_valid'],'beacon_valid',1)
                if k['beacon_valid'] and 'beacon_rad' not in r:raise ValueError('信标有效时需 beacon_rad')
            item=Inputs(dt=dt,**k)
            if item.dt<=0:raise ValueError('dt 太小')
            yield item
            prev=item
        except ValueError as e:raise ValueError(f'传感器 CSV 第 {line} 行，{e}') from e

def labels(path):
    result={}
    if path is None:return result
    for line,r in _rows(path,('sample','row','center_px')):
        try:
            i=_integer(r['sample'],'sample')
            row=_integer(r['row'],'row',HEIGHT-1)
            x=_number(r['center_px'],'center_px')
            if not 0<=x<=WIDTH-1:raise ValueError('参考中点必须在图像内')
            if row in result.setdefault(i,{}):raise ValueError('同一采样同一行有重复参考中点')
            result[i][row]=x
        except ValueError as e:raise ValueError(f'标注 CSV 第 {line} 行，{e}') from e
    return result

def frames(path,fmt='auto',stride=0,header=0):
    path=Path(path)
    if min(stride,header)<0:raise ValueError('行步长和帧头长度不能为负')
    if path.is_dir() or (fmt=='auto' and path.suffix.lower() in IMAGES):
        if fmt!='auto' or stride or header:raise ValueError('格式、步长、帧头选项只适用于连续字节文件')
        def natural(f):return [int(x) if x.isdecimal() else x.lower() for x in re.split(r'([0-9]+)',f.name)]
        files=[path] if path.is_file() else sorted(
            (f for f in path.iterdir() if f.is_file() and f.suffix.lower() in IMAGES
             and not f.stem.lower().endswith(('_lines','_panel','_compare'))),key=natural)
        if not files:raise ValueError('找不到未叠线的相机图像')
        stems=set()
        for p in files:
            if p.stem.casefold() in stems:raise ValueError('同名的不同格式图片会造成重复采样，请只留一种格式')
            stems.add(p.stem.casefold())
            mat=cv2.imdecode(np.frombuffer(p.read_bytes(),np.uint8),cv2.IMREAD_UNCHANGED)
            if mat is None or mat.dtype!=np.uint8 or mat.shape not in ((HEIGHT,WIDTH),(HEIGHT,WIDTH,3)):
                raise ValueError(f'{p.name} 应为 188×120 的 8 位灰度或三通道原图')
            if mat.ndim==2:yield cv2.cvtColor(mat,cv2.COLOR_GRAY2RGB),mat,True
            else:yield cv2.cvtColor(mat,cv2.COLOR_BGR2RGB),cv2.cvtColor(mat,cv2.COLOR_BGR2GRAY),False
        return
    if fmt=='auto' and path.suffix.lower() not in ('.bin','.raw','.gray','.gray8','.y8'):
        raise ValueError('不认识这个文件。裸字节请显式传 --format gray8、rgb24 或 bgr24')
    n=3 if fmt in ('rgb24','bgr24') else 1
    row=WIDTH*n
    stride=stride or row
    if stride<row or stride>65536 or header>16*1024*1024:raise ValueError('检查每行字节数和帧头长度')
    frame_bytes=header+HEIGHT*stride
    count,tail=divmod(path.stat().st_size,frame_bytes)
    if count==0 or tail:raise ValueError(f'每帧 {frame_bytes} 字节，得到 {count} 帧，另有 {tail} 字节。检查宽高、帧头和行步长')
    with path.open('rb') as fh:
        for i in range(count):
            raw=fh.read(frame_bytes)
            if len(raw)!=frame_bytes:raise ValueError(f'读第 {i} 帧时文件长度改变')
            pixels=np.frombuffer(raw,np.uint8,offset=header).reshape(HEIGHT,stride)[:,:row].copy()
            if n==1:yield cv2.cvtColor(pixels,cv2.COLOR_GRAY2RGB),pixels,True
            else:
                rgb=pixels.reshape(HEIGHT,WIDTH,3)
                if fmt=='bgr24':rgb=cv2.cvtColor(rgb,cv2.COLOR_BGR2RGB)
                yield rgb,cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY),False

def convert(path,dest,*,sensor_csv=None,label_csv=None,fmt='auto',hz=30.,stride=0,header=0,fresh_only=False):
    if not 1<=hz<=10000:raise ValueError('检查默认帧率 --hz')
    if fresh_only and not sensor_csv:raise ValueError('--fresh-only 需要传感器记录')
    if fmt not in ('auto','gray8','rgb24','bgr24'):raise ValueError('未知字节格式')
    dest=Path(dest)
    if dest.exists():raise FileExistsError('已有输出文件，请指定新目录')
    marks=labels(label_csv)
    dest.parent.mkdir(parents=True,exist_ok=True)
    camera=frames(path,fmt,stride,header)
    stream=sensors(sensor_csv,hz) if sensor_csv else None
    recorder=Recorder(dest,1)
    total=reads=mono=repeats=dropped=0
    last=pic=None
    try:
        while True:
            if stream is None:
                stamp=total/hz
                inp=pack(total,stamp,stamp,1./hz,{})
            else:
                inp=next(stream,None)
                if inp is None:
                    if next(camera,None) is not None:raise ValueError('图像比传感器 CSV 多，请核对两者对应关系')
                    break
            repeated=last is not None and inp.frame_id==last.frame_id
            if not repeated or not fresh_only:
                current=next(camera,None)
                if current is None:
                    if stream is not None:raise ValueError(f'采样 {total} 缺少图像。只保存新帧时用 --fresh-only')
                    break
                reads+=1
                if repeated and not np.array_equal(current[0],pic[0]):
                    raise ValueError(f'采样 {total} 的编号与上一帧相同，但图像内容变了')
                pic=current
            if last is not None and not repeated:dropped+=((inp.frame_id-last.frame_id)&MASK)-1
            repeats+=int(repeated)
            rgb,gray,is_mono=pic;mono+=int(is_mono)
            target=np.full(HEIGHT,np.nan,dtype=np.float32)
            for row,x in marks.get(total,{}).items():target[row]=x
            recorder.append(rgb,gray,target,inp,'external')
            total+=1;last=inp
        if total==0:raise ValueError('文件中没有可回放的画面')
        if marks and max(marks)>=total:raise ValueError(f'标注超过最后一个控制采样 {total-1}')
        info=dict(samples=total,images_read=reads,gray_samples=mono,duplicates=repeats,skipped_ids=dropped,
                  recorded_sensors=bool(sensor_csv),nominal_hz=hz,labels=sum(map(len,marks.values())))
        recorder.close(info)
        return info
    finally:
        camera.close()
        if stream is not None:stream.close()
        recorder.abort()

def main(argv=None):
    p=argparse.ArgumentParser(description='Import camera log and optional time-aligned sensors for C replay')
    p.add_argument('input',type=Path)
    p.add_argument('--sensors',type=Path,help='CSV with one row per control callback')
    p.add_argument('--labels',type=Path,help='optional CSV with sample,row,center_px')
    p.add_argument('--hz',type=float,default=30.,help='default time base for images without timestamps')
    p.add_argument('--format',choices=('auto','gray8','rgb24','bgr24'),default='auto')
    p.add_argument('--stride',type=int,default=0,help='raw bytes per row, including padding')
    p.add_argument('--header',type=int,default=0,help='bytes to skip at start of each raw frame')
    p.add_argument('--fresh-only',action='store_true',help='one image per fresh frame, retain repeated control samples in CSV')
    p.add_argument('--out',type=Path,default=HERE/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_import'))
    p.add_argument('--source',help='also run this controller and create the analysis page')
    p.add_argument('--extra',action='append',default=[])
    p.add_argument('--pick',action='append',type=int,default=[])
    a=p.parse_args(argv)
    if a.out.exists() and (not a.out.is_dir() or any(a.out.iterdir())):p.error('请指定新的或空的输出目录')
    if (a.extra or a.pick) and not a.source:p.error('--extra 和 --pick 需要 --source')
    if any(i<0 for i in a.pick):p.error('采样从 0 开始')
    dest=a.out/'replay.npz'
    try:info=convert(a.input,dest,sensor_csv=a.sensors,label_csv=a.labels,fmt=a.format,hz=a.hz,
                     stride=a.stride,header=a.header,fresh_only=a.fresh_only)
    except (OSError,ValueError,csv.Error,cv2.error) as e:p.error(str(e))
    print('保存到',dest)
    print('控制采样',info['samples'],'重复',info['duplicates'],'原图',info['images_read'],'标注行',info['labels'])
    if not a.sensors:print('没有传感器 CSV，使用合成时钟，传感器置零。只适合测单帧视觉。')
    if info['gray_samples']:print('灰度输入按原字节保留，RGB 复制灰度，不能据此验证彩色识别。')
    if a.source:
        from replay import compare
        compare(dest,a.source,a.out,a.extra,pick=a.pick or [0],interval=max(1,(info['samples']+39)//40))
        print('分析报告',a.out/'index.html')

if __name__=='__main__':main()

