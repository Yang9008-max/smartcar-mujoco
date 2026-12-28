"""导出仿真或其他 NPZ 片段，作为单片机数据格式样例。每次控制采样一帧。
导出前瞻行的参考点需要显式指定 --row。手工标注与仿真投影须分开使用。
"""
from datetime import datetime
from pathlib import Path
import argparse,csv
import numpy as np
from contextlib import ExitStack
from interface import Inputs,HERE
from replay import clips

def export(src,out,*,rgb=False,row=None,first=0,limit=None):
    src,out=Path(src),Path(out)
    if src.suffix.lower()!='.npz' or not src.is_file():raise ValueError('需要已存在的 NPZ 回放')
    with np.load(src,allow_pickle=False) as data:
        if data['schema'][1]!=1:raise ValueError('抽帧的 dt 不能代表控制间隔。请使用 --save-every 1 记录全帧。')
    if first<0 or (limit is not None and limit<=0) or (row is not None and not 0<=row<120):
        raise ValueError('检查起始采样、数量和行号')
    if out.exists() and (not out.is_dir() or any(out.iterdir())):raise ValueError('请使用新的或空的目录')
    out.mkdir(parents=True,exist_ok=True)
    seq=clips(src)
    count=0
    fields=[name for name,_ in Inputs._fields_]
    with ExitStack() as ctx:
        ctx.callback(seq.close)
        def output_csv(name,cols):
            writer=csv.writer(ctx.enter_context((out/name).open('x',encoding='utf-8',newline='')))
            writer.writerow(cols)
            return writer
        for i,(color,gray,target,inp,_) in enumerate(seq):
            if i<first:continue
            if count==0:
                pixels=ctx.enter_context((out/('rgb24.bin' if rgb else 'gray8.bin')).open('xb'))
                imu=output_csv('sensors.csv',fields)
                if row is not None:ref=output_csv('labels.csv',['sample','row','center_px'])
            pixels.write((color if rgb else gray).tobytes())
            imu.writerow([getattr(inp,k) for k in fields])
            if row is not None and np.isfinite(target[row]) and 0<=target[row]<=187:
                ref.writerow([count,row,float(target[row])])
            count+=1
            if limit is not None and count>=limit:break
    if count==0:raise ValueError('起始采样超出文件范围')
    return count

def main():
    p=argparse.ArgumentParser(description='Export camera frames as packed raw bytes and matching SCInput records')
    p.add_argument('input',nargs='?',type=Path,default=HERE/'reports/user_straight/replay.npz')
    p.add_argument('--out',type=Path,default=HERE/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_raw'))
    p.add_argument('--rgb',action='store_true',help='interleaved RGB24 instead of gray8')
    p.add_argument('--row',type=int,help='optional reference row for labels.csv')
    p.add_argument('--first',type=int,default=0)
    p.add_argument('--limit',type=int)
    a=p.parse_args()
    try:n=export(a.input,a.out,rgb=a.rgb,row=a.row,first=a.first,limit=a.limit)
    except (OSError,ValueError) as e:p.error(str(e))
    print(n,'samples ->',a.out)
if __name__=='__main__':main()

