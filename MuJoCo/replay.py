"""Replay identical RGB/gray frames and associated sensors through a C99 DLL.
Outputs from this script DO NOT modify the trajectory of an already recorded run.
"""
from pathlib import Path
import ctypes as C
import numpy as np
import cv2
import argparse
from datetime import datetime
from measure import *
from engine import WIDTH,HEIGHT
from interface import Controller,pack,Inputs,HERE
from recording import chunks,import_info

def clips(src):
    if src.suffix.lower()=='.npz':
        for rgb,gray,labels,inputs,areas in chunks(src,report=True):
            if inputs.dtype!=np.uint8 or inputs.shape[1:]!=(C.sizeof(Inputs),) or len(set(map(len,[rgb,gray,labels,inputs,areas])))!=1:
                raise ValueError('Malformed replay or wrong ABI')
            if labels.shape[1:]!=(HEIGHT,):raise ValueError('Bad label size')
            for i in range(len(rgb)):
                inp=Inputs.from_buffer_copy(inputs[i])
                if not np.isfinite([inp.dt,inp.gyro_z,inp.left_mps,inp.right_mps]).all() or inp.dt<=0:
                    raise ValueError('Corrupt sensors or invalid dt')
                yield rgb[i],gray[i],labels[i],inp,str(areas[i])
    else:
        # For external stills, neutral IMU/encoders and a synthetic 30 Hz clock.
        # A folder should contain only the unmarked source frames to be compared.
        files=[src] if src.is_file() else sorted(p for p in src.iterdir() if
             p.suffix.lower() in ('.png','.jpg','.bmp','.jpeg','.pgm') and
             not p.stem.endswith(('_lines','_panel')) and
             not (p.suffix.lower()=='.pgm' and p.with_suffix('.png').exists()))
        if not files:raise ValueError('No camera frames found')
        for i,p in enumerate(files):
            bgr=cv2.imdecode(np.frombuffer(p.read_bytes(),np.uint8),cv2.IMREAD_COLOR)
            if bgr is None:raise ValueError('Cannot decode '+str(p))
            rgb=cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB)
            if rgb.shape[:2]!=(HEIGHT,WIDTH):
                raise ValueError(f'{p.name}: expected 188x120. Crop or calibrate deliberately before replay.')
            gray=cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY)
            t=i/30
            yield rgb,gray,np.full(HEIGHT,np.nan),pack(i,t,t,1./30,{}),'external'

def compare(src,source,out,extra=(),lib=None,interval=0,pick=(),failures=True,targets=None):
    ctrl=Controller(source,extra,lib)
    out=Path(out);out.mkdir(parents=True,exist_ok=True)
    results=[];requested=set(pick);shots={};worst={};lost={}
    def snapshot(index,rgb,gray,labels,v,r):
        stem=f'f{index:05d}'
        if index not in shots:
            save_frame(out,stem,rgb,gray,labels,v,r);shots[index]=stem
    for n,(rgb,gray,labels,inp,category) in enumerate(clips(Path(src))):
        # A human test is blind. Never fill an unmarked row with model geometry.
        if targets is not None:
            labels=np.full(HEIGHT,np.nan,dtype=np.float32)
            for row,x in targets.get(n,{}).items():labels[row]=x
        v,d,us=ctrl.step(gray,rgb,inp)
        r=vision_row(inp,v,labels,us)
        r.update(ctrl.return_trace())
        r.update(area=category,request_mps=num(d.speed),request_rad=num(d.steer),request_stop=int(d.stop))
        results.append(r)
        if n in requested or (interval and n%interval==0):snapshot(n,rgb,gray,labels,v,r)
        if failures:
            err=r['residual_px']
            if err is not None and (category not in worst or abs(err)>worst[category][0]):
                worst[category]=(abs(err),(n,rgb.copy(),gray.copy(),labels.copy(),v,r))
            if not v.valid and category not in lost:
                lost[category]=(n,rgb.copy(),gray.copy(),labels.copy(),v,r)
    if not results:raise ValueError('No samples in replay')
    if targets is not None and max(targets,default=-1)>=len(results):
        raise ValueError('标注的 sample 超出回放范围')
    for peak,entry in worst.values():snapshot(*entry)
    for entry in lost.values():snapshot(*entry)
    if requested-set(shots):raise IndexError(f'Index outside 0..{len(results)-1}')
    summary=report_rows(results)
    if targets is not None:
        summary['manual']=dict(samples=len(targets),rows=sum(map(len,targets.values())),
                               linked=(out/'labels.csv').is_file())
    if Path(src).suffix.lower()=='.npz':
        info=import_info(src)
        if info is not None:summary['imported']=info
    summary.update(source=Path(source).name if not lib else Path(lib).name,library=ctrl.file.name,kind='replay_only',data=Path(src).name,
        snapshots=[shots[n] for n in sorted(shots)],worst={tag:dict(index=row[0],abs_px=peak) for tag,(peak,row) in worst.items()})
    write_json(out/'summary.json',summary);write_csv(out/'predictions.csv',results)
    from review import report
    report(out,summary,results)
    print(Path(source).name,'frames',len(results),'valid %',summary['valid_pct'],
       'compared',summary['comparable'],'P95 px',summary['abs_px_p95'])
    return results
if __name__=='__main__':
    a=argparse.ArgumentParser(description='A/B replay without moving the car')
    a.add_argument('input',type=Path,nargs='?',default=HERE/'reports/shadow_30/replay.npz')
    a.add_argument('--source',default='user.c')
    a.add_argument('--extra',action='append',default=[])
    a.add_argument('--lib')
    a.add_argument('--labels',type=Path,help='replace all references with sample,row,center_px CSV labels')
    a.add_argument('--out',default=HERE/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_replay'))
    a.add_argument('--overlay-every',type=int,default=0)
    a.add_argument('--pick',action='append',type=int,default=[],help='save a specific zero-based sample, repeatable')
    a.add_argument('--no-examples',action='store_true',help='omit automatic per-area worst and first invalid snapshots')
    args=a.parse_args()
    if args.lib and (args.source!='user.c' or args.extra):a.error('--lib and sources are mutually exclusive')
    if args.overlay_every<0 or any(n<0 for n in args.pick):a.error('negative sampling option')
    from import_log import labels
    compare(args.input,args.source,args.out,args.extra,args.lib,args.overlay_every,args.pick,not args.no_examples,
            targets=labels(args.labels) if args.labels else None)
    print('Report:',Path(args.out)/'index.html')

