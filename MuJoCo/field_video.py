"""Real-road video audit with the unmodified single-image path from board_gray.c.
No frame generates wheel commands, odometry or IMU data. Labels are only read for scoring.
"""
from pathlib import Path
import argparse,csv,hashlib
import cv2 as cv
import numpy as np
from board_port import HERE,NativePort,ArmPort
from measure import write_csv,write_json,write_pgm
DATA=HERE/'examples'/'road_video'
EXPECTED={
 'tilted':('倾斜30°测试.mp4','876a1169cc606d0f46e9b321e260905c60e3dc034297c78ee0bb62a5b7be7fd6',5018),
 'flat':('未倾斜测试.mp4','c614e401e3aad9979e5c423e319914f9fa3e85f35deab5300ddd7abc4d2ff26d',1653)}
SOURCE='https://github.com/HaliFax-Desk/SmartCar21-Loongson/tree/c5aecf69b44dd5525ccc8a2fe9a0d6d008db0dc1/LineDetect/Camera_recode'
def decode(clip,path,frames):
    if not path:
        for k in sorted(frames):
            name=DATA/(clip+'_%04d.pgm'%k)
            b=name.read_bytes()
            if not b.startswith(b'P5\n188 120\n255\n'):raise ValueError(name)
            yield k,np.frombuffer(b,dtype='uint8',offset=15).reshape((120,188))
        return
    expected=EXPECTED[clip]
    if hashlib.sha256(path.read_bytes()).hexdigest()!=expected[1]:
        raise ValueError('视频不匹配，禁止按旧帧号套标签。自己的片子请改用 import_log.py。')
    cap=cv.VideoCapture(str(path));i=0
    try:
        if not cap.isOpened():raise OSError(path)
        while True:
            ok,img=cap.read()
            if not ok:break
            if img.shape!=(480,640,3):raise ValueError(img.shape)
            g=cv.cvtColor(img,cv.COLOR_BGR2GRAY)
            g=np.ascontiguousarray(cv.resize(g,(188,141),interpolation=cv.INTER_AREA)[10:130])
            if i in frames:write_pgm(DATA/(clip+'_%04d.pgm'%i),g)
            yield i,g;i+=1
        if i!=expected[2]:raise ValueError('视频解码提前结束')
    finally:cap.release()
def stats(checks):
    def desc(values):
        a=np.abs(np.array(values))
        if len(a)==0:return dict(count=0,mae_px=None,p95_px=None)
        return dict(count=len(a),mae_px=round(float(a.mean()),3),p95_px=round(float(np.quantile(a,.95)),3),
                    within5=int((a<=5).sum()),worst_px=float(a.max()))
    result={}
    for side in ('left','right'):
        v=[q for q in checks if q[side]>=0]
        errors=[q['det_'+side]-q[side] for q in v if q['det_'+side]>=0]
        a=[q for q in checks if q[side]==-1]
        result[side]=dict(visible=len(v),missed=len(v)-len(errors),not_visible=len(a),estimated_on_missing=sum(q['det_'+side]>=0 for q in a),**desc(errors))
    pairs=[q for q in checks if min(q['left'],q['right'])>=0]
    errors=[q['mid_error_px'] for q in pairs if q['mid_error_px'] is not None]
    result['mid']=dict(annotated=len(pairs),not_reported=len(pairs)-len(errors),**desc(errors))
    return result

def main(args):
    base=args.out
    base.mkdir(exist_ok=True,parents=True)
    driver=NativePort()
    arm=ArmPort() if args.arm else None
    rows=[];checked=[];comparisons=[];meta={}
    labels=list(csv.DictReader((DATA/'labels.csv').open(encoding='utf-8-sig')))
    for clip,(name,sha,n) in EXPECTED.items():
        index={}
        for f in labels:
            if f['clip']!=clip:continue
            q={k:int(f[k]) for k in f if k!='clip'}
            if q['frame']!=int(n*(q['sample']+.5)/32):raise ValueError(q)
            index.setdefault(q['frame'],[]).append(q)
        if len(index)!=32:raise ValueError('labels')
        count=valid=0
        for k,g in decode(clip,getattr(args,clip),index):
            v=driver.probe(g);count+=1;valid+=int(bool(v.valid))
            r=dict(clip=clip,frame=k,threshold=v.threshold,valid=v.valid,error_px=v.error_px if v.valid else None)
            for y in (42,87):
                r.update({f'left_{y}':v.left[y],f'right_{y}':v.right[y],f'mid2_{y}':v.mid2[y]})
            rows.append(r)
            if k not in index:continue
            if arm:
                u=arm.probe(g)
                comparisons.append(dict(clip=clip,frame=k,same_edges=int(u.left[:]==v.left[:] and u.right[:]==v.right[:] and u.mid2[:]==v.mid2[:]),
                    same_flags=int(v.valid==u.valid and v.threshold==u.threshold and v.flags==u.flags),delta_px=abs(v.error_px-u.error_px),
                    byte_match=int(bytes(u)==bytes(v))))
            for q in index[k]:
                y=q['row'];l=q['left'];h=q['right'];mid=v.mid2[y]/2 if v.mid2[y]>=0 else None
                err=mid-.5*(l+h) if min(l,h)>=0 and mid is not None else None
                checked.append(dict(clip=clip,**q,det_left=v.left[y],det_right=v.right[y],det_mid=mid,mid_error_px=err))
        meta[clip]=dict(file=name,sha256=sha,frames=count,valid_87=valid,rows={
            str(y):stats([q for q in checked if q['clip']==clip and q['row']==y]) for y in (42,87)})
        print(clip,count,valid,[meta[clip]['rows'][y]['mid'] for y in ('42','87')])
    assert len(checked)==128
    report=dict(source=SOURCE,clips=meta,combined=stats(checked),manual_rows=len(checked))
    if arm:
        assert len(comparisons)==64
        report['arm']=dict(tested=len(comparisons),byte_match=sum(q['byte_match'] for q in comparisons),edge_match=sum(q['same_edges'] for q in comparisons),
                           max_delta_px=max(q['delta_px'] for q in comparisons))
        write_csv(base/'arm.csv',comparisons)
        assert all(q['same_edges'] and q['same_flags'] and q['delta_px']<1e-4 for q in comparisons)
    write_csv(base/'observations.csv',rows)
    write_csv(base/'labels_checked.csv',checked)
    write_json(base/'analysis.json',report)
    print(report['combined'],report.get('arm'))
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=HERE/'runs'/'real_samples')
    p.add_argument('--arm',action='store_true')
    for k in EXPECTED:p.add_argument('--'+k,type=Path)
    main(p.parse_args())

