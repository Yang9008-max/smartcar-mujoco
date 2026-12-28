"""Use the same plain C estimator as the offline lab. See 实拍回放.md."""
from pathlib import Path
from datetime import datetime
from itertools import islice
from statistics import median
import ctypes as C
import argparse
from interface import Controller,HERE,LAB
from measure import write_csv,write_json
from replay import clips,compare

NAMES=['threshold','rows','first','last','far_px','near_px','uncapped_near_px','mid_x2','drift_x2','median_error_mpx']
REASONS=['通过','反差不足','可见双边行太少','路宽不符合直道或遮挡太多','居中或朝向偏差过大','超出宽度模型范围']

def estimate(src,dest,limit=60,replay=False):
    src,dest=Path(src),Path(dest)
    if dest.exists() and (not dest.is_dir() or any(dest.iterdir())):raise ValueError('请指定新的或空的目录')
    if limit<1:raise ValueError('至少要有一张原图')
    dest.mkdir(exist_ok=True,parents=True)
    ctrl=Controller('experiments/width_probe.c',[LAB/'width_fit.c'])
    fn=ctrl.dll.qjty_width_probe
    fn.argtypes=[C.c_void_p,C.POINTER(C.c_int),C.c_int];fn.restype=C.c_int
    buf=(C.c_int*len(NAMES))()
    rows=[];prev_id=None
    seq=clips(src)
    try:
        for sample,(_,g,_,inp,_) in enumerate(islice(seq,limit)):
            if prev_id==inp.frame_id:continue
            prev_id=inp.frame_id
            code=fn(g.ctypes.data,buf,len(buf))
            if code<0 or code>=len(REASONS):raise ValueError('标定函数返回异常')
            rows.append(dict(sample=sample,frame_id=prev_id,status=REASONS[code],**dict(zip(NAMES,buf))))
    finally:seq.close()
    if not rows:raise ValueError('没有图像')
    write_csv(dest/'widths.csv',rows)
    good=[r for r in rows if r['status']==REASONS[0]]
    result=dict(frames=len(rows),accepted=len(good),candidate=False)
    if len(good)*10>=len(rows)*7:
        far,near=[int(median(x[k] for x in good)+.5) for k in ('far_px','near_px')]
        stable=sum(abs(r['far_px']-far)<=4 and abs(r['near_px']-near)<=5 for r in good)
        if stable*10>=len(good)*8:
            result.update(candidate=True,far_px=far,near_px=near,
                center_median=median(x['mid_x2'] for x in good)/2.,
                extrapolate=any(x['uncapped_near_px']>188 for x in good))
            # This is a new file in a fresh directory. Never edit the user's source.
            path=dest/'profile.c'
            with path.open('x',encoding='utf8') as f:
                f.write('/* 仅更改路宽，参考列与前瞻行保持原设置。 */\n')
                f.write(f'#define SC_FAR_PX {far}\n#define SC_NEAR_PX {near}\n#include "user.c"\n')
            print('直道路宽候选',far,near,'px，中心观测',result['center_median'],'px。参考列未自动修改。')
            if result['extrapolate']:print('近处路面超出画面，宽度上限取 188 px，边框仍不算实测边线。')
            if len(good)<8:print('可用图片很少。建议另拍多张平直路段验证。')
            if replay:
                for source,name in [('user.c','before'),(str(path.resolve()),'after')]:
                    compare(src,source,dest/name,pick=[0])
    if not result['candidate']:print('未生成候选值。区分直道与弯道，核对外参、曝光和白路遮挡情况，详见 widths.csv。')
    write_json(dest/'widths.json',result)
    return result

def main():
    p=argparse.ArgumentParser(description='Estimate pixel width from centered and level straight road images')
    p.add_argument('input',type=Path)
    p.add_argument('--limit',type=int,default=60,help='first N samples to inspect')
    p.add_argument('--replay',action='store_true',help='run user.c and the new width-only variant')
    p.add_argument('--out',type=Path,default=HERE/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_width'))
    a=p.parse_args()
    try:r=estimate(a.input,a.out,a.limit,a.replay)
    except (OSError,ValueError) as e:p.error(str(e))
    print('已检查',r['frames'],'帧，通过',r['accepted'],'帧。见',a.out)
    if not r['candidate']:raise SystemExit(2)
if __name__=='__main__':main()

