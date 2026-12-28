"""读取标准场驾驶录像，再用带中间变量导出的相同 C 程序重算并核对全部输出。
python evidence.py
"""
from pathlib import Path
import csv,json,ctypes as C,base64
import numpy as np
from interface import Controller,HERE
from replay import clips
from review import UI

DATA=HERE/'reports/pilot_30'
NAMES='mode side both voteL voteR xL yL rL xR yR rR radius remain end hits seen spacing stripe red wide bottom yaw path blind stale fresh'.split()
def enc(a):
    return base64.b64encode(np.ascontiguousarray(a).tobytes()).decode('ascii')
def examples(source=DATA):
    ctrl=Controller('experiments/explain.c')
    debug=ctrl.dll.pv_evidence;debug.argtypes=[C.c_void_p,C.c_void_p];debug.restype=None
    labels=np.zeros((120,188),np.uint8)
    values=np.zeros(len(NAMES),np.float32)
    with (source/'telemetry.csv').open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
    cases={}
    for i,(rgb,g,ref,inp,region) in enumerate(clips(source/'replay.npz')):
        v,d,_=ctrl.step(g,rgb,inp);r=rows[i]
        if not (inp.frame_id==int(r['frame_id']) and v.flags==int(r['flags']) and v.valid==int(r['valid'])
                and (not v.valid or abs(v.error_px-float(r['error_px']))<.000006)
                and abs(d.steer-float(r['request_rad']))<.000006
                and abs(d.speed-float(r['request_mps']))<.000006 and int(d.stop)==int(r['request_stop'])):
            raise ValueError('Replay differs at '+str(i))
        if r['lap']!='0':continue
        debug(labels.ctypes.data,values.ctypes.data)
        stats={k:round(float(x),6) for k,x in zip(NAMES,values)}
        def save(key,u=94,y=87):
            if key in cases:return
            cases[key]=dict(key=key,i=i,t=round(inp.now_us/1e6,3),u=int(u),v=int(y),rgb=enc(rgb),
              g=enc(g),labels=enc(labels),z=stats,valid=bool(v.valid),
              error=round(v.error_px,3),steer=round(float(d.steer)*180/np.pi,3),flags=int(v.flags))
        if stats['mode']==0 and stats['spacing'] and stats['seen']:save('entry',45,30)
        if region=='zebra' and stats['stripe']>=10:save('zebra',94,72)
        if region=='bricks' and stats['red']>420:
            yy,xx=np.where(labels==3);k=np.argmax(yy-(abs(xx-94)*.1))
            save('brick',xx[k],yy[k])
        if stats['xL'] and not stats['xR'] and stats['voteL']==4 and not stats['both']:
            yy,xx=np.where(labels==4);save('single',np.median(xx),np.median(yy))
        if region=='cross_ns' and stats['wide']>=30 and not v.valid:save('cross')
        if stats['xL'] and stats['xR'] and stats['both']:
            yy,xx=np.where(labels==5);save('eight',np.median(xx),np.median(yy))
        if stats['hits']==4 and stats['end']>0 and stats['mode']==5:
            save('exit',94,round(59.5+101.8598*np.tan(np.arctan2(.28955,stats['end']-.092)-np.deg2rad(29))))
        if stats['mode']==6 and not stats['bottom'] and abs(inp.gyro_z)>1.:save('gap')
        if stats['mode']==7 and 1<=stats['bottom']<10:save('return',94,92)
    if len(rows)!=i+1:raise ValueError('Frame count mismatch')
    names=['single','eight','cross','brick','zebra','entry','exit','gap','return']
    print('Matched',i+1,'samples. Cases:',[(k,q['i']) for k,q in cases.items()])
    missing=set(names)-cases.keys()
    if missing:raise ValueError('Missing examples '+repr(missing))
    return dict(total=len(rows),cases=[cases[k] for k in names])
def main():
    data=examples()
    raw=json.dumps(data,ensure_ascii=False,separators=(',',':'),allow_nan=False)
    page=(UI/'evidence.tpl').read_text('utf8').replace('/*THEME*/',(UI/'theme.css').read_text('utf8'))
    page=page.replace('/*CODE*/',(UI/'evidence.js').read_text('utf8')).replace('/*DATA*/',raw)
    (HERE/'相机识别过程.html').write_text(page,'utf8')
if __name__=='__main__':main()

