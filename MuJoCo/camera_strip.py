"""Store lossless on-board Gray8 tiles and the actual C row arrays at every vision update."""
from pathlib import Path
import numpy as np
import cv2,base64,json,csv
from panel import pilot_stage

class CameraLog:
    def __init__(self,folder):
        self.folder=Path(folder)/'camera'
        self.folder.mkdir(exist_ok=True,parents=True)
        self.plane=np.zeros((8*120,8*188),'uint8')
        self.rows=[];self.xy=bytearray()
    def push(self,g,v,r):
        i=len(self.rows);y,x=divmod(i%64,8)
        self.plane[y*120:y*120+120,x*188:x*188+188]=g
        self.rows.append([int(r['frame_id']),float(r['age_ms']),int(v.look_y),int(v.threshold),
                          float(v.error_px) if v.valid else None,float(v.confidence),pilot_stage(v.flags)])
        for field in ('left','right','mid2'):
            self.xy.extend(np.asarray(getattr(v,field),dtype='<i2').tobytes())
        if i%64==63:self.flush()
    def flush(self):
        i=(len(self.rows)-1)//64
        ok,b=cv2.imencode('.png',self.plane,[cv2.IMWRITE_PNG_COMPRESSION,2])
        if not ok:raise RuntimeError('cannot encode camera page')
        (self.folder/f'{i:04d}.png').write_bytes(b)
        self.plane.fill(0)
    def finish(self):
        if len(self.rows)%64:self.flush()
        data=dict(rows=self.rows,edges=base64.b64encode(self.xy).decode('ascii'))
        (self.folder/'frames.json').write_text(json.dumps(data,ensure_ascii=False,separators=(',',':')),'utf8')

def pack(folder,arm=False):
    from board_port import NativePort,ArmPort,build,test_cal,FIELD,SPORT,ENTRY,OUT,PCB,EXPLORE,PACE
    from replay import clips
    report=json.loads((folder/'summary.json').read_text('utf8'))
    source=report['source']
    if source not in (ENTRY,SPORT,FIELD,PCB,EXPLORE,PACE):raise ValueError('Only bundled grayscale controllers')
    if report['run']['save_every']!=1:raise ValueError('requires all input frames')
    cal=test_cal()
    if source in (FIELD,SPORT,PCB,EXPLORE,PACE):cal.wheel_limit_mps=4.7
    from pace_profiles import recorded
    params=recorded(folder) if source==PACE else ()
    p=(ArmPort if arm else NativePort)(build(arm,name=source,defines=params,dest=OUT/'camera' if arm else None),cal)
    camera=CameraLog(folder)
    with (folder/'telemetry.csv').open(encoding='utf-8-sig') as f:
        for r,(rgb,g,_,s,_) in zip(csv.DictReader(f),clips(folder/'replay.npz'),strict=True):
            v,d,cost=p.step(g,rgb,s)
            if (v.flags!=int(r['flags']) or v.valid!=int(r['valid']) or v.threshold!=int(r['threshold'])
                or v.look_y!=int(r['look']) or (v.valid and abs(float(r['error_px'])-v.error_px)>.002)
                or int(p.last.target.servo_us)!=int(r['servo_us']) or int(s.frame_id)!=int(r['frame_id'])):
                raise AssertionError('recompiled controller does not match recording at '+str(s.frame_id))
            camera.push(g,v,r)
    camera.finish()
    print(folder,len(camera.rows),'matched input, row, threshold, state, error and pulse')
    from dashboard import dashboard
    dashboard(folder)
if __name__=='__main__':
    import argparse
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('folder',type=Path);a.add_argument('--arm',action='store_true')
    args=a.parse_args();pack(args.folder,args.arm)

