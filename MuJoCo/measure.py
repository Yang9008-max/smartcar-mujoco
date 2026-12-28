"""Offline measurement. Never call or pass these labels inside a student's controller."""
from dataclasses import dataclass
from pathlib import Path
from collections import defaultdict
import csv,json,os
import numpy as np
import cv2
from engine import HEIGHT,WIDTH

class Labels:
    """Project known surface center into the same camera at exposure time.

    For crossings there can be multiple valid white branches. The target here is
    the running direction of this route. It is NOT a segmentation/occlusion mask.
    """
    def __init__(self,car,sensor,monitor):
        self.car=car;self.camid=car.m.camera('onboard').id;self.t=monitor.t
        self.f=float(sensor.K[1,1]);self.k1=sensor.k1
        z=np.zeros(len(self.t.xy));which=self.t.s<self.t.ramp_end+self.t.entry_arc+.04
        z[which]=np.interp(self.t.xy[which,0],self.t.profile[:,0],self.t.profile[:,1],left=0,right=0)
        self.xyz=np.column_stack([self.t.xy,z])
        self.row=np.arange(HEIGHT,dtype=float)
    def label(self,s):
        t=self.t
        row=np.full(HEIGHT,np.nan,dtype='float32')
        if s<-.001:return row
        a=s%t.length
        if a>t.road_length:return row
        i,j=np.searchsorted(t.s,[a+.07,min(t.road_length,a+1.72)])
        if j-i<3:return row
        d=self.car.d
        local=(self.xyz[i:j]-d.cam_xpos[self.camid])@d.cam_xmat[self.camid].reshape(3,3)
        depth=-local[:,2]
        keep=depth>.055
        if not np.any(keep):return row
        x=local[keep,0]/depth[keep];y=-local[keep,1]/depth[keep]
        factor=1.+self.k1*(x*x+y*y)
        u=(WIDTH-1)/2+self.f*x*factor;v=(HEIGHT-1)/2+self.f*y*factor
        # For a ring choose the first forward intersection of each scanline.
        changed=np.where(np.diff(v)>=-.00001)[0]
        if len(changed):n=int(changed[0])+1;u=u[:n];v=v[:n]
        if len(u)<2:return row
        row=np.interp(self.row,v[::-1],u[::-1],left=np.nan,right=np.nan)
        row[(row<0)|(row>WIDTH-1)]=np.nan
        return row.astype('float32')

def area(t,s):
    if s<0:return 'garage'
    a=s%t.length
    if a>t.road_length:return 'gap'
    for key,name in [('cross_s','cross_ns'),('cross_e','cross_ew')]:
        if -.87<a-t.samples[key]<.30:return name
    if a>t.road_length-.66:return 'exit'
    if a<t.stripe_x+.10:return 'zebra'
    if t.ramp_start-.54<=a-t.entry_arc<t.ramp_end+.07:return 'ramp'
    if t.bricks[0][0]-.78<=a-t.entry_arc<=t.bricks[-1][0]+.12:return 'bricks'
    for key,end in [('single','after_single'),('eight','after_eight')]:
        if t.samples[key]-.8<a<t.samples[end]+.12:return key
    return t.tag(s)

def num(x,places=5):return round(float(x),places)
def visible(x):return num(x) if np.isfinite(x) else None
def vision_row(inp,v,label,cost):
    y=int(v.look_y);ref=label[y]
    # Align the scoring zero with the calibration chosen for the supplied C code.
    target=float(ref)-94.0
    return dict(frame_id=int(inp.frame_id),capture_us=int(inp.capture_us),now_us=int(inp.now_us),
        age_ms=num(((int(inp.now_us)-int(inp.capture_us))&0xffffffff)/1000.,3),
        left_mps=num(inp.left_mps),right_mps=num(inp.right_mps),yaw_rate=num(inp.gyro_z),
        measured_steer=num(inp.steer_rad),look=y,threshold=int(v.threshold),
        left=int(v.left[y]),right=int(v.right[y]),mid2=int(v.mid2[y]),valid=int(bool(v.valid)),
        confidence=num(v.confidence),flags=int(v.flags),error_px=num(v.error_px) if v.valid else None,
        target_px=visible(target),residual_px=visible(v.error_px-target) if v.valid else None,
        controller_us=num(cost,2))

def quantile(xs,q):
    data=[float(x) for x in xs if x is not None and np.isfinite(x)]
    return round(float(np.quantile(data,q)),4) if data else None

def report_rows(records):
    if not records:return {}
    def metrics(rows):
        residuals=[abs(r['residual_px']) for r in rows if r['residual_px'] is not None]
        miss=worst=0
        for r in rows:
            miss=miss+1 if not r['valid'] else 0;worst=max(miss,worst)
        n=sum(r['valid'] for r in rows)
        return dict(samples=len(rows),valid=n,valid_pct=round(n*100./len(rows),3),
                    projected_samples=sum(r['target_px'] is not None for r in rows),
                    comparable=len(residuals),abs_px_p50=quantile(residuals,.5),
                    abs_px_p95=quantile(residuals,.95),longest_invalid_samples=worst)
    by_area=defaultdict(list)
    for r in records:by_area[r['area']].append(r)
    result=metrics(records)
    result['by_area']={}
    for k,g in by_area.items():
        m=metrics(g);m.pop('longest_invalid_samples');result['by_area'][k]=m
    result['c_call_us_p95']=quantile([r['controller_us'] for r in records],.95)
    result['age_ms_p95']=quantile([r['age_ms'] for r in records],.95)
    return result

def write_csv(path,rows):
    if not rows:return
    with Path(path).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,list(rows[0]));w.writeheader();w.writerows(rows)
def write_json(path,obj):
    Path(path).write_text(json.dumps(obj,indent=2,ensure_ascii=False,allow_nan=False),encoding='utf8')
def write_pgm(path,gray):
    Path(path).write_bytes(b'P5\n188 120\n255\n'+gray.tobytes())
def save_image(path,rgb):
    # cv2.imwrite through some Windows builds cannot handle non-ASCII file names.
    ok,data=cv2.imencode(Path(path).suffix,cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR))
    if not ok:raise OSError(path)
    Path(path).write_bytes(data.tobytes())

def save_frame(directory,label,rgb,gray,reference,v,rec,panel=None):
    """Use one file format in live mode and fixed-input replay."""
    folder=Path(directory)/'frames';folder.mkdir(exist_ok=True,parents=True)
    save_image(folder/(label+'.png'),rgb)
    write_pgm(folder/(label+'.pgm'),gray)
    save_image(folder/(label+'_lines.png'),overlay(rgb,v,reference,4))
    if panel is not None:save_image(folder/(label+'_panel.png'),panel)
    def opt(x):return '' if not np.isfinite(x) else num(x,3)
    rows=[dict(y=y,left_px=v.left[y],right_px=v.right[y],mid_x2=v.mid2[y],
               projected_center_px=opt(reference[y])) for y in range(HEIGHT)]
    write_csv(folder/(label+'_rows.csv'),rows)
    write_json(folder/(label+'.json'),rec)

def overlay(rgb,v,truth=None,zoom=2):
    out=cv2.resize(rgb,(WIDTH*zoom,HEIGHT*zoom),interpolation=cv2.INTER_NEAREST)
    q=zoom//2
    y=int(v.look_y)*zoom+q
    cv2.line(out,(0,y),(out.shape[1]-1,y),(255,198,58),1)
    for yy in range(2,HEIGHT-1,4):
        cv2.line(out,(94*zoom,yy*zoom),(94*zoom,(yy+2)*zoom),(151,166,180),1)
    def trace(arr,col,divider=1,dashed=False):
        a=np.asarray(arr,dtype=float)/divider
        mask=np.isfinite(a)&(a>=0)&(a<=WIDTH-1)
        # Keep sparse human annotations visible even on a would-be dash gap.
        if dashed and mask.sum()>HEIGHT//3:mask&=(np.arange(HEIGHT)%5)<3
        idx=np.where(mask)[0]
        if not len(idx):return
        pt=np.array([a[idx]*zoom+q,idx*zoom+q]).T.round().astype(np.int32)
        cuts=np.flatnonzero((np.diff(idx)>1)|(np.abs(np.diff(a[idx]))>14))+1
        for p in np.split(pt,cuts):
            if len(p)>1:cv2.polylines(out,[p],False,col,max(1,(zoom+1)//2),cv2.LINE_AA)
            elif len(p):cv2.circle(out,tuple(p[0]),max(1,zoom if dashed else 1),col,-1,cv2.LINE_AA)
    trace(v.left,(16,177,212));trace(v.right,(245,86,68));trace(v.mid2,(13,142,71),2)
    if truth is not None:trace(truth,(175,79,225),1,True)
    if v.valid:
        x=round((94+v.error_px)*zoom)+q
        cv2.circle(out,(max(-40,min(x,WIDTH*zoom+40)),y),max(3,zoom*2),(13,53,43),-1,cv2.LINE_AA)
        cv2.circle(out,(max(-40,min(x,WIDTH*zoom+40)),y),max(2,zoom),(130,251,159),-1,cv2.LINE_AA)
    return out

