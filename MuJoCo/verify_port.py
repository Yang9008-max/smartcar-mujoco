"""Compare two independent compilations on the same raw stream. No labels enter C."""
import argparse, csv, json, time
from datetime import datetime
import ctypes as C
from pathlib import Path
from board_port import HERE, NativePort, ArmPort, Cal, Target, test_cal, clean_input, build, ENTRY
from interface import Controller, Output, Inputs
from replay import clips
from measure import write_json

DEFAULT=HERE/'reports/transfer/mono_standard/replay.npz'
def checks(port):
    import numpy as np
    g=np.empty((120,188),'uint8');g[:,:94]=36;g[:,94:]=198
    rgb=np.repeat(g[:,:,None],3)
    def read(t=0,idx=0,dt=.034,age=0,velocity=0.,capture=None):
        i=Inputs(frame_id=idx,now_us=t,capture_us=t-age if capture is None else capture,
                 left_mps=velocity,gyro_y=0,accel_z=9.81,dt=dt)
        return port.invoke(g,rgb,i)
    done=[]
    def check(key,b):
        if not b:raise AssertionError(key)
        done.append(key)
    port.reset()
    def stopped(v,n):
        return v.fault==n and v.target.brake==1 and v.target.servo_us==0 and not v.target.left_mps and not v.target.right_mps
    check('stale camera',stopped(read(100001,age=100000),5))
    check('latch',stopped(read(133001,1),5))
    port.reset()
    check('invalid sensor',stopped(read(velocity=float('nan')),3))
    port.reset();read(20,4)
    check('nonmonotone frame',stopped(read(34020,3),5))
    port.reset();read(0,10)
    check('duplicate ID with forged new timestamp',stopped(read(34000,10),5))
    port.reset();read()
    check('dt mismatch',stopped(read(30000,1),4))
    port.reset();read()
    check('expired control',stopped(read(96000,1),7))
    port.reset();read()
    check('one duplicate allowed',read(34000,0,age=34000).fault==0)
    check('exposure timeout',stopped(read(102000,0,dt=.068,age=102000),5))
    port.reset()
    check('time and frame wrap',read(2**32-20000,2**32-1).fault==0 and read(14000,0).fault==0)
    port.reset()
    check('camera unplugged',stopped(port.invoke(None,None,Inputs(dt=.034)),5))
    bad=test_cal();bad.center_us=bad.right_us
    check('refuse incomplete calibration',port.begin(bad)==2 and stopped(read(),2))
    if isinstance(port,NativePort):
        lib=port.dll
        lib.qj_disarm();check('power off',stopped(read(),1))
        def mix(d,c=None):
            c=c or test_cal();u=Target()
            if lib.qj_mix(C.byref(c),C.byref(d),C.byref(u)):raise AssertionError('mix')
            return u
        v=mix(Output(.6,0,0))
        check('straight',v.left_mps==v.right_mps and v.servo_us==1500)
        a=mix(Output(.6,.3,0));b=mix(Output(.6,-.3,0))
        check('left/right wheel sign',a.left_mps<a.right_mps and a.servo_us>1500 and b.right_mps==a.left_mps and b.servo_us<1500)
        c=test_cal();c.left_us,c.right_us=c.right_us,c.left_us
        check('reversed servo',mix(Output(.6,.3,0),c).servo_us==b.servo_us)
        m=mix(Output(2,.3,0));check('ratio when clipped',m.limited and abs(m.right_mps-1.2)<1.e-5 and abs(m.left_mps/m.right_mps-a.left_mps/a.right_mps)<1.e-5)
        v=mix(Output(.6,.9,0));check('steering clip',v.servo_us==1900 and v.limited)
        v=mix(Output(.7,-.2,1));check('brake priority',v.brake and not v.left_mps and not v.right_mps)
        f=lib.qj_mps;f.argtypes=[C.c_int32,C.c_float,C.c_uint32];f.restype=C.c_float
        z=lib.qj_rad_s;z.argtypes=[C.c_float];z.restype=C.c_float
        check('tick direction / time',abs(f(-4,-.001,8000)-.5)<1e-6 and np.isnan(f(2,1.,0)))
        check('rad/s',abs(z(180)-np.pi)<1e-6)
    port.reset()
    return done

def compare(src,out,arm=True,limit=None,name=ENTRY,extra=(),gray=True):
    out=Path(out);out.mkdir(parents=True,exist_ok=True)
    n=NativePort(build(False,name,extra,gray),gray=gray)
    passed={'native':checks(n)}
    a=None
    if arm:
        a=ArmPort(build(True,name,extra,gray),gray=gray)
        passed['arm']=checks(a)
    desktop=Controller(name,extra)
    n.reset();length=0;total=0;drive_fault=0
    t0=time.perf_counter()
    maxima={};sums={};first={}
    with (out/'delta.csv').open('w',newline='',encoding='utf-8-sig') as f:
        for i,(rgb,g,_,s,_) in enumerate(clips(Path(src))):
            if limit and i>=limit:break
            clean=clean_input(s)
            v,cmd,cost=desktop.step(g,rgb,clean)
            x=n.invoke(g,rgb,clean)
            y=a.invoke(g,rgb,clean) if arm else x
            native_equal=bytes(v)==bytes(x.vision) and (cmd.speed,cmd.steer,cmd.stop)==(x.request.speed_mps,x.request.steer_rad,bool(x.request.stop))
            p,q=x.vision,y.vision
            diff=dict(bridge_mismatch=int(not native_equal),fault=int(bool(x.fault or y.fault)))
            if arm:
                diff.update(edge_cells=sum(b!=c for key in ('left','right','mid2') for b,c in zip(getattr(p,key),getattr(q,key))),
                        flags=int(p.flags!=q.flags),valid=int(p.valid!=q.valid),threshold=int(p.threshold!=q.threshold),
                        row=int(p.look_y!=q.look_y),error_px=abs(p.error_px-q.error_px),confidence=abs(p.confidence-q.confidence),
                        speed_mps=abs(x.request.speed_mps-y.request.speed_mps),steer_rad=abs(x.request.steer_rad-y.request.steer_rad),
                        stop=int(x.request.stop!=y.request.stop),left_mps=abs(x.target.left_mps-y.target.left_mps),
                        right_mps=abs(x.target.right_mps-y.target.right_mps),pulse_us=abs(x.target.servo_us-y.target.servo_us),
                        limited=int(x.target.limited!=y.target.limited),brake=int(x.target.brake!=y.target.brake))
            if not i:
                w=csv.writer(f);w.writerow(['sample','frame_id','time_us','native_fault','arm_fault' if arm else 'mirror_fault',*diff])
            w.writerow([i,s.frame_id,s.now_us,x.fault,y.fault,*diff.values()])
            for k,d in diff.items():
                maxima[k]=max(d,maxima.get(k,0))
                sums[k]=sums.get(k,0)+int(d>0)
                if d and k not in first:first[k]=i
            length+=1;total+=int(bytes(x)==bytes(y));drive_fault+=int(bool(x.fault or y.fault))
            if i>0 and not i%1000:print('compared',i,flush=True)
    if not length:raise ValueError('No samples')
    ok=(not drive_fault and not maxima['bridge_mismatch'] and (not arm or
        not any(maxima[k] for k in ('valid','edge_cells','flags','threshold','row','stop','brake','limited'))
        and max(maxima[k] for k in ('speed_mps','steer_rad','left_mps','right_mps'))<=.0001
        and maxima['pulse_us']<=1 and maxima['error_px']<=.001 and maxima['confidence']<=.0001))
    report=dict(samples=length,controller=str(name),input=Path(src).name,gray_only=gray,arm=arm,
                sections=a.sections if arm else None,arm_identical=total if arm else None,checks=passed,
                max_delta=maxima,changed_samples=sums,first_changed=first,within_test_tolerances=bool(ok),
                elapsed_host_s=round(time.perf_counter()-t0,2))
    write_json(out/'audit.json',report)
    print(json.dumps({k:v for k,v in report.items() if k!='checks'},ensure_ascii=False))
    return report

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('input',type=Path,nargs='?',default=DEFAULT)
    ap.add_argument('--out',type=Path,default=HERE/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_port'))
    ap.add_argument('--native',action='store_true')
    ap.add_argument('--source',default=ENTRY)
    ap.add_argument('--extra',action='append',default=[])
    ap.add_argument('--limit',type=int)
    args=ap.parse_args()
    r=compare(args.input,args.out,not args.native,args.limit,args.source,args.extra,args.source==ENTRY)
    if not r['within_test_tolerances']:raise SystemExit('Review audit.json and delta.csv')

