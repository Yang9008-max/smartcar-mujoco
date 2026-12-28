"""相机黑屏后，比较同一次行驶的停车距离。只验证事故工况，不能计为完赛。"""
from pathlib import Path
import ctypes as C
import argparse,hashlib
import numpy as np
from pace_suite import ROOT,read,fingerprint
from board_port import NativePort,PACE,build,Cal,Inputs,Result
from sport_tests import bench
from power_board import REF
from measure import write_csv,write_json

EXTRA=Path(__file__).resolve().with_name('stop_lab.c')
class StopState(C.Structure):
    _fields_=[('last_mps',C.c_float),('braking',C.c_uint32)]
class StopPort(NativePort):
    def __init__(self):
        self.rate=0.
        super().__init__(build(name=PACE,extra=(EXTRA,)))
        self.apply=self.dll.stop_lab_step
        self.apply.argtypes=[C.POINTER(k) for k in (StopState,Cal,Inputs,Result)]+[C.c_float]
        self.apply.restype=C.c_uint32
    def begin(self,c):
        self.state=StopState()
        self.commands=[]
        return super().begin(c)
    def invoke(self,g,rgb,s):
        r=super().invoke(g,rgb,s)
        if self.rate:
            err=self.apply(C.byref(self.state),C.byref(self.cal),C.byref(s),C.byref(r),self.rate)
            if err!=r.fault:raise ValueError(err)
        self.commands.append((int(s.now_us),int(r.vision.flags),float(r.request.speed_mps),int(r.request.stop)))
        return r

def evaluate(out):
    out.mkdir(parents=True,exist_ok=True)
    port=StopPort()
    rows=[];history=[];key=fingerprint()
    code=hashlib.sha256(EXTRA.read_bytes()).hexdigest()
    # At 6 s the car is on a straight before the first turn. At 6.4 s there
    # is less room. A further negative test starts with the car already turning.
    tests=[(6.,[0.,3.7,4.35]),(6.4,[0.,3.7,4.35]),(8.3,[0.,3.7,4.35])]
    for when,rates in tests:
        common=None
        for rate in rates:
            tag='loss_%04d_%03d'%(round(when*100),round(rate*100))
            port.rate=rate
            dest=out/tag
            r=bench(port,['--blackout-at',str(when),'--blackout-for','.3','--duration','16'],tag,
                    realistic=True,circuit_file=str(REF),driver=PACE,save=dest)
            with np.load(dest/'motor_log.npz') as obj:d=dict(zip(obj['columns'],obj['data'].T))
            t=d['t_s'];v=d['body_mps']
            count=next(i for i,c in enumerate(port.commands) if c[1]&(1<<14))
            detected=port.commands[count][0]*1.e-6
            i=int(np.searchsorted(t,detected-1.e-7))
            xy=np.column_stack((d['x_m'],d['y_m']))
            prefix=np.column_stack((xy,v,d['gyro_z'],d['left_ticks'],d['right_ticks']))[:i]
            if common is None:common=prefix
            else:assert np.array_equal(common,prefix)
            speeds=port.commands[count:]
            assert all(a[2]+1.e-6>=b[2] for a,b in zip(speeds,speeds[1:]))
            parked=next((j for j in range(i,len(t)-99) if max(abs(v[j:j+100]))<=.03),None)
            # Report contacts explicitly. An impact is not a successful brake test.
            stop=parked if parked is not None else len(t)-1
            delta=np.r_[0.,np.linalg.norm(np.diff(xy[i:],axis=0),axis=1)].cumsum()
            dist=round(float(delta[stop-i]),4) if parked is not None else None
            stage=('contact' if r['contacts'] else 'boundary' if r['end']=='BOUNDARY' else
                   'not_stopped' if parked is None else 'lost_load' if r['unloaded_wheel_ms'] else
                   'slip' if r['slip_events'] else 'alarm' if r['alarms'] else 'fault' if r['fault'] else 'stopped')
            rows.append(dict(case=tag,blackout_s=when,command_rate_mps2=rate or 1.65,
                        detect_s=round(detected,5),speed_mps=round(float(v[i]),5),
                        stopped_s=round(float(t[stop]),5) if parked is not None else None,
                        travel_m=dist,result=stage,end=r['end'],contacts=r['contacts'],
                        unloaded_wheel_ms=r['unloaded_wheel_ms'],slip_events=r['slip_events'],
                        peak_pack_A=r['peak_A'],alarms=r['alarms'],penalty_s=r['penalty_s']))
            for j in range(i,len(t),5):
                history.append(dict(case=tag,t_s=round(float(t[j]),4),distance_m=round(float(delta[j-i]),5),
                                    speed_mps=round(float(v[j]),5)))
            print(tag,stage,dist,r['contacts'],r['unloaded_wheel_ms'],r['slip_events'],flush=True)
            assert key==fingerprint() and code==hashlib.sha256(EXTRA.read_bytes()).hexdigest()
            write_json(out/'summary.json',dict(build=key,extra_c=code,rows=rows))
            write_csv(out/'tests.csv',rows);write_csv(out/'history.csv',history)
    return rows

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,default=ROOT/'stopping')
    evaluate(parser.parse_args().out)

