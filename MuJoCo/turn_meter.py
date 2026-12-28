"""把相同的 C 旁路计算应用于 telemetry.csv 或实拍 sensors.csv，逐帧对照运动和视觉曲率。"""
import argparse,csv,ctypes as C,math
from pathlib import Path
from statistics import median
import numpy as np
from board_port import NativePort,build,PACE,HERE,Inputs
from measure import write_csv,write_json

class Measurement(C.Structure):
    _fields_=[(s,C.c_float) for s in ('mps','yaw','curvature','lat','travel')]

def compile_meter():
    lib=NativePort(build(name=PACE,extra=(HERE/'turn_meter.c',))).dll
    link=lib.qj_turn_meter
    link.argtypes=[C.POINTER(Inputs),C.c_float,C.POINTER(Measurement)]
    link.restype=C.c_uint
    return link

def table(f):
    with f.open(encoding='utf-8-sig') as stream:return list(csv.DictReader(stream))
def timestamp(raw):
    u=int(raw)
    if not 0<=u<2**32:raise ValueError('时间戳应为 uint32 微秒')
    return u

def measure(rows,offset=None,trace=None,link=None):
    if not rows:raise ValueError('传感器日志为空')
    if trace is not None and len(trace)!=len(rows):raise ValueError('帧数不对应')
    times=[0.]
    last=timestamp(rows[0]['now_us'])
    for row in rows[1:]:
        t=timestamp(row['now_us']);dt=(t-last)&0xffffffff
        if dt==0 or dt>2**31:raise ValueError('时间戳重复或倒退')
        times.append(times[-1]+dt*1e-6);last=t
    if offset is None:
        still=[r for r,t in zip(rows,times) if t<=.6+1.e-8]
        if len(still)<12 or times[len(still)-1]<.45 or any(
                abs(float(r['left_mps']))>.03 or abs(float(r['right_mps']))>.03 or
                abs(float(r['gyro_z']))>.1 for r in still):
            raise ValueError('需要开头静止约 0.6 s 的数据，或用 --bias 指定实测零偏，单位 rad/s')
        offset=median(float(r['gyro_z']) for r in still)
    if not math.isfinite(offset):raise ValueError('无效的陀螺仪零偏')
    link=link or compile_meter()
    result=[]
    for i,(sec,r) in enumerate(zip(times,rows)):
        inp=Inputs()
        inp.capture_us=timestamp(r['capture_us']);inp.now_us=timestamp(r['now_us'])
        inp.left_mps=float(r['left_mps']);inp.right_mps=float(r['right_mps'])
        inp.gyro_z=float(r['gyro_z']);m=Measurement()
        status=link(C.byref(inp),offset,C.byref(m))
        if not status&1:raise ValueError('无效数据，第 %d 条'%(i+1))
        if trace is not None and (int(r['frame_id'])!=int(trace[i]['frame_id']) or
                                  abs(sec-float(trace[i]['t_s']))>.0005):
            raise ValueError('传感器和调速回放时间不匹配')
        visual=trace[i] if trace else {}
        a=float(r['accel_y']) if r.get('accel_y') else None
        if a is not None and not math.isfinite(a):raise ValueError('非有限值 accel_y')
        result.append(dict(t_s=round(sec,6),frame_id=int(r['frame_id']),
            image_age_ms=round(((inp.now_us-inp.capture_us)&0xffffffff)*.001,3),
            travel_mm=round(1000*m.travel,4) if status&4 else None,
            speed_est_mps=round(m.mps,6),yaw_rad_s=round(m.yaw,6),
            k_motion_signed_inv_m=round(m.curvature,6) if status&2 else None,
            ay_est_mps2=round(m.lat,6),imu_ay_mps2=round(a,6) if a is not None else None,
            k_vision_abs_inv_m=float(visual['k_inv_m']) if visual and float(visual['k_inv_m'])>0 else None,
            speed_request_mps=visual.get('request_mps'),area_for_review=visual.get('area')))
    return offset,result

def run(file,out,bias=None,link=None):
    p=Path(file)
    if p.is_dir():
        p=p/('telemetry.csv' if (p/'telemetry.csv').exists() else 'sensors.csv')
    trace=p.with_name('pace_trace.csv')
    trace=table(trace) if p.name=='telemetry.csv' and trace.exists() else None
    rows=table(p)
    offset,samples=measure(rows,offset=bias,trace=trace,link=link)
    moving=[z for z in samples if z['k_motion_signed_inv_m'] is not None]
    both=[abs(z['ay_est_mps2']-z['imu_ay_mps2']) for z in moving if z['imu_ay_mps2'] is not None]
    summary=dict(rows=len(rows),bias_rad_s=offset,estimated_bias=bias is None,
                 valid_motion_rows=len(moving),stale_rows=sum(z['travel_mm'] is None for z in samples),
                 peak_abs_ay_est_mps2=max((abs(z['ay_est_mps2']) for z in moving),default=None),
                 imu_difference_abs_p95_mps2=round(float(np.percentile(both,95)),5) if both else None)
    out=Path(out) if out else p.parent/'turn_meter'
    out.mkdir(exist_ok=True,parents=True)
    if p.resolve()==(out/'motion.csv').resolve():raise ValueError('请把输出指向另一个目录')
    write_csv(out/'motion.csv',samples);write_json(out/'summary.json',summary)
    print(out,summary)
    return samples
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path,help='传感器 CSV 或一次仿真的目录')
    p.add_argument('--bias',type=float,help='已标定的陀螺仪 Z 轴零偏，rad/s。默认用起步前 0.6 s 的中位数')
    p.add_argument('--out',type=Path)
    a=p.parse_args()
    run(a.source,a.out,a.bias)

