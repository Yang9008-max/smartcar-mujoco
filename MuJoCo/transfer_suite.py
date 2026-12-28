"""Matched sim-to-board tests. Rig changes remain invisible to the algorithm until calibrated."""
import argparse,contextlib,io,json
from datetime import datetime
from pathlib import Path
from dataclasses import asdict
from board_port import ENTRY,NativePort,build,test_cal,HERE
from transfer_drive import Rig,drive
from measure import write_json,write_csv

def case(title,args='',rig=None,cal=None,defines=()):
    return dict(title=title,args=args.split(),rig=rig or {},cal=cal or {},defines=list(defines))

SHIFT=dict(left_us=1912,center_us=1512,right_us=1112)
STRESS=dict(counts_rev=1024,lag_ms=8,wheel_tau_ms=14.,servo_tau_ms=10.)
MIX='--gyro-bias-dps .3 --gyro-noise-dps .08 --noise 2 --blur .3 --latency 1 --drop-every 14'
CASES={
    'nominal':case('C 差速和脉宽取整'),
    'center':case('舵机三个标定点均偏 12 µs',rig=SHIFT),
    'center_fit':case('实测舵机三点写回 C',rig=SHIFT,cal=SHIFT),
    'pitch':case('镜头俯角 32°，仍按 29° 算','--pitch 32'),
    'pitch_fit':case('镜头与投影都用 32°','--pitch 32',defines=['PV_PITCH=32.f']),
    'scale':case('轮速读数多 4%','--wheel-scale 1.04'),
    'scale_fit':case('里程系数除以 1.04','--wheel-scale 1.04',defines=['PV_ODOMETRY=0.95446154f']),
    'ticks':case('每轮一圈 1,024 个计数',rig={'counts_rev':1024}),
    'lag':case('另加 24 ms 指令延迟',rig={'lag_ms':24}),
    'image_delay':case('感知滞后一帧','--latency 1'),
    'combined':case('计数、执行器滞后、图像及惯导扰动',MIX,STRESS),
    'exposure':case('照度增益 0.62 与阴影','--gain .62 --shadow-band'),
    'dark':case('照度增益 0.43','--gain .43'),
    'lose':case('第 5 s 起相机全黑 300 ms','--blackout-at 5 --blackout-for .3'),
    'blur':case('镜头模糊与图像噪声','--blur 1.0 --noise 5'),
    'roll':case('左轮响应多 1%，右轮少 1%',rig={'left_gain':1.01,'right_gain':.99})
}
def summary(key,c,r):
    p=r['port'];d=r['driver_stop'];events=[e['event'] for e in r['events']]
    missing=r['route']['wheel_support']['total_missing_ms']
    goal=(r['status']==r['end']=='FINISHED' and r['completed_laps']==2 and d['stopped'] and
          d['offset_mm'] is not None and 0<=d['offset_mm']<=50 and not r['contacts'] and not r['penalty_s']
          and not missing and not p['first_fault'] and events.count('RING')==6 and events.count('CROSS_STRAIGHT')==4
          and events.count('CONE_INSIDE')==16 and r['entry_count']==3 and r['exit_count']==2)
    return dict(key=key,title=c['title'],pass_all=bool(goal),end=r['end'],laps=r['completed_laps'],rings=events.count('RING'),
        exit_count=r['exit_count'],stripes=len(r['stripe_s']),run_time_s=r['simulation_s'],score_s=r['training_score_s'],
        penalty_s=r['penalty_s'],contacts=','.join(r['contacts']),missing_ms=missing,
        stopped=d['stopped'],offset_mm=d['offset_mm'],fault=str(p['first_fault'] or ''),samples=p['step_count'])
def suite(folder,keys,source=ENTRY,extra=(),reuse=False):
    root=Path(folder);root.mkdir(parents=True,exist_ok=True)
    tests=[];drivers={}
    for key in keys:
        c=CASES[key];path=root/key
        cfg=dict(source=source,extra=list(extra),**c)
        if reuse and (path/'case.json').is_file() and (path/'summary.json').is_file():
            if json.loads((path/'case.json').read_text('utf8'))!=cfg:raise ValueError('case settings changed: '+key)
            r=json.loads((path/'summary.json').read_text('utf8'))
        else:
            rig=Rig(**c['rig']);cal=test_cal()
            for name,value in c['cal'].items():setattr(cal,name,value)
            defs=tuple(c['defines'])
            if defs not in drivers:
                drivers[defs]=NativePort(build(False,source,extra,source==ENTRY,defs),gray=source==ENTRY)
            with contextlib.redirect_stdout(io.StringIO()):
                r=drive(['--source',source,'--out',str(path),'--snapshots',*c['args'],
                    *(v for name in extra for v in ('--extra',name))],rig,cal,driver=drivers[defs])
            write_json(path/'case.json',cfg)
        item=summary(key,c,r);tests.append(item)
        print(key,item['pass_all'],item['end'],item['laps'],item['rings'],item['offset_mm'],item['missing_ms'],
              item['contacts'],item['fault'],flush=True)
        write_csv(root/'cases.csv',tests);write_json(root/'cases.json',tests)
    return tests
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--case',choices=CASES,action='append')
    p.add_argument('--source',default=ENTRY)
    p.add_argument('--extra',action='append',default=[])
    p.add_argument('--out',type=Path,default=HERE/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_transfer'))
    a=p.parse_args()
    tests=suite(a.out,a.case or list(CASES),a.source,a.extra)
    print(sum(t['pass_all'] for t in tests),'/',len(tests),'met all simulator checks. See',a.out/'cases.csv')

