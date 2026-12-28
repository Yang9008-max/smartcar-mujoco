"""用同一份 C 程序跑一套额外留出轮载余量的参数。不会修改默认仿真或控制器源码。"""
from pathlib import Path
import argparse,gc
from pace_suite import ROOT,fingerprint,read
from board_port import build,NativePort,PACE
from sport_tests import bench
from power_board import REF
from measure import write_json,write_csv
from pace_profiles import PRESETS
DEFINES=PRESETS['reserve']
def run(groups,keep=(),out=ROOT/'reserve'):
    out.mkdir(exist_ok=True,parents=True)
    key=fingerprint();port=NativePort(build(name=PACE,defines=DEFINES))
    path=out/'test.json'
    state=dict(build=key,defines=list(DEFINES),rows=[])
    if path.exists():
        state=read(path)
        if state['build']!=key or state['defines']!=list(DEFINES):
            raise ValueError('输入已变动，使用 --out 另选目录')
    rows=state['rows']
    for group in groups:
        base=read(ROOT/group/'results.json')
        if base['build']!=key:raise RuntimeError('未找到同版本的默认参数对照')
        for pair in base['pairs']:
            a=pair['new'];name=a['case']
            if any(q['group']==group and q['case']==name for q in rows):continue
            b=bench(port,a['args'].split(),name,realistic=True,circuit_file=str(REF),
                    driver=PACE,save=out/(group+'_'+name) if name in keep else None)
            row=dict(group=group,default_s=a['time_s'],default_mps=a['mean_mps'],default_peak_A=a['peak_A'],
                     default_loss_ms=a['unloaded_wheel_ms'],default_pass=a['passed_all'],**b)
            if key!=fingerprint():raise RuntimeError('测试期间输入变动')
            rows.append(row)
            write_csv(out/'reserve.csv',rows);write_json(path,state)
            print(group,name,b['end'],b['time_s'],b['mean_mps'],b['unloaded_wheel_ms'],b['slip_events'],b['passed_all'],flush=True)
            gc.collect()
    for group in groups:
        sub=[r for r in rows if r['group']==group]
        print(group,len(sub),'passed',sum(q['default_pass'] for q in sub),'->',sum(q['passed_all'] for q in sub),
              'with unloading',sum(q['default_loss_ms']>0 for q in sub),'->',sum(q['unloaded_wheel_ms']>0 for q in sub))
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--group',choices=('layouts','angles','checks'),nargs='+',default=['layouts'])
    p.add_argument('--out',type=Path,default=ROOT/'reserve')
    p.add_argument('--keep',nargs='*',default=[])
    cfg=p.parse_args();run(cfg.group,cfg.keep,cfg.out)

