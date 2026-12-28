"""成对比较固定控制参数。工况由仿真端指定，传给 C 的输入都相同。"""
from pathlib import Path
import argparse,gc
from pace_profiles import PRESETS
from pace_suite import ROOT,read,fingerprint
from sport_tests import bench
from board_port import PACE,NativePort,build
from power_board import REF
from measure import write_csv,write_json

# 控制器仅接收数值常量。测试端单独注入轮胎、相机和风机变化。
TESTS={
    'capped':'','raised':'','farther':'',
    'low_grip':'--mu .75','slow_camera':'--hz 50','no_fan':'--fan-n 0',
    'shade':'--shadow-band --gain .85'
}
SEEDS=(2207,17,9921)
def cases():
    for profile,arg in TESTS.items():
        for seed in (SEEDS if arg else SEEDS[:1]):
            args=arg+(' --seed '+str(seed) if seed!=2207 else '')
            yield profile+'_'+str(seed),profile,args.strip(),seed

def run(out,only,keep):
    out.mkdir(parents=True,exist_ok=True)
    path=out/'test.json'
    key=fingerprint()
    state=read(path) if path.exists() else dict(build=key,rows=[])
    rows=state['rows']
    if state['build']!=key:raise ValueError('控制器已变化。请另选 --out 目录')
    for tag,name,opts,seed in cases():
        if only and name not in only:continue
        defs=PRESETS[name]
        past=next((x for x in rows if x['case']==tag),None)
        if past is not None:
            if tuple(past['defines'])!=defs or past['args']!=opts:raise ValueError(tag+' 设置有变化，改用新目录')
            continue
        port=NativePort(build(name=PACE,defines=defs))
        b=bench(port,opts.split(),tag,realistic=True,circuit_file=str(REF),driver=PACE,
                save=out/tag if name in keep and seed==2207 else None)
        if key!=fingerprint():raise RuntimeError('测试过程中代码变动')
        rows.append(dict(profile=name,seed=seed,defines=list(defs),**b))
        write_csv(out/'results.csv',rows);write_json(path,state)
        print(tag,b['end'],b['time_s'],b['mean_mps'],b['peak_mps'],b['unloaded_wheel_ms'],
              b['slip_events'],b['peak_A'],b['passed_all'],flush=True)
        gc.collect()
    return rows
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=ROOT/'environment')
    p.add_argument('--only',choices=tuple(TESTS),nargs='*')
    p.add_argument('--keep',choices=tuple(TESTS),nargs='*',default=[])
    a=p.parse_args()
    run(a.out,a.only,a.keep)

