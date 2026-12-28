"""用固定参数对比参考车和假设的低重心车。不向控制器提供布局或质量状态。"""
import argparse,gc,hashlib
from pathlib import Path
from board_port import build,NativePort,PACE,HERE
from measure import write_csv,write_json
from pace_suite import ROOT,read,fingerprint,cases
from pace_profiles import PRESETS
from pace_mass import fixture
from power_board import REF
from sport_tests import bench

REFERENCE=('layouts','angles','checks')
NEW_LAYOUTS=('standard','edged','mirror','compact','detour','ring_exit','ring_entry')
# 先指定新场地种子，整个比较期间固定。原有 27 个场地是开发集。
FRESH=tuple((name,36107+i) for i,name in enumerate(NEW_LAYOUTS))
OUT=ROOT/'mass'
def stamp():
    h=hashlib.sha256()
    h.update(fingerprint().encode())
    for f in ('build_scene.py','pace_mass.py','pace_mass_suite.py','pace_profiles.py'):
        h.update((HERE/f).read_bytes())
    return h.hexdigest()

def matrix():
    # 先跑开发集去重后的全部 27 个场地。再跑未用来选参数的七个场地。
    for group in REFERENCE:
        for case,opts,_ in cases(group):
            if group=='angles' and case=='control':continue
            yield group,case,opts,'balance',20
    for name,seed in FRESH:
        yield 'fresh',name,f'--layout {name} --course-seed {seed} --duration 141','balance',20
    # 固定调参版控制器，保留原车质心。在相同的 14 个布局上逐一对比轮载。
    for case,opts,_ in cases('layouts'):
        yield 'layouts',case,opts,'balance',0
        if case in ('standard','compact_22189'):
            yield 'layouts',case,opts,'fast',20
    for name,seed in FRESH:
        yield 'fresh',name,f'--layout {name} --course-seed {seed} --duration 141','reserve',0

def run(out,groups=()):
    out.mkdir(exist_ok=True,parents=True)
    key=stamp()
    state=dict(build=fingerprint(),experiment=key,profiles={tag:list(PRESETS[tag]) for tag in ('fast','reserve','balance')},
               physics={},rows=[])
    path=out/'test.json'
    if path.exists():
        state=read(path)
        if state['experiment']!=key:raise ValueError('代码或设置变化，请另选 --out')
    rows=state['rows']
    ports={}
    for group,case,opts,profile,grams in matrix():
        if groups and group not in groups:continue
        tag=f'{group}_{case}_{profile}_{grams}'
        if any(r['id']==tag for r in rows):continue
        if profile not in ports:
            ports[profile]=NativePort(build(name=PACE,defines=PRESETS[profile]))
        keep=group=='layouts' and case in ('standard','compact_22189')
        with fixture(grams) as meta:
            trial=bench(ports[profile],opts.split(),case,realistic=True,circuit_file=str(REF),driver=PACE,
                        save=out/tag if keep else None)
        if not meta or key!=stamp():raise RuntimeError('模型没有加载或测试中更改了文件')
        if state['physics'].setdefault(str(grams),meta)!=meta:raise RuntimeError('不同布局车辆不一致')
        row=dict(id=tag,group=group,profile=profile,grams=grams,**trial)
        rows.append(row)
        write_csv(out/'trials.csv',rows);write_json(path,state)
        print(len(rows),tag,trial['end'],trial['time_s'],trial['lap1_mps'],trial['lap2_mps'],
              trial['unloaded_wheel_ms'],trial['slip_events'],trial['passed_all'],flush=True)
        gc.collect()

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=OUT)
    p.add_argument('--group',choices=(*REFERENCE,'fresh'),nargs='+')
    a=p.parse_args()
    run(a.out,a.group)

