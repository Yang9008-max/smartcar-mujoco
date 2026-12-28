"""冻结三项衔接改动后，按相同的 34 个开发场地及 7 个新场地对照。"""
from pathlib import Path
import argparse,gc,hashlib
from pace_transition_driver import key,compile_port,ROOT
from pace_suite import read
from pace_mass_suite import OUT,stamp,NEW_LAYOUTS
from pace_mass import fixture
from measure import write_json,write_csv
from board_port import PACE,NativePort
from sport_tests import bench
from power_board import REF

HOLDOUT=tuple((name,76211+i) for i,name in enumerate(NEW_LAYOUTS))
PROFILES=(('balance',20),('reserve',0))
def schedule():
    data=read(OUT/'test.json')
    if data['experiment']!=stamp():raise ValueError('配重试验与控制器版本不符')
    seen=[(r['group'],r['case'],r['args']) for r in data['rows'] if r['profile']=='balance' and r['grams']==20]
    assert len(seen)==34
    more=[('new',n,'--layout %s --course-seed %s --duration 141'%(n,s)) for n,s in HOLDOUT]
    for p,g in PROFILES:
        for gr,n,cmd in seen+more:
            yield p,g,gr,n,cmd
def test_key():return hashlib.sha256(Path(__file__).read_bytes()+key().encode()).hexdigest()
def run(out,profile=None):
    out.mkdir(exist_ok=True,parents=True)
    tag=test_key()
    dest=out/'results.json'
    obj=read(dest) if dest.exists() else dict(build=key(),test=tag,rows=[],mass={})
    if obj['test']!=tag:raise ValueError('试验设置已变化，请选择新的 --out')
    ports={};rows=obj['rows']
    for pr,grams,group,n,args in schedule():
        if profile and profile!=pr:continue
        name=f'{group}_{n}_{pr}_{grams}'
        if any(z['id']==name for z in rows):continue
        if pr not in ports:ports[pr]=NativePort(compile_port(pr))
        save=out/name if (group,n) in (('layouts','standard'),('layouts','ring_entry'),('fresh','compact'),('fresh','ring_entry')) else None
        with fixture(grams) as meta:
            trial=bench(ports[pr],args.split(),n,realistic=True,circuit_file=str(REF),driver=PACE,save=save)
        assert meta and obj['mass'].setdefault(pr,meta)==meta and tag==test_key()
        row=dict(id=name,group=group,profile=pr,grams=grams,**trial)
        rows.append(row)
        print(len(rows),name,trial['end'],trial['time_s'],trial['lap1_mps'],trial['lap2_mps'],
              trial['unloaded_wheel_ms'],trial['slip_events'],trial['penalty_s'],trial['contacts'],trial['passed_all'],flush=True)
        write_csv(out/'checks.csv',rows);write_json(dest,obj)
        gc.collect()
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=ROOT)
    p.add_argument('--profile',choices=('balance','reserve'))
    args=p.parse_args()
    run(args.out,args.profile)
