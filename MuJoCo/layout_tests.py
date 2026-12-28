"""Measure performance on simulated course families. The reference route table is deliberately replayed out of domain as a negative control."""
from pathlib import Path
import argparse
import gc
from track import SCENES
from board_port import PCB,NativePort,build
from sport_tests import bench
from power_board import REF
from measure import write_json,write_csv

def one(item):
    dll,driver,layout,seed,out,keep,opts=item
    k=layout+('_'+str(seed) if seed is not None else '')
    args=['--layout',layout]+(['--course-seed',str(seed)] if seed is not None else [])
    p=NativePort(dll,gray=True)
    row=bench(p,[*args,'--duration','141',*opts],k,realistic=True,circuit_file=str(REF),
              save=out/k if keep else None,driver=driver)
    gc.collect()
    return dict(driver=driver,layout=layout,course_seed=seed,**row)
def run(out,driver,seeds,layouts=SCENES,workers=1,keep=False,defines=(),opts=()):
    out=Path(out);out.mkdir(exist_ok=True,parents=True)
    dll=build(name=driver,gray=True,defines=defines)
    jobs=[(dll,driver,b,s,out,keep,opts) for s in seeds for b in layouts]
    rows=[]
    def process(seq):
        for r in seq:
            rows.append(r)
            write_csv(out/'results.csv',rows);write_json(out/'results.json',rows)
            print(r['case'],r['end'],r['laps'],r['time_s'],r['mean_mps'],r['end_area'],r['contacts'],
                  r['penalty_s'],r['stop_mm'],r['unloaded_wheel_ms'],r['slip_events'],r['passed_all'],flush=True)
    if workers!=1:raise ValueError("Use one MuJoCo graphics context at a time")
    process(map(one,jobs))
    return rows
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--driver',default=PCB)
    p.add_argument('--out',type=Path,default=Path('reports/transfer/known_table_elsewhere'))
    p.add_argument('--seed',nargs='+',default=['default'])
    p.add_argument('--layout',nargs='+',choices=SCENES,default=SCENES)
    p.add_argument('--keep',action='store_true')
    p.add_argument('--define',action='append',default=[])
    p.add_argument('--jobs',type=int,default=1,choices=(1,))
    a=p.parse_args();run(a.out,a.driver,[None if s=='default' else int(s) for s in a.seed],
                         a.layout,a.jobs,a.keep,a.define)

