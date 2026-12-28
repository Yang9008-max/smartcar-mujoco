"""A/B a parallel-only driver against the experimental pose-based return, with identical visual speed planning."""
from pathlib import Path
import argparse,gc
from board_port import build,NativePort,EXPLORE
from sport_tests import bench
from power_board import REF
from measure import write_json,write_csv
CASES=[
 ('offset','standard',0,-.62),
 ('slant','standard',-15,-.45),
 ('control','standard',0,0),
 ('mirror','mirror',-15,-.45),
 ('shallow','standard',-10,.18),
 ('opposite','standard',7,-.35),
 ('wide','standard',-22,-.85),
 ('black','edged',-12,-.35)]
# Independent, fixed combinations not used for adjusting the speed or visual gates.
HOLDOUT=[('unseen_22190','standard',-18,-.58,22190),('unseen_22191','mirror',-11,-.14,22191),
         ('unseen_22192','edged',-9,.12,22192),('unseen_22193','standard',4,-.55,22193),
         ('unseen_22194','mirror',-13,-.32,22194),('unseen_22195','edged',-20,-.72,22195)]
def tests(out,cases,keep=False,jobs=('parallel','pose')):
    out.mkdir(exist_ok=True,parents=True)
    runs=[]
    for mode in jobs:
        defines=['QJ_TANGENT=0'] if mode=='parallel' else []
        port=NativePort(build(name=EXPLORE,defines=defines))
        for name,layout,angle,dx,*seed in cases:
            opts=['--layout',layout,'--exit-deg',str(angle),'--exit-dx',str(dx)]
            if seed:opts+=['--course-seed',str(seed[0])]
            row=bench(port,opts,name,realistic=True,circuit_file=str(REF),driver=EXPLORE,route_file=out/(mode+'_'+name+'.csv'),save=out/(mode+'_'+name) if keep else None)
            runs.append(dict(method=mode,angle_deg=angle,offset_m=dx,layout=layout,**row))
            write_json(out/'results.json',runs);write_csv(out/'results.csv',runs)
            print(mode,name,row['end'],row['laps'],row['end_area'],row['mean_mps'],row['time_s'],row['contacts'],row['stop_mm'],row['unloaded_wheel_ms'],row['passed_all'],flush=True)
            gc.collect()
    return runs
if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path)
    parser.add_argument('--keep',action='store_true')
    parser.add_argument('--mode',choices=['parallel','pose','both'])
    parser.add_argument('--holdout',action='store_true',help='six fresh geometries plus independent course seeds')
    parser.add_argument('--cases',nargs='+',choices=[c[0] for c in CASES])
    a=parser.parse_args()
    if a.holdout and a.cases:parser.error('--cases selects the original eight only')
    mode=a.mode or ('pose' if a.holdout else 'both')
    out=a.out or Path('reports/transfer')/('gap_holdout' if a.holdout else 'angled_exits')
    todo=HOLDOUT if a.holdout else [c for c in CASES if not a.cases or c[0] in a.cases]
    tests(out,todo,a.keep,('parallel','pose') if mode=='both' else (mode,))

