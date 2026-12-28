"""Compare rear-wheel gains against the same reference 2S circuit, tire and camera inputs."""
import argparse
from pathlib import Path
from sport_tests import bench,build,NativePort,PCB,Setting,write_csv,write_json
from power_board import REF

GAINS=[(.36,1.8,0.),(.48,.6,0.),(.45,1.2,.0003),(.33,2.5,.0005),(.28,1.,0.),(.5,0.,0.)]
def compare(out,reference=REF):
    port=NativePort(build(name=PCB))
    out.mkdir(parents=True,exist_ok=True)
    rows=[]
    for i,gs in enumerate(GAINS):
        gains=Setting(*gs)
        row=bench(port,[],'tune_%d'%i,setting=gains,realistic=True,circuit_file=str(reference))
        rows.append(dict(kp=gs[0],ki=gs[1],kd=gs[2],default=int(gains==Setting()),**row))
        write_csv(out/'results.csv',rows);write_json(out/'results.json',rows)
        print(gs,row['time_s'],row['mean_mps'],row['left_error_rms'],row['peak_A'],row['passed_all'],flush=True)
    return rows
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--circuit',type=Path,default=REF)
    p.add_argument('--out',type=Path,default=Path('reports/transfer/tuning'))
    a=p.parse_args();compare(a.out,a.circuit)

