"""Single-factor checks around the electrically driven reference. Failures are retained."""
from pathlib import Path
import argparse
from dataclasses import asdict,replace
from vehicle_io import Plant
from sport_tests import bench
from wheel_control import Setting
from board_port import build,NativePort,FIELD
from measure import write_csv,write_json

TESTS=[
 ('baseline',[],{}),('latency_2',['--latency','2'],{}),('seed_19',['--seed','19'],{}),
 ('seed_213',['--seed','213','--gyro-noise-dps','.5'],{}),
 ('battery_7V',[],{'open_v':7.0}),('battery_8V',[],{'open_v':8.0}),
 ('mass_plus_8',[],{'mass_scale':1.08}),('servo_8ms',[],{'servo_delay_ms':8}),
 ('servo_trim_3us',[],{'servo_trim_us':3.}),('fan_80pct',[],{'fan_gain':.80}),
 ('motor_skew_4',[],{'skew':.04}),('mu_1',['--mu','1'],{}),
 ('bias_2dps',['--gyro-bias-dps','2'],{}),('scale_101',['--wheel-scale','1.01'],{}),
 ('pitch_30',['--pitch','30'],{}),('light_80',['--gain','.80'],{}),
 ('drop25',['--drop-every','25'],{}),('60Hz',['--hz','60'],{}),
 ('pitch_32',['--pitch','32'],{}),('blackout',['--blackout-at','6','--blackout-for','.30'],{}),
 ('no_fan',['--fan-n','0'],{}),('cylinder',['--tire','cylinder'],{}),
 ('shadow',['--shadow-band'],{}),('mu_075',['--mu','.75'],{}),
 ('combined',['--seed','180','--gyro-bias-dps','1','--blur','.7','--noise','4','--gain','.91','--wheel-scale','1.005','--offset','.01'],{'open_v':7.34,'mass_scale':1.03,'fan_gain':.96,'skew':.02})]

def main(root,cases=TESTS):
    root.mkdir(parents=True,exist_ok=True)
    p=NativePort(build(name=FIELD));out=[]
    for name,args,change in cases:
        spec=replace(Plant(),**change).check()
        file=root/(name+'.json')
        write_json(file,asdict(spec))
        q=bench(p,args,name,realistic=True,plant_file=str(file))
        q['plant_changes']=' '.join(f'{k}={v}' for k,v in change.items())
        q['target_2mps']=int(bool(q['passed'] and q['mean_mps']>=2.))
        print(name,q['end'],q['mean_mps'],q['unloaded_wheel_ms'],q['slip_events'],q['stop_mm'],q['target_2mps'],flush=True)
        out.append(q)
        write_csv(root/'road_sweep.csv',out);write_json(root/'road_sweep.json',out)
    return out
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=Path('reports/transfer/road_sweep'))
    p.add_argument('--quick',action='store_true')
    arg=p.parse_args();main(arg.out,TESTS[:3] if arg.quick else TESTS)

