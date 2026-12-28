"""Repeat closed-loop races while modifying selected electrical or environmental parameters."""
import argparse
from pathlib import Path
from power_board import load_board
from sport_tests import bench,build,NativePort,PCB
from measure import write_json,write_csv
from vehicle_io import Plant
from dataclasses import asdict,replace

CASES=[
 ('reference',{},[],{}),
 ('soc95',{'battery.start_soc':[.95,.94]},[],{}),
 ('soc32',{'battery.start_soc':[.32,.31]},[],{}),
 ('soc15',{'battery.start_soc':[.15,.14]},[],{}),
 ('r0_x2',{'battery.r0_mohm':[30,32]},[],{}),
 ('narrow_main',{'pcb.paths.main_pos.width_mm':1.,'pcb.paths.main_gnd.width_mm':1.},[],{}),
 ('thick_cu',{'pcb.copper_um':70},[],{}),
 ('connector',{'harness.connector_pair_mohm':38},[],{}),
 ('warm_40',{'ambient_c':40},[],{}),
 ('servo_and_cam',{'loads.servo_stall_a':2.6,'loads.camera_ma':180},[],{}),
 ('latency20ms',{},['--latency','2'],{}),
 ('servo8ms',{},[],{'servo_delay_ms':8}),
 ('fan80',{},[],{'fan_gain':.80}),
 ('gyro_noise',{},['--seed','976','--gyro-bias-dps','1.2','--gyro-noise-dps','.5','--blur','.6'],{}),
 ('drop',{},['--drop-every','25'],{}),
 ('tilt1deg',{},['--pitch','30'],{}),
 ('mu1',{},['--mu','1'],{}),
 ('small_cap',{'pcb.bulk_uf':220,'pcb.bulk_esr_mohm':50},[],{}),
 ('stress',{'battery.start_soc':[.25,.2],'battery.r0_mohm':[32,45],'harness.connector_pair_mohm':40,'pcb.paths.main_pos.width_mm':1.},
        ['--seed','925','--gyro-noise-dps','.4'],{'servo_delay_ms':8,'fan_gain':.86}),
 ('mix',{'battery.start_soc':[.59,.58]},['--seed','989','--gyro-noise-dps','.4','--gyro-bias-dps','1.3',
        '--latency','2','--wheel-scale','1.005','--blur','.6','--noise','4'],{'skew':.02,'mass_scale':1.04})]
def changed(updates):
    cfg=load_board()
    for path,v in updates.items():
        t=cfg
        parts=path.split('.')
        for part in parts[:-1]:t=t[part]
        assert parts[-1] in t,path
        t[parts[-1]]=v
    return cfg
def sweep(folder,cases):
    folder.mkdir(exist_ok=True,parents=True);port=NativePort(build(name=PCB))
    rows=[]
    for name,upd,args,plant in cases:
        board=folder/(name+'.json');wires=folder/(name+'_plant.json')
        write_json(board,changed(upd));write_json(wires,asdict(replace(Plant(),**plant).check()))
        row=bench(port,args,name,realistic=True,plant_file=str(wires),circuit_file=str(board))
        row['circuit_changes']=str(upd);row['plant_changes']=str(plant)
        rows.append(row);write_csv(folder/'results.csv',rows);write_json(folder/'results.json',rows)
        print(name,row['time_s'],row['mean_mps'],row['min_bus'],row['peak_A'],row['unloaded_wheel_ms'],
              row['alarms'],row['passed_all'],flush=True)
    return rows
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=Path('reports/transfer/pcb_sweep'))
    p.add_argument('--quick',action='store_true')
    a=p.parse_args();sweep(a.out,CASES[:3] if a.quick else CASES)

