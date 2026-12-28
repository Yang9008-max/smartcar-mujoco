"""Short robustness runs. Keep summary rows rather than duplicating the 500 Hz CSV per case."""
from pathlib import Path
import argparse,contextlib,io
from board_port import build,NativePort,test_cal,SPORT,FIELD,PCB
from pid_run import PIDTrial,Setting,full_metrics,add_splits,REAL_DEFAULT
from simulate import parse
from measure import write_csv,write_json
import numpy as np

CASES=[
 ('standard',[]),('latency_1',['--latency','1']),('latency_2',['--latency','2']),
 ('zero_fan',['--fan-n','0']),('flat_tread',['--tire','cylinder']),('original',['--tire','cylinder','--fan-n','0']),
 ('fifty',['--hz','50']),('blur',['--noise','3','--blur','.5','--gyro-noise-dps','.3']),
 ('pitch_30',['--pitch','30']),('scale_101',['--wheel-scale','1.01']),('offset',['--offset','.012']),
 ('shadow',['--shadow-band','--gain','.85']),('drop',['--drop-every','25']),
 ('low_mu',['--mu','.75']),('blackout',['--blackout-at','6','--blackout-for','.3'])]
def bench(port,opts,name,setting=None,realistic=False,plant_file=None,save=None,circuit_file=None,driver=None,route_file=None):
    x=list(opts);tire='rounded';mu=None
    if '--tire' in x:
        i=x.index('--tire');tire=x[i+1];del x[i:i+2]
    if '--mu' in x:
        i=x.index('--mu');mu=float(x[i+1]);del x[i:i+2]
    common=REAL_DEFAULT if realistic else []
    a=parse(['--source',driver or (PCB if circuit_file else FIELD if realistic else SPORT),'--hz','100','--fan-n','3','--mode','user','--start','garage','--driver-stop',
             '--duration','95','--out','build/transfer/bench',*common,*x])
    a.tire_profile=tire
    a.realistic=realistic;a.plant_file=plant_file
    a.pcb=bool(circuit_file);a.circuit_file=circuit_file
    c=test_cal();c.wheel_limit_mps=4.7;port.reset(c)
    with PIDTrial(a,port,setting or Setting(),mu) as s:
        # Avoid the projection renderer. The controller receives the actual images unchanged.
        s.labels.label=lambda _:np.full(120,np.nan,dtype='float32')
        while True:
            r=s.tick()
            if s.end:break
            s.advance()
        v=s.vehicle;j=s.judge;q=s.arr[:s.n]
        metrics,events=full_metrics(q)
        if save:
            from pid_run import NAMES
            folder=Path(save);folder.mkdir(parents=True,exist_ok=True)
            write_csv(folder/'log.csv',s.records)
            np.savez_compressed(folder/'motor_log.npz',columns=np.array(NAMES),data=q)
            write_json(folder/'events.json',events)
            write_json(folder/'instrument.json',metrics)
            if realistic:s.speed_loop.electrics.save(folder)
        if route_file:
            fields='t_s frame_id x_m y_m yaw_deg speed_mps flags request_mps request_rad'.split()
            write_csv(route_file,[{k:r[k] for k in fields} for r in s.records if
                                  r['area'] in ('exit_lane','gap','exit','entry','zebra') or int(r['flags']) & (256|4096)])
        m=metrics['slip']
        assert s.alerts==m['sustained_count']
        u=j.stripes
        elapsed=round(u[2]-u[0],6) if len(u)>2 else None
        metrics['timing']=dict(stripe_s=u)
        add_splits(metrics,q)
        support=v.support_report()
        electric=s.speed_loop.electrics.stats() if realistic else None
        near_zero=sum(m['wheels'][k]['unloaded_ms'] for k in m['wheels'])
        offset=round(1000*(v.xy[0]-s.track.stripe_x),3) if elapsed else None
        ok=s.end=='FINISHED' and j.completed==2 and not j.penalty and not v.contacts and not port.faults and offset is not None and abs(offset)<50 and not near_zero and not m['sustained_count']
        extra={}
        if circuit_file:
            report=s.speed_loop.electrics.board_stats()
            data=report['metrics'];alarms=[k for k,v in report['alarm'].items() if v['count']]
            speeds=metrics['per_lap']
            extra=dict(left_error_rms=metrics['wheels']['left']['error']['rms'],
                    right_error_rms=metrics['wheels']['right']['error']['rms'],
                    left_saturated_ms=metrics['wheels']['left']['saturated_ms'],
                    right_saturated_ms=metrics['wheels']['right']['saturated_ms'],
                    net_mah=round(report['net_mah'],5),net_wh=round(report['net_wh'],6),
                    cell_min_v=round(min(data[k]['min'] for k in ('cell1_V','cell2_V')),5),
                    rail5_min_v=round(data['rail5_V']['min'],5),camera_min_v=round(data['camera_V']['min'],5),
                    battery_rms_a=round(data['battery_A']['rms'],5),copper_mean_w=round(data['copper_W']['mean'],6),
                    max_trace_c=round(max(z['peak_c'] for z in report['paths'].values()),4),
                    ldo_peak_c=round(data['ldo_C']['max'],4),
                    lap1_mps=round(speeds[0]['mean_mps'],5) if len(speeds)>0 else None,
                    lap2_mps=round(speeds[1]['mean_mps'],5) if len(speeds)>1 else None,
                    alarms=' '.join(alarms),passed_all=int(bool(ok and not alarms and len(speeds)==2 and all(q['mean_mps']>=2 for q in speeds))))
        return dict(case=name,args=' '.join(opts),end=s.end,laps=j.completed,time_s=elapsed,realistic=realistic,
             mean_mps=round(metrics['timed_speed']['mean_mps'],5) if elapsed else None,peak_mps=metrics['speed']['body']['peak_abs'],
             penalty_s=j.penalty,contacts=' '.join(sorted(v.contacts)),stop_mm=offset,missing_ms=support['total_missing_ms'],
             unloaded_wheel_ms=near_zero,slip_events=m['sustained_count'],fault=str(port.faults[0]) if port.faults else '',
             min_bus=round(electric['min_bus_v'],4) if electric else None,
             peak_A=round(electric['peak_battery_a'],4) if electric else None,
             mean_fan_N=round(electric['average_downforce_n'],4) if electric else None,
             passed=int(ok),end_area=r['area'],end_s=round(v.now,3),**extra)
def main(out,cases,realistic=False):
    out.mkdir(parents=True,exist_ok=True);p=NativePort(build(name=FIELD if realistic else SPORT))
    rows=[]
    for name,opts in cases:
        row=bench(p,opts,name,realistic=realistic)
        rows.append(row);write_csv(out/'sport_cases.csv',rows);write_json(out/'sport_cases.json',rows)
        print(name,row['end'],row['time_s'],row['stop_mm'],row['peak_mps'],row['missing_ms'],row['slip_events'],row['passed'],flush=True)
    return rows
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--out',type=Path,default=Path('reports/transfer'))
    p.add_argument('--quick',action='store_true')
    p.add_argument('--realistic',action='store_true')
    args=p.parse_args();main(args.out/('road' if args.realistic else 'ideal'),CASES[:3] if args.quick else CASES,args.realistic)

