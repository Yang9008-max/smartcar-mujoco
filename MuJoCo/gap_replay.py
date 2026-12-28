"""Offline, one-way diagnostic of the exact C program using the saved camera frames.
Simulation ground truth is attached to the CSV only after each C step has returned.
"""
import argparse,csv,ctypes as C,json,math
from pathlib import Path
import numpy as np
from board_port import build,NativePort,clean_input,test_cal,PCB,FIELD,SPORT,EXPLORE,ENTRY,PACE
from replay import clips
from pace_profiles import recorded
from measure import write_csv,write_json
from PIL import Image
FIELDS='mode path_m yaw_rad odom_x_m odom_y_m entry_x_m bias_rad_s corrected_z_rad_s measured_mps spacing_m end_m votes radius_m turn_at_m lock_rad side link_n link_at dock seen'.split()
MODES='START TRACK_ROAD APPROACH LOOP LEAVE EXIT_LINE TURN_BACK REACQUIRE OUTSIDE HALT'.split()

def reconstruct(folder):
    cfg=json.loads((folder/'summary.json').read_text('utf8'))
    source=cfg['source']
    if source not in (PCB,FIELD,SPORT,EXPLORE,ENTRY,PACE) or cfg['run']['save_every']!=1:
        raise ValueError('Use a complete gray controller run with --save-every 1')
    cal=test_cal()
    if source!=ENTRY:cal.wheel_limit_mps=4.7
    selected=recorded(folder) if source==PACE else ()
    if (folder/'transition.json').exists():
        if source!=PACE:raise ValueError('Unexpected transition metadata')
        from pace_transition_driver import replay_build
        file=replay_build(folder,reports=('QJ_GAP_REPORT=1',))
    else:file=build(name=source,defines=[*selected,'QJ_GAP_REPORT=1'])
    port=NativePort(file,cal)
    report=port.dll.qj_gap_report
    report.argtypes=[C.POINTER(C.c_float),C.c_int];report.restype=C.c_int
    buf=(C.c_float*len(FIELDS))()
    records=[];images={};transitions=[];last='';peak=0.;prev_dock=0
    with (folder/'telemetry.csv').open(encoding='utf-8-sig') as f:
        for j,((_,g,_,s,_),r) in enumerate(zip(clips(folder/'replay.npz'),csv.DictReader(f),strict=True)):
            a=port.invoke(g,None,clean_input(s))
            if a.fault or a.target.servo_us!=int(r['servo_us']) or a.vision.flags!=int(r['flags']):
                raise AssertionError('C replay diverged at row %d'%j)
            for k,field in [('left_mps','board_left_mps'),('right_mps','board_right_mps')]:
                peak=max(peak,abs(getattr(a.target,k)-float(r[field])))
            if report(buf,len(buf))!=len(buf):raise ValueError('missing trace')
            row=dict(zip(FIELDS,buf))
            mode=MODES[int(row.pop('mode'))];t=float(r['t_s'])
            yy=math.degrees(row['yaw_rad'])
            heading=float(r['yaw_deg'])
            o=dict(t_s=t,frame_id=s.frame_id,mode=mode,relock=int(bool(a.vision.flags&(1<<23))),**row,
                  left_mps=s.left_mps,right_mps=s.right_mps,gyro_z=s.gyro_z,servo_us=a.target.servo_us,
                  target_mps=a.request.speed_mps,steer_rad=a.target.steer_rad,
                  true_x_m=float(r['x_m']),true_y_m=float(r['y_m']),true_yaw_deg=heading,true_v_mps=float(r['speed_mps']),
                  estimated_heading_deg=(yy+180)%360-180,error_deg=(yy-heading+180)%360-180,
                  estimated_x_from_entry_m=row['odom_x_m']-row['entry_x_m'])
            if mode!=last or o['relock'] or o['dock']!=prev_dock:
                if last in ('EXIT_LINE','TURN_BACK','REACQUIRE','OUTSIDE') or mode in ('EXIT_LINE','TURN_BACK','REACQUIRE','OUTSIDE'):
                    transitions.append(dict(index=j,previous=last,**o))
            prev_dock=o['dock'];last=mode
            if mode in ('EXIT_LINE','TURN_BACK','REACQUIRE','OUTSIDE') or o['relock'] or (transitions and j-transitions[-1]['index']<18):
                images[j]=g.copy()
            records.append(o)
    if peak>1.e-4:raise AssertionError('saved targets differ '+str(peak))
    write_csv(folder/'gap_trace.csv',records)
    write_json(folder/'gap_events.json',dict(compared_frames=len(records),max_target_delta_mps=peak,events=transitions))
    print('Matched',len(records),'frames. Peak wheel target difference',peak)
    for x in transitions:
        print(x['t_s'],x['frame_id'],x['mode'],x['relock'],*[round(x[k],4) for k in ('spacing_m','radius_m','end_m','estimated_heading_deg','true_yaw_deg','error_deg','odom_y_m','true_y_m','estimated_x_from_entry_m','true_x_m')])
    return records,transitions,images
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',nargs='?',type=Path,default=Path('reports/transfer/pcb_native'))
    folder=p.parse_args().folder
    records,transitions,images=reconstruct(folder)
    if transitions and transitions[0]['mode']=='EXIT_LINE':
        from gap_figure import make
        make(folder,records,transitions,images)

