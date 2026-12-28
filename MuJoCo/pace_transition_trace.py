"""用原始相机与本车输入复算衔接状态。额外的读数函数不参与控制。"""
from pathlib import Path
import ctypes as C
from board_port import NativePort,clean_input,test_cal
from pace_transition_driver import NAME,compile_port,key
from pace_profiles import recorded,PRESETS
from pace_report import telemetry
from pace_suite import read
from replay import clips
from measure import write_csv,write_json

PROBE=r"""
void qj_read_transition(float *q){
    q[0]=p.fresh;q[1]=z.visits;q[2]=z.armed;
    q[3]=p.path-z.last_s;q[4]=z.line_s-p.path;q[5]=obs.stripe;
    q[6]=p.votes[0];q[7]=p.votes[1];q[8]=obs.ahead[0];q[9]=obs.ahead[1];
    q[10]=explore.stage;q[11]=slope.nose;q[12]=explore.brick_votes;q[13]=explore.wall;
    q[14]=explore.road_width;q[15]=explore.wall_corr;q[16]=cal.corrected.gyro_z;
    q[17]=p.path-p.ban_until;q[18]=pace.climbing;
}
"""
FIELDS=('fresh visits armed confirmed_m line_m stripe_rows left_votes right_votes left_x_m right_x_m '
        'stage pitch_rad brick_votes side_hold_m width_m correction_rad yaw_rate cooldown_delta_m climbing').split()

def run(folder):
    meta=read(folder/'transition.json');name=meta['profile']
    if not (meta['name']==NAME and meta['build']==key() and recorded(folder)==PRESETS[name]):
        raise ValueError('衔接试验与当前版本不同')
    cal=test_cal();cal.wheel_limit_mps=4.7
    port=NativePort(compile_port(name,extra_source=PROBE),cal)
    get=port.dll.qj_read_transition;get.argtypes=[C.POINTER(C.c_float)];get.restype=None
    buf=(C.c_float*len(FIELDS))()
    data=[];marks={};hints={};peak=0.
    for i,((_,g,_,inp,_),r) in enumerate(zip(clips(folder/'replay.npz'),telemetry(folder),strict=True)):
        res=port.invoke(g,None,clean_input(inp));get(buf)
        assert not res.fault and res.vision.flags==int(r['flags']) and res.target.servo_us==int(r['servo_us'])
        assert inp.frame_id==int(r['frame_id']) and res.request.stop==int(r['request_stop'])
        peak=max(peak,abs(res.request.steer_rad-float(r['request_rad'])),
                 abs(res.target.left_mps-float(r['board_left_mps'])),abs(res.target.right_mps-float(r['board_right_mps'])))
        q=dict(t_s=r['t_s'],frame_id=inp.frame_id,**dict(zip(FIELDS,buf)),
               steer_rad=res.request.steer_rad,servo_us=res.target.servo_us,side_active=int(bool(res.vision.flags&(1<<30))))
        data.append(q)
        ms=round(float(r['t_s'])*1000)
        if q['side_active']:
            tag='grade_side' if q['stage']==2 else 'side'
            marks.setdefault(tag,ms)
            hints[i]=dict(kind='side',stage=int(q['stage']),angle=round(q['steer_rad'],5),servo=q['servo_us'],width=round(q['width_m']*1000))
        line_no=int(q['visits'])+int(q['armed'])
        if (res.vision.flags&1 and line_no in (1,2) and (q['armed'] or .0<=q['confirmed_m']<=.18)
            and q['line_m']>.25 and q['fresh']):
            for side in ('right','left'):
                n=int(q[side+'_votes']);x=q[side+'_x_m']
                angular_block=abs(q['yaw_rate'])>=.25 and x<=0 and 0<n<4
                if not (1<=n<=4 and (x>0 or angular_block)):continue
                tag='stripe_ring'+str(line_no)
                marks.setdefault(tag,ms)
                if i not in hints or hints[i].get('votes',0)<n:
                    hints[i]=dict(kind='ring',side=side,votes=n,x=round(x,3),armed=bool(q['armed']),
                                  blocked=angular_block,yaw=round(q['yaw_rate'],4),since=round(1000*q['confirmed_m'],1))
    if 'grade_side' in marks:marks.pop('side',None)
    assert len(data)==read(folder/'summary.json')['port']['step_count'] and peak<.0001
    result=dict(build=key(),frames=len(data),points=marks,hints=hints,max_command_diff=peak)
    write_csv(folder/'transition_trace.csv',data)
    write_json(folder/'transition_trace.json',result)
    print('transition trace',folder.name,len(data),marks,flush=True)
    return result

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path,nargs='+')
    for folder in p.parse_args().folder:run(folder)

