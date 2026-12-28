"""离线复核提速记录、C 代码的出口投票、圆拟合、两次闭环及整组对照。"""
import argparse,ctypes as C,csv
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
import numpy as np
import imageio_ffmpeg
import verify_transfer as audit
from board_port import build,NativePort,ArmPort,PACE,EXPLORE,test_cal,clean_input
from pace_suite import ROOT,read,cases,fingerprint,GROUPS
from pace_report import signals,telemetry
from pace_profiles import PRESETS,recorded
from replay import clips
from measure import write_json,write_csv

# 仅临时编译到离线测试，绝不链接到被测车上。
FIXTURE=r"""
#include "pace_gray.c"
int exit_probe(int clear,float path,float end,float w,int stripes,int fresh,int cross){
    SCInput in={0};
    if(clear)sc_reset();
    p.path=path;p.fresh=fresh;p.prev_angle=0;
    in.gyro_z=w;in.dt=fresh==2?.020f:.010f;obs.end_m=end;obs.stripe=stripes;obs.transverse=cross;
    int accept=pace_exit_seen(&in);
    return p.end_hits+(accept?100:0);
}
float circle_probe(float radius,int side){
    int16_t samples[SC_H];
    sc_reset();
    for(int i=0;i<SC_H;i++)samples[i]=-1;
    for(int i=PV_FIRST;i<=PV_LAST;i++){
        float dx=forward_x[i]-.30f;
        float z=square_p(radius+.232f)-dx*dx;
        if(dx<0 || z<=0)continue;
        float y=radius-sqrtf(z);
        if(y>=0)continue;
        samples[i]=(int16_t)lroundf(94.f-side*y/metres[i]);
    }
    return pace_radius(samples,side);
}
"""

def fixture():
    check=audit.check
    with TemporaryDirectory() as tmp:
        src=Path(tmp)/'test_pace.c';src.write_text(FIXTURE,'utf8')
        # Windows 上 DLL 在加载期间会被锁定，交给原有的编译缓存目录保存。
        dll=NativePort(build(name=src,gray=True,defines=['QJ_SPORT_SIM=1'])).dll
        vote=dll.exit_probe
        vote.argtypes=[C.c_int]+[C.c_float]*3+[C.c_int]*3;vote.restype=C.c_int
        def seq(pattern,slow=False,first=.92):
            res=[]
            for i,k in enumerate(pattern):
                # + 正常，m 孤立干扰，z 真条纹，d 重复帧，x 横道，a 未回正，r 位置冲突
                dist=first-.028*i if k in '+ar' else 0.
                if k=='r':dist-=.2
                res.append(vote(int(i==0),.028*i,dist,.54 if k=='a' else .04,
                              {'m':1,'z':3}.get(k,0),(2 if slow else 1) if k!='d' else 0,k=='x'))
            return res
        check(seq('++++')==[1,2,3,104],'Four consistent fresh observations')
        check(seq('++m++')==[1,2,2,3,104],'One missed frame adds no vote and preserves recent votes')
        for tag in ('++mm++','++z++','++d++','++x++','++r++','aaaa','aaaam'):
            check(max(seq(tag))<100,'Cannot exit on '+tag)
        check(seq('aaaamm+')[-1]>=100,'Turn settling with recent confirmed edge and fresh reacquisition')
        check(seq('aaaammmmm+')[-1]<100,'Expired history cannot trigger an exit')
        check(seq('+m++mmm++')[-1]==102,'Five consistent detections over nine, two recent, settled and aligned')
        check(max(seq('+m++mmm++',slow=True))<100,'Longer vote window disabled at 50 Hz')
        check(max(seq('+m++mmm++',first=.64))<100,'No extended confirmation near the missing edge')
        for tag in ('+m++mmm+m+','+m++mmx++','+m++mmz++','+m++mmd++','+m++mmm+r','+m++mmm+a'):
            check(max(seq(tag))<100,'Extended confirmation rejected on '+tag)
        circle=dll.circle_probe;circle.argtypes=[C.c_float,C.c_int];circle.restype=C.c_float
        for side in (-1,1):
            for r in (.52,.62):
                estimated=circle(r,side)
                check(abs(estimated-r)<.03 and ((r<.54)==(estimated<.54)),
                      'Projected outer edge R %g side %d -> %.4f m'%(r,side,estimated))

def replay(folder,arm=False):
    cfg=read(folder/'summary.json');name=cfg['source']
    cal=test_cal();cal.wheel_limit_mps=4.7
    if (folder/'transition.json').exists():
        from pace_transition_driver import replay_build
        assert name==PACE
        file=replay_build(folder,arm=arm)
    else:file=build(arm=arm,name=name,defines=recorded(folder) if name==PACE else ())
    driver=(ArmPort if arm else NativePort)(file,cal)
    output={'frames':0,'max_wheel_diff':0.,'max_angle_diff':0.}
    for (_,g,_,inp,_),r in zip(clips(folder/'replay.npz'),telemetry(folder),strict=True):
        z=driver.invoke(g,None,clean_input(inp))
        if (z.fault or z.vision.flags!=int(r['flags']) or z.vision.valid!=int(r['valid']) or
            z.vision.threshold!=int(r['threshold']) or z.target.servo_us!=int(r['servo_us']) or
            z.request.stop!=int(r['request_stop']) or inp.frame_id!=int(r['frame_id'])):
            raise AssertionError('Replay mismatch at '+r['t_s'])
        output['frames']+=1
        output['max_angle_diff']=max(output['max_angle_diff'],abs(z.request.steer_rad-float(r['request_rad'])))
        for wheel in ('left','right'):
            delta=abs(getattr(z.target,wheel+'_mps')-float(r['board_'+wheel+'_mps']))
            output['max_wheel_diff']=max(output['max_wheel_diff'],delta)
    audit.check(output['frames']==cfg['port']['step_count'] and output['max_angle_diff']<1.e-4 and
                output['max_wheel_diff']<1.e-4,'Full input replay '+folder.name)
    return output

def record_checks(arm=False):
    audit.checks.clear();fixture()
    check=audit.check
    with patch.object(audit,'OUT',ROOT):
        records={n:audit.run_case(n) for n in ('baseline','standard','arm')}
    a,b,c=[read(ROOT/n/'summary.json') for n in ('baseline','standard','arm')]
    check(a['source']==EXPLORE and b['source']==c['source']==PACE,'Controller selection')
    check('ARM' in c['port']['backend'] and b['port']['gray_only'] and c['port']['gray_only'],'ARM backend and gray-only control')
    for n in ('config','tire_profile','model_version'):
        check(a[n]==b[n]==c[n],'Same '+n)
    for key in ('gains','surface_override'):
        check(a['pid'][key]==b['pid'][key]==c['pid'][key],'Same '+key)
    for key in ('plant','calibration'):
        check(a['pid']['electrics'][key]==b['pid']['electrics'][key]==c['pid']['electrics'][key],'Same '+key)
    for key in ('hz','latency','noise','gain','blur','k1','seed','gyro_bias_dps','gyro_noise_dps',
                'wheel_scale','wheel_noise','fan_n','pcb','realistic','start','driver_stop'):
        check(a['run'][key]==b['run'][key]==c['run'][key],'Same '+key)
    check(read(ROOT/'baseline/circuit.json')==read(ROOT/'standard/circuit.json')==read(ROOT/'arm/circuit.json'),'Identical 2S setup')
    check(b['elapsed_s']<a['elapsed_s'] and b['pid']['timed_speed']['mean_mps']>a['pid']['timed_speed']['mean_mps'],'Faster car and shorter time')
    maximum={}
    for name in ('motor_log','power_log','board_log'):
        x=signals(ROOT/'standard',name);y=signals(ROOT/'arm',name)
        check(x.keys()==y.keys(),'PC and ARM names '+name)
        for k in x:
            if not np.allclose(x[k],y[k],equal_nan=True,atol=1e-5,rtol=0):raise AssertionError(k)
        maximum[name]=max(float(np.nanmax(abs(x[k]-y[k]))) for k in x)
        check(maximum[name]<1.e-5,name+' PC and ARM closed-loop numerical difference')
    corr=read(ROOT/'comparison.json')
    check(abs(sum(z['saved_s'] for z in corr['segments'])-corr['saved_s'])<.0001,'Time gains add up')
    info=read(ROOT/'standard/pace_trace.json');gap=read(ROOT/'standard/gap_events.json')
    check(info['compared_frames']==gap['compared_frames']==b['port']['step_count'] and len(info['frames'])==6 and
          max(info['max_abs_error'].values())<.0001 and gap['max_target_delta_mps']<.0001,'C trace, visual examples and returns')
    video=imageio_ffmpeg.count_frames_and_secs(str(ROOT/'standard/drive.mp4'))
    # simulate.run 以正常速度录制，并保留最后的停车仪表两秒。
    fps=b['run']['video_fps']
    expected_frames=int(np.ceil((b['simulation_s']-1.e-7)*fps))+2*fps
    check(b['run']['video_rate']==1 and video[0]==expected_frames and
          abs(video[1]-expected_frames/fps)<.01,'Full-speed video plus two seconds of final telemetry')
    parts={k:replay(ROOT/k,k=='arm') for k in (('baseline','standard','arm') if arm else ('baseline','standard'))}
    payload=dict(checks=audit.checks,records=records,closed_loop_max_diff=maximum,video=video,replay=parts,build=fingerprint())
    write_json(ROOT/('verified_arm.json' if arm else 'verified.json'),payload)
    print('PASS',len(audit.checks),'video',video,'PC/ARM',maximum,'replay',parts)

def wheel_events(group,case,record):
    """Locate every zero normal-force sample in the geometry runs. Judge labels are for review only."""
    d=ROOT/group/(case+'_new')
    with (d/'log.csv').open(encoding='utf-8-sig') as f:
        frames=list(csv.DictReader(f))
    a=signals(d,'motor_log')
    assert abs(float(frames[-1]['t_s'])-record['end_s'])<1e-4
    assert abs(float(frames[-1]['lap1_s'])+float(frames[-1]['lap2_s'])-record['time_s'])<1e-4
    assert abs(np.max(abs(a['body_mps']))-record['peak_mps'])<1e-6
    times=np.array([float(r['t_s']) for r in frames])
    def nearest(t):return frames[int(abs(times-t).argmin())]
    events=[]
    for wheel in ('front','left','right'):
        for i in np.flatnonzero(a[wheel+'_load_N']==0):
            t=float(a['t_s'][i])
            f=nearest(t)
            events.append(dict(group=group,case=case,wheel=wheel,t_s=round(t,4),
                area=f['area'],body_mps=round(float(a['body_mps'][i]),5),
                frame_t_s=f['t_s'],pitch_before_70ms_deg=nearest(t-.07)['pitch_deg'],
                body_pitch_deg=f['pitch_deg'],pitch_after_70ms_deg=nearest(t+.07)['pitch_deg'],
                load_prev_N=round(float(a[wheel+'_load_N'][i-1]),6) if i>0 else None,
                load_N=0,load_next_N=round(float(a[wheel+'_load_N'][i+1]),6) if i+1<len(a['t_s']) else None))
    assert len(events)*2==record['unloaded_wheel_ms']
    return events

def suite_checks():
    stamp=fingerprint();brief={};events=[]
    for group in GROUPS:
        actual=read(ROOT/group/'results.json')
        if actual['build']!=stamp:raise AssertionError('Changed inputs: '+group)
        expected={k:args for k,args,_ in cases(group)}
        assert len(actual['pairs'])==len(expected)
        for pair in actual['pairs']:
            x=pair['old'];y=pair['new']
            assert x['case']==y['case'] and x['args']==y['args']==expected.pop(y['case'])
            if group!='stress' and y['unloaded_wheel_ms'] and y['end']=='FINISHED':
                events.extend(wheel_events(group,y['case'],y))
            for v in (x,y):
                ok=(v['end']=='FINISHED' and v['laps']==2 and not v['penalty_s'] and not v['contacts']
                    and not v['fault'] and v['stop_mm'] is not None and abs(v['stop_mm'])<50 and
                    not v['unloaded_wheel_ms'] and not v['slip_events'] and not v['alarms'] and
                    min(v['lap1_mps'] or 0,v['lap2_mps'] or 0)>=2)
                assert int(ok)==v['passed_all']
        assert not expected
        brief[group]=len(actual['pairs'])
    r=read(ROOT/'layouts/results.json')['pairs']
    std=next(p for p in r if p['new']['case']=='standard')
    for k,n in [('old','baseline'),('new','standard')]:
        measured=read(ROOT/n/'summary.json')
        assert abs(measured['elapsed_s']-std[k]['time_s'])<.00002
        assert abs(measured['pid']['timed_speed']['mean_mps']-std[k]['mean_mps'])<.00001
    if events:write_csv(ROOT/'zero_load_samples.csv',events)
    write_json(ROOT/'suite_verified.json',dict(build=stamp,paired=brief,geometry_zero_samples=len(events)))
    print('PASS paired checks',brief)

def meter_checks():
    import math
    from turn_meter import table,measure,compile_meter,Measurement
    from board_port import Inputs
    check=audit.check
    link=compile_meter()
    s=Inputs();m=Measurement()
    s.now_us=5000;s.capture_us=2**32-5000
    s.left_mps=1.8;s.right_mps=2.2;s.gyro_z=-3.8
    check(link(C.byref(s),.2,C.byref(m))==7 and math.isclose(m.travel,.02,abs_tol=1e-6)
          and (m.mps,m.yaw,m.curvature,m.lat)==(2.,-4.,-2.,-8.),'Turn observer sign and wrapping clock')
    s.left_mps=s.right_mps=.1;s.capture_us=s.now_us+1
    check(link(C.byref(s),0.,C.byref(m))==1 and m.curvature==m.travel==0.,'Low speed and invalid frame age')
    s.left_mps=float('nan')
    check(not link(C.byref(s),0.,C.byref(m)) and not m.mps,'Non-finite observer input')
    sample=table(Path(__file__).with_name('examples')/'gray8/sensors.csv')
    check(audit.rejected(lambda:measure(sample,link=link)),'Automatic calibration requires a stationary prefix')
    _,example=measure(sample,offset=0.,link=link)
    check(len(example)==len(sample)==24,'Use actual camera log format')
    for tag in ('practice','standard'):
        folder=ROOT/tag
        raw=table(folder/'telemetry.csv')
        trace=table(folder/'pace_trace.csv')
        offset,rows=measure(raw,trace=trace,link=link)
        saved=table(folder/'turn_meter/motion.csv')
        check(len(saved)==len(rows)==len(raw) and
              abs(offset-read(folder/'turn_meter/summary.json')['bias_rad_s'])<1e-8,tag+' turn observer length and gyro zero')
        for x,y,r in zip(rows,saved,raw,strict=True):
            assert all(str(v if v is not None else '')==y[k] for k,v in x.items())
            v=.5*(float(r['left_mps'])+float(r['right_mps']))
            w=float(r['gyro_z'])-offset
            assert abs(v*w-x['ay_est_mps2'])<.00001
            if x['k_motion_signed_inv_m'] is not None:assert abs(w/v-x['k_motion_signed_inv_m'])<.00001
            assert abs(float(r['age_ms'])*v-x['travel_mm'])<.0001
        check(True,tag+' independent signed curvature, lateral acceleration and image delay check')

def failure_checks():
    """复算暗光图像和停车试验，撞到锥桶不能算成功停车。"""
    from hashlib import sha256
    check=audit.check
    dark=ROOT/'illumination'
    frame=read(dark/'probe.json')
    for label in ('fast','shade'):
        where=dark/label
        s=read(where/'summary.json')
        check(recorded(where)==PRESETS[label] and s['run']['gain']==.85 and s['run']['shadow_band']
              and s['end']==('NO_PROGRESS' if label=='fast' else 'FINISHED'),'Shadow setup and outcome '+label)
        check(replay(where)['frames']==s['port']['step_count'],'Complete shadow replay '+label)
    gray=next(g for _,g,_,s,_ in clips(dark/'fast/replay.npz') if s.frame_id==frame['frame_id'])
    for label,key in (('fast','old'),('shade','new')):
        v=NativePort(build(name=PACE,defines=PRESETS[label])).probe(gray)
        check(v.threshold==frame[key] and int(bool(v.flags&16))==frame[key+'_gap']==int(key=='old'),
              'Same shadow image with '+label+' threshold')
    base=ROOT/'stopping'
    info=read(base/'summary.json')
    rows=info['rows']
    check(info['build']==fingerprint() and info['extra_c']==sha256(Path(__file__).with_name('stop_lab.c').read_bytes()).hexdigest(),
          'Emergency braking test build')
    check(len(rows)==9 and {(r['blackout_s'],r['command_rate_mps2']) for r in rows}==
          {(b,k) for b in (6.,6.4,8.3) for k in (1.65,3.7,4.35)},'All nine braking trials')
    prefixes={}
    for r in rows:
        name=r['case']
        m=signals(base/name)
        t,v=m['t_s'],m['body_mps']
        i=int(np.searchsorted(t,r['detect_s']-1.e-7))
        pre=np.column_stack([m[k][:i] for k in ('x_m','y_m','body_mps','gyro_z','left_ticks','right_ticks')])
        common=prefixes.setdefault(r['blackout_s'],pre)
        assert np.array_equal(pre,common) and abs(t[i]-r['detect_s'])<1e-6
        assert abs(v[i]-r['speed_mps'])<1e-5 and abs(t[i]-r['blackout_s']-.01)<1e-6
        assert np.max(np.diff(m['ref_mps'][i:]))<.00001
        # First contiguous 200 ms with |v| <= 0.03 m/s at 500 Hz.
        slow=np.convolve((abs(v[i:])<=.03).astype(int),np.ones(100,dtype=int),'valid')
        stop=i+int(np.flatnonzero(slow==100)[0])
        dist=np.hypot(np.diff(m['x_m'][i:stop+1]),np.diff(m['y_m'][i:stop+1])).sum()
        assert abs(t[stop]-r['stopped_s'])<1e-6 and abs(dist-r['travel_m'])<.0001
        lost=sum(np.count_nonzero(m[k+'_load_N']==0) for k in ('front','left','right'))*2
        assert r['end']=='NO_PROGRESS' and lost==r['unloaded_wheel_ms']
        contact=r['blackout_s']==6.4 and r['command_rate_mps2']<4.35 or r['blackout_s']==6. and r['command_rate_mps2']==1.65
        check(bool(r['contacts'])==contact and r['result']==('contact' if contact else 'stopped')
              and (contact or not (lost or r['slip_events'] or r['alarms'])),'Braking from identical prefix '+name)

def profile_checks():
    """Check preset identities, sensor recordings, paired trials and the failed partial lap."""
    from pace_compare import compare
    from pace_environment import cases as environment_cases
    from pace_guard_review import extract
    from pace_dynamics import make as dynamics
    import pace_profiles
    key=fingerprint()
    check=audit.check
    audit.checks.clear()
    with patch.object(audit,'OUT',ROOT):
        verify=audit.run_case('practice')
        corrected=audit.run_case('reacquire/reserve')
    for tag,kind in [('practice','reserve'),('reacquire/reserve','reserve'),('reacquire/old_confirm','old_confirm')]:
        check(recorded(ROOT/tag)==PRESETS[kind],tag+' saved compilation settings')
        check(replay(ROOT/tag)['frames']==read(ROOT/tag/'summary.json')['port']['step_count'],tag+' accurate full replay')
    # A modified metadata file must not become a source of arbitrary compiler flags.
    with TemporaryDirectory() as tmp:
        write_json(Path(tmp)/'pace_profile.json',dict(name='reserve',defines=['UNLISTED=1']))
        check(audit.rejected(lambda:pace_profiles.recorded(tmp)),'Unrecognized modified profile rejected')
    # Compare every 2 ms sample against fresh benchmarks after any source edits.
    for front,bench in [('standard','layouts/standard_new'),('practice','reserve/layouts_standard'),
                        ('reacquire/reserve','reserve/checks_unseen_22193')]:
        for file in ('motor_log.npz','power_log.npz','board_log.npz'):
            with np.load(ROOT/front/file) as a,np.load(ROOT/bench/file) as b:
                check(np.array_equal(a['columns'],b['columns']) and np.array_equal(a['data'],b['data'],equal_nan=True),
                      front+' same closed loop as benchmark '+file)
    fail=ROOT/'reacquire/old_confirm'
    summary=read(fail/'summary.json');m=read(fail/'instrument.json')
    a=signals(fail)
    t0,t1=summary['stripe_s']
    whole=a['body_mps'][a['t_s']>=t0]
    lap=a['body_mps'][(a['t_s']>=t0)&(a['t_s']<t1)]
    check(len(whole)>len(lap) and len(whole)==m['partial_timed_speed']['samples']
          and abs(whole.mean()-m['partial_timed_speed']['mean_mps'])<1.e-7
          and abs(lap.mean()-m['timed_speed']['mean_mps'])<1.e-7,'Failed run preserves full-lap and partial means separately')
    meter_checks()
    failure_checks()
    result=extract(ROOT/'reacquire')
    verify_sets=compare()
    dynamics()
    expected={(g,n):args for g in ('layouts','angles','checks') for n,args,_ in cases(g)}
    more={t:(k,args,seed) for t,k,args,seed in environment_cases()}
    for label in ('reserve','environment'):
        state=read(ROOT/label/'test.json')
        check(state['build']==key,label+' same controller')
        if label=='reserve':check(tuple(state['defines'])==PRESETS[label],label+' numeric parameters')
        for r in state['rows']:
            if label=='reserve':
                assert expected.pop((r['group'],r['case']))==r['args']
            else:
                k,args,seed=more.pop(r['case'])
                assert k==r['profile'] and seed==r['seed'] and r['args']==args and tuple(r['defines'])==PRESETS[k]
            ok=(r['end']=='FINISHED' and r['laps']==2 and not r['penalty_s'] and not r['contacts']
                and not r['fault'] and r['stop_mm'] is not None and abs(r['stop_mm'])<50 and
                not r['unloaded_wheel_ms'] and not r['slip_events'])
            assert int(ok)==r['passed']
            assert int(ok and not r['alarms'] and min(r['lap1_mps'] or 0,r['lap2_mps'] or 0)>=2)==r['passed_all']
    check(not expected and not more,'All planned reserve and environmental tests are present')
    check(read(ROOT/'verified_arm.json')['build']==read(ROOT/'suite_verified.json')['build']==key,'ARM replay and tests match current build')
    obj=dict(build=key,checks=audit.checks,practice=verify,corrected=corrected,case_study=result,geometry=verify_sets['unique_geometry'])
    write_json(ROOT/'profiles_verified.json',obj)
    print('PASS profiles',len(audit.checks),verify)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--arm',action='store_true',help='also replay every camera frame in the ARM instruction emulator')
    p.add_argument('--suite',action='store_true',help='check all completed comparison groups')
    p.add_argument('--profiles',action='store_true',help='check practice, failed lap, sensor logs and manual profiles')
    a=p.parse_args()
    record_checks(a.arm)
    if a.suite or a.profiles:suite_checks()
    if a.profiles:profile_checks()

