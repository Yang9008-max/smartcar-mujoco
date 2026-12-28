"""Offline cross-check of the delivered controller runs, gap geometry and 2S logs.
No MuJoCo renderer or internet is needed. Use verify.py --full for driving tests.
"""
from pathlib import Path
from dataclasses import replace
from unittest.mock import patch
import json,zipfile,contextlib,io,math,tempfile
import numpy as np
from measure import write_json
from track import Track,config_for
from power_board import load_board,analyze,P_NAMES
from gap_tests import CASES,HOLDOUT
from wheel_slip import V_MIN
import launch
from board_options import choose
from export_board import FILES,PRESETS

HERE=Path(__file__).resolve().parent
OUT=HERE/'reports'/'transfer'
checks=[]
def check(ok,message):
    if not ok:raise AssertionError(message)
    checks.append(message)
def doc(path):
    return Path(path).read_text("utf-8-sig")
def read(path):
    return json.loads(doc(path))
def rejected(f):
    try:f()
    except ValueError:return True
    return False
def geometry():
    for name,layout,angle,dx in CASES:
        c=replace(config_for(layout),exit_deg=angle,exit_dx=dx)
        c.check();q=Track(c)
        pt=np.array([q.exit_x,q.exit_y]);d=np.array(q.exit_forward);n=np.array([-d[1],d[0]])
        sign=-1 if c.mirror else 1
        check(abs(q.exit_x-dx)<1.e-8 and np.allclose(pt,q.pvc[-1]) and
              np.allclose(d,[-math.cos(math.radians(angle)),-sign*math.sin(math.radians(angle))]),
              name+' physical portal centre and tangent')
        check(np.allclose(q.exit_local(*(pt+.09*d-.04*n)),[.09,-.04],atol=1.e-7)
              and all(q.touches(pt-.045*d+l*n) and not q.touches(pt+.045*d+l*n)
                      for l in (-.12,0,.12)),name+' square cut and signed crossing plane')
    for opts in (dict(exit_deg=11.),dict(exit_dx=-2.),dict(exit_deg=float('nan')),dict(exit_deg=1.,ring_entry=True)):
        check(rejected(replace(config_for('standard'),**opts).check),'Reject invalid geometry '+str(opts))
def menus():
    with tempfile.TemporaryDirectory() as tmp,contextlib.redirect_stdout(io.StringIO()):
        folder=Path(tmp)
        with patch.object(launch,'browse') as browser:
            for k in '123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ':
                browser.reset_mock()
                with patch('builtins.input',return_value=k):launch.data_menu()
                check(browser.call_count==1 and browser.call_args[0][0].is_file(),'D / '+k+' opens a delivered file')
        with patch.object(launch,'HERE',folder),patch.object(launch,'browse'),patch.object(launch,'own_file',return_value='user.c'),patch.object(launch,'layout_choice',return_value='standard'),patch.object(launch,'job',return_value=0) as job:
            for seq,want in ((['1'],['--sport','--pcb']),(['2'],['--layout','standard']),(['3'],['--source','user.c','--pcb','straight']),
                             (['4'],['--source','user.c','--pcb','standard']),(['5'],['--arm']),(['6',''],['--kp','0.33','2.5','0.0005']),
                             (['7'],['--video']),(['8',str(HERE/'power/reference_2s.json'),'n'],['--circuit']),
                             (['9']+['']*9+['n'],['--circuit']),(['A','',''],['--explore','-15','-0.45']),
                             (['B','22189'],['--explore','--course-seed','22189']),(['C'],['--pace']),
                             (['D'],['pace_profiles.py','reserve','--layout','standard']),
                             (['E'],['pace_profiles.py','slow_camera','--hz','50']),
                             (['F'],['pace_profiles.py','low_grip','--mu','.75']),
                             (['G'],['pace_profiles.py','no_fan','--fan-n','0']),
                             (['H'],['pace_profiles.py','capped']),
                             (['I'],['pace_profiles.py','shade','--shadow-band','--gain','.85']),
                             (['J',''],['pace_transition.py','reserve','--layout','standard']),
                             (['K','36110'],['pace_transition.py','balance','--relocate-g','20','--course-seed','36110'])):
                job.reset_mock()
                with patch('builtins.input',side_effect=seq):launch.instrument_menu()
                args=job.call_args[0][0] if job.called else []
                check(len(args)>0 and all(k in args for k in [*want,'--out','--save-every']) and
                      Path(args[-1]).is_relative_to(folder),'J / '+seq[0]+' forwards the selected options')
        with patch('builtins.input',side_effect=['']*9+['n']):
            opts=choose(folder/'c',True)
        cfg=load_board(opts[1]);ref=load_board()
        cfg['label']=ref['label']
        check(cfg==ref,'Interactive 2S defaults preserve the reference')
        with patch('builtins.input',side_effect=['nan']):
            check(rejected(lambda:choose(folder/'d',True)),'Reject nonfinite form input')
        for field,v in [('series',3),('start_soc',[1.5,.5]),('r0_mohm',[float('nan'),16]),('capacity_mah',[0,860])]:
            cfg=load_board();cfg['battery'][field]=v
            path=folder/(field+'.json');path.write_text(json.dumps(cfg),'utf8')
            check(rejected(lambda:load_board(path)),'Reject invalid circuit '+field)
def matrix(f,kind):
    with np.load(f/(kind+'_log.npz'),allow_pickle=False) as d:
        names=list(d['columns']);a=d['data']
    channels=dict(zip(names,a.T))
    valid=len(names)==len(channels)==a.shape[1]
    for key,col in channels.items():
        if kind=='motor' and key.endswith('_slip_ratio'):
            wheel=key.split('_')[0]
            scale=np.maximum(abs(channels[wheel+'_hub_mps']),abs(channels[wheel+'_rim_mps']))
            valid=valid and np.array_equal(np.isnan(col),scale<V_MIN) and not np.isinf(col).any()
        else:valid=valid and np.isfinite(col).all()
    check(valid,f.name+' finite channels, undefined low speed slip only / '+kind)
    return a,channels
def run_case(name):
    d=OUT/name
    s=read(d/'summary.json');m=read(d/'instrument.json');e=read(d/'electrical.json');cfg=load_board(d/'circuit.json')
    check(s['status']=='FINISHED' and s['completed_laps']==s['exit_count']==2 and s['entry_count']==3
          and not any(s[k] for k in ('penalty_s','failures','contacts','review','off_pvc_samples'))
          and s['driver_stop']['stopped'] and abs(s['driver_stop']['offset_mm'])<50,name+' clean laps and parking')
    a,mot=matrix(d,'motor');b,pcb=matrix(d,'board');_,p=matrix(d,'power');t=mot['t_s']
    check(m['count']==len(t)==e['sample_count'] and np.allclose(t,np.arange(len(t))*.002,atol=1.e-7,rtol=0)
          and np.array_equal(t,pcb['t_s']) and np.array_equal(t,p['t_s']),name+' 2 ms clock alignment')
    check(list(pcb)==P_NAMES and all(np.array_equal(p[k],pcb[j]) for k,j in [
          ('battery_A','battery_A'),('bus_V','bus_V'),('left_duty','left_pwm'),('right_duty','right_pwm'),
          ('left_A','left_motor_A'),('right_A','right_motor_A'),('fan_N','fan_N')]),name+' identical pack, motor and fan channels')
    check(all(np.array_equal(np.diff(mot[k+'_ticks']),mot[k+'_delta'][1:]) for k in ('left','right')) and
        all(np.std(mot[k])>.01 for k in ('gyro_z','gyro_y','accel_x','accel_y','accel_z')),name+' encoders and IMU')
    rec=analyze(b,cfg)
    check(max(rec['validation'].values())<1.e-7 and not any(z['count'] for z in rec['alarm'].values())
          and len(rec['paths'])==12 and rec==e,name+' recomputed KCL, KVL, charge, energy, thermal and alarms')
    check(abs(np.sum(pcb['battery_A'])*.002/3.6-e['net_mah'])<1.e-7 and
          abs(np.dot(pcb['battery_A'],pcb['pack_V'])*.002/3600-e['net_wh'])<1.e-7,name+' independent charge and energy sums')
    ts=s['stripe_s']
    for i,(lo,hi) in enumerate(zip(ts,ts[1:])):
        q=mot['body_mps'][(t>=lo)&(t<hi)]
        check(2.<=q.mean() and abs(q.mean()-m['per_lap'][i]['mean_mps'])<1.e-7 and
              abs(hi-lo-s['splits_s'][i])<.00002,name+' lap '+str(i+1)+' timed body mean >= 2')
    check(not m['slip']['sustained_count'] and all(w['unloaded_ms']==0 for w in m['slip']['wheels'].values()),
          name+' no sustained slip or unloading')
    html=doc(d/'dashboard.html')
    ui=json.loads(html.split('id="meta">',1)[1].split('</script>',1)[0])
    count=s['port']['step_count']
    check(len(ui['camera']['rows'])==count and all((d/'camera'/f'{i:04d}.png').is_file() for i in range((count+63)//64))
          and all((d/x).exists() for x in ui['files']),name+' camera tiles and offline links')
    check('@@META@@' not in html and 'boardLink.href' in html and '#ms-' in html,name+' linked instrument times')
    del html
    board=doc(d/'board.html')
    check('@@META@@' not in board and 'dashboard.html#ms-' in board
          and ('spice/checks.csv' in board)==(d/'spice/checks.csv').is_file(),name+' linked board times and waveform data')
    del board
    if name in ('pcb_native','slant_native'):
        g=read(d/'gap_events.json');z=g['events']
        check(g['compared_frames']==count and g['max_target_delta_mps']<=.0001 and len(z)==len(ui['gap'])
              and sum(r['mode']=='TRACK_ROAD' for r in z)==2,name+' C replay and two returns to vision')
        if name=='slant_native':
            check(s['run']['exit_deg']==-15 and s['run']['exit_dx']==-.45 and z[0]['mode']=='OUTSIDE' and
                  abs(z[0]['radius_m']-abs(z[0]['spacing_m'])/2)>.08 and any(r['dock'] for r in z),
                  'Oblique portal uses pose, then visual alignment')
        else:
            check(z[0]['mode']=='EXIT_LINE' and abs(z[0]['radius_m']-abs(z[0]['spacing_m'])/2)<1.e-5,
                  'Aligned portal uses measured spacing')
    return dict(frames=count,steps=len(t),elapsed_s=s['elapsed_s'],mean_mps=m['timed_speed']['mean_mps'],net_mah=e['net_mah'])
def compare():
    z=read(OUT/'pcb_compare/audit.json')
    check(z['within_tolerance'] and z['images']==5745 and z['pwm_cycles']==z['pid_cycles']==28720,
          'PC versus emulated Cortex-M7')
    check(read(OUT/'low_grip/instrument.json')['slip']['sustained_count']>0,'Positive control for slip')
    sp={r['case']:r for r in read(OUT/'pcb_native/spice/checks.json')}
    check(len(sp)==11 and abs(sp['steady']['mean_difference_mV'])<.001 and
          sp['switching']['ripple_pp_mV']<sp['in_phase']['ripple_pp_mV'] and
          sp['peak_pack']['battery_peak_A']>sp['peak_pack']['pack_2ms_A'],'SPICE steady, switching and phase checks')
    x=read(OUT/'pcb_sweep/results.json')
    check(len(x)==20 and sum(z['passed_all'] for z in x)==16 and
          any(z['case']=='stress' and 'min_cell_v' in z['alarms'] for z in x),'2S sweep including low voltage')
    g=read(OUT/'entry_guard/compare.json')
    check(g['before']['1721']['anchor'] and not g['after']['1721']['anchor'] and
          g['before']['2570']['mode']=='HALT' and g['after']['2570']['mode']=='EXIT_LINE' and
          g['after']['status']=='FINISHED','A crossing can no longer reset the local origin')
    x=read(OUT/'real/analysis.json');z=x['combined']['mid']
    check(sum(q['frames'] for q in x['clips'].values())==6671 and
          z['annotated']==50 and z['count']==17 and z['within5']==14,'Report both missing and detected manual midpoints')
    with zipfile.ZipFile(OUT/'车载C移植包.zip') as z:
        check(json.loads(z.read('MuJoCo/pace_presets.json'))=={k:list(v) for k,v in PRESETS.items()},
              'Simulation presets match C configuration')
        check(not z.testzip() and all(z.read('MuJoCo/'+n)==(HERE/n).read_bytes() for n in FILES)
              and all(z.read('vision_lab/'+n)==(HERE.parent/'vision_lab'/n).read_bytes() for n in ('vision.h','vision.c')),
              'Driver ZIP matches current source and documentation')
    stats={}
    for f in ('known_table_elsewhere','explore_layouts','angled_exits'):
        data=read(OUT/f/'results.json')
        check(len(data)==(16 if f=='angled_exits' else 14),f+' sample count')
        for mode in (('parallel','pose') if f=='angled_exits' else (f,)):
            cases={x['case']:x for x in data if x.get('method',mode)==mode}
            stats[mode]=dict(cases=len(cases),finished=sum(r['end']=='FINISHED' for r in cases.values()),
                      passed=sum(r['passed_all'] for r in cases.values()))
            check(len(cases)==(8 if f=='angled_exits' else 14) and
              all((not r['passed_all']) or (r['end']=='FINISHED' and min(r['lap1_mps'],r['lap2_mps'])>=2 and
              not r['unloaded_wheel_ms'] and not r['slip_events'] and not r['contacts'] and not r['penalty_s'] and not r['alarms'])
              for r in cases.values()),mode+' pass flag consistency')
            if mode=='pose':
                check(all(v['end']=='FINISHED' for v in cases.values()) and
                      abs(cases['slant']['time_s']-read(OUT/'slant_native/summary.json')['elapsed_s'])<2.e-5,
                      'Eight completed pose cases and reproducible slant timing')
    extra=read(OUT/'gap_holdout/results.json')
    check(len(extra)==6 and all(any(row['case']==k and row['angle_deg']==a and row['offset_m']==x and
          ('--course-seed '+str(seed)) in row['args'] for row in extra) for k,layout,a,x,seed in HOLDOUT),
          'Six distinct geometry and seed holdouts recorded')
    stats['holdout']=dict(cases=len(extra),finished=sum(r['end']=='FINISHED' for r in extra),
                          passed=sum(r['passed_all'] for r in extra))
    slow=read(OUT/'slant_native/slow_motion.json')
    check(slow['fps']==25 and slow['frames']==round((slow['to_s']-slow['from_s'])*100)+1 and
          (OUT/'slant_native/断口慢放.mp4').stat().st_size>100000,'Slow motion time base')
    return stats
def main():
    checks.clear();geometry();menus()
    runs={k:run_case(k) for k in ('pcb_native','pcb_arm','slant_native')}
    results=compare()
    write_json(OUT/'transfer_checks.json',dict(passed=len(checks),checks=checks,runs=runs,groups=results))
    print('PASS',len(checks),'transfer checks',results)
if __name__=='__main__':main()

