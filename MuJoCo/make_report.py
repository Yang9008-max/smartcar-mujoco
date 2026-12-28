"""Build the local summary from the measured results, with cross-run consistency checks."""
import json,csv
from pathlib import Path
import numpy as np
from panel import areas
from track import HERE,LAYOUTS,SCENES
from review import UI,report
from export_samples import spec
from batch import clear_race
ROOT=HERE/'reports'
def js(path):return path.with_suffix('.json')
def get(path):return json.loads(js(path).read_text('utf8'))
def table(path):
    with path.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def confirm(original,again):
    a=table(ROOT/original/'telemetry.csv');b=table(ROOT/again/'predictions.csv')
    if len(a)!=len(b):raise ValueError('Not the same frame count')
    for k in b[0]:
        if k=='controller_us':continue
        if any(x[k]!=y[k] for x,y in zip(a,b)):raise ValueError('Replay mismatch: '+k)
    return len(a)
def data():
    pilot={name:'pilot_30' if name=='standard' else 'pilot_'+name for name in LAYOUTS}
    names=['map_30','map_50','shadow_30','edges_30','replay_edges','replay_baseline','user_straight','user_turn','user_lost','detour_slow',*LAYOUTS[1:],
           *pilot.values(),'pilot_50','lagged','faded','mono_30','fixed_hold','old_cal','new_cal']
    names.extend('stop_'+k for k in (*LAYOUTS,'delay','50','negative'))
    names.extend(('entry','entry_original','entry_guide'))
    names.extend(('gate270_base','gate270_low','gate360_base','gate360_door','gate500_base','gate500_door'))
    names.extend(('gate_replay_terrain','gate_replay_door'))
    names.extend(('ramp30_base','ramp25_base','ramp30_replay','ramp30_near','ramp25_near','ramp20_near',
                  'detour_mixed','detour_homing','manual_example'))
    names.extend(('import_example','external_bmp','width_example/before','width_example/after'))
    names.extend('fault_'+k for k in ('bias','calibrated','mixed','relock','blackout','smooth','wheel','noise'))
    results={k:get(ROOT/k/'summary') for k in names}
    for n in (270,360,500):
        a=results[f'gate{n}_base'];b=results[f'gate{n}_'+('low' if n==270 else 'door')]
        if a['run']['gate_mm']!=n or a['completed_laps'] or (('gate_bar' in a['contacts'])!=(n==270)):
            raise ValueError('Review baseline for gate '+str(n))
        if (b['run']['gate_mm']!=n or b['completed_laps']!=2 or b['contacts'] or b['penalty_s']
              or b['route']['wheel_support']['missing_steps'] or not b['driver_stop']['stopped']
              or sum(e['event']=='RING' for e in b['events'])!=6):
            raise ValueError('Review aperture or controller for gate '+str(n))
    aa,bb=[table(ROOT/('gate_replay_'+k)/'predictions.csv') for k in ('terrain','door')]
    orig=table(ROOT/'gate360_base/telemetry.csv')
    if (len(aa)!=91 or len(bb)!=91 or float(aa[42]['portal_spacing_m'])!=0 or
         abs(float(bb[42]['portal_spacing_m'])-.834)>.002 or
         any(x[k]!=y[k] for x,y in zip(aa,orig) for k in x if k!='controller_us') or
         any(x[k]!=y[k] for x,y in zip(aa,bb) for k in ('frame_id','capture_us','now_us','left_mps','right_mps','yaw_rate'))):
        raise ValueError('Review camera prefix and the two replay traces')
    for ext in ('.png','.pgm'):
        if len({(ROOT/k/('frames/f00042'+ext)).read_bytes()
              for k in ('gate360_base','gate_replay_terrain','gate_replay_door')})!=1:
            raise ValueError('Different input frames for gate comparison')
    ref=table(ROOT/'user_straight'/'telemetry.csv')
    check=table(ROOT/'import_example'/'predictions.csv')
    if len(check)!=24 or not all(a[key]==b[key] for a,b in zip(ref,check)
            for key in b if key not in ('area','controller_us')):
        raise ValueError('Review import sample predictions')
    total=confirm('shadow_30','replay_baseline')
    if total!=confirm('edges_30','replay_edges'):raise ValueError('different image sources')
    a,b=[table(ROOT/k/'predictions.csv') for k in ['replay_baseline','replay_edges']]
    if any((u['frame_id'],u['target_px'],u['now_us'])!=(v['frame_id'],v['target_px'],v['now_us']) for u,v in zip(a,b)):
        raise ValueError('inconsistent measurements')
    shared=[(abs(float(x['residual_px'])),abs(float(y['residual_px']))) for x,y in zip(a,b) if x['residual_px'] and y['residual_px']]
    common=dict(n=len(shared),p95=np.round(np.quantile(shared,.95,axis=0),3).tolist())
    te=[('00_start','车库',''),('01_zebra','斑马线','zebra'),('02_ramp','上坡','ramp'),('03_crest','坡顶','crest'),
         ('04_bricks','连续红砖',''),('05_turn','弯道','turn'),('06_single','单侧环岛',''),('07_s','S 弯',''),
         ('08_cross','十字路口','cross'),('09_eight','八字入口','eight'),('10_switch','两环切换','switch'),
         ('11_exit','出口','exit'),('12_gap','断路区','gap'),('13_return','重新入轨','return')]
    def pair(stem,title,lab,folder1,folder2):
        files=[k+'/frames/'+stem for k in (folder1,folder2)]
        x,y=[get(ROOT/k) for k in files]
        if (x['frame_id'],x['now_us'])!=(y['frame_id'],y['now_us']):raise ValueError('unpaired frame')
        if (ROOT/(files[0]+'.pgm')).read_bytes()!=(ROOT/(files[1]+'.pgm')).read_bytes():raise ValueError('unmatched camera input')
        return dict(key=stem,title=title,lab=lab,files=files,values=[x,y])
    pics=[pair('f00488','反例 · 单环 #488','ring','replay_baseline','replay_edges'),
          pair('f00239','反例 · 红砖 #239','brick','replay_baseline','replay_edges')]
    pics.extend(pair(k,v,q,'shadow_30','edges_30') for k,v,q in te)
    jump={}
    for key in ('map_30','pilot_30','pilot_detour','entry'):
        seq=[(v,get(ROOT/key/'frames'/k)['t_s']) for k,v,q in te]
        if key=='pilot_detour':
            start=next(e['time'] for e in results[key]['events'] if e['event']=='EXIT')
            seq.extend([('外侧绕行',start+6),('调头对准入口',start+18)])
        if key=='pilot_30':
            seq.extend([('识别单环',get(ROOT/key/'frames/f00548')['t_s']),
                        ('判断断口',get(ROOT/key/'frames/f02920')['t_s'])])
        if key=='entry':
            seq.extend([('条纹与单环同帧',get(ROOT/key/'frames/f00054')['t_s']),
                        ('第三次确认条纹',results[key]['driver_stop']['confirmed'][2]['time']),
                        ('自主停稳',results[key]['simulation_s'])])
        seq.extend([('第二圈',results[key]['stripe_s'][1]),('过线停车',results[key]['stripe_s'][2]-.8)])
        jump[key]=sorted(seq,key=lambda q:q[1])
    info={}
    for name in SCENES:
        m=get(HERE/'scenes'/name/'track')
        info[name]=dict(travel=m['route_length'],road=m['pvc_path_length'],
             gap=m['route_length']-m['pvc_path_length'],w=m['config']['width'],gate=m['config']['gate'],
             r=m['config']['eight_radius'],bricks=len(m['bricks']),x=m['config']['brick_gap'],height=m['ramp_height'])
    for key in pilot.values():
        r=results[key]
        if (r['status']!='FINISHED' or r['penalty_s'] or r['contacts'] or r['route']['wheel_support']['missing_steps']
            or r['completed_laps']!=2 or sum(e['event']=='RING' for e in r['events'])!=6):
            raise ValueError('Review full-race conclusions: '+key)
    before=results['entry_original'];after=results['entry']
    if before['penalty_s']!=60 or after['penalty_s'] or not after['driver_stop']['stopped']:
        raise ValueError('Review entrance challenge outcomes')
    for suffix in ('png','pgm'):
        if (ROOT/'entry'/('frames/f00054.'+suffix)).read_bytes()!=(ROOT/'entry_original'/('frames/f00054.'+suffix)).read_bytes():
            raise ValueError('Entrance challenge no longer has identical inputs')
    for k in (*LAYOUTS,'delay','50','negative'):
        r=results['stop_'+k];d=r['driver_stop']
        if r['status']!='FINISHED' or r['contacts'] or r['penalty_s'] or r['route']['wheel_support']['missing_steps']:
            raise ValueError('Review autonomous braking race: '+k)
        if k=='negative':
            if d['stopped'] or r['end']!='STOP_TIMEOUT':raise ValueError('Control unexpectedly parked')
        elif not d['stopped'] or not 0<d['offset_mm']<50 or len(d['confirmed'])!=3:
            raise ValueError('Review autonomous braking: '+k)
    ramp=pair('f00158','反例 · 坡顶 #158','crest','ramp30_base','ramp30_replay')
    x,y=ramp['values']
    if ((ROOT/'ramp30_base/frames/f00158.png').read_bytes()!=(ROOT/'ramp30_replay/frames/f00158.png').read_bytes()
        or (x['look'],y['look'])!=(87,107) or abs(x['residual_px'])<11 or abs(y['residual_px'])>.25
        or results['ramp30_base']['end']!='NO_PROGRESS' or not results['ramp25_base']['route']['wheel_support']['missing_steps']
        or results['detour_mixed']['status']!='FAIL' or results['detour_mixed']['completed_laps']!=1):
        raise ValueError('Review recorded crest and long-return failures')
    for k in ('ramp30_near','ramp25_near','ramp20_near','detour_homing'):
        r=results[k]
        if (r['status']!='FINISHED' or r['penalty_s'] or r['contacts'] or r['route']['wheel_support']['missing_steps']
            or r['completed_laps']!=2 or not r['driver_stop']['stopped']):
            raise ValueError('Review closed-loop terrain runs: '+k)
    labels=table(ROOT/'manual_example/predictions.csv')
    if (len(labels)!=24 or float(labels[0]['residual_px'])!=-.02 or
        any(q['residual_px'] for q in labels[1:])):
        raise ValueError('Review manual example')
    runs=[];terrain=[]
    for group,seed,source,stress in [('seven',None,'entry.c',None),('seven_22001',22001,'entry.c',None),
                                    ('terrain_peak',None,'terrain.c','peak'),('terrain_mixed',22002,'terrain.c','mixed')]:
        suite=get(ROOT/group/'summary')
        rows=suite['rows']
        if (suite.get('course_seed')!=seed or len(rows)!=len(SCENES) or
            set(q['sample'] for q in rows)!=set(SCENES) or not
            all(q['source']==source and clear_race(q,True) for q in rows)):
            raise ValueError('Review seven-field regression: '+group)
        for q in rows:
            raw=get(ROOT/group/q['folder']/'summary')
            if (raw['run'].get('course_seed')!=seed or raw['track']!=q['sample'] or
                raw['driver_stop']['offset_mm']!=q['stop_mm'] or raw['training_score_s']!=q['score_s'] or
                sum(e['event']=='CROSS_STRAIGHT' for e in raw['events'])!=4 or
                sum(e['event']=='CONE_INSIDE' for e in raw['events'])!=16):
                raise ValueError('Check suite contents: '+q['sample'])
            if stress:
                args=raw['run']
                if (suite['stress']!=stress or args['seed']!=(2207 if stress=='peak' else 6505)
                    or args['ramp_deg']!=(30. if stress=='peak' else None) or args['gyro_bias_dps']!=.3
                    or args['noise']!=2. or args['blur']!=.3 or args['wheel_noise']!=.005
                    or args['gyro_noise_dps']!=.08 or args['latency']!=1 or args['drop_every']!=14):
                    raise ValueError('Review stress configuration: '+group)
            (terrain if stress else runs).append(dict(offset=q['stop_mm'],steps=raw['route']['wheel_support']['steps']))
    experiments={}
    for k in ('mixed','relock'):
        rows=table(ROOT/('fault_'+k)/'telemetry.csv')
        trials=[dict(frame=int(x['frame_id']),dy=1000*float(x['return_dy_m']),mode=int(float(x['pilot_mode'])))
            for i,x in enumerate(rows) if float(x['end_hits'])==4 and float(rows[i-1]['end_hits'])!=4]
        if len(trials)!=2 or trials[1]['mode']!=(9 if k=='mixed' else 5):
            raise ValueError('Review estimator comparison: '+k)
        experiments[k]=trials
    for k in ('blackout','smooth'):
        r=results['fault_'+k];rows=table(ROOT/('fault_'+k)/'telemetry.csv')
        first=next(x for x in rows if float(x['t_s'])>=r['run']['blackout_at'])
        experiments[k]=dict(frame=int(first['frame_id']),mm=1000*(float(rows[-1]['x_m'])-float(first['x_m'])))
    wheels=get(ROOT/'media/wheel_test')
    if any(r['lost_steps'] or r['peak_front_motor_Nm'] for r in wheels['runs']):
        raise ValueError('Review front-wheel bench test')
    return dict(results=results,links=info,pilot=pilot,common=common,total=total,photos=pics,jumps=jump,area=areas,wheels=wheels,
        runs=runs,terrain=terrain,crest=ramp,experiments=experiments,
        verified=get(ROOT/'verification')['passed'])
def main():
    d=data()
    for name in d['results']:report(ROOT/name)
    for group in ('comparison','seven','seven_22001','terrain_peak','terrain_mixed'):
        for p in (ROOT/group).rglob('summary.json'):
            if (p.parent/'telemetry.csv').exists() or (p.parent/'predictions.csv').exists():report(p.parent)
    raw=json.dumps(d,ensure_ascii=False,separators=(',',':'),allow_nan=False).replace('<','\\u003c')
    page=(UI/'overview.tpl').read_text('utf8')
    text=page.replace('/*THEME*/',(UI/'theme.css').read_text('utf8')).replace('/*CODE*/',(UI/'overview.js').read_text('utf8'))
    (HERE/'打开仿真报告.html').write_text(text.replace('/*DATA*/',raw),encoding='utf8')
    print('Matched',d['total'],'live and replay samples per algorithm. Shared:',d['common'])
if __name__=='__main__':main()

