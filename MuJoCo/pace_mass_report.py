"""在看到成绩前固定 57 组测试。按相同控制、相同质量或相同场地分别复核。"""
import csv,math
from pathlib import Path
from statistics import median
from collections import Counter
import numpy as np
from pace_mass_suite import OUT,matrix,stamp,FRESH,REFERENCE
from pace_profiles import PRESETS
from pace_suite import ROOT,read,fingerprint
from pace_report import signals
from pace_cases_plot import describe,number,NAMES
from measure import write_json,write_csv
from gap_figure import D,G,W,A,B,M
from transfer_figures import page

def accept(r):
    return bool(r['end']=='FINISHED' and r['laps']==2 and not r['penalty_s'] and not r['contacts']
                and not r['fault'] and r['stop_mm'] is not None and abs(r['stop_mm'])<50 and
                not r['unloaded_wheel_ms'] and not r['slip_events'] and not r['alarms']
                and min(r['lap1_mps'] or 0,r['lap2_mps'] or 0)>=2)

def validate(state,complete=True):
    assert state['experiment']==stamp() and state['build']==fingerprint()
    assert state['profiles']=={n:list(PRESETS[n]) for n in ('fast','reserve','balance')}
    checks={(g,k,profile,grams):args for g,k,args,profile,grams in matrix()}
    assert len(checks)==57
    for amount,meta in state['physics'].items():
        shift=float(amount)
        assert shift==meta['shift_g'] and math.isclose(meta['car_kg'],.938) and math.isclose(meta['group_kg'],.75)
        assert math.isclose(meta['lower_mm'],shift*.225/.938,abs_tol=1e-10)
        assert math.isclose(meta['whole_car_com_above_axle_before_m']-meta['whole_car_com_above_axle_after_m'],
                            meta['lower_mm']/1e3,abs_tol=1e-10)
        delta=.225*shift/750.
        assert np.allclose(meta['chassis_com_after_m'],[.055,0.,.032-delta],atol=1e-10)
        # 从车身原点计算惯量，再平移到新的质心，独立检查与绕原质心计算的结果一致。
        di=.75*(.032**2-(.032-delta)**2)+shift*.001*(.020**2-.245**2)
        assert np.allclose(meta['inertia_after_kg_m2'],[.0035+di,.0041+di,.0046],atol=1e-10)
    for r in state['rows']:
        g,n,p,w=r['group'],r['case'],r['profile'],r['grams']
        assert r['id']==f'{g}_{n}_{p}_{w}' and checks.pop((g,n,p,w))==r['args']
        assert str(w) in state['physics'] and r['realistic']
        assert int(accept(r))==r['passed_all'],r
    if complete:assert not checks,('Waiting for',len(checks))
    return len(checks)

def sample_checks(d,r):
    """500 Hz 记录按原精度复算，统计整个仿真含出库和停车。"""
    m=signals(d);b=signals(d,'board_log')
    assert np.array_equal(m['t_s'],b['t_s']) and np.allclose(np.diff(m['t_s']),.002)
    front,left,right=[m[w+'_load_N'] for w in ('front','left','right')]
    loads=np.column_stack([front,left,right])
    assert int(np.count_nonzero(loads==0))*2==r['unloaded_wheel_ms']
    assert abs(max(abs(m['body_mps']))-r['peak_mps'])<1e-6
    assert abs(b['battery_A'].max()-r['peak_A'])<.0001
    with (d/'log.csv').open(encoding='utf-8-sig') as f:log=list(csv.DictReader(f))
    assert abs(float(log[-1]['lap1_s'])+float(log[-1]['lap2_s'])-r['time_s'])<.0001
    names=np.array([v['area'] for v in log])[m['sample'].astype(int)]
    lost=Counter(names[loads.min(axis=1)==0].tolist())
    info=read(d/'instrument.json')
    assert info['slip']['sustained_count']==r['slip_events']
    return dict(trial=r.get('id',r['case']),samples=len(front),min_N=round(float(loads.min()),5),
                front_min_N=round(float(front.min()),5),left_min_N=round(float(left.min()),5),right_min_N=round(float(right.min()),5),
                peak_abs_gyro_z=round(float(max(abs(m['gyro_z']))),6),
                lateral_p95_mm=round(float(np.percentile([abs(float(q['lateral_mm'])) for q in log],95)),3),
                peak_side_front_mps=abs(info['slip']['wheels']['front']['lateral']['value']),
                unloaded_by_area_samples=' '.join(f'{name}={k}' for name,k in sorted(lost.items())))
def summary(rows):
    return dict(total=len(rows),finish=sum(r['end']=='FINISHED' for r in rows),
                passed=sum(accept(r) for r in rows),lost=sum(r['unloaded_wheel_ms']>0 for r in rows),
                slip=sum(r['slip_events']>0 for r in rows),penalty=sum(r['penalty_s']>0 for r in rows),
                fail=[(r['case'],describe(r)) for r in rows if not accept(r)])
def paired(left,right):
    assert len(left)==len(right)
    for a,b in zip(left,right):
        assert a['args']==b['args'] and a['case']==b['case']
    saved=[a['time_s']-b['time_s'] for a,b in zip(left,right) if accept(a) and accept(b)]
    return dict(both=len(saved),faster=sum(x>0 for x in saved),median_s=round(median(saved),6) if saved else None)
def records():
    state=read(OUT/'test.json');validate(state)
    ref={}
    for g in REFERENCE:
        src=read(ROOT/g/'results.json')
        assert src['build']==state['build']
        for row in src['pairs']:
            if g=='angles' and row['new']['case']=='control':continue
            ref[g,row['new']['case']]=row['new']
    practice=read(ROOT/'reserve/test.json')
    assert practice['build']==state['build'] and tuple(practice['defines'])==PRESETS['reserve']
    reserve={(row['group'],row['case']):row for row in practice['rows'] if (row['group'],row['case']) in ref}
    assert len(ref)==len(reserve)==27
    index={(r['group'],r['case'],r['profile'],r['grams']):r for r in state['rows']}
    order=list(ref)
    normal=[ref[key] for key in order]
    practice=[reserve[key] for key in order]
    lower=[index[(*key,'balance',20)] for key in order]
    afresh=[index['fresh',n,'reserve',0] for n,_ in FRESH]
    bfresh=[index['fresh',n,'balance',20] for n,_ in FRESH]
    undisturbed=[index[g,n,'balance',0] for g,n in order if g=='layouts']
    moved=[r for r in lower if r['group']=='layouts']
    assert len(moved)==len(undisturbed)==14
    data=dict(fast=summary(normal),reserve=summary(practice),test=summary(lower),
              compare_fast=paired(normal,lower),compare_reserve=paired(practice,lower),
              fresh_base=summary(afresh),fresh_test=summary(bfresh),fresh_compare=paired(afresh,bfresh),
              same_speed_original=summary(undisturbed),same_speed_moved=summary(moved),
              same_speed_compare=paired(undisturbed,moved))
    cells=[];signals_data=[]
    for n in ('standard','compact_22189'):
        for k,m in (('fast',0),('fast',20),('balance',0),('balance',20)):
            r=ref['layouts',n] if (k,m)==('fast',0) else index['layouts',n,k,m]
            d=ROOT/'layouts'/(n+'_new') if (k,m)==('fast',0) else OUT/r['id']
            assert r['args']==ref['layouts',n]['args']
            si=sample_checks(d,r)
            signals_data.append(si)
            cells.append(dict(layout=n,profile=k,grams=m,min_N=si['min_N'],**{t:r[t] for t in (
                'time_s','mean_mps','lap1_mps','lap2_mps','stop_mm','peak_A','net_mah',
                'unloaded_wheel_ms','slip_events','penalty_s','passed_all')}))
    write_csv(OUT/'paired_four.csv',cells)
    write_csv(OUT/'loads.csv',signals_data)
    write_json(OUT/'verified.json',dict(build=state['experiment'],test_count=len(index),
               stats=data,raw_verified=signals_data,physics=state['physics']))
    return data,cells,afresh,bfresh,undisturbed,moved

def sheet(data,cells,afresh,bfresh,undisturbed,moved):
    im,d,txt,box=page(1640,1420,'降低重心能换来多少速度？','单独改变质量分布与弯速参数    /    自建场地')
    txt(40,166,'假设把 20 g 等效质量从后轴上方 245 mm 移至 20 mm，整车重心降低 4.80 mm。相机不动，总质量仍为 938 g。',21,D,True)
    txt(40,202,'每个场地都用同一套轮速 PID、轮胎、2S 电池和参考板。配重试验参数同时改变弯速、坡速、环速等，详见参数表。',20,M)
    box(31,237,1578,430)
    x=[54,279,498,647,790,967,1126,1269,1421,1572]
    for j,k in enumerate(('场地','速度参数','下移质量','两圈 / s','均速 m/s','慢圈 m/s','最小轮载','零载荷','峰值电流','结果')):
        txt(x[j],272,k,20,M,True,'lm' if j<2 else 'rm')
    for j,z in enumerate(cells):
        y=316+40*j+17*(j//4)
        if j==4:d.line((54,y-26,1588,y-26),'#ccdcd6',2)
        values=['标准' if j<4 else '紧凑 · 22189','快速' if z['profile']=='fast' else '配重试验',
                f"{z['grams']} g",number(z['time_s'],3),number(z['mean_mps'],3),number(min(z['lap1_mps'],z['lap2_mps']),3),'%.3f N'%z['min_N'],
                '%g ms'%z['unloaded_wheel_ms'],'%.2f A'%z['peak_A'],'通过' if z['passed_all'] else '未通过']
        for i,v in enumerate(values):
            color=(G if z['passed_all'] else A) if i==9 else D
            if i==5 and min(z['lap1_mps'],z['lap2_mps'])<2:color=A
            if i==7 and z['unloaded_wheel_ms']:color=A
            txt(x[i],y,v,21,color,i in (1,9),'lm' if i<2 else 'rm')
    box(31,690,759,530);box(812,690,797,530)
    txt(55,733,'同一套配重试验参数，14 组布局',24,D,True)
    txt(55,778,'每个方块代表一个场地的轮载检查。',19,M)
    for j,(items,label) in enumerate(((undisturbed,'原质量分布'),(moved,'下移 20 g'))):
        y=832+112*j
        txt(56,y,label,21,D,True)
        fail=sum(r['unloaded_wheel_ms']>0 for r in items)
        txt(753,y,f'{fail} 组出现零轮载',20,A if fail else G,True,'rm')
        for i,item in enumerate(items):
            px=57+49*i;los=item['unloaded_wheel_ms']
            d.rounded_rectangle((px,y+24,px+43,y+66),6,'#f8dec9' if los else '#daf4e7')
            if los:
                d.line((px+14,y+37,px+29,y+53),A,4)
                d.line((px+14,y+53,px+29,y+37),A,4)
            else:d.line([(px+10,y+45),(px+18,y+53),(px+33,y+36)],G,4)
    txt(55,1050,'左起为标准、黑边、镜像、紧凑、长绕行、出口接环、入口接环。',19,M)
    txt(55,1086,'后七格为相同顺序的 22189 变体。单次零载荷也记作未通过。',19,M)
    txt(55,1151,'轮载检查通过，仍可能因漏环、碰撞或单圈过慢而失分。',20,D,True)
    txt(839,733,'固定参数后再测七个新场地',24,D,True)
    txt(839,778,'场地与种子',19,M);txt(1348,778,'练习 · 原车',19,M,True,'rm')
    txt(1574,778,'试验 · 下移 20 g',19,M,True,'rm')
    for i,(a,b) in enumerate(zip(afresh,bfresh)):
        y=823+44*i
        txt(839,y,NAMES[a['case']]+'  '+str(FRESH[i][1]),20,D,True)
        for x,r in [(1348,a),(1574,b)]:
            label=f"{r['time_s']:.3f} s" if accept(r) else describe(r).replace('圈速未达标','慢圈未达标')
            if r['contacts'] and r['end']=='BOUNDARY':label='碰砖后终止'
            txt(x,y,label,20 if accept(r) else 17,G if accept(r) else A,True,'rm')
    txt(839,1151,'仅通过的记录列出两圈时间。慢圈取第一、二圈均速中较低者。',19,M)
    s=data['test'];t=data['fresh_test'];u=data['fresh_base']
    txt(40,1264,f"27 组开发场地通过 {s['passed']} 组，另测七组通过 {t['passed']} 组。练习参数在新场地通过 {u['passed']} 组。",24,D,True)
    txt(40,1317,'通过要求包括两圈均速各自达到 2 m/s、无罚时、无碰撞、无零轮载或持续打滑、无板级报警，停车误差绝对值小于 50 mm。',20,M)
    txt(40,1364,'重心与惯量来自点质量置换假设。仿真中零载荷是单轮 2 ms 采样的接触力结果。实物车架强度、支架重量与附着尚未测量。',20,M)
    im.save(OUT/'重心与圈速.png')

if __name__=='__main__':
    result=records()
    sheet(*result)
    print(result[0])

