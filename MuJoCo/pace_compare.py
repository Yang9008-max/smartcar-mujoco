"""绘制实际通过率和用时，包含零轮载与未达到每圈目标的场地。"""
from statistics import median
from pace_suite import ROOT,fingerprint,read
from pace_cases_plot import NAMES,describe,number
from pace_profiles import PRESETS
from gap_figure import D,G,W,A,B,M
from measure import write_csv,write_json
from transfer_figures import page

TAGS=('old','reserve','new')
def compare():
    state=read(ROOT/'reserve/test.json')
    if state['build']!=fingerprint() or tuple(state['defines'])!=PRESETS['reserve']:
        raise ValueError('练习参数或代码有变化，需要复测')
    practice={(r['group'],r['case']):r for r in state['rows']}
    groups={};rows=[]
    for g in ('layouts','angles','checks'):
        obj=read(ROOT/g/'results.json')
        if obj['build']!=state['build']:raise ValueError('各组代码版本不一致')
        pairs=obj['pairs']
        for pair in pairs:
            case=pair['new']['case']
            match=practice[g,case]
            if match['args']!=pair['new']['args']:raise ValueError(case)
            pair['reserve']=match
            r=dict(group=g,case=case,args=match['args'],duplicate=int(g=='angles' and case=='control'))
            for k in TAGS:
                z=pair[k]
                for col in ('end','passed_all','time_s','mean_mps','lap1_mps','lap2_mps','peak_A',
                            'unloaded_wheel_ms','slip_events','penalty_s','stop_mm','contacts','alarms'):
                    r[k+'_'+col]=z[col]
            rows.append(r)
        groups[g]=pairs
    groups['unique_geometry']=[p for g,seq in groups.items() for p in seq if not (g=='angles' and p['new']['case']=='control')]
    write_csv(ROOT/'profiles.csv',rows)
    summary={}
    for g,pairs in groups.items():
        summary[g]={}
        for k in TAGS:
            data=[z[k] for z in pairs]
            both=[z['old']['time_s']-z[k]['time_s'] for z in pairs if z[k]['passed_all'] and z['old']['passed_all']]
            summary[g][k]=dict(n=len(data),finish=sum(z['end']=='FINISHED' for z in data),
                passed=sum(z['passed_all'] for z in data),lost_load=sum(z['unloaded_wheel_ms']>0 for z in data),
                slips=sum(z['slip_events'] for z in data),failures=[(z['case'],describe(z)) for z in data if not z['passed_all']],
                both_pass=len(both),faster=sum(d>0 for d in both),median_gain_s=round(median(both),6) if both else None)
    write_json(ROOT/'profiles.json',summary)
    draw(groups,summary)
    print('Compared',len(groups['unique_geometry']),'unique cases.')
    for k in TAGS:print(k,summary['unique_geometry'][k])
    return summary

def draw(groups,s):
    items=groups['layouts']
    def title(p):
        n=p['new']['case']
        return NAMES[n.removesuffix('_22189')]+(' · 22189' if n.endswith('_22189') else '')
    z=next(p for p in items if p['new']['case']=='standard')
    im,d,text,box=page(1640,1350,'哪组参数适合先跑？','相同轮速 PID    /    车载图像自主调速    /    每次两圈')
    for i,(k,label) in enumerate(zip(TAGS,('原自主视觉','练习参数    J → D','快速参数    J → C'))):
        x=32+i*530
        box(x,155,516,176,'#d9f6e4' if k=='reserve' else W)
        text(x+20,188,label,24,D,True)
        a=z[k];t=s['unique_geometry'][k]
        text(x+20,233,f"{a['time_s']:.2f} s     {a['mean_mps']:.3f} m/s",30,D,True)
        text(x+20,271,f"标准场峰值 {a['peak_mps']:.2f} m/s    电池峰值 {a['peak_A']:.2f} A",19,M)
        text(x+20,308,f"共 {t['n']} 组，完赛 {t['finish']} 组，通过 {t['passed']} 组",20,D,True)
    text(40,369,'下表为七种场地的两套配置',24,D,True)
    text(1597,369,'上方汇总另含 13 组断口变化，标准场只计一次。',19,M,False,'rm')
    box(32,400,1576,811)
    for x,v in [(53,'场地'),(391,'原版 / s'),(543,'练习 / s'),(692,'快速 / s'),
                (894,'练习慢圈 / m/s'),(1109,'快速慢圈 / m/s'),(1150,'练习验收'),(1381,'快速验收')]:
        text(x,435,v,19,M,True,'lm' if x in (53,1150,1381) else 'rm')
    for i,p in enumerate(items):
        y=485+i*53
        if i%2==0:d.rectangle((44,y-25,1594,y+25),fill='#f2f7f5')
        if i==7:d.line((44,y-26,1594,y-26),fill='#a7cbbb',width=2)
        text(53,y,title(p),20,D,True)
        for k,x in zip(TAGS,(391,543,692)):
            text(x,y,number(p[k]['time_s'],2),21,D,k=='reserve','rm')
        for k,x,u in [('reserve',894,1150),('new',1109,1381)]:
            a=p[k];low=min(a['lap1_mps'] or 0,a['lap2_mps'] or 0)
            text(x,y,number(low or None,3),21,D if low>=2 else A,False,'rm')
            text(u,y,describe(a),19,G if a['passed_all'] else A,True)
    text(40,1250,'慢圈取两圈中较低的车身均速。验收要求两圈各达 2 m/s、停车偏差小于 50 mm、无罚时、无碰撞、无失载、无持续打滑和故障报警。',19,D)
    text(40,1290,'同一组参数适用于表中所有场地。控制器拿不到布局、场地种子和裁判坐标。计时从首次过线至第三次过线，峰值电流按 500 Hz 记录。',19,M)
    text(40,1322,'标准场为自建练习场。3 N 风机、2S 电池和参考 PCB 使用模型参数，尚未用实车标定。',19,M)
    im.save(ROOT/'速度参数对照.png')

if __name__=='__main__':compare()

