"""将成对的场地测试结果排成可离线阅读的对照表。保留未完赛与所有未通过项。"""
from pathlib import Path
from statistics import median
from gap_figure import D,W,G,A,B,M,L
from pace_suite import ROOT,read,match
from measure import write_csv,write_json
from transfer_figures import page
NAMES={'standard':'标准','edged':'黑边','mirror':'镜像','compact':'紧凑','detour':'长绕行',
       'ring_entry':'入口接环','ring_exit':'出口接环'}
STRESS={'noise_17':'噪声种子 17','noise_2208':'噪声种子 2208','noise_9921':'噪声种子 9921',
        'latency_2':'两帧延迟','fifty_hz':'视觉 50 Hz','drop_25':'每 25 帧丢一帧',
        'shadow':'阴影与低照度','pitch_30':'镜头俯角加 1°','scale_101':'轮速比例 1.01',
        'low_grip':'附着系数 0.75','fan_off':'关闭风机','low_charge':'电量 25% / 24%','blackout':'第 6 秒黑屏 0.3 秒'}
def describe(r):
    if r['passed_all']:return '通过'
    if r['end']!='FINISHED':
        return {'BOUNDARY':'越界或翻车','NO_PROGRESS':'停滞超时','FAIL':'判负','TIME_LIMIT':'超时','STALLED':'未继续行驶','STOPPED':'停驶'}.get(r['end'],r['end'])
    e=[]
    if r['unloaded_wheel_ms']:e.append('失载 %g ms'%r['unloaded_wheel_ms'])
    if r['slip_events']:e.append('打滑 %d 次'%r['slip_events'])
    if r['penalty_s']:e.append('罚 %g 秒'%r['penalty_s'])
    if r['contacts']:e.append('碰撞')
    if r['alarms']:e.append('电路报警')
    if r['stop_mm'] is not None and abs(r['stop_mm'])>=50:e.append('停车超差')
    if min(r['lap1_mps'] or 0,r['lap2_mps'] or 0)<2:e.append('圈速未达标')
    return '，'.join(e) or '需核对'

def number(value,n):
    return f'{value:.{n}f}' if value is not None else '—'
def load(group,folder=ROOT):
    return read(folder/group/'results.json')['pairs']
def figures(folder=ROOT):
    items={group:load(group,folder) for group in ('layouts','angles','checks','stress') if (folder/group/'results.json').exists()}
    def label(g,p):
        q=p['old'];s=q['case']
        if g=='layouts':
            name=s.removesuffix('_22189')
            return NAMES[name]+('   ·   22189' if name!=s else '')
        if g=='stress':return STRESS[s]
        ref=NAMES[q['layout']]
        if g=='checks':ref=s.split('_')[-1]
        return f"{ref}  {q['angle_deg']:+g}°  {q['offset_m']:+.2f} m"
    totals={};rows=[match(g,p['old'],p['new']) for g,pairs in items.items() for p in pairs]
    groups=items.copy()
    if all(k in items for k in ('layouts','angles','checks')):
        groups['unique_geometry']=[p for g in ('layouts','angles','checks') for p in items[g]
                                   if not (g=='angles' and p['new']['case']=='control')]
    for g,pairs in groups.items():
        both=[p for p in pairs if p['old']['passed_all'] and p['new']['passed_all']]
        totals[g]=dict(total=len(pairs),old_pass=sum(z['old']['passed_all'] for z in pairs),
           new_pass=sum(z['new']['passed_all'] for z in pairs),new_finish=sum(z['new']['end']=='FINISHED' for z in pairs),
           new_both_laps_at_2=sum(min(z['new']['lap1_mps'] or 0,z['new']['lap2_mps'] or 0)>=2 for z in pairs),
           new_unloaded=sum(z['new']['unloaded_wheel_ms']>0 for z in pairs),
           new_slips=sum(z['new']['slip_events'] for z in pairs),
           new_collisions=sum(bool(z['new']['contacts']) for z in pairs),
           new_penalties=sum(bool(z['new']['penalty_s']) for z in pairs),
           both_pass=len(both),faster_in_both=sum(p['old']['time_s']>p['new']['time_s'] for p in both),
           median_saved_s=round(median(p['old']['time_s']-p['new']['time_s'] for p in both),6) if both else None)
    write_csv(folder/'all_cases.csv',rows);write_json(folder/'totals.json',totals)
    for lst,head,sub,filename in [
       (['layouts'],'七种练习场，每种跑两套配置','无预跑表    /    22189 表示同一组场地变体种子','多场地复测'),
       (['angles','checks'],'改变出口角度与错位','前八组为原断口测试，后六组同时改变场地参数','断口复测'),
       (['stress'],'改变采集、附着和供电条件','同一工况对照两版控制器    /    每次目标为两圈并自主停车','扰动复测')]:
        if not all(g in items and items[g] for g in lst):continue
        pairs=[(g,p) for g in lst for p in items[g]]
        if lst==['layouts']:pairs.sort(key=lambda gp:('_22189' in gp[1]['old']['case'],list(NAMES).index(gp[1]['old']['layout'])))
        n=len(pairs);ht=388+59*n
        im,d,text,box=page(1700,ht,head,sub)
        count=lambda k:sum(p[k]['passed_all'] for _,p in pairs)
        text(39,171,f"原版通过 {count('old')}/{n}    ·    提速版通过 {count('new')}/{n}",25,D,True)
        text(1660,171,'均速单位为 m/s。未完赛的时间和圈均速留空。',19,M,False,'rm')
        box(31,211,1634,84+n*59)
        for x,t in [(53,'测试条件'),(410,'原版两圈 / s'),(585,'提速两圈 / s'),(728,'第一圈'),(868,'第二圈'),(1016,'峰值 / A'),(1164,'原版验收'),(1242,'提速版验收')]:
            text(x,249,t,19,M,True,'lm' if x in (53,1242) else 'rm')
        for i,(g,p) in enumerate(pairs):
            y=306+i*59
            x,z=p['old'],p['new']
            if i%2==0:d.rectangle((48,y-27,1645,y+27),fill='#f2f7f5')
            if i and (pairs[i-1][0]!=g or g=='layouts' and i==7):d.line((48,y-30,1645,y-30),fill='#a7cbbb',width=3)
            text(53,y,label(g,p),20,D,True)
            for col,num in [(410,x['time_s']),(585,z['time_s']),(728,z['lap1_mps']),(868,z['lap2_mps']),(1016,z['peak_A'])]:
                text(col,y,number(num,3 if col in (728,868) else 2),21,M if col==410 else D,col==585,'rm')
            text(1164,y,'通过' if x['passed_all'] else '未通过',20,G if x['passed_all'] else A,False,'rm')
            status=describe(z)
            text(1242,y,status,19 if len(status)<19 else 16,G if z['passed_all'] else A,True)
        text(40,ht-65,'通过条件为每圈均速至少 2 m/s、停车偏差小于 50 mm、零罚时、无碰撞和失载、无持续打滑、控制器无故障、参考板无报警。',19,D)
        note='处于黑屏、低附着等异常工况时，先检查停车保护与故障记录。' if lst==['stress'] else '两圈用时不含罚时，未通过的行只供定位问题。失载按三轮各自的时间相加，不能视为整车离地时长。'
        text(40,ht-28,note,18,M)
        im.save(folder/(filename+'.png'))
    print(totals)
if __name__=='__main__':figures()

