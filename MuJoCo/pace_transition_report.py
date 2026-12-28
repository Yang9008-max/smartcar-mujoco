"""按冻结的输入核对两种车的各 41 场记录，分组保留每一场未通过原因。"""
import argparse,hashlib
import numpy as np
from pace_transition_tests import schedule,test_key,HOLDOUT,PROFILES
from pace_transition_driver import ROOT,key
from pace_transition_replay import CASES,DEFAULT,check_logs
from pace_mass_suite import OUT
from pace_mass_report import accept,summary,paired,sample_checks,validate
from pace_suite import read,fingerprint
from pace_profiles import PRESETS
from pace_report import signals
from pace_cases_plot import number,describe,NAMES
from gap_figure import D,G,W,M,A,B,L
from transfer_figures import page
from measure import write_csv,write_json

def results(subset):
    s=summary(subset)
    s.update(both_laps_2=sum(min(z['lap1_mps'] or 0,z['lap2_mps'] or 0)>=2 for z in subset),
             contact=sum(bool(z['contacts']) for z in subset),alarm=sum(bool(z['alarms']) for z in subset),
             worst_lap_mps=min((min(z['lap1_mps'],z['lap2_mps']) for z in subset if z['end']=='FINISHED'),default=None),
             max_pack_A=max(z['peak_A'] for z in subset),min_bus_V=min(z['min_bus'] for z in subset))
    s['fail']=[dict(id=z.get('id',z['group']+'_'+z['case']),args=z['args'],why=describe(z)) for z in subset if not accept(z)]
    return s

def validate_data(complete=True):
    base=read(OUT/'test.json');validate(base)
    old=read(OUT.parent/'reserve/test.json')
    assert old['build']==fingerprint() and tuple(old['defines'])==PRESETS['reserve']
    cur=read(ROOT/'results.json')
    assert cur['test']==test_key() and cur['build']==key()
    jobs=list(schedule())
    assert len(jobs)==82 and len(set(jobs))==82
    assert len({q[-1] for q in jobs})==41
    expected={(p,g,group,n):args for p,g,group,n,args in jobs}
    table={}
    for r in cur['rows']:
        p,g,grp,n=r['profile'],r['grams'],r['group'],r['case']
        assert r['args']==expected.pop((p,g,grp,n)) and r['id']==f'{grp}_{n}_{p}_{g}'
        assert r['realistic'] and accept(r)==bool(r['passed_all']),r['id']
        assert cur['mass'][p]==base['physics'][str(g)]
        if r['end']=='FINISHED':
            assert r['laps']==2 and min(r['lap1_mps'],r['lap2_mps'])-1.e-5<=r['mean_mps']<=max(r['lap1_mps'],r['lap2_mps'])+1.e-5
        table[p,grp,n]=r
    if not complete:return len(expected)
    assert not expected,('Unfinished',len(expected))
    earlier={(r['profile'],r['group'],r['case']):r for r in base['rows'] if (r['profile'],r['grams']) in PROFILES}
    earlier.update({('reserve',r['group'],r['case']):r for r in old['rows'] if r['case']!='control'})
    assert len(earlier)==68
    order=[(grp,n) for p,g,grp,n,args in jobs if p=='balance']
    assert order[34:]==[('new',n) for n,_ in HOLDOUT]
    assert sum(x[0] in ('layouts','angles','checks') for x in order)==27
    assert sum(x[0]=='fresh' for x in order)==7
    profiles={};prior={};report=dict(test=test_key(),build=key(),profiles={})
    changes=[];size=[]
    for p,g in PROFILES:
        refs=prior[p]=[earlier[p,grp,n] for grp,n in order[:34]]
        now=profiles[p]=[table[p,grp,n] for grp,n in order]
        for orig,new in zip(refs,now[:34],strict=True):
            assert orig['args']==new['args'] and orig['case']==new['case']
            assert accept(orig)==bool(orig['passed_all'])
            changes.append(dict(profile=p,grams=g,group=new['group'],case=new['case'],args=new['args'],
                original=describe(orig),transition=describe(new),
                before_s=orig['time_s'],after_s=new['time_s'],before_penalty_s=orig['penalty_s'],after_penalty_s=new['penalty_s'],
                before_end=orig['end'],after_end=new['end'],before_unloaded_ms=orig['unloaded_wheel_ms'],
                after_unloaded_ms=new['unloaded_wheel_ms'],before_ok=orig['passed_all'],after_ok=new['passed_all']))
        report['profiles'][p]=dict(grams=g,old=results(refs),first27=results(now[:27]),second7=results(now[27:34]),
                                   development=results(now[:34]),new7=results(now[34:]),both_ok=paired(refs,now[:34]),
                                   recovered=[y['id'] for x,y in zip(refs,now[:34]) if not accept(x) and accept(y)],
                                   regressed=[y['id'] for x,y in zip(refs,now[:34]) if accept(x) and not accept(y)])
        for grp,n in (('layouts','standard'),('layouts','ring_entry'),('fresh','compact'),('fresh','ring_entry')):
            r=table[p,grp,n];folder=ROOT/r['id']
            if r['end']=='FINISHED':size.append(sample_checks(folder,r))
        # 标准场无需触发修正的地方应保持完全一致。
        ref_folder=OUT/'replay/normal' if p=='balance' else OUT.parent/'practice'
        report['profiles'][p]['standard_identical']=check_logs(ref_folder,ROOT/now[0]['id'])
    report['same_conditions']={}
    for label,subset in (('development',slice(0,34)),('new7',slice(34,41))):
        report['same_conditions'][label]=paired(profiles['reserve'][subset],profiles['balance'][subset])
    loss=[]
    r=table['balance','fresh','ring_entry']
    m=signals(ROOT/r['id'])
    for wheel in ('front','left','right'):
        for i in np.flatnonzero(m[wheel+'_load_N']==0):
            loss.append(dict(wheel=wheel,t_s=round(float(m['t_s'][i]),6),preceding_N=round(float(m[wheel+'_load_N'][i-1]),4),
                             following_N=round(float(m[wheel+'_load_N'][i+1]),4),speed_mps=round(float(m['body_mps'][i]),5)))
    assert len(loss)*2==r['unloaded_wheel_ms']
    report['entry_36113_zero_load']=loss
    write_csv(ROOT/'paired_34.csv',changes)
    write_csv(ROOT/'loads.csv',size)
    write_json(ROOT/'verified.json',report)
    plot(report,profiles)
    return report

def plot(report,profiles):
    im,d,text,box=page(1660,1304,'先把漏环和撞砖算进去，再比较圈速','每版 41 场   /   两圈计时   /   独立记录')
    text(40,171,'先在 34 个已看过的场地上复查三个改动，再用 7 个新种子复测。两套控制都读本车传感器，速度参数和质量分布不同。',21,D,True)
    for col,(p,name,c) in enumerate((('reserve','原车   ·   练习参数',B),('balance','低重心假设   ·   提高弯速',G))):
        x=30+810*col;box(x,212,790,338)
        report_p=report['profiles'][p]
        text(x+25,255,name,26,c,True)
        base=profiles[p][0]
        text(x+758,255,f"标准场 {base['time_s']:.3f} s    {base['mean_mps']:.3f} m/s",19,D,True,'rm')
        for y0,cell in zip((24,301,469,656),('场地与版本','完赛','两圈均达标','全项通过')):
            text(x+y0,315,cell,19,M,True)
        for j,(label,k) in enumerate((('开发场地   改前','old'),('开发场地   改后','development'),('新场地       改后','new7'))):
            y=368+j*63;s=report_p[k]
            d.line((x+24,y-29,x+758,y-29),fill=L,width=1)
            text(x+24,y,label,21,D)
            for xx,f in ((301,'finish'),(469,'both_laps_2'),(656,'passed')):
                text(x+xx,y,f"{s[f]} / {s['total']}",23,c if f=='passed' else D,True)
    box(30,575,1600,549)
    text(57,613,'7 组新场地的两圈均速和检查结果',25,D,True)
    text(1608,613,'两列速度分别对应第一、第二圈，单位 m/s',18,M,False,'rm')
    for x,s,c in ((61,'场地',M),(228,'种子',M),(416,'原车  1 圈',B),(594,'2 圈',B),(724,'验收',B),
                  (1035,'低重心  1 圈',G),(1242,'2 圈',G),(1370,'验收',G)):
        text(x,673,s,19,c,True)
    for j,(name,seed) in enumerate(HOLDOUT):
        y=726+j*56
        b,a=profiles['balance'][34+j],profiles['reserve'][34+j]
        assert a['case']==b['case']==name
        if not (accept(a) and accept(b)):d.rectangle((46,y-26,1612,y+26),fill='#fff4e6')
        text(61,y,NAMES[name],21,D,True);text(228,y,seed,20,M)
        for r,x1,x2,x3 in ((a,416,594,724),(b,1035,1242,1370)):
            for x,k in ((x1,'lap1_mps'),(x2,'lap2_mps')):
                text(x,y,number(r[k],3),21,D if (r[k] or 0)>=2 else A,True)
            text(x3,y,describe(r),18,G if accept(r) else A,True)
    text(41,1165,'全项要求每圈均速至少 2 m/s，停车偏差小于 50 mm，无罚时、碰撞、零轮载、持续打滑、电路告警或控制器故障。',20,D,True)
    text(41,1209,'同一组参数在标准场改前、改后的 500 Hz 电机、电源和 PCB 记录完全一致。改动解决的是部分场地漏环、碰砖和坡脚过快的问题。',19,M)
    text(41,1250,'低重心模型将等效 20 g 质量下移 225 mm，整车重心降低 4.80 mm。所有数据取自仿真，7 个新种子无法代表真实比赛的通过率。',19,M)
    im.save(ROOT/'场地复核.png')

def replay_checks():
    report=read(ROOT/'verified.json')
    assert report['test']==test_key()
    package=read(ROOT/'export_verified.json')
    assert package['build']==key()
    assert hashlib.sha256((ROOT/'衔接版C源码.zip').read_bytes()).hexdigest()==package['archive_sha256']
    evidence={}
    for n in DEFAULT:
        path=ROOT/'replay'/n
        r=read(path/'verified.json')
        assert r['id']==CASES[n] and r['test']==test_key()
        assert check_logs(path,ROOT/r['id'])==r['samples_500hz']
        k=read(path/'transition.json')['profile']
        host=package['profiles'][k]['replay'][n]
        assert host['frames']==r['camera_frames'] and max(host['max_wheel_diff'],host['max_angle_diff'])<.0001
        arm=read(path/'arm_verified.json')
        assert arm['test']==test_key() and arm['id']==r['id'] and arm['replay']['frames']==r['camera_frames']
        assert max(arm['replay']['max_wheel_diff'],arm['replay']['max_angle_diff'])<.0001
        evidence[n]=dict(controller=k,frames=host['frames'],physical_samples=r['samples_500hz']['motor'][0],
                         arm=arm['replay'],native=host)
        for target in ('看相机提速.html','board.html','dashboard.html','turn_meter/motion.csv','pace_trace.csv'):
            assert (path/target).stat().st_size>1000
    ring=read(OUT/'window/compared.json');brick=read(ROOT/'edge_verified.json')
    assert brick['closed_loop_inputs_compared']==482 and brick['build']==ring['full_build']==test_key()
    assert all(r['identical_pixels']==188*120 for r in ring['frames'])
    write_json(ROOT/'all_replays_verified.json',dict(test=test_key(),evidence=evidence,
        total_frames=sum(r['frames'] for r in evidence.values()),total_samples=sum(r['physical_samples'] for r in evidence.values())))
    print('Frame checks',sum(r['frames'] for r in evidence.values()))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--partial',action='store_true')
    p.add_argument('--replays',action='store_true')
    opts=p.parse_args()
    if opts.partial:print('Waiting for',validate_data(complete=False),'cases')
    else:
        result=validate_data()
        for name,v in result['profiles'].items():print(name,v['development'],v['new7'])
        print('paired',result['same_conditions'])
        if opts.replays:replay_checks()

