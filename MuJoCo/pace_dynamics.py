"""按 2 ms 物理采样拆开速度、力矩、H 桥指令和电流限制。只读已完成的实验。"""
import numpy as np
from pace_suite import ROOT,read
from pace_report import signals,telemetry,ZONES
from measure import write_csv,write_json
from transfer_figures import page
from gap_figure import D,G,B,M,A,W

def inspect(name):
    folder=ROOT/name
    s=read(folder/'summary.json')
    info=read(folder/'instrument.json')
    a=signals(folder);b=signals(folder,'board_log');p=signals(folder,'power_log')
    t=a['t_s'];ts=s['stripe_s']
    assert len(ts)==3 and np.array_equal(t,b['t_s']) and np.array_equal(t,p['t_s'])
    ok=(t>=ts[0])&(t<ts[-1])
    v=a['body_mps'];cfg=info['electrics']['calibration']
    def both(src,tag):
        return np.maximum(abs(src['left_'+tag]),abs(src['right_'+tag]))
    command=both(b,'cmd_duty')
    current_req=both(a,'tau_Nm')/(cfg['gear']*cfg['efficiency']*cfg['motor_kt'])
    clipped=current_req>cfg['current_a']
    pwm_high=command>=cfg['duty']-.5/cfg['pwm_counts']
    pid=both(a,'saturated')>0
    active=p['current_limited']>0
    # qj_voltage 的 limited 将电流请求裁剪和占空比裁剪合并为一位。
    # 只在本次没有接近 PWM 顶限时，才能把它逐点归因给电流请求。
    assert not np.any(ok&pwm_high) and np.array_equal(clipped[ok],p['voltage_limited'][ok]>0)
    rec=telemetry(folder)
    index=np.rint(a['sample']).astype(int)
    assert min(index)>=0 and max(index)<len(rec)
    areas=np.array([r['area'] for r in rec])[index]
    assert set(areas[ok])<=set(x for z in ZONES.values() for x in z)
    code=both(b,'motor_A')
    fmin=np.minimum.reduce([a[w+'_load_N'] for w in ['front','left','right']])
    def sec(mask):return round(float(np.count_nonzero(mask))*.002,4)
    def segment(mask):
        selected=ok&mask;n=int(selected.sum())
        return dict(samples=n,time_s=sec(selected),distance_m=round(float(v[selected].sum())*.002,5),
            mean_mps=round(float(v[selected].mean()),5),peak_mps=round(float(v[selected].max()),5),
            pid_limit_s=sec(pid&selected),request_clip_s=sec(clipped&selected),pwm_clip_s=sec(pwm_high&selected),
            plant_limit_s=sec(active&selected),max_pwm=round(float(command[selected].max()),5),
            peak_pack_A=round(float(b['battery_A'][selected].max()),5),
            peak_motor_A=round(float(code[selected].max()),5),min_wheel_N=round(float(fmin[selected].min()),5))
    data=[dict(run=name,zone=k,**segment(np.isin(areas,labels))) for k,labels in ZONES.items()]
    all_laps=segment(ok)
    assert sum(r['samples'] for r in data)==all_laps['samples']==s['pid']['timed_speed']['samples']
    for k in ('pid_limit_s','request_clip_s'):
        assert abs(sum(y[k] for y in data)-all_laps[k])<1.e-6
    bounds=[-np.inf,1.,2.,2.5,3.,3.5,4.,np.inf]
    hist=[sec(ok&(v>=lo)&(v<hi)) for lo,hi in zip(bounds,bounds[1:])]
    assert abs(sum(hist)-all_laps['time_s'])<1.e-5
    return dict(total=all_laps,by_zone=data,speed_seconds=hist,
            request_limit_A=cfg['current_a'],pwm_limit=cfg['duty'],
            pid_torque_limit=info['gains']['max_torque'],
            request_unclipped_peak_A=round(float(max(current_req[ok])),6))

def make():
    runs={k:inspect(k) for k in ('baseline','practice','standard')}
    rows=[r for item in runs.values() for r in item['by_zone']]
    write_csv(ROOT/'dynamics.csv',rows)
    x=runs['standard'];q=x['total'];old=runs['baseline'];practice=runs['practice']
    bands=['低于 1','1 至 2','2 至 2.5','2.5 至 3','3 至 3.5','3.5 至 4','达到 4']
    write_json(ROOT/'dynamics.json',dict(bands_mps=bands,runs=runs))
    im,d,text,box=page(1640,1330,'跑得慢，限制到底在哪？','标准场两圈    /    计时区间 500 Hz 记录')
    box(32,156,770,468);box(820,156,788,468)
    text(56,194,'车身在各速度区间待了多久',25,D,True)
    text(56,232,'速度 / m/s',18,M)
    text(646,232,'原版 / s',18,B,True,'rm');text(776,232,'快速 / s',18,G,True,'rm')
    for i,(a,b) in enumerate(zip(old['speed_seconds'],x['speed_seconds'])):
        y=273+i*47
        text(56,y,bands[i],20,D,True)
        for offset,k,col in [(-10,a,B),(3,b,G)]:
            if k:d.rectangle((187,y+offset,187+16.7*k,y+offset+9),fill=col)
        text(642,y,'%.3f'%a,21,B,False,'rm')
        text(772,y,'%.3f'%b,21,G,True,'rm')
    text(56,595,'每段包含下限，不含上限。最后一段包含所有 ≥ 4 m/s 的采样点。',17,M)
    text(846,194,'后轮指令在哪一级触顶',25,D,True)
    for j,k in enumerate(('原版','练习','快速')):
        text(1328+123*j,237,k,19,D,True,'rm')
    for j,(title,k,factor,fmt) in enumerate([
         ('轮速 PID 达力矩限值 / s','pid_limit_s',1,'%.3f'),
         ('软件请求电流限幅 / s','request_clip_s',1,'%.3f'),
         ('电机模型实际限流 / s','plant_limit_s',1,'%.3f'),
         ('最大占空比 / %','max_pwm',100,'%.2f'),
         ('单电机电流峰值 / A','peak_motor_A',1,'%.2f'),
         ('电池总电流峰值 / A','peak_pack_A',1,'%.2f')]):
        y=286+j*48
        if j%2==0:d.rectangle((842,y-21,1587,y+21),fill='#f2f7f5')
        text(852,y,title,20,D)
        for i,row in enumerate((old,practice,x)):
            text(1328+123*i,y,fmt%(row['total'][k]*factor),21,G if i==2 else D,i==2,'rm')
    text(845,589,'任一后轮达到条件即计时。左右轮同时触发只算一次。',18,M)
    box(32,645,1576,530)
    text(56,682,'快速参数的九个分段',25,D,True)
    text(1579,682,'最低轮载为三轮中最小值。每段按车身当前所在区域归类。',18,M,False,'rm')
    titles=['路段','时间 / s','距离 / m','均速 / m/s','力矩触顶 / s','电流请求限幅 / s','峰值占空比','最低轮载 / N']
    pos=[55,395,558,735,936,1184,1384,1578]
    for k,head in zip(pos,titles):text(k,733,head,18,M,True,'lm' if k==55 else 'rm')
    for i,r in enumerate(sorted(x['by_zone'],key=lambda a:-a['time_s'])):
        y=776+44*i
        if i%2==0:d.rectangle((50,y-21,1588,y+21),fill='#f2f7f5')
        text(pos[0],y,r['zone'],20,D,True)
        vals=[r[k] for k in ('time_s','distance_m','mean_mps','pid_limit_s','request_clip_s','max_pwm','min_wheel_N')]
        for j,(k,val) in enumerate(zip(pos[1:],vals)):
            s='%.2f%%'%(100*val) if j==5 else ('%.3f' if j in (0,2,3,4,6) else '%.2f')%val
            text(k,y,s,20,A if (j==6 and val<1) else G if j==2 else D,j==2,'rm')
    text(40,1208,f"三组共用单轮 {x['pid_torque_limit']:.3f} N·m 限幅。按齿比、效率和力矩常数换算，最大需求约 {x['request_unclipped_peak_A']:.2f} A，软件将其限制在 {x['request_limit_A']:.2f} A。占空比上限为 {x['pwm_limit']:.0%}。",19,D)
    text(40,1251,'C 的限幅标志合并了电流请求和占空比。逐点核对发现，计时区间内占空比均低于上限，标志与电流请求超限逐点相同。',19,M)
    text(40,1292,'每个采样点计 2 ms，与过线插值会相差少量时间。H 桥占空比与电池总电流来自参考模型，无法据此确定实物器件额定值。',19,M)
    im.save(ROOT/'动力与速度分布.png')
    print(q)
if __name__=='__main__':make()

