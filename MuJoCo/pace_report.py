"""离线对照。裁判时间、分区和接触数据均在两圈结束后读取。"""
from pathlib import Path
import csv,json
import numpy as np
from transfer_figures import page
from gap_figure import D,G,W,A,B,M,L
from measure import write_csv,write_json
from pace_suite import ROOT,read

ZONES={
    '普通直道及返回直道':('straight','straight_lane','exit_lane'),
    '单环和八字环':('single','eight'), '普通弯':('bend',),
    '坡道':('ramp',),'连续红砖':('bricks',),'S 弯':('s_curve',),
    '十字路口':('cross_ns','cross_ew'),'驶离断口与回转':('exit','gap','entry'),
    '计时线附近':('stripe','zebra')}
def telemetry(folder):
    with (folder/'telemetry.csv').open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def signals(folder,name='motor_log'):
    with np.load(folder/(name+'.npz')) as a:return dict(zip(a['columns'],a['data'].T))
def data(folder):
    m=read(folder/'instrument.json')
    e=read(folder/'electrical.json')
    s=read(folder/'summary.json')
    t0,t1,t2=m['timing']['stripe_s']
    u=m['timed_speed']
    q=signals(folder);t=q['t_s'];v=q['body_mps']
    first=(t>=t0)&(t<t1);timed=(t>=t0)&(t<t2)
    distance=np.cumsum(v[first]*.002)
    speed=v[first]
    support=[float(q[k+'_load_N'].min()) for k in ('front','left','right')]
    assert len(t)==m['count']==e['sample_count'] and np.isclose(u['mean_mps'],v[timed].mean())
    # 车辆所在区域由 100 Hz 记录估计。将帧间隔截到精确的过线区间内。
    r=telemetry(folder)
    ts=np.array([float(a['t_s']) for a in r])
    dt=np.diff(np.clip(ts,t0,t2),append=t2)
    area=np.array([a['area'] for a in r]);zones={}
    for name,labels in ZONES.items():
        use=np.isin(area,labels)
        zones[name]=float(dt[use].sum())
    if abs(sum(zones.values())-(t2-t0))>.0001:raise ValueError(set(area[dt>0])-set(sum(ZONES.values(),())))
    wh=m['slip']['wheels']
    stats=dict(source=s['source'],s=s['elapsed_s'],lap_s=s['splits_s'],distance_m=u['distance_m'],
            mean_mps=u['mean_mps'],lap_mps=[x['mean_mps'] for x in m['per_lap']],peak_mps=u['max_mps'],
            above_four_s=round(.002*int(np.count_nonzero(timed&(v>=4.))),3),
            stop_mm=s['driver_stop']['offset_mm'],penalty_s=s['penalty_s'],contacts=s['contacts'],
            yaw_peak_rad_s=u['peak_yaw_rad_s'],lateral_p95_mm=s['route']['p95_abs_lateral_mm'],
            min_load_N=dict(zip(('front','left','right'),support)),loss_ms=sum(a['unloaded_ms'] for a in wh.values()),
            slip_events=m['slip']['sustained_count'],side_longest_ms=max(a['side_longest_ms'] for a in wh.values()),
            long_longest_ms=max(a['long_longest_ms'] for a in wh.values()),
            battery_peak_a=e['metrics']['battery_A']['max'],min_bus_v=e['metrics']['bus_V']['min'],
            battery_rms_a=e['metrics']['battery_A']['rms'],net_mah=e['net_mah'],net_wh=e['net_wh'],
            alarms=[k for k,d in e['alarm'].items() if d['count']],gains=m['gains'],
            samples=len(t),frames=len(r),review=s['review'],warnings=s['warnings'])
    mark={}
    for k in ('ramp','bricks','single','s_curve','eight','exit_lane','gap'):
        idx=np.where((area==k)&(ts>=t0)&(ts<t1))[0]
        mark[k]=[float(np.interp(ts[i],t[first],distance)) for i in (idx[0],idx[-1])]
    return stats,zones,(distance,speed,mark)
def compare(root=ROOT):
    a,ta,sa=data(root/'baseline')
    b,tb,sb=data(root/'standard')
    assert a['gains']==b['gains']
    rows=[dict(segment=k,original_s=round(ta[k],5),pace_s=round(tb[k],5),saved_s=round(ta[k]-tb[k],5))
          for k in ZONES]
    rows.sort(key=lambda r:-r['saved_s'])
    write_csv(root/'segments.csv',rows)
    diff=a['s']-b['s'];saved=100*diff/a['s'];gain=100*(b['mean_mps']/a['mean_mps']-1)
    write_json(root/'comparison.json',dict(baseline=a,pace=b,saved_s=diff,time_cut_pct=saved,
               speed_gain_pct=gain,segments=rows))
    im,d,text,box=page(1640,1284,'时间省在了哪里？','标准练习场    /    两圈计时    /    同一台仿真车')
    for j,(label,value,small) in enumerate([
          ('两圈用时',f"{b['s']:.2f} 秒",f"原来 {a['s']:.2f} 秒，缩短 {saved:.1f}%"),
          ('计时区间均速',f"{b['mean_mps']:.3f} m/s",f"原来 {a['mean_mps']:.3f} m/s，提高 {gain:.1f}%"),
          ('车速峰值',f"{b['peak_mps']:.2f} m/s",f"达到 4 m/s 合计 {b['above_four_s']:.2f} 秒"),
          ('电池侧峰值电流',f"{b['battery_peak_a']:.2f} A",f"原来 {a['battery_peak_a']:.2f} A，2S 参考电路")]):
        x=32+j*398
        box(x,154,380,151)
        text(x+24,183,label,21,M);text(x+23,231,value,36,D,True);text(x+24,278,small,19,G,True)
    box(32,328,1574,408)
    text(58,366,'第一圈车身速度',26,D,True)
    text(316,368,'按实际行驶距离对齐，位置差异会让峰谷略微错开',18,M)
    for j,(label,color) in enumerate([('原自主视觉',B),('分段调速',G)]):
        x=1180+j*204
        d.line((x,366,x+48,366),fill=color,width=5)
        text(x+60,366,label,20,color,True)
    x0=119;right=1560;bottom=654
    xmax=max(55,sa[0][-1],sb[0][-1])
    px=lambda x:round(x0+(right-x0)*x/xmax)
    py=lambda y:round(bottom-53*y)
    for name,label in [('ramp','坡道'),('bricks','红砖'),('single','单环'),('s_curve','S 弯'),
                       ('eight','八字环'),('exit_lane','返回直道'),('gap','断路')]:
        x1,x2=map(px,sb[2][name])
        d.rectangle((x1,427,x2,bottom),fill='#edf6f1')
        text((x1+x2)//2,411,label,17,G,True,'mm')
    for val in range(5):
        d.line((x0,py(val),right,py(val)),fill=L,width=2)
        text(x0-15,py(val),val,17,M,False,'rm')
    text(47,415,'m/s',16,M)
    for val in range(0,56,5):
        text(px(val),678,val,17,M,False,'mm')
    text(837,710,'距第一次过线的行驶距离（米）',17,M,False,'mm')
    for (dist,speed,_),color in ((sa,B),(sb,G)):
        d.line([(px(x),py(y)) for x,y in zip(dist[::2],speed[::2])],fill=color,width=4,joint='curve')
    box(32,760,810,465);box(862,760,744,465)
    text(59,799,'两圈分段用时',25,D,True);text(815,799,'单位为秒',18,M,False,'rm')
    for x,label in [(63,'区段'),(430,'原来'),(561,'现在'),(816,'节省')]:
        text(x,851,label,19,M,False,'lm' if x==63 else 'rm')
    scale=max(.01,max(q['saved_s'] for q in rows))
    for i,r in enumerate(rows):
        y=888+i*37
        if i%2==0:d.rectangle((54,y-17,823,y+17),fill='#f4f8f6')
        text(63,y,r['segment'],19,D)
        text(430,y,f"{r['original_s']:.2f}",19,M,False,'rm');text(561,y,f"{r['pace_s']:.2f}",19,D,False,'rm')
        value=r['saved_s'];color=G if value>=0 else A
        d.rectangle((600,y-5,600+max(1,min(133,133*abs(value)/scale)),y+5),fill=color)
        text(816,y,f"{value:.2f}",20,color,True,'rm')
    text(890,799,'提速后的检查',25,D,True)
    checks=[
       ('第一圈',f"{b['lap_s'][0]:.3f} 秒   /   {b['lap_mps'][0]:.3f} m/s"),
       ('第二圈',f"{b['lap_s'][1]:.3f} 秒   /   {b['lap_mps'][1]:.3f} m/s"),
       ('车轮累计失载',f"{b['loss_ms']:.0f} 毫秒"),
       ('持续打滑',f"{b['slip_events']} 次，最长侧滑超限 {b['side_longest_ms']} 毫秒"),
       ('碰撞与罚时',f"{len(b['contacts'])} 类碰撞，罚时 {b['penalty_s']:.0f} 秒"),
       ('停车偏差',f"{b['stop_mm']:+.1f} 毫米"),
       ('母线最低电压',f"{b['min_bus_v']:.2f} V"),
       ('启动到停车净耗电',f"{b['net_mah']:.2f} mAh，电路报警 {len(b['alarms'])} 项")]
    for i,(lab,val) in enumerate(checks):
        y=855+45*i
        text(892,y,lab,20,M);text(1570,y,val,21,D,True,'rm')
        if i<7:d.line((890,y+22,1572,y+22),fill=L)
    text(40,1254,'分段按 100 Hz 画面的所在地估算。过线计时与 500 Hz 轮载复核独立进行。原版和提速版都只用灰度图、IMU 和编码器，轮速 PID 相同。',18,M)
    im.save(root/'提速对照.png')
    print('seconds',a['s'],b['s'],'saved',round(diff,5),'mean m/s',round(b['mean_mps'],5))
if __name__=='__main__':compare()

