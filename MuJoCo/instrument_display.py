"""Read-only live dashboard for the 500 Hz encoder/IMU and wheel contact logger."""
from PIL import Image,ImageDraw
import numpy as np
from panel import pill,text,MINT,LIGHT,DARK,CALM,PANE
from board_port import ArmPort

WIDE=1648
ACCENT='#096b52';MARK='#a04630';MUTED='#b0cdc2'
def num(v,n=3):return '—' if v is None or not np.isfinite(v) else f'{v:.{n}f}'
def pct(v):return num(100*v,2)+'%' if v is not None else '—'
def instrument(base,sim,r):
    res=Image.new('RGB',(WIDE,864),LIGHT);res.paste(base)
    d=ImageDraw.Draw(res);g=sim.pid_setting
    d.rectangle((1216,0,WIDE,76),fill=DARK)
    text(d,1224,29,'两后轮速度环  /  500 Hz',20,'white',True)
    desc=('ARM 指令仿真' if isinstance(sim.controller,ArmPort) else '电脑原生 C')
    info=('  ·  母线 '+num(r['bus_V'],2)+' V  ·  电机模型') if sim.realistic else '  ·  直接力矩'
    text(d,1224,55,desc+'  ·  '+str(g.counts_rev)+' 计数/转'+info,13,MUTED)
    x=1230;z=1605
    def label(y,s):text(d,x,y,s,14,CALM)
    def right(y,s,color=DARK):text(d,z,y,s,16,color,True,'rm')
    pill(d,(1215,94,1624,252),PANE,15)
    label(119,'车身前进速度');right(119,'计时均速 '+num(r['race_mean_mps'])+' m/s',ACCENT)
    text(d,x,156,num(r['speed_mps']),36,DARK,True)
    text(d,x+122,163,'m/s',16,CALM)
    right(158,'峰值 '+num(r['race_peak_mps'])+' m/s')
    label(196,'目标  /  编码器均值')
    right(196,num(r['command_mps'])+'  /  '+num(r['encoder_mps'])+' m/s')
    label(229,'轮端 PID')
    right(229,'P %g    I %g    D %g'%(g.kp,g.ki,g.kd))
    pill(d,(1215,264,1624,456),PANE,15)
    text(d,x,288,'编码器与驱动',16,DARK,True)
    text(d,1494,288,'左后轮',15,ACCENT,True,'rm')
    text(d,z,288,'右后轮',15,ACCENT,True,'rm')
    for i,(s,k,n) in enumerate([('累计计数','ticks',0),('本视觉周期增量','delta_ticks',0),
                                  ('目标速度  m/s','target_mps',3),('滤波轮速  m/s','filt_mps',3),
                                  ('实际力矩  N·m','actual_Nm' if sim.realistic else 'tau_Nm',4)]):
        y=319+i*29;label(y,s)
        for j,side in enumerate(('left','right')):
            text(d,(1494,z)[j],y,num(r[side+'_'+k],n),16,DARK,True,'rm')
    pill(d,(1215,468,1624,579),PANE,15)
    text(d,x,490,'六轴 IMU',16,DARK,True)
    for j,ax in enumerate('xyz'):
        q=1410+97*j
        text(d,q,490,ax.upper(),14,ACCENT,True,'rm')
        for i,key in enumerate(('gyro','accel')):
            text(d,q,523+i*31,num(r[key+'_'+ax],3),15,DARK,True,'rm')
    label(523,'角速率  rad/s');label(554,'比力  m/s²')
    pill(d,(1215,591,1624,703),PANE,15)
    text(d,x,613,'轮地接触',16,DARK,True)
    alert=r['slipping_now'];n=r['slip_alerts']
    right(613,('持续打滑' if alert else '累计持续滑移 '+str(n)+' 段')+'    峰值 '+pct(r['slip_peak_so_far']),MARK if n else ACCENT)
    label(645,'本帧区间峰值');label(675,'纵滑 / 横滑')
    for i,(k,name) in enumerate(zip(('left','right','front'),('左后','右后','前轮'))):
        q=1409+i*97
        text(d,q,645,name,14,CALM,False,'rm')
        text(d,q,668,pct(r[k+'_slip_ratio_peak']),15,DARK,True,'rm')
        val=r[k+'_side_mps_peak']
        text(d,q,688,num(1000*val if val is not None else None,1)+' mm/s',12,CALM,False,'rm')
    pill(d,(1215,715,1624,802),DARK,15)
    text(d,x,740,'单圈  1 / 2',15,MUTED)
    text(d,z,740,num(r['lap1_s'])+'  /  '+num(r['lap2_s'])+' s',17,'white',True,'rm')
    done=len(sim.judge.stripes)>sim.args.laps
    text(d,x,778,'两圈净用时' if done and sim.args.laps==2 else '过线计时',15,MUTED)
    text(d,z,775,num(r['time_from_first_s'])+' s' if sim.judge.stripes else '待首次过线',22,MINT,True,'rm')
    text(d,1217,832,'滑移判据   |纵滑| ≥ 10% 或 |横滑| ≥ 50 mm/s 持续 50 ms',14,CALM)
    if getattr(sim.args,'pcb',False):
        return battery_bar(res,sim)
    return res

def battery_bar(base,sim):
    out=Image.new('RGB',(WIDE,992),LIGHT);out.paste(base)
    d=ImageDraw.Draw(out);e=sim.speed_loop.electrics
    b=e.latest
    def val(k,n=2):return num(b.get(k),n)
    rows=[
      ('01    2S 电池与母线',
       '包端 '+val('pack_V')+' V     板端 '+val('bus_V')+' V     '+val('battery_A')+' A',
       '单体 '+val('cell1_V')+' / '+val('cell2_V')+' V     SOC '+val('soc1_pct',1)+' / '+val('soc2_pct',1)+'%'),
      ('02    左后轮  /  右后轮',
       '绕组 '+val('left_motor_A')+' / '+val('right_motor_A')+' A',
       'H 桥输入 '+val('left_bridge_A')+' / '+val('right_bridge_A')+' A'),
      ('03    辅助供电',
       '风扇 '+val('fan_A')+' A     舵机 '+val('servo_A')+' A',
       '5 V 轨 '+val('rail5_V',3)+' V      相机 '+val('camera_V',3)+' V'),
      ('04    PCB 估算  ·  500 Hz',
       '铜损 '+val('copper_W',3)+' W     板温 '+val('board_C',1)+' °C',
       '主路压降 '+num((b['main_pos_mV']+b['main_gnd_mV']) if b else None,1)+' mV     LDO '+val('ldo_C',1)+' °C')]
    for j,(name,a,c) in enumerate(rows):
        x=24+j*405
        pill(d,(x,863,x+385,977),DARK,15)
        text(d,x+16,887,name,16,MINT,True)
        text(d,x+16,923,a,16,'white',True)
        text(d,x+16,954,c,14,'#deede5')
    return out

