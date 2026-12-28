"""逐帧复跑提速版的完整灰度控制器。相机、IMU 和轮速传入 C，真值只在 C 返回后取用。"""
from pathlib import Path
import argparse,ctypes as C,math
import numpy as np
from PIL import Image,ImageDraw
from board_port import build,NativePort,clean_input,test_cal,PACE
from measure import write_csv,write_json
from replay import clips
from pace_report import telemetry
from pace_suite import ROOT,read
from pace_profiles import recorded
from transfer_figures import page
from gap_figure import D,W,G,M,A,B
from gap_replay import MODES
FIELDS=('mode clear_m k_inv_m far_m small_r_m tight across local_cap_mps grade_stage pitch_rad '
        'down ring_r_m turn_rad end_m votes retained visits width_m').split()
TITLES={'straight':'长直道','bend':'连续 S 弯','cross':'十字路口','loop':'环岛入口','ramp':'下坡','exit':'断口'}
def run(folder,illustrate=True):
    summary=read(folder/'summary.json')
    if summary['source']!=PACE or summary['run']['save_every']!=1:raise ValueError('需要 --pace --save-every 1')
    cal=test_cal();cal.wheel_limit_mps=4.7
    if (folder/'transition.json').exists():
        from pace_transition_driver import replay_build
        file=replay_build(folder,reports=('QJ_PACE_REPORT=1',))
    else:file=build(name=PACE,defines=[*recorded(folder),'QJ_PACE_REPORT=1'])
    port=NativePort(file,cal)
    trace=port.dll.qj_pace_report
    exit_stats=port.dll.qj_exit_window
    exit_stats.argtypes=[];exit_stats.restype=C.c_int
    trace.argtypes=[C.POINTER(C.c_float),C.c_int];trace.restype=C.c_int
    buf=(C.c_float*len(FIELDS))()
    peaks=dict(steer_rad=0.,target_mps=0.,speed_mps=0.)
    frames={};rows=[]
    for (rgb,g,_,s,_),r in zip(clips(folder/'replay.npz'),telemetry(folder),strict=True):
        res=port.invoke(g,None,clean_input(s))
        if trace(buf,len(FIELDS))!=len(FIELDS):raise RuntimeError('pace report not available')
        v=res.vision;t=res.target
        same=(v.flags==int(r['flags']) and v.valid==int(r['valid']) and v.threshold==int(r['threshold'])
              and t.servo_us==int(r['servo_us']) and not res.fault and s.frame_id==int(r['frame_id'])
              and res.request.stop==int(r['request_stop']))
        if not same:raise AssertionError('control mismatch at '+r['t_s'])
        for field in ('left_mps','right_mps'):
            peaks['target_mps']=max(peaks['target_mps'],abs(getattr(t,field)-float(r['board_'+field])))
        for field,val,key in [('steer_rad',res.request.steer_rad,'request_rad'),
                              ('speed_mps',res.request.speed_mps,'request_mps')]:
            peaks[field]=max(peaks[field],abs(val-float(r[key])))
        f=dict(zip(FIELDS,buf));mode=MODES[int(f.pop('mode'))]
        for k in ('tight','across','grade_stage','down','votes','retained','visits'):f[k]=int(f[k])
        extra,votes9=divmod(exit_stats(),100)
        row=dict(t_s=float(r['t_s']),frame_id=s.frame_id,mode=mode,**f,votes9=votes9,extra_confirm=extra,
                 measured_mps=.5*(s.left_mps+s.right_mps),gyro_z_rad_s=s.gyro_z,
                 left_mps=t.left_mps,right_mps=t.right_mps,steer_us=t.servo_us,
                 request_mps=res.request.speed_mps,true_speed_mps=float(r['speed_mps']),area=r['area'])
        rows.append(row)
        if int(r['stripes'])!=1:continue
        def take(k,score):
            if k not in frames or score>frames[k][0]:
                frames[k]=(score,row,g.copy(),np.array(v.left),np.array(v.right),v.threshold)
        if mode=='TRACK_ROAD' and r['area']=='exit_lane' and f['clear_m']>1.2:take('straight',row['true_speed_mps'])
        if mode=='TRACK_ROAD' and r['area']=='s_curve' and f['k_inv_m']>.2:take('bend',f['k_inv_m'])
        if mode=='TRACK_ROAD' and r['area'].startswith('cross') and f['across'] and f['far_m']>.66:
            take('cross',1-v.valid+f['far_m']*.1)
        if mode=='APPROACH' and f['ring_r_m']>0:take('loop',-row['t_s'])
        if mode=='TRACK_ROAD' and f['grade_stage']==2 and f['down']:take('ramp',-abs(f['pitch_rad']+.19))
        if mode in ('EXIT_LINE','OUTSIDE') and f['end_m']>0:take('exit',-row['t_s'])
    if max(peaks.values())>1e-4:raise AssertionError(peaks)
    write_csv(folder/'pace_trace.csv',rows)
    doc=dict(compared_frames=len(rows),max_abs_error=peaks,frames={k:x[1] for k,x in frames.items()})
    write_json(folder/'pace_trace.json',doc)
    print('C matched',len(rows),'frames',peaks)
    if illustrate and set(TITLES)==set(frames):sheet(frames,folder)
    elif illustrate:print('只保存实测数据。第一圈缺少完整的六个场景',sorted(set(TITLES)-set(frames)))
    return doc

def sheet(frames,folder):
    if set(TITLES)!=set(frames):raise RuntimeError('未完整捕获六种情景 '+str(set(TITLES)-set(frames)))
    layout=read(folder/'summary.json')['run']['layout']
    label='标准练习场' if layout=='standard' else '练习场 '+layout
    im,d,text,box=page(1640,1300,'一帧图像怎样改变目标车速',label+'    /    第一圈    /    原始灰度 188 × 120')
    text(40,169,'绿色和橙色是扫到的左右边界。蓝点表示双边的几何中点，白底数字为采样时刻。指令已经过加减速限幅，车身速度会有滞后。',20,M)
    for i,key in enumerate(TITLES):
        _,r,g,l,b,threshold=frames[key]
        x=32+530*(i%3);y=205+523*(i//3)
        box(x,y,514,504)
        text(x+22,y+34,TITLES[key],25,D,True)
        text(x+490,y+35,f"{r['t_s']:.2f} s    /    帧 {r['frame_id']}",18,M,False,'rm')
        shot=Image.fromarray(g).convert('RGB').resize((470,300),Image.Resampling.NEAREST)
        p=ImageDraw.Draw(shot)
        def dot(a,j,color):
            col=2.5*(a+.5);line=2.5*(j+.5)
            p.ellipse((col-2,line-2,col+2,line+2),fill=color)
        for j in range(35,115):
            if l[j]>=0:dot(l[j],j,'#02e18e')
            if b[j]>=0:dot(b[j],j,'#ff922d')
            if l[j]>=0 and b[j]>=0 and j%3==1:dot(.5*(l[j]+b[j]),j,'#2650b2')
        if key=='straight':
            for j in range(34,20,-1):
                fx=60/math.tan(math.radians(30.5));a=math.radians(29)
                mx=.28955/(fx*math.sin(a)+(j-59.5)*math.cos(a))
                xm=.092+(fx*math.cos(a)-(j-59.5)*math.sin(a))*mx
                if xm>r['clear_m']+.001:break
                left=right=94
                while left>0 and g[j,left-1]>threshold:left-=1
                while right<187 and g[j,right+1]>threshold:right+=1
                dot(left,j,'#02e18e');dot(right,j,'#ff922d')
        im.paste(shot,(x+22,y+64))
        lab={
         'straight':(f"连续可见约 {r['clear_m']:.2f} m",'远处仍有两条边，留足回到弯速的刹车距离。'),
         'bend':(f"中线前瞻曲率 {r['k_inv_m']:.2f} /m",'检查多行中点，弯得越急，允许的速度越低。'),
         'cross':(f"远端双边到 {r['far_m']:.2f} m",'中间连续为白，确认对侧有路才保持速度。'),
         'loop':(f"估计半径 {r['ring_r_m']:.2f} m",'连续识别封闭暗区，入环和换向前预留余量。'),
         'ramp':(f"估计俯仰 {math.degrees(r['pitch_rad']):+.1f}°",'用陀螺仪判断坡顶已过，恢复下坡速度。'),
         'exit':(f"当前断口估距 {r['end_m']:.2f} m",'确认同一断口后，再用轮速和航向完成回转。')}[key]
        text(x+24,y+397,lab[0],22,D,True)
        text(x+24,y+432,lab[1],19,M)
        text(x+24,y+472,f"速度指令 {r['request_mps']:.2f}   /   车身 {r['true_speed_mps']:.2f} m/s",21,G,True)
    text(40,1270,'边界与速度指令来自 C 的逐帧回放。车身速度和所在区域只用于赛后核对。蓝点没有经过分支筛选，十字和坡道上的点不能直接当作转向目标。',18,M)
    im.save(folder/'视觉调速.png')
if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('folder',nargs='?',default=ROOT/'standard',type=Path)
    a.add_argument('--trace-only',action='store_true')
    opts=a.parse_args();run(opts.folder,not opts.trace_only)

