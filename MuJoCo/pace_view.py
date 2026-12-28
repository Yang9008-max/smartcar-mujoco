"""将赛后图像、速度指令和刹车依据同步到本地回放。无需服务器。"""
import argparse,base64,csv,json,math,os
from html import escape
from urllib.parse import quote
from pathlib import Path
import cv2
import numpy as np
from pace_suite import ROOT,read

def table(f):
    with f.open(encoding='utf-8-sig') as src:return list(csv.DictReader(src))

def build(folder):
    trace=table(folder/'pace_trace.csv')
    car=table(folder/'telemetry.csv')
    camera=read(folder/'camera/frames.json')
    meta=read(folder/'pace_trace.json')
    speed=read(folder/'summary.json')
    if not (len(car)==len(trace)==len(camera['rows'])==meta['compared_frames']):
        raise ValueError('影像、C 回放和车身记录必须逐帧对应')
    count=len(car)
    observer=folder/'turn_meter'/'motion.csv'
    motion=table(observer) if observer.is_file() else None
    if motion and len(motion)!=count:raise ValueError('运动估计和控制帧数不一致')
    xy=np.frombuffer(base64.b64decode(camera['edges']),dtype='<i2').reshape((count,3,120))
    rows=np.where(xy[:,:2,:]>=0,xy[:,:2,:],255).astype('uint8').transpose(0,2,1).copy()
    fx=60/math.tan(math.radians(30.5));ang=math.radians(29)
    def x_at(j):
        return .092+.28955*(fx*math.cos(ang)-(j-59.5)*math.sin(ang))/(fx*math.sin(ang)+(j-59.5)*math.cos(ang))
    frames=[];last=None
    for i,(r,a,c) in enumerate(zip(trace,car,camera['rows'],strict=True)):
        if int(r['frame_id'])!=c[0] or abs(float(r['t_s'])-float(a['t_s']))>.00001:raise ValueError(i)
        if i//64!=last:
            last=i//64
            page=cv2.imdecode(np.fromfile(folder/'camera'/f'{last:04d}.png',dtype=np.uint8),0)
            if page.shape!=(960,1504):raise ValueError('相机拼图尺寸无效')
        # Only reconstruct the far extension beyond the normal C scan. Use the
        # actual cutoff and C-reported distance. Never draw a synthetic middle edge.
        if r['mode']=='TRACK_ROAD' and float(r['clear_m'])>1.14:
            x=i%8*188;y=i%64//8*120
            g=page[y:y+120,x:x+188]
            for j in range(34,9,-1):
                if x_at(j)>float(r['clear_m'])+.0001 or g[j,94]<=c[3]:break
                left=right=94
                while left>0 and g[j,left-1]>c[3]:left-=1
                while right<187 and g[j,right+1]>c[3]:right+=1
                rows[i,j,:]=left,right
        z=[round(float(r['t_s'])*1000),c[0],r['area'],r['mode']]
        z.extend(round(float(r[k]),5) for k in
           ('clear_m','k_inv_m','far_m','tight','across','grade_stage','ring_r_m','end_m','votes',
            'local_cap_mps','request_mps','true_speed_mps','measured_mps','gyro_z_rad_s','left_mps','right_mps'))
        z.extend([round(float(a['battery_A']),4) if a['battery_A'] else None,c[3],c[1],int(r['votes9']),int(r['extra_confirm']),int(a['valid']),
                  round(float(r['pitch_rad'])*180/math.pi,2),round(float(r['small_r_m']),4)])
        if motion:
            u=motion[i]
            if int(u['frame_id'])!=c[0] or abs(float(u['t_s'])-float(a['t_s']))>.0005:
                raise ValueError('运动估计与相机没有对齐')
            z.extend(round(float(u[f]),5) if u[f] else None for f in
                     ('travel_mm','k_motion_signed_inv_m','ay_est_mps2','imu_ay_mps2','yaw_rad_s'))
        frames.append(z)
    lookup={k:round(v['t_s']*1000) for k,v in meta['frames'].items()}
    # First lap, latest straight where the visible distance is steadily reducing.
    if 'straight' in lookup and 'exit' in lookup:
        f=next((r for r in frames if lookup['straight']<r[0]<lookup['exit'] and 1.41<r[4]<1.51),None)
        if f:lookup['brake']=f[0]
    preset=read(folder/'pace_profile.json')['name'] if (folder/'pace_profile.json').exists() else 'fast'
    required=speed['run']['laps']
    elapsed=speed['elapsed_s'] if speed['completed_laps']==required else None
    config=dict(preset=preset,points=lookup,frames=frames,elapsed=elapsed,hz=speed['run']['hz'],
                mass=speed.get('mass_test'),penalty=speed.get('penalty_s',0.),score=speed.get('training_score_s'),
                motion=bool(motion),
                laps=required,done=speed['completed_laps'],board=(folder/'board.html').is_file(),
                dashboard=(folder/'dashboard.html').is_file(),
                edges=base64.b64encode(rows.tobytes()).decode('ascii'))
    if speed.get('transition') and (folder/'transition_trace.json').is_file():
        detail=read(folder/'transition_trace.json')
        assert detail['build']==speed['transition']['build'] and detail['frames']==count
        config['hints']=detail['hints']
        lookup.update(detail['points'])
    html=Path(__file__).with_name('pace_view.html.in').read_text('utf8')
    if config['mass']:
        grams=float(config['mass']['shift_g'])
        drop=float(config['mass']['lower_mm'])
        html=html.replace('2S 参考板',f'2S 参考板　 / 　仿真假设　下移 {grams:g} g，整车重心降低 {drop:.2f} mm')
    if speed.get('transition'):html=html.replace('2S 参考板','2S 参考板　 / 　路段衔接试验')
    if config['penalty']:
        note=f"训练罚时 +{float(config['penalty']):g} 秒"
        if config['score'] is not None:note+=f"，计入后 {float(config['score']):.3f} 秒"
        html=html.replace('<main>','<main><p style="margin-bottom:12px"><strong>'+note+'</strong></p>')
    report=ROOT.parents[1]/'打开仿真报告.html'
    links=[]
    if (folder/'视觉调速.png').is_file() and len(meta['frames'])==6:
        links.append('<a href="视觉调速.png">看六帧静态图</a>')
    if report.is_file():
        try: url=quote(Path(os.path.relpath(report,folder)).as_posix())
        except ValueError: url=report.as_uri() # Windows 不同盘符不能使用相对路径。
        links.append('<a href="'+escape(url)+'#pace">返回报告</a>')
    html=html.replace('@@LINKS@@','　'.join(links))
    path=folder/'看相机提速.html'
    payload=json.dumps(config,ensure_ascii=False,separators=(',',':')).replace('<',r'\u003c')
    path.write_text(html.replace('@@DATA@@',payload),encoding='utf8')
    print(path,count,lookup)
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path,nargs='*',default=[ROOT/'standard',ROOT/'practice'])
    for f in p.parse_args().folder:build(f)

