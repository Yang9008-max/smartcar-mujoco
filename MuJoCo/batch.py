"""批量回归。逐个启动子进程，避免错误 C 代码中断整批数据保存。
python batch.py --source mine.c --compare user.c
python batch.py --source mine.c --suite race
python batch.py --source mine.c --suite finish --strict
"""
from pathlib import Path
from html import escape
from datetime import datetime
import subprocess,sys,csv,json,argparse
import numpy as np
from track import HERE,LAYOUTS,SCENES
from measure import write_json,write_csv
from review import UI
from launch import MIXED

QUICK=[
 ('left','左偏 4 cm','--start straight --offset .04 --duration 3'),
 ('right','右偏 4 cm','--start straight --offset -.04 --duration 3'),
 ('corner','入弯','--start bend --duration 6'),
 ('bricks','密砖','--start bricks --layout edged --duration 4'),
 ('cross','十字直行','--start cross_s --duration 2.6'),
 ('ring','单环入口','--start single --duration 5'),
 ('disturb','延迟、丢帧、噪声','--start straight --offset .04 --duration 3 --latency 2 --drop-every 9 --noise 4'),
 ('dark','全黑画面','--start straight --gain 0 --duration 1.5')]
LAYOUT_TITLES={'standard':'标准场','compact':'紧凑场','mirror':'镜像','edged':'黑边密砖','detour':'长断路','ring_exit':'出环接断口'}
END={'FINISHED':'两圈完成','NO_PROGRESS':'停滞','TIME_LIMIT':'到达时长','FAIL':'判罚失败','BOUNDARY':'越界','USER_QUIT':'退出'}
LAYOUT_TITLES['ring_entry']='入口接单环'
END['STOP_TIMEOUT']='过线未停'
def load_csv(path):
    with path.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def measure_pair(folder_a,folder_b):
    a,b=[load_csv(p/'predictions.csv') for p in (folder_a,folder_b)]
    assert len(a)==len(b)>0
    shared=[];diffs=[];other=0
    for n,(x,y) in enumerate(zip(a,b)):
        assert (x['frame_id'],x['now_us'])==(y['frame_id'],y['now_us'])
        if x['look']!=y['look']:
            other+=1;continue
        if x['residual_px'] and y['residual_px']:
            dx,dy=abs(float(x['residual_px'])),abs(float(y['residual_px']))
            shared.append([dx,dy]);diffs.append((dy-dx,n))
    return dict(n=len(shared),different_row=other,
        p95=np.round(np.quantile(shared,.95,axis=0),4).tolist() if shared else [None,None],
        best=min(diffs)[1] if diffs and min(diffs)[0]<0 else None,
        worst=max(diffs)[1] if diffs and max(diffs)[0]>0 else None)
def launch(folder,program,argv,timeout):
    folder.mkdir(parents=True,exist_ok=False)
    cmd=[sys.executable,'-X','utf8',program,*argv,'--out',str(folder)]
    try:
        with (folder/'test.log').open('wb') as log:
            ret=subprocess.run(cmd,cwd=HERE,timeout=timeout,stdout=log,stderr=subprocess.STDOUT)
        if ret.returncode!=0:return None
    except subprocess.TimeoutExpired:
        with (folder/'test.log').open('a',encoding='utf8') as f:f.write('\nTimeout\n')
        return None
    return json.loads((folder/'summary.json').read_text('utf8'))
def summarize(name,title,folder,src,tag,r):
    q=dict(folder=folder.name,sample=name,title=title,side=tag,source=Path(src).name,status='ERROR',end='ERROR',
           samples=None,valid_pct=None,comparable=None,p95_px=None,distance_m=None,final_mm=None,p95_mm=None,
           stop_s=None,contacts=None,three_wheel_loss_ms=None,rings=None,penalty_s=None,score_s=None,
           autonomous_stop=None,stop_mm=None,stopped_s=None)
    if r is None:return q
    v=r.get('vision',r)
    q.update(valid_pct=v['valid_pct'],p95_px=v['abs_px_p95'],comparable=v['comparable'],samples=v['samples'])
    if name=='replay':
        q.update(status='REPLAY',end='REPLAY')
        return q
    t=r['route']
    first=next((float(z['t_s']) for z in load_csv(folder/'telemetry.csv') if z['request_stop']=='1'),None)
    q.update(status=r['status'],end=r['end'],distance_m=t['distance_m'],final_mm=t['final_lateral_mm'],
         p95_mm=t['p95_abs_lateral_mm'],stop_s=first,contacts=len(r['contacts']),
         three_wheel_loss_ms=t['wheel_support']['total_missing_ms'],
         rings=sum(e['event']=='RING' for e in r['events']),penalty_s=r['penalty_s'],score_s=r['training_score_s'])
    if 'driver_stop' in r:
        d=r['driver_stop']
        q.update(autonomous_stop=d['stopped'],stop_mm=d['offset_mm'],stopped_s=d['after_s'])
    return q

def clear_race(q,finish):
    base=(q['status']=='FINISHED' and q['end']=='FINISHED' and q['rings']==6 and
          q['contacts']==q['penalty_s']==q['three_wheel_loss_ms']==0 and q['score_s'] is not None)
    return base and (not finish or (q['autonomous_stop'] and 0<=q['stop_mm']<=50.))

def html_report(dest,rows,pair,race,finish=False,course_seed=None,stress=None):
    def fmt(x,n=2):return '—' if x is None else f'{x:.{n}f}'
    def link(q,title='曲线和原图'):
        ok=q['status']!='ERROR'
        return '<a href="'+q['folder']+('/index.html">' if ok else '/test.log">')+(title if ok else '运行日志')+'</a>'
    def table(head,body):
        return '<div class="tbl"><table><thead><tr>'+''.join('<th>'+v+'</th>' for v in head)+'</tr></thead><tbody>'+''.join(
            '<tr>'+''.join('<td>'+str(x)+'</td>' for x in r)+'</tr>' for r in body)+'</tbody></table></div>'
    fixed=[q for q in rows if q['sample']=='replay']
    def driver(q):return q['side']+' · '+escape(q['source'])
    body='<h1>七场闭环与自主停车</h1>' if finish else '<h1>六场闭环回归</h1>' if race else '<h1>视觉回放与八组局部闭环</h1>'
    body+='<p class="small pad">A 为可选对照，B 为待测代码。每个场景单独复位，所有运行均使用模型时间。程序错误可打开对应日志。</p>'
    if course_seed is not None:
        body+=f'<p class="note pad">场地种子 {course_seed}。表中场地名指原始模板。各模板的左右朝向、门架、黑边、半径、砖阵和照度经过重新抽取。具体数值见每次报告。</p>'
    if stress:
        note='坡角调至 30°，噪声种子 2207。' if stress=='peak' else '保留各场坡度，噪声种子 6505。'
        body+='<p class="note pad">'+note+'陀螺恒偏 +0.3°/s，角速度噪声 0.08°/s，轮速噪声 0.005 m/s，图像延迟一帧，每 14 帧丢 1 帧，图像噪声 2，模糊 0.3。</p>'
    if race:
        marked=[q for q in rows if q['side']=='B']
        body+='<p class="hint pad">已测试的 B 版通过 '+str(sum(clear_race(q,finish) for q in marked))+' / '+str(len(marked))+' 场。练习要求为完成两圈、绕环六次、零罚时、无碰障且三轮持续接地。'+('另要求由程序自主停稳，后轴位置在终点中心后 0～50 mm。' if finish else '过线后由仿真器制动。')+'此为本机检查标准。</p>'
    if fixed:
        body+='<section class="box"><h2>同一批曝光与惯导数据</h2>'
        body+=table(['程序','采样数','有效率 / %','可比帧','各自残差 P95 / px','共同帧 P95 / px','报告'],
                [[driver(q),q['samples'] or '—',fmt(q['valid_pct']),q['comparable'] if q['comparable'] is not None else '—',
                fmt(q['p95_px'],3),fmt(pair['p95'][i],3) if pair else '—',link(q)] for i,q in enumerate(fixed)])
        if pair:
            body+='<p class="hint pad">双方同时有效、有投影且前瞻行相同的采样有 '+str(pair['n'])+' 个。前瞻行不同的 '+str(pair['different_row'])+' 个采样未放在一起比较。</p>'
            for key,title in [('best','B 绝对残差减小最多'),('worst','B 绝对残差增加最多')]:
                n=pair[key]
                if n is not None:
                    body+='<p class="pad">'+title+'的样本为 '+str(n)+'　'+ '　'.join(
                         '<a href="'+q['folder']+'/index.html#frame-'+str(n)+'">查看 '+q['side']+' 的对应时刻</a>' for q in fixed)+'</p>'
        body+='</section>'
    body+='<section class="box"><h2>交给程序实际驾驶</h2><p class="small pad">两版车辆走过的轨迹可能不同。先检查是否停车、碰撞或偏出预定分支，再比较误差。到达练习时长不表示完成任务。车轮短时失去接触只作诊断。</p>'
    head=['场景','程序','结果','行驶 / m','横偏 P95 / mm','末端横偏 / mm','首次请求停 / s','碰障','少于三轮接地 / ms']
    if race:head+=['绕环','罚时 / s','用时 / s']
    if finish:head+=['自主停车','距线 / mm','过线后观测 / s']
    bodyrows=[]
    for q in rows:
        if q['sample']=='replay':continue
        status='须复核' if q['status']=='REVIEW' else END.get(q['end'],'运行异常')
        row=[q['title'],driver(q),status,fmt(q['distance_m']),fmt(q['p95_mm']),fmt(q['final_mm']),fmt(q['stop_s'],3),
             fmt(q['contacts'],0),fmt(q['three_wheel_loss_ms'],0)]
        if race:row+=[fmt(q['rings'],0),fmt(q['penalty_s'],0),fmt(q['score_s'],3)]
        if finish:row+=['停稳' if q['autonomous_stop'] else '未过线' if q['stop_mm'] is None else '未停稳',
                        fmt(q['stop_mm'],1),fmt(q['stopped_s'],3)]
        if race:row+=['通过' if clear_race(q,finish) else '检查原因']
        bodyrows.append(row+[link(q)])
    if race:head+=['练习检查']
    body+=table(head+['报告'],bodyrows)+'</section>'
    if not race:body+='<section class="box"><h2>先看这三组</h2><p class="pad">左右偏置应当给出相反的第一帧偏差，并朝中心收敛。全黑画面要检查是否继续盲走。单环入口要对照叠线图，直穿环口也可能得到很小的局部图像误差。</p></section>'
    template='''<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>批量测试 · 曲径通幽</title><style>'''+(UI/'theme.css').read_text('utf8')+'''</style></head><body>
<header><div class="navin"><div><span class="logo">22</span><b>相机与循迹　/　批量测试</b></div><nav><a href="scores.csv">查看 CSV</a><a href="summary.json">查看 JSON</a></nav></div></header>
<main>'''+body+'''</main><footer>测试适用于本机模型和指定初始条件。使用实车时请重新标定。</footer></body></html>'''
    (dest/'index.html').write_text(template,encoding='utf-8')

def main():
    p=argparse.ArgumentParser(description='Fixed frame comparison and repeatable closed-loop runs')
    p.add_argument('--source',default='user.c')
    p.add_argument('--extra',action='append',default=[])
    p.add_argument('--compare')
    p.add_argument('--compare-extra',action='append',default=[])
    p.add_argument('--suite',choices=('quick','race','finish'),default='quick')
    p.add_argument('--strict',action='store_true',help='exit 2 on failed race checks in B, after writing all reports')
    p.add_argument('--stress',choices=('peak','mixed'),help='peak: 30 degree ramps and mixed noise, mixed: original ramp angles and a different noise seed')
    p.add_argument('--course-seed',type=int,help='reproducible variants across race or finish suites')
    p.add_argument('--timeout',type=float,default=300,help='wall seconds per subprocess')
    p.add_argument('--out',type=Path,default=HERE/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_suite'))
    a=p.parse_args();race=a.suite!='quick';finish=a.suite=='finish'
    if a.strict and not race:p.error('--strict requires --suite race or --suite finish')
    if a.stress and not finish:p.error('--stress requires --suite finish')
    if a.course_seed is not None and (not race or not 0<=a.course_seed<2**32):p.error('--course-seed N requires race/finish and 0..4294967295')
    if a.timeout<=0 or not np.isfinite(a.timeout):p.error('positive finite timeout required')
    dest=a.out.resolve()
    if dest.exists() and any(dest.iterdir()):p.error('use an empty output directory for this batch')
    dest.mkdir(exist_ok=True,parents=True)
    variants=SCENES if finish else LAYOUTS
    cases=[(k,LAYOUT_TITLES[k],'--layout '+k+' --start garage --duration 480'+(' --driver-stop' if finish else '')) for k in variants] if race else [
         ('replay','固定输入','--pick 239 --pick 488'),*QUICK]
    codes=[('B',a.source,a.extra)]
    if a.compare:codes.insert(0,('A',a.compare,a.compare_extra))
    rows=[];pair=None
    for key,title,args in cases:
        for side,src,ext in codes:
            print(title,side,src,flush=True)
            folder=dest/(side+'_'+key)
            program='replay.py' if key=='replay' else 'simulate.py'
            opts=[] if key=='replay' else ['--mode','user','--snapshots','--pick','0']
            opts+=['--source',src,*args.split()]
            if a.course_seed is not None:opts+=['--course-seed',str(a.course_seed)]
            if a.stress:
                opts+=MIXED+(['--ramp-deg','30','--seed','2207'] if a.stress=='peak' else ['--seed','6505'])
            for extra in ext:opts+=['--extra',extra]
            r=launch(folder,program,opts,a.timeout)
            rows.append(summarize(key,title,folder,src,side,r))
        if key=='replay' and len(rows)==2 and all(q['status']=='REPLAY' for q in rows):
            pair=measure_pair(dest/'A_replay',dest/'B_replay')
        write_csv(dest/'scores.csv',rows)
        write_json(dest/'summary.json',dict(suite=a.suite,rows=rows,shared=pair,course_seed=a.course_seed,stress=a.stress))
        html_report(dest,rows,pair,race,finish,a.course_seed,a.stress)
    print('Report:',dest/'index.html')
    if any(q['status']=='ERROR' for q in rows):raise SystemExit(1)
    if a.strict and not all(clear_race(q,finish) for q in rows if q['side']=='B'):raise SystemExit(2)
if __name__=='__main__':main()

