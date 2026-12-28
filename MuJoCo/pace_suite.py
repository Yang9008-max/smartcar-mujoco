"""同一 2S 车辆的视觉调速对照。数据按工况逐项落盘，可断点续跑。"""
import argparse,gc,hashlib,json
from pathlib import Path
from board_port import build,NativePort,EXPLORE,PACE,HERE
from sport_tests import bench
from power_board import REF
from measure import write_json,write_csv

ROOT=HERE/'reports/pace'
OLD=HERE/'reports/transfer'
# 保留旧版跑过的完整集合与次序。control 是标准场的复测，不与 standard 重复计数。
PAIRS={'angles':'angled_exits','checks':'gap_holdout','layouts':'explore_layouts'}
EXTRA={
 'noise_17':'--seed 17','noise_2208':'--seed 2208','noise_9921':'--seed 9921',
 'latency_2':'--latency 2','fifty_hz':'--hz 50','drop_25':'--drop-every 25',
 'shadow':'--shadow-band --gain .85','pitch_30':'--pitch 30','scale_101':'--wheel-scale 1.01',
 'low_grip':'--mu .75','fan_off':'--fan-n 0','low_charge':'','blackout':'--blackout-at 6 --blackout-for .3'}
GROUPS=(*PAIRS,'stress')
def read(file):
    return json.loads(Path(file).read_text('utf-8-sig'))
def fingerprint():
    """用于发现跑到一半更换程序或试验设定的情况。"""
    files=[Path(__file__),Path(REF),*sorted((HERE/'controller').rglob('*.[ch]'))]
    files+=[HERE/n for n in ('pid_run.py','simulate.py','sport_tests.py','board_port.py','engine.py',
                             'track.py','power_board.py','vehicle_io.py','wheel_control.py')]
    files+=[HERE.parent/'vision_lab'/n for n in ('vision.c','vision.h')]
    h=hashlib.sha256()
    for f in files:
        h.update(f.name.encode());h.update(f.read_bytes())
    return h.hexdigest()
def cases(group):
    if group=='stress':
        for name,opts in EXTRA.items():yield name,opts,None
    else:
        for r in read(OLD/PAIRS[group]/'results.json'):
            if r.get('method','pose')!='pose':continue
            yield r['case'],r['args'],r
def match(group,old,new):
    ok=old['passed_all'] and new['passed_all']
    a,b=old['time_s'],new['time_s']
    return dict(group=group,case=new['case'],args=new['args'],old_end=old['end'],new_end=new['end'],
                old_s=a,new_s=b,saved_s=round(a-b,6) if a and b else None,
                old_mps=old['mean_mps'],new_mps=new['mean_mps'],old_pass=old['passed_all'],new_pass=new['passed_all'],
                both_pass=int(bool(ok)),faster_if_both=int(b<a) if ok else None,
                old_loss_ms=old['unloaded_wheel_ms'],new_loss_ms=new['unloaded_wheel_ms'],
                old_slip=old['slip_events'],new_slip=new['slip_events'],
                old_penalty_s=old['penalty_s'],new_penalty_s=new['penalty_s'],
                old_peak_A=old['peak_A'],new_peak_A=new['peak_A'],
                old_stop_mm=old['stop_mm'],new_stop_mm=new['stop_mm'])
def run(groups,out,redo=False,repeat_old=False,only=(),keep=()):
    out.mkdir(exist_ok=True,parents=True)
    stamp=fingerprint()
    ports={}
    def test(driver,case,opts,circuit,folder):
        if driver not in ports:ports[driver]=NativePort(build(name=driver))
        result=bench(ports[driver],opts.split(),case,realistic=True,circuit_file=str(circuit),driver=driver,
                     save=folder if case in keep else None)
        print(case,driver,result['end'],result['time_s'],result['mean_mps'],result['unloaded_wheel_ms'],
              result['slip_events'],result['penalty_s'],result['passed_all'],flush=True)
        gc.collect()
        return result
    for group in groups:
        result_dir=out/group;result_dir.mkdir(exist_ok=True,parents=True)
        report=result_dir/'results.json';pairs=[]
        if report.is_file() and not redo:
            state=read(report)
            if state['build']!=stamp:raise ValueError('源码或配置已变动。请用 --out 指定新目录，或 --redo 从头运行 '+group)
            pairs=state['pairs']
        for case,opts,r in cases(group):
            if only and case not in only:continue
            if any(p['new']['case']==case for p in pairs):continue
            circuit=REF
            if case=='low_charge':
                cfg=read(REF);cfg['battery']['start_soc']=[.25,.24]
                circuit=result_dir/'low_charge.json';write_json(circuit,cfg)
            archived=r is not None and not repeat_old
            old=r if archived else test(EXPLORE,case,opts,circuit,result_dir/(case+'_old'))
            new=test(PACE,case,opts,circuit,result_dir/(case+'_new'))
            if fingerprint()!=stamp:raise RuntimeError('本次运行中源文件已变动')
            pairs.append(dict(archived_baseline=archived,old=old,new=new))
            rows=[match(group,x['old'],x['new']) for x in pairs]
            write_json(report,dict(build=stamp,pairs=pairs))
            write_csv(result_dir/'comparison.csv',rows)
            write_csv(result_dir/'pace.csv',[x['new'] for x in pairs])
    return stamp

if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('--group',choices=GROUPS,nargs='+',default=GROUPS)
    a.add_argument('--out',type=Path,default=ROOT)
    a.add_argument('--redo',action='store_true',help='从头复测所选组')
    a.add_argument('--repeat-old',action='store_true',help='同时重跑基线，默认复用相同参数的已存基线')
    a.add_argument('--only',nargs='+',default=[])
    a.add_argument('--keep',nargs='+',default=[],help='为指定工况另存逐帧和电气日志')
    o=a.parse_args()
    run(o.group,o.out,o.redo,o.repeat_old,o.only,o.keep)

