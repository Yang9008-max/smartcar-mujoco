"""在独立编译目录跑路段衔接版 C，自动生成逐帧回放。默认不改变原车质心。"""
import argparse
from datetime import datetime
from pathlib import Path
from pace_transition_driver import NAME,compile_port,key
from pace_mass import fixture
from pace_profiles import PRESETS
from pace_suite import read,fingerprint
from board_port import NativePort,ArmPort,HERE,PACE
from measure import write_json
from pid_run import race,Setting

def review(folder):
    from dashboard import dashboard
    from pace_replay import run as replay
    from gap_replay import reconstruct
    from turn_meter import run as meter
    from pace_view import build as make_view
    from pace_transition_trace import run as trace_transition
    replay(folder)
    trace_transition(folder)
    reconstruct(folder)
    meter(folder,None)
    dashboard(folder)
    make_view(folder)
    print('回放',folder/'看相机提速.html',flush=True)

def run(profile,grams,opts,out=None,arm=False,mu=None,spice=False,skip_view=False):
    if profile not in ('balance','reserve'):raise ValueError(profile)
    if not 0<=grams<=25:raise ValueError('置换质量应为 0 至 25 g')
    if any(x.split('=')[0] in ('--extra','--source','--lib','--save-every','--out','--mode') for x in opts):
        raise ValueError('该试验使用单独编译的灰度控制器，按每帧保存')
    if out is None:
        stamp=datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        out=HERE/'runs'/f'{stamp}_transition_{profile}_{grams:g}g'
    out=Path(out)
    if out.exists() and (not out.is_dir() or any(out.iterdir())):raise ValueError('已有记录，请指定新的空路径')
    ver=key()
    meta=dict(name=NAME,build=ver,profile=profile,grams=grams)
    port=(ArmPort if arm else NativePort)(compile_port(profile,arm))
    print('路段衔接试验',profile,'质量置换',grams,'g',out,flush=True)
    with fixture(grams) as physics:
        summary=race(['--save-every','1','--duration','141',*opts,'--out',str(out)],
                     Setting(),arm,mu,port=port,pace=True,spice=spice)
    if not physics or key()!=ver:raise RuntimeError('本次测试中源码变化或参考模型未加载')
    if grams:
        summary['mass_test']=physics
        write_json(out/'mass_test.json',physics)
    summary['transition']=meta
    write_json(out/'summary.json',summary)
    write_json(out/'pace_profile.json',dict(name=profile,defines=list(PRESETS[profile]),source=PACE,build=fingerprint()))
    write_json(out/'transition.json',meta)
    if summary.get('pid') and not skip_view:review(out)
    if 'pid' in summary:
        print('每圈均速 m/s',[round(r['mean_mps'],4) for r in summary['pid'].get('per_lap',())],
              '罚时 s',summary['penalty_s'],'零轮载 ms',
              sum(w['unloaded_ms'] for w in summary['pid']['slip']['wheels'].values()))
    return summary

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    p.add_argument('--profile',choices=('reserve','balance'),default='reserve')
    p.add_argument('--relocate-g',type=float,default=0.)
    p.add_argument('--save-every',type=int,choices=(1,),default=1,help='整帧复算时固定为 1')
    p.add_argument('--out',type=Path)
    p.add_argument('--arm',action='store_true')
    p.add_argument('--mu',type=float)
    p.add_argument('--spice',action='store_true')
    p.add_argument('--skip-view',action='store_true')
    p.add_argument('--review',type=Path,help='对已有记录重新生成相机和仪表')
    p.add_argument('--export-c',type=Path,help='向空目录导出可编译的控制器源码')
    a,opts=p.parse_known_args()
    if a.export_c:
        from pace_transition_export import sources
        print(sources(a.export_c))
    elif a.review:
        if read(a.review/'transition.json')['build']!=key():raise ValueError('控制器版本与已记录文件不一致')
        review(a.review)
    else:run(a.profile,a.relocate_g,opts,a.out,a.arm,a.mu,a.spice,a.skip_view)
