"""速度参数只在编译时选取。相机和地面条件由外部单独设定。"""
from pathlib import Path
from datetime import datetime
import argparse,json

PRESETS={
 'fast':(),
 # 用于配重对照。不会自动更改车体，质量置换由 --relocate-g 单独选择。
 'balance':('EXP_BEND=2.26f','PACE_TIGHT=2.17f','SPORT_GAP=1.77f','PACE_CROSS=3.10f',
            'EXP_RISE=.725f','PACE_CLIMB=.72f','PACE_DESCENT=1.06f','PACE_RING_AY=8.85f',
            'SPORT_ACCEL=5.0f','PACE_STRIPE=1.80f','SPORT_RING=2.065f','PACE_CRUISE=2.91f'),
 'reserve':('EXP_BEND=2.19f','PACE_TIGHT=2.075f','SPORT_GAP=1.66f','EXP_RISE=.695f',
            'PACE_CLIMB=.72f','PACE_DESCENT=1.03f','PACE_RING_AY=8.03f','PACE_CROSS=2.78f',
            'PACE_FRONT=.40f'),
 'slow_camera':('EXP_BEND=2.01f','PACE_TIGHT=1.94f','SPORT_RING=1.86f','PACE_RING_AY=6.90f',
            'PACE_CRUISE=2.52f','SPORT_GAP=1.55f','PACE_CROSS=2.65f','EXP_RISE=.74f',
            'PACE_CLIMB=.735f','PACE_DESCENT=1.10f','PACE_FRONT=.41f'),
 'low_grip':('EXP_BEND=2.04f','PACE_TIGHT=1.94f','SPORT_RING=1.90f','PACE_RING_AY=7.0f',
            'PACE_CRUISE=2.49f','SPORT_GAP=1.55f','PACE_CROSS=2.60f','EXP_RISE=.74f',
            'PACE_CLIMB=.735f','PACE_DESCENT=1.10f','PACE_FRONT=.475f','PACE_BRAKE=2.95f',
            'SPORT_BRAKE=3.85f','SPORT_ACCEL=4.4f'),
 'no_fan':('EXP_MAX=3.6f','EXP_BEND=1.935f','PACE_TIGHT=1.79f','PACE_CRUISE=2.39f',
            'SPORT_RING=1.70f','PACE_RING_AY=5.55f','SPORT_GAP=1.48f','PACE_CROSS=2.50f',
            'PACE_FRONT=.455f','EXP_RISE=.675f','PACE_CLIMB=.66f','PACE_DESCENT=.96f',
            'SPORT_ACCEL=3.9f','SPORT_BRAKE=3.66f','PACE_BRAKE=2.87f'),
 'capped':('EXP_MAX=3.30f',),
 'raised':('EXP_MAX=4.70f',),
 'farther':('EXP_MAX=4.70f','PACE_FAR=2.35f'),
 'shade':('PACE_SHADOW=70','EXP_BEND=2.14f','PACE_TIGHT=2.04f','SPORT_GAP=1.61f',
          'EXP_RISE=.695f','PACE_CLIMB=.72f','PACE_DESCENT=1.03f','PACE_RING_AY=7.92f',
          'PACE_CROSS=2.63f','PACE_CRUISE=2.45f','PACE_FRONT=.455f','PACE_BRAKE=3.12f',
          'SPORT_BRAKE=3.72f','SPORT_ACCEL=4.4f')
}
PRESETS['old_confirm']=(*PRESETS['reserve'],'PACE_CONFIRM=0')
def recorded(folder):
    """只恢复已知的整套参数，不使用外部记录中的任意编译选项。"""
    path=Path(folder)/'pace_profile.json'
    if not path.exists():return ()
    stamp=json.loads(path.read_text('utf-8-sig'))
    if stamp['name'] not in PRESETS or tuple(stamp['defines'])!=PRESETS[stamp['name']]:
        raise ValueError('当前的速度参数与这次记录不一致，请用原版本回放')
    return PRESETS[stamp['name']]

def run(name,options,out,arm=False,friction=None,circuit=None,plant=None,spice=False,relocate_g=0.):
    from contextlib import nullcontext
    from board_port import NativePort,ArmPort,build,PACE
    from pid_run import race,Setting
    from measure import write_json
    from pace_suite import fingerprint
    if out is None:
        out=Path(__file__).resolve().parent/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_'+name)
    if out.exists() and (not out.is_dir() or any(out.iterdir())):raise ValueError('保留已有记录。请选新目录，或省略 --out 自动生成。')
    if any(x.split('=')[0] in ('--extra','--lib','--source','--out') for x in options):
        raise ValueError('速度试验只运行 pace_gray.c，其他源码请使用自己的 C 入口')
    defs=PRESETS[name]
    key=fingerprint()
    port=(ArmPort if arm else NativePort)(build(arm=arm,name=PACE,defines=defs))
    print('Profile',name,'| C defines',*defs,flush=True)
    if relocate_g:
        from pace_mass import fixture
        print('Experimental mass redistribution (g)',relocate_g,flush=True)
    with (fixture(relocate_g) if relocate_g else nullcontext()) as meta:
        summary=race(['--save-every','1',*options,'--out',str(out)],Setting(),arm,friction,
                     port=port,pace=True,circuit=circuit,plant_file=plant,spice=spice)
    if relocate_g:
        if not meta:raise RuntimeError('质量分布未写入本场车辆')
        summary['mass_test']=meta
        write_json(out/'mass_test.json',meta)
        write_json(out/'summary.json',summary)
    write_json(out/'pace_profile.json',dict(name=name,defines=list(defs),source=PACE,build=key))
    print('Result',out,summary['status'],summary['splits_s'])
    if 'pid' in summary:
        p=summary['pid']
        print('Lap speed / m/s',[round(x['mean_mps'],4) for x in p.get('per_lap',())])
        print('Zero wheel load / ms',sum(x['unloaded_ms'] for x in p['slip']['wheels'].values()),
              'sustained slip',p['slip']['sustained_count'])
    return summary

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    p.add_argument('--profile',choices=tuple(PRESETS),default='reserve')
    p.add_argument('--out',type=Path)
    p.add_argument('--arm',action='store_true')
    p.add_argument('--mu',type=float)
    p.add_argument('--circuit',type=Path)
    p.add_argument('--plant',type=Path)
    p.add_argument('--spice',action='store_true')
    p.add_argument('--relocate-g',type=float,default=0.,help='将 0 至 25 g 等效质量下移 225 mm，仅改变本场仿真')
    a,opts=p.parse_known_args()
    run(a.profile,opts,a.out,a.arm,a.mu,a.circuit,a.plant,a.spice,a.relocate_g)

