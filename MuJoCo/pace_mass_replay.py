"""复跑质量试验的代表场次，保存传感器、车载判断与裁判事件。"""
import argparse,gc
from pathlib import Path
import numpy as np
from pace_mass_suite import OUT,stamp
from pace_suite import read,ROOT,fingerprint
from pace_profiles import run
from pace_replay import run as replay
from gap_replay import reconstruct
from dashboard import dashboard
from turn_meter import run as meter,compile_meter
from pace_view import build as make_view
from measure import write_json

DEMOS={
 'entry':'layouts_ring_entry_balance_20',
 'compact':'fresh_compact_balance_20',
 'normal':'layouts_standard_balance_20',
 'compact_reserve':'fresh_compact_reserve_0',
 'entry_reserve':'layouts_ring_entry_reserve_0',
}
def details(names):
    data=read(OUT/'test.json')
    if data['experiment']!=stamp():raise ValueError('质量试验设置或代码发生了变化')
    rows={r['id']:r for r in data['rows']}
    reserve=read(ROOT/'reserve/test.json')
    assert reserve['build']==fingerprint()
    # 同一场地原练习参数的结果来自此前已完成的 27 组测试。
    ref=next(r for r in reserve['rows'] if r['group']=='layouts' and r['case']=='ring_entry')
    rows[DEMOS['entry_reserve']]=dict(ref,profile='reserve',grams=0)
    link=compile_meter()
    for name in names:
        request=rows[DEMOS[name]]
        folder=OUT/'replay'/name
        if not (folder/'summary.json').exists():
            run(request['profile'],request['args'].split(),folder,relocate_g=request['grams'])
        r=read(folder/'summary.json')
        assert r['end']==request['end'] and r['completed_laps']==request['laps']
        assert r['penalty_s']==request['penalty_s'] and r.get('mass_test',{}).get('shift_g',0)==request['grams']
        assert read(folder/'pace_profile.json')['name']==request['profile']
        if request['time_s'] is not None:assert abs(r['elapsed_s']-request['time_s'])<1e-5
        assert abs(r['pid']['speed']['body']['peak_abs']-request['peak_mps'])<1e-5
        assert sum(w['unloaded_ms'] for w in r['pid']['slip']['wheels'].values())==request['unloaded_wheel_ms']
        assert r['pid']['slip']['sustained_count']==request['slip_events']
        if name=='normal':
            for file in ('motor_log.npz','board_log.npz','power_log.npz'):
                with np.load(folder/file) as front,np.load(OUT/DEMOS[name]/file) as reference:
                    assert np.array_equal(front['columns'],reference['columns'])
                    assert np.array_equal(front['data'],reference['data'],equal_nan=True)
        out=replay(folder)
        reconstruct(folder)
        meter(folder,None,link=link)
        dashboard(folder)
        make_view(folder)
        brief=dict(run_id=DEMOS[name],test=data['experiment'],status=r['end'],time_s=r['elapsed_s'],
                   penalty_s=r['penalty_s'],camera_frames=out['compared_frames'],events=r['events'])
        write_json(folder/'verified.json',brief)
        print(name,brief['status'],[(e['time'],e['event'],e['detail']) for e in r['events']
                                    if e['event'] in ('RING','MISS_RING','CONTACT','STRIPE')],flush=True)
        gc.collect()
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--case',nargs='+',choices=tuple(DEMOS),default=tuple(DEMOS))
    details(p.parse_args().case)

