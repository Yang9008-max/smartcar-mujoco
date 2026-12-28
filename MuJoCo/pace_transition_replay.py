"""复跑衔接试验并核对每个 2 ms 记录，支持不重跑物理模型的 Cortex-M7 指令复算。"""
import argparse,gc
from pathlib import Path
import numpy as np
from pace_transition_driver import ROOT,key
from pace_transition_tests import test_key
from pace_transition import run,review
from pace_suite import read
from measure import write_json

CASES={
    'entry':'layouts_ring_entry_balance_20',
    'bricks':'fresh_compact_balance_20',
    'entry_36113':'fresh_ring_entry_balance_20',
    'practice':'layouts_standard_reserve_0',
    'standard':'layouts_standard_balance_20',
    'bricks_practice':'fresh_compact_reserve_0',
}
DEFAULT=('entry','bricks','entry_36113','practice','standard')

def check_logs(path,bench):
    sizes={}
    for what in ('motor','board','power'):
        file=what+'_log.npz'
        with np.load(path/file) as trace,np.load(bench/file) as record:
            assert np.array_equal(trace['columns'],record['columns']),file
            assert np.array_equal(trace['data'],record['data'],equal_nan=True),file
            sizes[what]=list(trace['data'].shape)
    assert len({s[0] for s in sizes.values()})==1
    return sizes

def verify(name,request,arm,redo_view):
    folder=ROOT/'replay'/name
    if not (folder/'summary.json').exists():
        run(request['profile'],request['grams'],request['args'].split(),folder)
    elif redo_view or not (folder/'看相机提速.html').exists():
        review(folder)
    actual=read(folder/'summary.json')
    meta=actual['transition']
    assert meta==read(folder/'transition.json') and meta['build']==key()
    assert meta['profile']==request['profile'] and meta['grams']==request['grams']
    assert actual['end']==request['end'] and actual['completed_laps']==request['laps']
    assert actual['penalty_s']==request['penalty_s']
    assert actual.get('mass_test',{}).get('shift_g',0)==request['grams']
    assert read(folder/'pace_profile.json')['name']==request['profile']
    if request['time_s'] is not None:
        assert abs(actual['elapsed_s']-request['time_s'])<1.e-5
    assert abs(actual['pid']['speed']['body']['peak_abs']-request['peak_mps'])<1.e-5
    assert sum(w['unloaded_ms'] for w in actual['pid']['slip']['wheels'].values())==request['unloaded_wheel_ms']
    assert actual['pid']['slip']['sustained_count']==request['slip_events']
    shapes=check_logs(folder,ROOT/request['id'])
    n=read(folder/'pace_trace.json')['compared_frames']
    assert n==actual['port']['step_count']
    result=dict(test=test_key(),id=request['id'],status=actual['end'],samples_500hz=shapes,
                camera_frames=n,events=actual['events'],time_s=actual['elapsed_s'],
                penalty_s=actual['penalty_s'],unloaded_wheel_ms=request['unloaded_wheel_ms'])
    if arm:
        from verify_pace import replay
        res=replay(folder,arm=True)
        assert res['frames']==n and max(res['max_wheel_diff'],res['max_angle_diff'])<.0001
        write_json(folder/'arm_verified.json',dict(**result,replay=res))
        print(name,'ARM',res,flush=True)
    write_json(folder/'verified.json',result)
    print(name,n,'frames',shapes,actual['end'],actual['elapsed_s'],flush=True)
    gc.collect()

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--case',nargs='+',choices=tuple(CASES),default=DEFAULT)
    p.add_argument('--arm',action='store_true',help='在模拟内核中执行 ARM 指令复算灰度与板上输入')
    p.add_argument('--view',action='store_true',help='更新现有报告')
    a=p.parse_args()
    data=read(ROOT/'results.json')
    if data['test']!=test_key():raise ValueError('控制器或试验配置已变化')
    cases={r['id']:r for r in data['rows']}
    for name in a.case:verify(name,cases[CASES[name]],a.arm,a.view)

if __name__=='__main__':main()

