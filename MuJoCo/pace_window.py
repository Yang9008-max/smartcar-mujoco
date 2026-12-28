"""只换计时线处的搜环条件。临时编译控制器副本，不改已有记录使用的源码。"""
from pathlib import Path
import argparse,ctypes as C,gc,hashlib,shutil,tempfile
import cv2
from board_port import SRC,LAB,PACE,NativePort,build
from pace_mass import fixture
from pace_mass_suite import OUT,stamp
from pace_suite import read
from pace_profiles import PRESETS
from measure import write_csv,write_json
from sport_tests import bench
from power_board import REF
ROOT=OUT/'window'
ENTRY=Path(__file__).with_name('pace_window')/'entry.c'
FIRST=('layouts_ring_entry_balance_20','layouts_ring_entry_22189_balance_20','fresh_ring_entry_balance_20')
FIELDS=('mode path_m armed visits confirmed_m line_m ban_m left_n right_n left_x right_x '
        'left_r right_r gyro_z_rad_s fresh stripe_rows').split()
PROBE=r"""
void qj_window_read(float *d) {
    d[0]=p.mode;d[1]=p.path;d[2]=z.armed;d[3]=z.visits;d[4]=p.path-z.last_s;d[5]=z.line_s-p.path;
    d[6]=p.ban_until-p.path;d[7]=p.votes[0];d[8]=p.votes[1];d[9]=obs.ahead[0];d[10]=obs.ahead[1];
    d[11]=obs.radius[0];d[12]=obs.radius[1];d[13]=cal.corrected.gyro_z;d[14]=p.fresh;d[15]=obs.stripe;
}
"""
def signature():
    h=hashlib.sha256(stamp().encode())
    for f in (Path(__file__),ENTRY):h.update(f.read_bytes())
    return h.hexdigest()

def compile_driver(extra,profile='balance',arm=False,probe=True):
    # 结构与移植包一致。删除的只是 TemporaryDirectory 拥有的编译输入副本。
    with tempfile.TemporaryDirectory(prefix='qj_entry_') as tmp:
        tree=Path(tmp)/'MuJoCo'/'controller'
        for f in SRC.rglob('*.[ch]'):
            dest=tree/f.relative_to(SRC);dest.parent.mkdir(exist_ok=True,parents=True)
            shutil.copyfile(f,dest)
        vision=Path(tmp)/'vision_lab';vision.mkdir()
        shutil.copyfile(LAB/'vision.h',vision/'vision.h')
        if extra:shutil.copyfile(ENTRY,tree/'experiments/entry.c')
        if probe:
            with (tree/PACE).open('a',encoding='utf8') as o:o.write('\n'+PROBE)
        return build(arm=arm,name=tree/PACE,gray=True,defines=('QJ_SPORT_SIM=1',*PRESETS[profile]))

class Watch(NativePort):
    def __init__(self,extra):
        self.tag=None
        super().__init__(compile_driver(extra))
        self.probe_data=self.dll.qj_window_read
        self.probe_data.argtypes=[C.POINTER(C.c_float)]
        self.probe_data.restype=None
        self.buf=(C.c_float*len(FIELDS))()
    def begin(self,cal):
        self.log=[]
        return super().begin(cal)
    def invoke(self,g,rgb,s):
        r=super().invoke(g,rgb,s)
        if self.tag:
            self.probe_data(self.buf)
            row=dict(zip(FIELDS,self.buf))
            t=s.now_us/1.e6
            self.log.append(dict(t_s=t,frame_id=s.frame_id,flags=r.vision.flags,request_mps=r.request.speed_mps,
                            servo_us=r.target.servo_us,**row))
            if 25.79<=t<=25.99 or 1.78<=t<=1.86:
                cv2.imencode('.png',g)[1].tofile(self.tag/f'gray_{s.frame_id}.png')
        return r

def run(all_cases=False,out=ROOT):
    source=read(OUT/'test.json');assert source['experiment']==stamp()
    key=signature()
    out.mkdir(exist_ok=True,parents=True)
    path=out/'results.json'
    state=read(path) if path.is_file() else dict(build=key,params=list(PRESETS['balance']),rows=[])
    if state['build']!=key:raise ValueError('实验文件已更改，请用 --out 指定新目录')
    pairs={r['id']:r for r in source['rows'] if r['profile']=='balance' and r['grams']==20}
    assert len(pairs)==34
    planned=[(FIRST[0],False)]+[(tag,True) for tag in FIRST]
    if all_cases:planned.extend((tag,True) for tag in pairs if tag not in FIRST)
    ports={}
    for tag,extra in planned:
        if any(x['id']==tag and x['extend']==extra for x in state['rows']):continue
        if extra not in ports:ports[extra]=Watch(extra)
        port=ports[extra]
        cap=tag==FIRST[0]
        log=out/('after' if extra else 'before')
        port.tag=log if cap else None
        if cap:log.mkdir(exist_ok=True)
        original=pairs[tag]
        with fixture(20) as meta:
            b=bench(port,original['args'].split(),original['case'],realistic=True,circuit_file=str(REF),
                    driver=PACE,save=log if cap else None)
        if not extra:
            for k in b:assert b[k]==original[k],(k,b[k],original[k])
        assert meta==source['physics']['20'] and signature()==key
        if cap:write_csv(log/'vision.csv',port.log)
        z=dict(id=tag,extend=extra,old_pass=original['passed_all'],old_penalty=original['penalty_s'],
               old_time=original['time_s'],**b)
        print(tag,extra,b['end'],b['time_s'],b['lap2_mps'],b['unloaded_wheel_ms'],b['penalty_s'],b['passed_all'],flush=True)
        state['rows'].append(z)
        write_json(path,state);write_csv(out/'trials.csv',state['rows'])
        gc.collect()
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--all',action='store_true')
    p.add_argument('--out',type=Path,default=ROOT)
    a=p.parse_args();run(a.all,a.out)
