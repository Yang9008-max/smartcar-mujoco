"""Build a self-contained 2 ms inspection page from the original, full precision samples."""
import argparse,base64,json,csv
from pathlib import Path
import numpy as np
from measure import write_json
from panel import areas
HERE=Path(__file__).resolve().parent
def dashboard(folder):
    folder=Path(folder)
    def read(n):
        f=folder/(n+'.json')
        return json.loads(f.read_text('utf8')) if f.is_file() else {}
    r=read('summary');m=read('instrument')
    with np.load(folder/'motor_log.npz',allow_pickle=False) as z:
        values=z['data'];cols=list(map(str,z['columns']))
    assert values.shape==(m['count'],len(cols))
    if m.get('electrics'):
        with np.load(folder/'power_log.npz',allow_pickle=False) as z:
            e=z['data'];fields=list(map(str,z['columns']))
        assert np.allclose(values[:,0],e[:,0])
        values=np.column_stack([values,e[:,1:]]);cols+=fields[1:]
    if m.get('electrics',{}).get('board'):
        from board_report import report_board
        report_board(folder)
        with np.load(folder/'board_log.npz',allow_pickle=False) as z:
            b=z['data'];keys=list(map(str,z['columns']))
            assert np.allclose(values[:,0],b[:,0])
            for k in ('bus_V','battery_A','fan_N'):
                assert np.allclose(values[:,cols.index(k)],b[:,keys.index(k)])
        signals='pack_V cell1_V cell2_V soc1_pct soc2_pct rail5_V rail33_V servo_V camera_V rail5_A rail33_A servo_A fan_A mcu_A camera_A imu_A encoder_pair_A buck_in_A left_bridge_A right_bridge_A copper_W board_C left_junction_C right_junction_C ldo_C buck_C main_pos_mV main_gnd_mV'.split()
        values=np.column_stack([values,b[:,[keys.index(k) for k in signals]]]);cols+=signals
    dt=m['step_us']*1.e-6
    assert np.allclose(values[:,0],np.arange(len(values))*dt,rtol=0,atol=1e-6)
    if m.get('timing') and not 'timed_speed' in m:
        from pid_run import add_splits
        add_splits(m,values)
        write_json(folder/'instrument.json',m)
        if r:
            r['pid']=m;write_json(folder/'summary.json',r)
    m['name']=folder.name;m['source']=r.get('source','')
    if 'mass_test' in r:m['mass_test']=r['mass_test']
    if 'transition' in r:m['transition']=r['transition']['name']
    m['run']=r.get('run',{});m['status']=r.get('status','')
    m['port']=r.get('port',{})
    m['driver_stop']=r.get('driver_stop')
    m['support']=r.get('route',{}).get('wheel_support')
    m['contacts']=r.get('contacts',[])
    m['files']=[f for f in ('index.html','drive.mp4','telemetry.csv','physics_500hz.csv','instrument.json','slip_events.csv',
                             'motor_log.npz','frames','mass_test.json') if (folder/f).exists() and (f!='drive.mp4' or m['run'].get('video'))]
    if m.get('electrics'):m['files'].append('power_500hz.csv')
    if m.get('electrics',{}).get('board'):m['files'].extend(['board_500hz.csv','board.html'])
    m['gap']=[]
    if (folder/'gap_events.json').is_file():
        gaps=read('gap_events')
        if gaps.get('compared_frames')==m['port'].get('step_count'):
            m['gap']=[[q['t_s'],q['mode'],q['dock'],q['relock']] for q in gaps['events']]
            m['files']+=['gap_trace.csv']
    m['marks']=[]
    for ev in r.get('events',[]):
        if ev['event'] in ('STRIPE','RING','EXIT','ENTRY','CONTACT','CROSS','CROSS_OK','CROSS_TURN','FAIL'):
            m['marks'].append([ev['time'],ev['event'],str(ev['detail'])])
    m['sections']=[]
    if 'telemetry.csv' in m['files']:
        last=''
        with (folder/'telemetry.csv').open(encoding='utf-8-sig',newline='') as f:
            for row in csv.DictReader(f):
                if row['area']!=last:
                    last=row['area']
                    m['sections'].append([float(row['t_s']),areas.get(last,last)])
    max_index=int(np.argmax(values[:,cols.index('body_mps')]))
    over=values[:,cols.index('body_mps')]>=4.
    m['top']=int(max_index)
    m['over4']=round(float(over.sum()*dt),4)
    m['tire']=r.get('tire_profile','cylinder')
    cam=folder/'camera'/'frames.json'
    if cam.is_file() and m['run'].get('save_every')==1:
        stream=json.loads(cam.read_text('utf8'))
        if len(stream['rows'])==m['port'].get('step_count'):
            m['camera']=stream
    # The original matrix and CSV keep all columns. The page stores each channel at 500 Hz.
    # Float32 error is small for speeds. Encoder counters keep exact int32 values.
    encoded={}
    for i,k in enumerate(cols):
        if k in ('t_s','x_m','y_m','lap'):continue
        a=values[:,i].astype('<i4' if k.endswith('_ticks') else '<f4')
        encoded[k]=base64.b64encode(a.tobytes()).decode('ascii')
    tpl=(HERE/'ui'/'instrument.tpl').read_text('utf8')
    js=(HERE/'ui'/'instrument.js').read_text('utf8')
    def safe(x):return json.dumps(x,ensure_ascii=False,allow_nan=False,separators=(',',':')).replace('<',r'\u003c')
    html=tpl.replace('@@JS@@',js).replace('@@META@@',safe(m)).replace('@@DATA@@',safe(encoded))
    (folder/'dashboard.html').write_text(html,'utf8')
    return folder/'dashboard.html'
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',nargs='+',type=Path)
    for f in p.parse_args().folder:print(dashboard(f))

