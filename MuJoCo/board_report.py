"""Generate an offline 500 Hz battery, power tree, copper and optional ngspice report."""
from pathlib import Path
import json,base64,re
import numpy as np

HERE=Path(__file__).resolve().parent
def pack(a):
    return base64.b64encode(np.asarray(a,dtype='<f4').tobytes()).decode('ascii')
def dump(z):
    return json.dumps(z,separators=(',',':'),allow_nan=False,ensure_ascii=False).replace('<',r'\u003c')

def report_board(folder):
    folder=Path(folder)
    def read(n):
        return json.loads((folder/(n+'.json')).read_text('utf-8'))
    s=read('electrical');cfg=read('circuit');inst=read('instrument')
    with np.load(folder/'board_log.npz',allow_pickle=False) as a:
        z=a['data'];ch=list(map(str,a['columns']))
        if len(z)!=s['sample_count'] or not len(z):raise ValueError('inconsistent electrical samples')
        t=z[:,0]
        if not np.allclose(t,np.arange(len(t))*s['period_us']*1e-6,rtol=0,atol=1e-6):raise ValueError('invalid board timestamps')
        def get(k):return z[:,ch.index(k)]
        brake=np.argmin(get('left_bridge_A')+get('right_bridge_A'))
        keep=[k for k in ch if k not in ('t_s','kcl_error_A','kv_error_V','reg_limited') and
              (not k.startswith('trace_') or k.endswith(('_mV','_C')))]
        data={k:pack(get(k)) for k in keep}
    meta=dict(name=folder.name,backend=inst.get('backend'),time=inst.get('timing'),speed=inst.get('timed_speed'),
              brake=int(brake),summary=s,config=cfg,spice=[],waves={},sweep=[])
    if (folder/'mass_test.json').is_file():meta['mass_test']=read('mass_test')
    # Only associate the standard sweep with the exact board and matching reference replay.
    sweep=folder.parent/'pcb_sweep'
    if folder.name in ('pcb_native','pcb_arm') and (sweep/'reference.json').is_file() and (sweep/'results.json').is_file():
        if json.loads((sweep/'reference.json').read_text('utf8'))==cfg:
            meta['sweep']=json.loads((sweep/'results.json').read_text('utf8'))
    sp=folder/'spice'
    if (sp/'checks.json').is_file():
        checks=read('spice/checks')
        for case in checks:
            k=case['case']
            if not k.replace('_','').isalnum():raise ValueError('invalid case name')
            idx=case['sample']
            if idx>=len(t) or abs(get('bus_V')[idx]-case['bus_2ms_V'])>1e-7 or abs(t[idx]-case['t_s'])>1e-6:
                raise ValueError('SPICE report mismatch. Run spice_check.py on this result again.')
            a=np.loadtxt(sp/k/'last_10_cycles.csv',delimiter=',',skiprows=1,ndmin=2)
            tail=a[a[:,0]>=a[-1,0]-2.0/cfg['bridge']['pwm_hz']-1e-11].copy()
            tail[:,0]=(tail[:,0]-tail[0,0])*1e6
            # Keep nonuniform SPICE steps, including the extrema at switching edges.
            meta['waves'][k]={ch:pack(tail[:,i]) for i,ch in enumerate('us bus pack ibat bulk left right ground vc lvm rvm'.split())}
        meta['spice']=checks
    tpl=(HERE/'ui/board.tpl').read_text('utf8')
    for key,section in (('spice','spice'),('sweep','cases')):
        if not meta[key]:
            start=f'<section id="{section}" hidden>'
            tpl=re.sub(re.escape(start)+r'.*?</section>',start+'</section>',tpl,flags=re.S)
    js=(HERE/'ui/board.js').read_text('utf8')
    html=tpl.replace('@@JS@@',js).replace('@@DATA@@',dump(data)).replace('@@META@@',dump(meta))
    output=folder/'board.html'
    output.write_text(html,'utf8')
    return output
if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',nargs='+',type=Path)
    for f in parser.parse_args().folder:print(report_board(f))

