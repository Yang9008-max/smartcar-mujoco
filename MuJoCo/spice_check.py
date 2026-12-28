"""Replay the 2 ms load samples around high-current events as PWM in ngspice.
The winding currents are held over the selected interval, not a second motor model.
"""
from pathlib import Path
import csv,json,os,shutil,subprocess,argparse
import numpy as np
from measure import write_json,write_csv
from power_board import load_board
HERE=Path(__file__).resolve().parent

def binary():
    candidate=HERE/'build/ngspice/Library/bin/ngspice_con.exe'
    if candidate.is_file():return str(candidate)
    result=shutil.which('ngspice_con') or shutil.which('ngspice')
    if not result:raise FileNotFoundError('ngspice CLI missing. Install ngspice, or see setup_spice.py on Windows.')
    return result

def fmt(q):return '%.12g'%q
def circuit(x,c,name,local=True,feed=1.,scale=1.,esr=1.,phase=None,steady=False):
    h=c['harness'];p=c['pcb'];g=c['bridge'];T=1/g['pwm_hz']
    r1,r2=[.001*v for v in c['battery']['r0_mohm']]
    rp=x['trace_main_pos_mohm']*.001;rn=x['trace_main_gnd_mohm']*.001
    rs=h['current_shunt_mohm']*.001
    rw=x['source_ohm']-r1-r2-rp-rn-rs
    text=[f'2S {name}  trace time {x["t_s"]:.6f} s',
          '* Cell OCV minus RC polarisation over the selected operating point',
          'Vone n1 0 '+fmt(x['ocv1_V']-x['cell1_polar_V']),'Rone n1 a '+fmt(r1),
          'Vtwo n2 a '+fmt(x['ocv2_V']-x['cell2_polar_V']),'Rtwo n2 pack '+fmt(r2),
          'Rwire pack cable '+fmt(rw),'Lwire cable nb '+fmt(h['loop_inductance_nh']*1e-9),
          'Vmeasure nb input 0','Rshunt input sh '+fmt(rs),'Rmain sh bus '+fmt(rp),
          'Rreturn star 0 '+fmt(rn),
          'Vbulk bus top 0','Lesl top nbk '+fmt(p['bulk_esl_nh']*1.e-9),
          'Resr nbk cap '+fmt(p['bulk_esr_mohm']*esr*.001),'Cbulk cap star '+fmt(p['bulk_uf']*scale*1.e-6)]
    text+=['Cplane bus star 220p']
    for j,k in enumerate(('left','right')):
        duty=x[k+'_pwm'];d=abs(duty)
        ion=(1 if duty>=0 else -1)*x[k+'_motor_A']
        iq=x[k+'_bridge_A']-d*ion
        delay=0 if j==0 else T*(g['right_phase'] if phase is None else phase)
        tr=min(g['edge_ns']*1.e-9,d*T*.4,(1-d)*T*.4)
        src=fmt(x[k+'_bridge_A'])
        if not steady and tr>1.e-10:
            src='PULSE('+ ' '.join(map(fmt,[iq,ion+iq,delay,tr,tr,d*T-tr,T]))+')'
        conn='n'+k if not local else 'trace'+k
        text+=['R'+k+' bus '+conn+' '+fmt(x['trace_'+k+'_vm_mohm']*1.e-3),'V'+k+' n'+k+' '+k+' 0','I'+k+' '+k+' star '+src]
        if local:
            paras=c['hf']
            text+=['Cpin'+k+' n'+k+' star 110p','Lfeed'+k+' '+conn+' n'+k+' '+fmt(paras['bridge_feed_nh']*1e-9*feed)]
            for s,cap in [('local',paras['local_effective_uf']*1e-6),('ceramic',paras['ceramic_nf']*1e-9)]:
                z=s+k
                text+=['Lc'+z+' n'+k+' c1'+z+' '+fmt(paras[s+'_esl_nh']*1e-9),
                       'Rc'+z+' c1'+z+' c2'+z+' '+fmt(paras[s+'_esr_mohm']*1e-3),
                       'Cc'+z+' c2'+z+' star '+fmt(cap)]
    for k in ('fan','buck_in'):
        text+=['R'+k+' bus '+k+' '+fmt(x['trace_'+k+'_mohm']*.001),
               'I'+k+' '+k+' star '+fmt(x[k+'_A'])]
    if steady:text+=['Icapavg bus star '+fmt(x['cap_A'])]
    cols='v(bus,star) v(pack) i(Vmeasure) i(Vbulk) i(Vleft) i(Vright) v(star) v(cap,star) v(left,star) v(right,star)'
    text+=['.options method=gear maxord=2 reltol=1e-5 abstol=1e-10',' .control'.strip(),'set noaskquit','set wr_singlescale','set wr_vecnames',
           'tran '+fmt(T/240)+' '+fmt(T*40)+' 0 '+fmt(T/240),
           'wrdata wave.dat '+cols,'quit','.endc','.end']
    return '\n'.join(text)+'\n'

def solve(folder,name,net,T):
    folder=folder/name;folder.mkdir(exist_ok=True,parents=True)
    (folder/'bus.cir').write_text(net,'ascii')
    f=folder/'wave.dat'
    if f.exists():f.unlink()
    r=subprocess.run([binary(),'-n','-b','-o','solver.log','bus.cir'],cwd=folder,capture_output=True,timeout=45)
    if r.returncode or not f.is_file():
        raise RuntimeError(r.stdout[-500:],(folder/'solver.log').read_text(errors='replace')[-800:])
    a=np.loadtxt(f,skiprows=1)
    if a.shape[1]!=11 or a[-1,0]<39.999*T:raise ValueError(a.shape)
    # Integrate the last ten complete cycles with a point interpolated at the left edge.
    start=T*30;left=np.array([np.interp(start,a[:,0],q) for q in a.T])
    z=np.vstack((left,a[a[:,0]>start]));time=z[:,0];q=z[:,1:]
    avg=np.trapezoid(q,time,axis=0)/(time[-1]-time[0])
    rms=(np.trapezoid(q*q,time,axis=0)/(time[-1]-time[0]))**.5
    mn=q.min(0);mx=q.max(0)
    np.savetxt(folder/'last_10_cycles.csv',z,delimiter=',',fmt='%.11g',
       header='time_s,bus_V,pack_V,battery_A,bulk_A,left_bridge_A,right_bridge_A,ground_V,ideal_cap_V,left_VM_V,right_VM_V',comments='')
    f.unlink()
    return dict(bus_mean_V=avg[0],bus_min_V=mn[0],bus_max_V=mx[0],ripple_pp_mV=(mx[0]-mn[0])*1000,
       pack_min_V=mn[1],battery_avg_A=avg[2],battery_peak_A=mx[2],battery_min_A=mn[2],
       cap_rms_A=rms[3],cap_peak_abs_A=max(abs(mn[3]),abs(mx[3])),ground_peak_mV=mx[6]*1000,
       left_peak_abs_A=max(abs(mn[4]),abs(mx[4])),right_peak_abs_A=max(abs(mn[5]),abs(mx[5])),
       left_vm_pp_mV=(mx[8]-mn[8])*1000,right_vm_pp_mV=(mx[9]-mn[9])*1000,
       left_vm_min=mn[8],right_vm_min=mn[9],points=int(len(z)))
def test(folder,parasitics=None):
    folder=Path(folder);root=folder/'spice';root.mkdir(exist_ok=True)
    c=load_board(folder/'circuit.json')
    c['hf']=json.loads(Path(parasitics or HERE/'power/parasitics.json').read_text('utf-8-sig'))
    if not all(isinstance(v,(float,int)) and v>0 and np.isfinite(v) for v in c['hf'].values()):raise ValueError('invalid parasitics')
    write_json(root/'parasitics.json',c['hf'])
    with np.load(folder/'board_log.npz',allow_pickle=False) as a:
        x=dict(zip(map(str,a['columns']),a['data'].T))
    peak=int(np.argmax(x['battery_A']));servo=int(np.argmax(x['servo_A']))
    braking=int(np.argmin(x['left_bridge_A']+x['right_bridge_A']))
    high_ripple=int(np.argmax(sum(x[k+'_motor_A']**2*abs(x[k+'_pwm'])*(1.-abs(x[k+'_pwm'])) for k in ('left','right'))))
    cases=[('steady',peak,dict(steady=True)),('peak_pack',peak,{}),
           ('switching',high_ripple,{}),('in_phase',high_ripple,dict(phase=0)),
           ('small_cap',high_ripple,dict(scale=220/c['pcb']['bulk_uf'],esr=50/c['pcb']['bulk_esr_mohm'])),
           ('large_cap',high_ripple,dict(scale=2.,esr=.5)),('servo',servo,{}),('braking',braking,{}),
           ('lumped_peak',peak,dict(local=False)),('lumped',high_ripple,dict(local=False)),
           ('long_loop',high_ripple,dict(feed=2.5))]
    out=[]
    for name,i,kwargs in cases:
        sel={k:float(q[i]) for k,q in x.items()};g=c['bridge']
        z=solve(root,name,circuit(sel,c,name,**kwargs),1./g['pwm_hz'])
        ds=abs(z['bus_mean_V']-sel['bus_V'])
        row=dict(case=name,sample=i,t_s=round(sel['t_s'],6),bus_2ms_V=sel['bus_V'],
              pack_2ms_A=sel['battery_A'],**z,mean_difference_mV=ds*1000)
        out.append(row)
        if name=='steady' and (ds>1.e-5 or abs(z['battery_avg_A']-sel['battery_A'])>1.e-5):raise AssertionError('DC match')
        print(name,'ripple %.2f mV  battery peak %.3f A  cap RMS %.3f A  mean diff %.4f mV'%(
              z['ripple_pp_mV'],z['battery_peak_A'],z['cap_rms_A'],ds*1000))
    write_csv(root/'checks.csv',out);write_json(root/'checks.json',out)
    return out
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('run',type=Path,nargs='?',default=Path('reports/transfer/pcb_native'))
    p.add_argument('--parasitics',type=Path)
    args=p.parse_args();test(args.run,args.parasitics)

