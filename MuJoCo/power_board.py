"""Two series cells, copper/connector network, motor bridges, buck, LDO and thermal estimates.
All numbers in power/reference_2s.json are replaceable assumptions. This is not PCB qualification.
"""
from pathlib import Path
from math import exp,pi,isfinite,sqrt
import json
import numpy as np
from vehicle_io import ElectricDrive,limit
from measure import write_csv,write_json

HERE=Path(__file__).resolve().parent
REF=HERE/'power/reference_2s.json'
DT=.002
PATHS=('main_pos','main_gnd','left_vm','right_vm','left_out','right_out','fan','buck_in','rail5','servo','rail33','camera')
def load_board(path=None):
    f=Path(path or REF)
    a=json.loads(f.read_text('utf-8-sig'))
    def validate(z,t,label):
        if isinstance(t,dict):
            if not isinstance(z,dict) or set(z)!=set(t):raise ValueError('Unexpected keys at '+label)
            for k,w in t.items():validate(z[k],w,label+'.'+k)
        elif isinstance(t,list):
            if not isinstance(z,list) or (len(z)!=len(t) and label!='.battery.soc_ocv_v'):raise ValueError('Unexpected size '+label)
            for i,w in enumerate(z):validate(w,t[min(i,len(t)-1)],label)
        elif isinstance(t,(int,float)):
            if type(z) not in (int,float) or not isfinite(z):raise ValueError(label)
            if label=='.ambient_c':
                if not -20<=z<=70:raise ValueError(label)
            elif z<0 or (not z and t>0 and not label.endswith(('_ma','_mohm','.vias','right_phase','start_soc'))):
                raise ValueError('Invalid '+label)
        elif not isinstance(z,str):
            raise ValueError('Expected string '+label)
    validate(a,json.loads(REF.read_text('utf8')),'')
    b=a['battery'];p=a['pcb'];g=a['bridge'];l=a['loads']
    if b['series']!=2 or any(s>1. for s in b['start_soc']) or any(x<10 for x in b['capacity_mah']):raise ValueError('2S parameters')
    if not 0<l['buck_eff']<=1. or max(l['servo_idle_a'],0.)>l['servo_stall_a']:raise ValueError('regulator or servo')
    if not 0<=g['right_phase']<1. or not 100<=g['pwm_hz']<=1.e6:raise ValueError('PWM')
    if any(int(w['vias'])!=w['vias'] for w in p['paths'].values()):raise ValueError('via count')
    x=b['soc_ocv_v']
    if len(x)<2 or x[0][0]!=0 or x[-1][0]!=1 or not all(u[0]<v[0] and 0<u[1]<=v[1] for u,v in zip(x,x[1:])):raise ValueError('OCV table')
    return a

def resistance(p,w):
    # Length is the full loop downstream of the common split, except for the two explicitly separate main traces.
    rho=p['rho_20_ohm_mm2_per_m']
    cu=rho*w['length_mm']*.001/(w['width_mm']*p['copper_um']*.001*p['planes_parallel'])
    vias=w['vias']
    wall=p['via_plating_um']*.001
    barrel=pi*(p['via_finished_mm']+wall)*wall
    via=rho*p['board_mm']*.001/(barrel*vias) if vias else 0.
    return cu+via

def ocv(s,points):
    for i in range(1,len(points)):
        hi,v1=points[i]
        if hi>=s:
            lo,v0=points[i-1]
            return v0+(v1-v0)*(s-lo)/(hi-lo)
    return points[-1][1]

def thermal(previous,base,power,k_per_w,j_per_k,dt=DT):
    return previous+(base+power*k_per_w-previous)*(-np.expm1(-dt/(k_per_w*j_per_k)))

CORE=['t_s','ocv1_V','ocv2_V','cell1_V','cell2_V','soc1_pct','soc2_pct','cell1_C','cell2_C','battery_A',
      'pack_V','connect_V','bus_V','cap_A','cap_V','main_pos_mV','main_gnd_mV','shunt_mV','harness_W',
      'left_bridge_A','right_bridge_A','left_motor_A','right_motor_A','left_pwm','right_pwm',
      'left_bridge_W','right_bridge_W','left_junction_C','right_junction_C',
      'fan_A','fan_V','fan_N','buck_in_A','buck_in_V','buck_W','buck_C','rail5_A','rail5_V','servo_A',
      'servo_V','ldo_in_A','ldo_W','ldo_C','rail33_A','rail33_V','camera_A','camera_V',
      'mcu_A','imu_A','encoder_pair_A','other33_A','copper_W','board_C','kcl_error_A','kv_error_V',
      'battery_loss_W','left_coil_W','right_coil_W','cell1_polar_V','cell2_polar_V','source_V','source_ohm',
      'left_cmd_duty','right_cmd_duty','servo_torque_Nm','left_emf_V','right_emf_V','reg_limited']
P_NAMES=CORE+['trace_'+name+'_'+unit for name in PATHS for unit in ('A','mV','W','C','mohm')]
class BoardDrive(ElectricDrive):
    def __init__(self,sim,w,c,path=None):
        super().__init__(sim,w,c)
        a=self.config=load_board(path)
        self.bat=b=a['battery'];self.g=a['bridge'];self.p=p=a['pcb'];self.loads=l=a['loads']
        self.ambient=a['ambient_c']
        self.soc=list(b['start_soc']);self.polar=[0.,0.]
        self.pr=[v*.001 for v in b['polar_mohm']]
        self.r0=[v*.001 for v in b['r0_mohm']]
        self.e_rc=[exp(-DT/v) for v in b['polar_tau_s']]
        self.cellT=[self.ambient]*2
        self.vbus=sum(ocv(z,b['soc_ocv_v']) for z in self.soc)
        self.cap=self.vbus
        self.zcap=DT*1.e6/p['bulk_uf']+p['bulk_esr_mohm']*.001
        h=a['harness']
        self.r_ext=1.e-3*(p['rho_20_ohm_mm2_per_m']*h['wire_loop_mm']/h['wire_mm2']+
                         h['connector_pair_mohm']+h['switch_fuse_mohm']+h['current_shunt_mohm'])
        self.r_s=h['current_shunt_mohm']*.001
        self.tBoard=self.ambient
        self.temp={k:self.ambient for k in PATHS}
        self.chips=[self.ambient]*4
        self.base={k:resistance(p,p['paths'][k]) for k in PATHS}
        self.air=0.
        self.fan_tau=1.-exp(-DT/l['fan_tau_s'])
        self.nominal=sim.vehicle.t.cfg.fan_n
        self.board_rows=[];self.peak_kcl=0.
        self.idx_servo=int(self.v.m.joint('steer').dofadr[0])
        self.servo_torque=0.
        self.last_k=0
        self.sim=sim
        self.latest={}
    def motor(self,i,voltage,duty,Rpath,rb,omega):
        """Analytical RL under one held PWM average. A current limiter can reduce effective duty."""
        c=self.c;g=self.g
        Rm,K,_,_=self.sides[i]
        E=K*omega
        R=Rm+Rpath+rb
        old=self.prev[i]
        x=DT*R/c.inductance_h
        decay=exp(-x)
        equilibrium=(duty*voltage-E)/R
        wanted=equilibrium+(old-equilibrium)*decay
        final=limit(wanted,c.current_a)
        active=abs(wanted-final)>1.e-9
        if active:
            # Equivalent duty which would produce the clipped end current over this interval.
            equilibrium=(final-old*decay)/(1.-decay)
            duty=limit((equilibrium*R+E)/max(1.,voltage),self.c.duty)
            equilibrium=(duty*voltage-E)/R
            final=equilibrium+(old-equilibrium)*decay
        mean=equilibrium+(old-equilibrium)*(1.-decay)/x
        i2=equilibrium**2+2*equilibrium*(old-equilibrium)*(1.-decay)/x+(old-equilibrium)**2*(1.-decay**2)/(2*x)
        switches=(g['edge_ns']*1.e-9*abs(mean)+2*g['gate_charge_nc']*1.e-9)*g['pwm_hz'] if abs(duty)>.0001 else 0.
        iq=g['idle_ma']*.001+switches
        input_a=duty*mean+iq
        loss=rb*i2+iq*voltage
        return input_a,mean,final,duty,loss,limit(K*c.efficiency*mean,.108),int(active),i2*Rm,E,i2
    def actuate(self,wheel,y,angle):
        v=self.v;c=self.c;p=self.p;g=self.g;l=self.loads;b=self.bat
        adc=round(self.vbus*4095/16)*16/4095
        output=self.b.step(y,adc)
        cmd=[round(z*c.pwm_counts)/c.pwm_counts for z in (output.left,output.right)]
        self.delay.append(angle)
        target=self.delay.popleft()+c.servo_trim_us*.59/400.
        if abs(target-self.steer)>c.servo_deadband_us*.59/400.:self.steer=limit(target,.59)
        amb=self.ambient
        rt={k:self.base[k]*(1+p['alpha_per_c']*(self.temp[k]-20.)) for k in PATHS}
        # Voltage at the pack terminals excludes the cable, contacts, shunt and PCB.
        e=[ocv(s,b['soc_ocv_v']) for s in self.soc]
        emf=[e[j]-self.polar[j] for j in (0,1)]
        supply=sum(emf)
        rpack=sum(self.r0)
        rbus=rpack+self.r_ext+rt['main_pos']+rt['main_gnd']
        # Expose the *previous physical* servo load to the servo electrical plant only.
        motor_t=abs(self.servo_torque)
        servo_i=l['servo_idle_a']+(l['servo_stall_a']-l['servo_idle_a'])*min(1.,motor_t/l['servo_stall_nm'])
        vision=self.sim.num!=self.last_k;self.last_k=self.sim.num
        mcu_i=.001*(l['mcu_idle_ma']+l['mcu_vision_ma']*vision)
        cam_i=.001*l['camera_ma'];imu_i=.001*l['imu_ma'];enc_i=.001*l['encoder_pair_ma'];aux_i=.001*l['other_33_ma']
        i33=mcu_i+cam_i+imu_i+aux_i
        ldo_i=i33+.001*l['ldo_iq_ma']
        i5=servo_i+ldo_i+enc_i
        overload=i5>l['buck_max_a']
        if overload:raise RuntimeError('5 V buck limit reached. This constant-load model cannot continue beyond dropout current.')
        omega=[float(v.d.qvel[self.j[i]]) for i in (0,1)]
        bridge_r=[(g['fet_pair_mohm']*(1+g['alpha_per_c']*(self.chips[j]-25.))+g['shunt_mohm'])*.001 for j in (0,1)]
        # Iterate the source drop and parallel loads. Positive battery current means discharge.
        trial=self.vbus
        m1=m2=if0=buck_i=0.
        for step in range(80):
            vl=trial-rt['left_vm']*m1
            vr=trial-rt['right_vm']*m2
            left=self.motor(0,vl,cmd[0],rt['left_out'],bridge_r[0],omega[0])
            right=self.motor(1,vr,cmd[1],rt['right_out'],bridge_r[1],omega[1])
            m1=left[0];m2=right[0]
            vf=trial-rt['fan']*if0
            ratio=vf/l['fan_rated_v']
            fan_target=ratio if self.nominal else 0.
            if0=self.nominal*c.fan_a_per_n*max(0.,ratio*ratio+(l['fan_inrush_ratio']-1.)*max(0.,ratio-self.air))
            vi=trial-rt['buck_in']*buck_i
            reg5=max(0.,min(l['buck_target_v'],vi-l['buck_dropout_v'])-.001*l['buck_out_mohm']*i5)
            buck_i=i5*reg5/(max(1.,vi)*l['buck_eff'])+.001*l['buck_iq_ma']
            loads=m1+m2+if0+buck_i
            vb=(supply-rbus*loads+rbus*self.cap/self.zcap)/(1+rbus/self.zcap)
            if not 1.5<vb<12.:raise ValueError('no valid 2S operating point')
            if step>=4 and abs(vb-trial)<2.e-9:break
            # A high source impedance can make the direct update alternate.
            # Under-relax difficult steps only, preserving the nominal trajectory.
            trial=vb if step<16 else .55*trial+.45*vb
        else:
            raise RuntimeError(f'bus solver failed at {v.now:.3f} s, V={vb:.6g}, residual={vb-trial:.3g}')
        ic=(vb-self.cap)/self.zcap
        ib=(supply-vb)/rbus
        error=ib-loads-ic
        self.peak_kcl=max(abs(error),self.peak_kcl)
        if abs(error)>1.e-7:raise RuntimeError('KCL failed')
        self.cap+=ic*DT*1.e6/p['bulk_uf']
        self.vbus=vb
        self.air+=self.fan_tau*(fan_target-self.air)
        down=self.nominal*c.fan_gain*self.air**2
        v.d.xfrc_applied[v.ch,2]=-down
        self.prev=[left[2],right[2]];self.applied=[left[5],right[5]]
        v.d.ctrl[:]=[*self.applied,self.steer]
        self.entries=[v.now,vb,adc,ib,left[3],right[3],left[1],right[1],*self.applied,output.limited,int(left[6] or right[6]),self.steer,down]
        cell=[emf[j]-self.r0[j]*ib for j in (0,1)]
        pack=sum(cell);connector=pack-self.r_ext*ib
        kv=connector-ib*(rt['main_pos']+rt['main_gnd'])-vb
        if abs(kv)>1.e-7:raise RuntimeError('KVL failed')
        rail5=reg5-i5*rt['rail5'];servov=rail5-servo_i*rt['servo']
        reg33=max(0.,min(l['ldo_v'],rail5-l['ldo_dropout_v'])-.001*l['ldo_out_mohm']*i33)
        rail33=reg33-i33*rt['rail33'];camera_v=rail33-cam_i*rt['camera']
        ldo_p=ldo_i*rail5-i33*reg33
        buck_p=buck_i*vi-i5*reg5
        currents=(ib,ib,m1,m2,left[1],right[1],if0,buck_i,i5,servo_i,i33,cam_i)
        heat=[];cu=0.
        for j,(key,u) in enumerate(zip(PATHS,currents)):
            i2=left[9] if j==4 else right[9] if j==5 else u*u
            r=rt[key];loss=i2*r;cu+=loss
            self.temp[key]=thermal(self.temp[key],self.tBoard,loss,p['thermal_trace_k_per_w'],p['thermal_trace_j_per_k'])
            heat.extend((u,1000*u*r,loss,self.temp[key],r*1000))
        losses=[left[4],right[4],buck_p,ldo_p]
        for j,pw in enumerate(losses):
            theta,capacity=(g['thermal_k_per_w'],g['thermal_j_per_k']) if j<2 else (l['reg_thermal_k_per_w'],l['reg_thermal_j_per_k'])
            self.chips[j]=thermal(self.chips[j],self.tBoard,pw,theta,capacity)
        self.tBoard=thermal(self.tBoard,amb,cu+sum(losses)+ib*ib*self.r_s,p['thermal_board_k_per_w'],p['thermal_board_j_per_k'])
        cell_heat=[ib*ib*self.r0[j]+(self.polar[j]**2/self.pr[j] if self.pr[j]>0 else 0.) for j in (0,1)]
        row=[v.now,*e,*cell,self.soc[0]*100,self.soc[1]*100,*self.cellT,ib,pack,connector,vb,ic,self.cap,heat[1],heat[6],
             self.r_s*ib*1000,self.r_ext*ib*ib,m1,m2,left[1],right[1],left[3],right[3],left[4],right[4],*self.chips[:2],
             if0,vf,down,buck_i,vi,buck_p,self.chips[2],i5,rail5,servo_i,servov,ldo_i,ldo_p,self.chips[3],i33,rail33,
             cam_i,camera_v,mcu_i,imu_i,enc_i,aux_i,cu,self.tBoard,error,kv,sum(cell_heat),left[7],right[7],*self.polar,
             supply,rbus,*cmd,self.servo_torque,left[8],right[8],int(overload)]
        if len(row)!=len(CORE):raise RuntimeError('PCB columns')
        self.latest=dict(zip(CORE,row))
        self.board_rows.append(row+heat)
        for j in (0,1):
            self.soc[j]-=ib*DT/(3.6*b['capacity_mah'][j])
            if not 0.<=self.soc[j]<=1.:raise RuntimeError('outside validated SOC interval')
            self.polar[j]=self.polar[j]*self.e_rc[j]+self.pr[j]*ib*(1.-self.e_rc[j])
            self.cellT[j]=thermal(self.cellT[j],amb,cell_heat[j],b['thermal_k_per_w'],b['thermal_j_per_k'])
    def record(self,t,raw):
        self.servo_torque=float(self.v.d.actuator_force[2])
        return super().record(t,raw)
    def board_stats(self):
        return analyze(np.asarray(self.board_rows),self.config)
    def save(self,folder):
        s=super().save(folder)
        a=np.asarray(self.board_rows,dtype='float64')
        np.savez_compressed(folder/'board_log.npz',columns=np.asarray(P_NAMES),data=a)
        np.savetxt(folder/'board_500hz.csv',a,delimiter=',',header=','.join(P_NAMES),comments='',fmt='%.10g',encoding='utf8')
        report=analyze(a,self.config)
        write_json(folder/'circuit.json',self.config);write_json(folder/'electrical.json',report)
        write_csv(folder/'paths.csv',list(report['paths'].values()))
        s['board']=report
        return s


def analyze(a,cfg):
    if len(set(P_NAMES))!=len(P_NAMES) or a.shape[1]!=len(P_NAMES) or not np.isfinite(a).all():
        raise ValueError('invalid PCB log')
    x=dict(zip(P_NAMES,a.T));t=x['t_s'];dt=DT
    def stats(k):
        q=x[k]
        return dict(min=float(q.min()),mean=float(q.mean()),rms=float(np.sqrt(np.mean(q*q))),max=float(q.max()),
                    max_at_s=float(t[np.argmax(q)]),min_at_s=float(t[np.argmin(q)]),end=float(q[-1]))
    v={k:stats(k) for k in CORE[1:]}
    paths={}
    for key in PATHS:
        u='trace_'+key+'_'
        spec=cfg['pcb']['paths'][key]
        amp=x[u+'A'];hot=x[u+'C']
        paths[key]=dict(path=key,**spec,resistance_20_mohm=1000*resistance(cfg['pcb'],spec),
           peak_abs_a=float(np.max(abs(amp))),rms_a=float(np.sqrt(np.mean(amp**2))),peak_abs_drop_mv=float(np.max(abs(x[u+'mV']))),
           loss_w=float(x[u+'W'].mean()),peak_c=float(hot.max()),rise_c=float(hot.max()-cfg['ambient_c']))
    cur=x['battery_A'];p=x['pack_V']*cur
    charge=float(cur.sum()*dt/3.6)
    limits=cfg['screen']
    monitors=dict(min_cell_v=np.minimum(x['cell1_V'],x['cell2_V'])<limits['min_cell_v'],
       max_cell_v=np.maximum(x['cell1_V'],x['cell2_V'])>limits['max_cell_v'],
       min_5_v=np.minimum(x['servo_V'],x['rail5_V'])<limits['min_5_v'],
       min_33_v=x['camera_V']<limits['min_33_v'],peak_pack_a=np.abs(cur)>limits['peak_pack_a'],
       max_bridge_c=np.maximum(x['left_junction_C'],x['right_junction_C'])>limits['max_bridge_c'],
       max_trace_rise_c=np.max([x['trace_'+key+'_C'] for key in PATHS],axis=0)-cfg['ambient_c']>limits['max_trace_rise_c'])
    alarms={k:dict(limit=limits[k],count=int(mask.sum()),duration_ms=int(mask.sum())*2,
        first_s=float(t[np.argmax(mask)]) if mask.any() else None) for k,mask in monitors.items()}
    # Source, star return, 5 V and 3.3 V KCL, separately evaluated from the stored channels.
    tests={
      'kcl_main_a':cur-x['left_bridge_A']-x['right_bridge_A']-x['fan_A']-x['buck_in_A']-x['cap_A'],
      'kcl_5_a':x['rail5_A']-x['servo_A']-x['ldo_in_A']-x['encoder_pair_A'],
      'kcl_33_a':x['rail33_A']-x['mcu_A']-x['imu_A']-x['camera_A']-x['other33_A'],
      'kvl_main_v':x['source_V']-x['source_ohm']*cur-x['bus_V'],
      'kvl_pack_v':x['cell1_V']+x['cell2_V']-x['pack_V']}
    validation={k:float(max(abs(z))) for k,z in tests.items()}
    if max(validation.values())>1.e-7:raise AssertionError(validation)
    return dict(sample_count=len(t),period_us=2000,elapsed_s=round(len(t)*dt,6),metrics=v,paths=paths,alarm=alarms,
         validation=validation,net_mah=charge,net_wh=float(p.sum()*dt/3600),peak_pack_w=float(p.max()),
         discharge_mah=float(cur.clip(min=0).sum()*dt/3.6),returned_mah=float(-cur.clip(max=0).sum()*dt/3.6),
         end_soc_pct=[float(100*(s-charge/k)) for s,k in zip(cfg['battery']['start_soc'],cfg['battery']['capacity_mah'])])

