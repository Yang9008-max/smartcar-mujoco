"""Repeatable checks. The judge is tested both with artificial paths and real MuJoCo runs.
Run this file before editing the bundled examples. Use --full for physical two-lap tests.
"""
from pathlib import Path
from dataclasses import replace
from math import pi, sin, cos, hypot, radians, atan2
from contextlib import redirect_stdout
import ctypes as C
import os, csv, json, sys, tempfile, io, argparse, time
import numpy as np
import cv2
import mujoco as mj
from track import Track,Config,config_for,LAYOUTS,SCENES,alternate,HERE
from judge import Judge
from engine import Vehicle,Sensor,RouteMonitor,Drive,guide,timing_steps,InstrumentErrors
from interface import Controller,Inputs,Vision,Output,pack
from simulate import parse,run,Trial,StopTest
from replay import compare
from measure import write_json
from make_prior import write_course
from dimensions import measure_chassis

checks=[]
def check(name,ok,details=None):
    if not ok:raise AssertionError(f'{name}: {details}')
    checks.append(dict(name=name,result='PASS',details=details))
    print('  ok',name,flush=True)

def layout_test(layout,course_seed=None):
    t=Track(config_for(layout) if course_seed is None else alternate(layout,course_seed));cfg=t.cfg
    if course_seed is not None:layout+=f' #{course_seed}'
    # Arc length here is the chord sum of the sampled path, hence 0.1 mm tolerance.
    k=np.abs(np.diff(t.yaw)/np.diff(t.s))
    r=1/k[t.s[1:]<=t.road_length].max()
    g=np.diff(t.profile,axis=0)
    angle=np.max(np.abs(np.arctan2(g[:,1],g[:,0])))*180/pi
    check(layout+' radii / slope / stripe',r>=.4999 and t.width>=.45 and t.stripe_x-.05>=.25
           and angle<=30.0001 and abs(angle-cfg.ramp_deg)<1e-5 and t.rings['eight_L'][2]==t.rings['eight_R'][2],
           dict(min_radius_m=round(float(r),5),degrees=round(float(angle),3)))
    # Check nonlocal PVC pairs. The crossing and the three tangent junctions
    # intentionally overlap; in those small neighborhoods the 60 cm test is inapplicable.
    a,b=t.tree.query_pairs(.60-1e-6,output_type='ndarray').T
    far=np.abs(t.s[a]-t.s[b])>1.
    for joint in (t.junction,t.single_touch,t.eight_touch):
        far&=~((np.linalg.norm(t.pvc[a]-joint,axis=1)<1.4)&(np.linalg.norm(t.pvc[b]-joint,axis=1)<1.4))
    check(layout+' separated lanes',not far.any(),dict(unexpected_close_pairs=int(far.sum())))
    ix=t.mark['cross_s'];iy=t.mark['cross_e']
    check(layout+' straight connections',abs(cos(t.yaw[ix]-t.yaw[iy]))<1e-6
          and all(t.tag(t.samples[tag]+d) in ('straight','exit_lane') for tag in ('cross_s','cross_e','single','after_single','eight','after_eight')
            for d in ([-.25] if tag in ('single','eight') else [.25] if tag.startswith('after') else [-.25,.25])))
    check(layout+' obstacles',all(.1-1e-6<=abs(y)-.0575 and abs(y)+.0575<=t.width/2+1e-6 for x,y in t.bricks)
          and all(b[0]-a[0]-.24>=.099999 for a,b in zip(t.bricks,t.bricks[1:]))
          and len(t.cones)==8 and all(abs(t.nearest((x,y))-t.width/2-.055-.05)<.001 for x,y,*_ in t.cones))
    if cfg.detour:
        direct=[t.touches((u*t.exit_x,u*t.exit_y)) for u in np.linspace(.1,.9,120)]
        traced=[t.touches(t.point(s),.093) for s in np.arange(t.road_length+.20,t.length-.20,.015)]
        check(layout+' blocks straight shortcut',any(direct) and not any(traced) and abs(t.garage[0])>3)
    if cfg.ring_exit:
        clean=t.road_length-t.samples['after_single']-np.sqrt(2*t.rings['single'][2]*t.width)
        check(layout+' near exit tangent after the eight',.25<=clean<.30 and
              t.mark['single']>t.mark['after_eight'],dict(clear_straight_m=round(clean,3)))
    if cfg.ring_entry:
        half=np.sqrt(2*t.rings['single'][2]*t.width)
        check(layout+' stripe before tangent and slope',t.stripe_x+.05<t.single_touch[0]-half and
              t.single_touch[0]+half+.25<t.ramp_start and
              t.mark['stripe']<t.mark['single']<t.mark['after_single']<t.mark['ramp'] and
              abs(t.samples['ramp']-t.entry_arc-t.ramp_start)<1e-6)
    return t

def mock_lap(t,skip=(),opposite=False,reverse=False,laps=1):
    path=Track(replace(t.cfg,left_first=not t.cfg.left_first) if opposite else t.cfg,skip)
    j=Judge(t,laps)
    for s in np.arange(t.garage[0],path.length*laps+t.stripe_x+.1,.029):
        j.tick(path.point(s),path.heading(s)+(pi if reverse else 0),s-t.garage[0])
    return j.result()

def judge_tests():
    t=Track()
    for name,skip,cost in [('single',('single',),30),('one lobe',('eight_L',),30),
        ('eight',('eight_L','eight_R'),60),('all rings',('single','eight_L','eight_R'),90)]:
        r=mock_lap(t,skip)
        check('miss '+name,r['status']=='FINISHED' and r['penalty_s']==cost and
              abs(r['training_score_s']-r['elapsed_s']-cost)<.00002,cost)
    r=mock_lap(t,opposite=True,reverse=True,laps=2)
    check('reverse driving + opposite loop order',r['status']=='FINISHED' and not r['penalty_s']
         and len(r['stripe_s'])==3 and abs(r['training_score_s']-2*t.length)<.003,r['stripe_s'])
    j=Judge(t);j.phase='ON_PVC'
    for i,q in enumerate([(-.55,0),(-.30,0),(-.12,0),(0,.1),(0,.39)]):
        j.tick(np.array(t.junction)+q,0,i*.1)
    check('turn at crossing fails',j.reasons==['CROSS_TURN'] and j.result()['training_score_s'] is None)
    j=Judge(t);j.phase='ON_PVC'
    x,y,cx,cy,r0=t.cones[0];a=atan2(y-cy,x-cx);radius=hypot(x-cx,y-cy)+.13
    for i,d in enumerate((-.1,.10)):j.tick((cx+radius*cos(a+d),cy+radius*sin(a+d)),a+pi/2,i*.2)
    check('outside pylon fails',j.reasons==['OUTSIDE_CONE_1'])
    d=Track(config_for('detour'));j=Judge(d);j.phase='TRANSFER'
    for i,u in enumerate(np.linspace(.9,.1,90)):
        j.tick((u*d.exit_x,u*d.exit_y),atan2(-d.exit_y,-d.exit_x),i*.05)
    check('unrelated PVC during transfer fails',j.reasons==['PVC_IN_GAP'])
    j=Judge(t);j.tick((-.35,t.exit_y),0,0);j.tick((-.13,t.exit_y),0,.1)
    check('wrong entry fails',j.reasons==['PVC_IN_GAP'])
    j=Judge(t,1)
    for i,x in enumerate((-.2,.02,.86,.65,.90)):j.tick((x,0),0,i)
    check('oscillation cannot finish a lap',len(j.stripes)==1 and j.result()['status']=='INCOMPLETE')
    j.stripe(10.)
    check('unverified shortcut has no score',j.result()['status']=='REVIEW' and j.result()['training_score_s'] is None)

def physics():
    with Vehicle() as v:
        d=v.d;m=v.m
        check('physical body and all three wheels',m.nu==3 and m.ncam==5 and
          v.supported_wheels()=={'left','right','front'} and abs(float(m.body_mass.sum())-.938)<1e-6
          and np.allclose(m.geom('brick_1').size*2,[.24,.115,.053]) and
          m.geom('front_tire').size[0]<.035 and m.geom('left_tire').size[0]<.035)
        q=measure_chassis(m)
        check('MJCF tire clearance, steering envelope and dynamics',q['ok'] and q['inside_clearance_mm']==141
          and q['wheelbase_mm']==164 and q['neutral_lwh_mm'][:2]==[228.,186.1]
          and abs(m.opt.timestep-.002)<1e-10 and abs(v.sensor()['accel_z']-9.81)<.03,q)
        # Equal center spacing, unequal widths. Only the inner tire gap decides Q95.
        import copy
        other=copy.copy(m)
        other.geom('left_tire').size[1]=.02
        other.geom('right_tire').size[1]=.022
        q=measure_chassis(other)
        check('exactly 120 mm inside the two tires is accepted',q['inside_clearance_mm']==120 and q['ok'])
        other.geom('left_tire').size[1]=.021
        q=measure_chassis(other)
        check('119 mm gap rejected despite 162 mm centers',q['inside_clearance_mm']==119
          and not q['checks']['inside_clearance_120'] and not q['ok'])
        other.geom('left_tire').size[1]=.01
        other.geom('front_tire').size[0]=.035
        q=measure_chassis(other)
        check('70 mm diameter rejected',not q['ok'] and not q['checks']['diameters_below_70'])
        other.geom('front_tire').size[0]=.029
        other.geom('cell').size[1]=.126
        q=measure_chassis(other)
        check('battery outside footprint rejected',q['neutral_lwh_mm'][1]==252 and not q['ok'])
        del other
        check('only vehicle sensors reach C',not any(x[0] in ('x','y','yaw','arc','phase','map','truth','center') for x in Inputs._fields_)
          and v.sensor()['beacon_valid']==0)
        v.reset(start='straight')
        rgb,gray=Sensor(v).capture()
        check('optical camera RGB / gray orientation',rgb.shape==(120,188,3) and gray.shape==(120,188) and
              gray[87,95]>gray[87,7]+70 and np.array_equal(gray,cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY)))
        g1=Sensor(v,noise=5.,seed=53,shadow=True,blur=1,k1=-.1).capture()[1]
        g2=Sensor(v,noise=5.,seed=53,shadow=True,blur=1,k1=-.1).capture()[1]
        check('repeatable image disturbances',np.array_equal(g1,g2) and not np.array_equal(g1,gray))
        # The fork yaws under a position servo. The wheel rolls on a distinct unpowered bearing.
        check('one yaw servo, two rear drives, no front drive',
              m.actuator_trnid[:,0].tolist()==[m.joint(j).id for j in ('left_spin','right_spin','steer')]
              and m.joint('front_spin').id not in m.actuator_trnid[:,0]
              and np.allclose(m.joint('steer').axis,[0,0,1])
              and np.allclose(m.actuator('steering_servo').forcerange,[-.35,.35]))
        for target in (.30,-.30):
            v.reset(start='straight');p=v.xy.copy()
            v.advance(Drive(0.,target),200)
            actual=float(v.sensor()['steer_rad'])
            shift_mm=1000*float(np.linalg.norm(v.xy-p))
            check('independent steering at zero drive %+.2f rad'%target,
                  abs(actual-target)<.002 and shift_mm<1. and np.allclose(v.d.ctrl,[0.,0.,target]),
                  dict(target_rad=target,actual_rad=actual,drift_mm=shift_mm,seconds=.4))
        v.reset(start='straight');v.advance(Drive(.6,.3),10)
        check('rear wheel speeds coordinated for a left turn',0<v.d.ctrl[0]<v.d.ctrl[1]
              and abs(v.d.ctrl[2]-.30)<1e-9,v.d.ctrl.tolist())
        from wheel_test import bench
        stats,records=bench(v)
        zero,moving,left,right=stats['runs']
        check('front tire clears deck, servo case, bridge and crown across steering range',
              min(stats['min_gap_mm'].values())>3.5,stats['min_gap_mm'])
        check('unpowered front roll through 800 physical steps, three contacts in every run',
              len(records)==800 and all(q['front_motor_Nm']==0 for q in records)
              and not any(r['lost_steps'] for r in stats['runs']))
        check('turning fork alone gives no sustained translation',
              zero['rear_displacement_mm']<.3 and zero['steer_deg']>16
              and abs(zero['front_mps'])<.002,zero)
        check('passive wheel spins at road speed under rear drive',
              moving['rear_displacement_mm']>200 and 194<moving['front_rpm']<199
              and abs(moving['front_mps']-moving['chassis_mps'])<.01,moving)
        check('inner wheel slower, signed yaw and fork angles follow both turns',
              left['left_mps']<left['right_mps'] and right['right_mps']<right['left_mps']
              and right['yaw_deg']<0<left['yaw_deg'] and right['steer_deg']<0<left['steer_deg'])
        v.reset();old=v.xy.copy()
        for _ in range(26):v.advance(Drive(.6,.19),10)
        check('actuation moves and turns the body',v.xy[0]>old[0]+.17 and v.yaw>.10 and v.speed>.3)
        v.reset(start='bricks',lateral=v.t.bricks[0][1])
        for _ in range(100):v.advance(Drive(.7,0),10)
        check('real 3D brick impact',any(x.startswith('brick_') for x in v.contacts),sorted(v.contacts))
        v.reset();v.advance(Drive(999.,999.),5)
        check('command limits',v.last.speed==2.2 and v.last.steer==.59)
    for n,h in ((270,.290),(360,.290),(500,.290),(270,.225)):
        cfg=replace(config_for('standard'),height=h)
        with Vehicle(config=cfg,gate_mm=n) as v:
            v.reset(s=-.55)
            bar=v.m.geom('gate_bar');post=v.m.geom('gate_post_1')
            aperture=np.array([bar.pos[2]-bar.size[2],2*(post.pos[1]-post.size[1])])
            for i in range(230):
                v.advance(Drive(.21,0),10)
                if v.contacts:break
            hit=(n==270 and h>.27)
            ok=v.contacts=={'gate_bar'} and v.xy[0]<0 if hit else (
                not v.contacts and v.xy[0]>.3 and v.missing_steps==0)
            check(f'portal {n} mm and camera {round(h*1000)} mm / aperture and clearance',
                  np.allclose(aperture,n*.001) and ok,
                  dict(x_m=float(v.xy[0]),contacts=sorted(v.contacts)))
    with Vehicle('edged') as v:
        check('optional gate',v.sensor()['beacon_valid']==1 and abs(v.sensor()['beacon_rad'])<.003)
    it=timing_steps(30)
    check('30 Hz clock phase',sum(next(it) for _ in range(300))==5000)
    for c in [Config(width=.44),Config(brick_gap=.08),Config(eight_radius=.48),Config(ramp_deg=31.)]:
        try:c.check()
        except ValueError:continue
        raise AssertionError('accepted invalid track')
    check('reject invalid track settings',True)
    for w in (.45,.465,.475,.49,.52):
        t=Track(replace(config_for('ring_exit'),width=w))
        assert t.road_length-t.samples['after_single']-np.sqrt(2*t.rings['single'][2]*w)>=.25
    check('wider tracks keep at least 25 cm clear straight after exit loop',True)
    for layout in SCENES:
        assert alternate(layout,22001)==alternate(layout,22001)!=alternate(layout,22002)
    for num in (-1,2**32,0.5):
        try:alternate('standard',num)
        except ValueError:continue
        raise AssertionError('invalid course seed accepted')
    check('course seed deterministic and checked',True)
    raw={'gyro_z':.3,'gyro_y':-.157,'left_mps':.4,'right_mps':.51}
    copy=raw.copy()
    with_bias=InstrumentErrors(2,.3,0.,1.02).apply(raw)
    check('instrument perturbations keep physical measurements separate',
          copy==raw==InstrumentErrors(2).apply(raw) and abs(with_bias['gyro_z']-.3-radians(.3))<1e-7
          and abs(with_bias['right_mps']-.5202)<1e-7 and with_bias['gyro_y']==raw['gyro_y'])
    def sample(seed):
        sensors=InstrumentErrors(seed,.3,.08,1.,.005)
        return [sensors.apply(raw) for _ in range(4)]
    check('inertial and encoder noise repeatable',sample(44)==sample(44)!=sample(45) and copy==raw)
    return rgb,gray

def controller_tests(tmp,rgb,gray):
    # A completely separate file and translation unit exercise the same API as student code.
    example=tmp/'entry.c';helper=tmp/'helper.c'
    example.write_text('''#include "smartcar.h"
extern float request(void);
void sc_reset(void){}
void sc_vision(const uint8_t g[SC_H][SC_W],const uint8_t c[SC_H][SC_W][3],const SCInput* in,SCVision* v){
    v->valid=1; v->look_y=88; v->confidence=1.f;
    v->error_px=(float)(g[2][3]+c[5][6][2]+in->frame_id);
}
void sc_control(const SCInput* in,const SCVision* v,SCDrive* d){
    (void)v;(void)in;d->steer_rad=-.1f;d->speed_mps=request();
}
''',encoding='ascii')
    helper.write_text('float request(void){return .43f;}\n',encoding='ascii')
    c=Controller(example,[helper]);inp=pack(11,0.,0.,.033,{})
    v,d,_=c.step(gray,rgb,inp)
    check('external C + --extra + raw pixel ordering',v.error_px==int(gray[2,3])+int(rgb[5,6,2])+11 and
         v.left[88]==-1 and v.look_y==88 and abs(d.speed-.43)<1e-6 and d.steer<0)
    lib=Controller(lib=c.file)
    check('prebuilt library ABI',lib.step(gray,rgb,inp)[0].error_px==v.error_px)
    for src in ('user.c','edges.c','pilot.c','experiments/mono.c'):
        ctrl=Controller(src)
        for shade in (0,255):
            blank=np.full_like(gray,shade);color=np.full_like(rgb,shade);ctrl.reset()
            for i in range(11):
                v,d,_=ctrl.step(blank,color,pack(i,i/30,i/30,1/30,{}))
            check(src+' uniform '+str(shade),not v.valid and d.stop)
        ctrl.reset()
        for i in range(9):
            v,d,_=ctrl.step(gray,rgb,pack(8,0,i/30,1/30,{}))
        check(src+' stale image stops',not v.valid and d.stop)
        ctrl.reset()
        for i in range(9):v,d,_=ctrl.step(gray,rgb,pack(3,i/30,i/30,1/30,{}))
        check(src+' duplicate id stops',d.stop)
        ctrl.reset();seq=[]
        for i,fid in enumerate([0xfffffffe,0xffffffff,0,1]):
            v,d,_=ctrl.step(gray,rgb,pack(fid,i/30,i/30,1/30,{}));seq.append(v.valid and not d.stop)
        check(src+' uint32 wrap',all(seq))
    def mono_signature(color):
        ctrl=Controller('experiments/mono.c')
        out=[]
        for i in range(5):
            v,d,_=ctrl.step(gray,color,pack(i,i/30,i/30,1/30,{}))
            out.append((bytes(v),d))
        return out
    check('mono does not read RGB',mono_signature(rgb)==mono_signature(np.zeros_like(rgb))==
          mono_signature(np.full_like(rgb,255)))
    c=Controller('pilot.c')
    for i in range(15):v,d,_=c.step(gray,rgb,pack(i,i/30,i/30,1/30,dict(left_mps=.75,right_mps=.75)))
    v,d,_=c.step(np.zeros_like(gray),np.zeros_like(rgb),pack(15,.5,.5,1/30,{}))
    check('pilot stops on camera blackout after starting',d.stop and not v.valid)
    for src in ['experiments/calibrated.c','experiments/relock.c']:
        c=Controller(src)
        for i in range(101):
            v,d,_=c.step(gray,rgb,pack(i,i/30,i/30,1/30,dict(right_mps=.08)))
            assert d.speed==0.
        check(src+' moving at startup prevents calibration and latches stop',d.stop and v.flags&(1<<14))
        c.reset()
        for i in range(34):
            v,d,_=c.step(gray,rgb,pack(i,i/30,i/30,1/30,dict(gyro_z=radians(.3))))
            if i<28:assert d.speed==0. and v.flags&(1<<21)
        check(src+' steady at startup enables driving',not d.stop and d.speed>.05)

def integration(tmp):
    st=StopTest(10.)
    sequence=[st.update(t,s,d) for t,s,d in [
        (10.,0.,Drive(.55)),(10.21,0.,Drive(.55)),
        (10.25,0.,Drive(stop=True)),(10.37,0.,Drive(stop=True)),
        (10.38,.06,Drive(stop=True)),(10.44,0.,Drive(stop=True)),
        (10.53,0.,Drive(stop=True)),(10.64,0.,Drive(stop=True))]]
    check('continuous commanded standstill after crossing',sequence==['']*7+['FINISHED'] and st.stopped)
    timed=StopTest(0.)
    check('a moving wheel does not count as parked',
          timed.update(1.9,.2,Drive(stop=True))=='' and
          timed.update(2.,.2,Drive(stop=True))=='STOP_TIMEOUT' and not timed.stopped)
    for offset in (.04,-.04):
        path=tmp/('left' if offset>0 else 'right')
        args=parse(['--mode','user','--start','straight','--offset',str(offset),'--duration','3','--save-every','1','--out',str(path)])
        with redirect_stdout(io.StringIO()):res=run(args)
        with (path/'telemetry.csv').open(encoding='utf-8-sig') as fh:rows=list(csv.DictReader(fh))
        check('closed-loop straight '+str(offset),
          float(rows[0]['error_px'])*offset>0 and float(rows[0]['request_rad'])*offset<0 and
          abs(res['route']['final_lateral_mm'])<5 and not res['contacts'] and
          res['vision']['comparable']>75 and res['vision']['abs_px_p95']<2.0,
          dict(final_mm=res['route']['final_lateral_mm'],p95_px=res['vision']['abs_px_p95']))
        with redirect_stdout(io.StringIO()):rr=compare(path/'replay.npz','user.c',path/'again')
        fields=[k for k in rr[0] if k!='controller_us']
        def cell(x):return '' if x is None else str(x)
        check('replay equals live '+str(offset),len(rows)==len(rr) and
              all(a[k]==cell(b[k]) for a,b in zip(rows,rr) for k in fields),len(rows))
    with Trial(parse(['--mode','user','--latency','4','--drop-every','3','--out',str(tmp/'lag')])) as sim:
        for k in range(17):sim.tick();sim.advance()
        r=sim.records
        check('frame loss/latency injection',all(q['command_stop'] for q in r[:4]) and
            r[7]['frame_id']==r[6]['frame_id'] and r[-1]['request_stop'] and r[-1]['age_ms']>125)
    with Trial(parse(['--mode','user','--blackout-at','.1','--blackout-for','.1','--out',str(tmp/'black')])) as sim:
        data=[]
        for k in range(10):
            r=sim.tick()
            data.append((r['frame_id'],not (sim.photo.gray.any() or sim.photo.rgb.any())))
            sim.advance()
        check('camera blackout preserves fresh ID and exposure times',data==[(k,3<=k<6) for k in range(10)],data)
    from view_frames import Comparison
    with Comparison(path/'replay.npz','user.c','user.c') as comp:
        before=comp.draw(12);comp.draw(80,0,True,False);after=comp.draw(12)
        check('frame viewer seeks without changing C state',not comp.diff and comp.n==91 and
           np.array_equal(before,after) and before.shape==(834,1248,3))
    from recording import Recorder,chunks
    test=tmp/'multi.npz'
    writer=Recorder(test,1)
    labels=np.full(120,np.nan,dtype=np.float32)
    rgb=np.zeros((120,188,3),np.uint8);gray=rgb[:,:,0].copy()
    for i in range(260):
        writer.append(rgb,gray,labels,pack(i,i/30,i/30,1/30,{}),'entry')
    writer.close()
    check('lossless chunk boundary',[len(g) for a,g,*_ in chunks(test)]==[256,4])
    with Comparison(test,'user.c','edges.c') as comp:
        check('frame viewer chunk boundary',all(Inputs.from_buffer_copy(comp.camera.read(i)[3]).frame_id==i
              for i in (259,254,256,255,0)))
    write_course(Track(),tmp/'map.h')
    check('survey source reproducible',(tmp/'map.h').read_text()==(HERE/'controller/standard_map.h').read_text())

def camera_log_tests(tmp):
    from import_log import convert,frames
    from export_log import export
    from recording import import_info
    from replay import clips
    from view_frames import Comparison
    root=HERE/'examples/gray8'
    cam=root/'gray8.bin'
    out=tmp/'灰度导入'
    data=out/'replay.npz'
    info=convert(cam,data,sensor_csv=root/'sensors.csv',label_csv=root/'labels.csv')
    original=clips(HERE/'reports/user_straight/replay.npz')
    dec=list(clips(data))
    for rgb,g,ref,inp,area_name in dec:
        _,g0,y0,row0,_=next(original)
        assert np.array_equal(g,g0) and np.array_equal(np.repeat(g[:,:,None],3,axis=2),rgb)
        assert bytes(inp)==bytes(row0) and ref[87]==y0[87] and sum(np.isfinite(ref))==1
        assert area_name=='external'
    original.close()
    check('24 gray frames with reference row and bit-exact sensor structs',
          len(dec)==24 and info==import_info(data) and info['labels']==24 and info['gray_samples']==24)
    with redirect_stdout(io.StringIO()):recs=compare(data,'user.c',out,pick=(0,23))
    check('external camera C predictions and labels',recs[0]['error_px']==9.98 and
          recs[0]['target_px']==9.6463 and all(q['residual_px'] is not None for q in recs))
    bare=tmp/'bare.npz'
    convert(cam,bare,hz=50.)
    from mark_lines import Marks
    markfile=tmp/'manual.csv'
    with Marks(data) as marks:
        for col in (45,163):
            marks.mouse(cv2.EVENT_LBUTTONDOWN,20+4*col+1,598)
        check('blind two-edge annotation, midpoint 104',marks.targets()=={0:{87:104.0}})
        marks.next_blank()
        marks.mouse(cv2.EVENT_RBUTTONDOWN,20+4*101+1,598)
        marks.erase();marks.restore()
        check('annotator seek, center click, erase, undo, draw',
              marks.targets()[1][87]==101 and marks.draw().shape==(681,1092,3))
        marks.restore();marks.save(markfile)
    with Marks(data) as marks:
        marks.load(markfile)
        with redirect_stdout(io.StringIO()):
            pred=compare(data,'user.c',tmp/'marked',targets=marks.targets())
        check('only explicitly marked frames and rows receive residuals',
              pred[0]['residual_px']==-.02 and len(pred)==24
              and all(r['residual_px'] is None for r in pred[1:]))
    with Marks(bare) as marks:
        try:marks.load(markfile)
        except ValueError as exc:
            check('prevent resuming annotations from a different recording','原图或传感器不同' in str(exc))
        else:raise AssertionError('accepted mismatched camera labels')
    with Comparison(bare,'user.c','edges.c') as comp:
        check('no labels never simulate a reference',comp.worst==[None,None] and
              not np.any(np.isfinite(comp.camera.read(5)[2])) and comp.draw(4).shape==(834,1248,3)
              and comp.preds[0][3].rec['now_us']==60000)
    raw=tmp/'color'
    source=HERE/'reports/user_straight/replay.npz'
    export(source,raw,rgb=True,limit=15)
    second=tmp/'color.npz'
    convert(raw/'rgb24.bin',second,sensor_csv=raw/'sensors.csv',fmt='rgb24')
    orig=clips(source);redo=list(clips(second))
    check('interleaved RGB and all C sensor bytes round trip',len(redo)==15 and
          all(np.array_equal(a,x) and np.array_equal(b,y) and bytes(j)==bytes(k)
              for (a,b,_,j,_),(x,y,_,k,_) in zip(redo,orig)))
    orig.close()
    bgr=tmp/'rows.raw'
    with bgr.open('wb') as f:
        for rgb,*_ in redo:
            f.write(b'FRAME')
            f.write(np.pad(rgb[:,:,::-1].reshape(120,-1),((0,0),(0,4))).tobytes())
    check('BGR, per-frame header and padded rows',all(np.array_equal(x[0],y[0])
          for x,y in zip(frames(bgr,'bgr24',568,5),redo,strict=True)))
    folder=tmp/'图像序列';folder.mkdir()
    for n,g in zip((1,2,10),[row[1] for row in dec]):
        (folder/(str(n)+'.png')).write_bytes(cv2.imencode('.png',g)[1].tobytes())
    check('folder uses natural numeric order',all(np.array_equal(x[1],y[1])
          for x,y in zip(frames(folder),dec[:3],strict=True)))
    wrap=tmp/'wrap.csv'
    header='frame_id,capture_us,now_us,left_mps,right_mps,gyro_z\n'
    series=header+'4294967295,4294937296,4294947296,.4,.5,.03\n4294967295,4294937296,10000,.4,.5,.03\n0,35500,40000,.4,.5,.03\n'
    wrap.write_text(series)
    pair=tmp/'two.raw';pair.write_bytes(cam.read_bytes()[:2*188*120])
    watch=tmp/'timed'/'replay.npz'
    meta=convert(pair,watch,sensor_csv=wrap,fresh_only=True)
    with redirect_stdout(io.StringIO()):rr=compare(watch,'user.c',watch.parent,pick=(0,1,2))
    check('logged repeats, sensor and frame counter wrap',
        [r['age_ms'] for r in rr]==[10.,40.,4.5] and meta['duplicates']==1 and meta['images_read']==2 and
        [r['frame_id'] for r in rr]==[0xffffffff,0xffffffff,0] and
        '4295007296' in (watch.parent/'index.html').read_text('utf8'))
    broken=tmp/'broken.raw';broken.write_bytes(b'bad')
    malformed=tmp/'bad.csv'
    badmarks=tmp/'badlabels.csv';badmarks.write_text('sample,row,center_px\n12,87,91.5\n')
    for i,(path,options) in enumerate([(broken,{}),(pair,dict(sensor_csv=wrap)),
                (pair,dict(label_csv=badmarks)),(cam,dict(sensor_csv=wrap,fresh_only=True)),
                (pair,dict(sensor_csv=malformed))]):
        malformed.write_text(header+'0,2,1,0,0,0\n1,3,4,0,0,0\n')
        dst=tmp/('rejected'+str(i)+'.npz')
        try:convert(path,dst,**options)
        except ValueError:pass
        else:raise AssertionError('invalid log accepted')
        assert not dst.exists() and not list(tmp.glob(dst.name+'.*.part'))
    check('reject incomplete or mismatched capture without partial recordings',True)
    for text in [header+'0,0,0,NaN,.1,0\n',header+'0,0,0,.1,.1,0\n0,5000,10000,.1,.1,0\n',
                 header+'1,1,2,.1,.1,0\n2,2,2,.1,.1,0\n',header+'1,1,2,.1,.1,0\n1,1,3,.1,.1,0\n']:
        malformed.write_text(text)
        try:convert(pair,tmp/'badtime.npz',sensor_csv=malformed)
        except ValueError:continue
        raise AssertionError('inconsistent timestamp or duplicate accepted')
    check('invalid sensor values, frozen control time and corrupt duplicate frame rejected',True)
    from calibrate_width import estimate
    bmp=HERE/'examples/optional/SEEKFREE_CAM_IMG.bmp'
    if bmp.is_file():
        with redirect_stdout(io.StringIO()):
            experiment=tmp/'宽度'
            s=estimate(bmp,experiment,replay=True)
        check('C width self-calibration on the alumni BMP',
              s['candidate'] and s['far_px']==92 and s['near_px']==188 and s['extrapolate']
              and s['center_median']==92.5,s)
        def first_row(name):
            with (experiment/name/'predictions.csv').open(encoding='utf-8-sig') as f:return next(csv.DictReader(f))
        a=first_row('before');b=first_row('after')
        check('width-only reprocessing leaves threshold and real-frame labels untouched',
              a['valid']=='0' and b['valid']=='1' and a['threshold']==b['threshold']=='76'
              and b['left']=='10' and b['right']=='175' and b['error_px']=='-1.76'
              and not a['target_px'] and not b['target_px'])
    else:print('  SKIP two optional third-party BMP checks')
    rejected=tmp/'不适合标定'
    with redirect_stdout(io.StringIO()):
        no=estimate(HERE/'reports/shadow_30/frames/08_cross.png',rejected)
    check('junction rejected for width calibration',not no['candidate'] and
              not (rejected/'profile.c').exists())

def full_physics(tmp):
    for name in SCENES:
        with Vehicle(name) as v:
            p=RouteMonitor(v.t,v.initial_s);j=Judge(v.t)
            steps=timing_steps(30)
            for frame in range(9000):
                p.update(v);j.sample(v)
                if j.phase in ('FAIL','FINISHED'):break
                v.advance(guide(v,p),next(steps))
            result=j.result()
            check(name+' 2 physical laps / guide',result['status']=='FINISHED' and result['completed_laps']==2
                  and not result['contacts'] and not result['penalty_s'] and result['exit_count']==2
                  and result['entry_count']==3 and sum(e['event']=='RING' for e in j.events)==6,
                  dict(stripe_s=result['stripe_s'],contacts=result['contacts']))
    for hz in (30,50):
        with redirect_stdout(io.StringIO()):
            result=run(parse(['--mode','map','--hz',str(hz),'--out',str(tmp/str(hz))]))
        check('map_demo.c physical race '+str(hz)+' Hz',result['status']=='FINISHED' and
              result['completed_laps']==2 and not result['contacts'] and result['penalty_s']==0 and
              result['route']['p95_abs_lateral_mm']<25 and result['route']['final_speed_mps']<.02,
              dict(score=result['training_score_s'],route=result['route']))
    scenarios=[(name,'pilot.c',30,[]) for name in LAYOUTS]+[
        ('standard','pilot.c',50,[]),
        ('standard','experiments/mono.c',30,[]),
        ('standard','experiments/tilted.c',30,['--height','.32','--pitch','33']),
        ('standard','pilot.c',30,['--latency','2','--drop-every','9','--noise','4','--blur','.3']),
        ('standard','pilot.c',30,['--noise','5','--gain','.85','--blur','.6','--shadow-band'])]
    for i,(layout,src,hz,opts) in enumerate(scenarios):
        with redirect_stdout(io.StringIO()):
            result=run(parse(['--mode','user','--source',src,'--layout',layout,'--start','garage',
                        '--hz',str(hz),'--out',str(tmp/('pilot_'+str(i))),*opts]))
        trace=result['route']
        check('local C / '+layout+' / '+src+' / '+str(hz)+' Hz '+' '.join(opts),
              result['status']=='FINISHED' and result['completed_laps']==2 and
              len(result['stripe_s'])==3 and result['entry_count']==3 and result['exit_count']==2 and
              sum(e['event']=='RING' for e in result['events'])==6 and
              sum(e['event']=='CROSS_STRAIGHT' for e in result['events'])==4 and
              sum(e['event']=='CONE_INSIDE' for e in result['events'])==16 and
              result['penalty_s']==0 and not result['contacts'] and not result['off_pvc_samples'] and
              not trace['wheel_support']['missing_steps'] and not trace['wheels_off_samples'] and
              trace['p95_abs_lateral_mm']<85 and trace['max_abs_lateral_mm']<120 and
              trace['final_speed_mps']<.02,dict(score=result['training_score_s'],route=trace))
    with redirect_stdout(io.StringIO()):
        bad=run(parse(['--mode','user','--source','pilot.c','--start','garage','--height','.32',
                  '--pitch','33','--out',str(tmp/'old_cal')]))
    check('unmodified calibration is a negative control',bad['status']!='FINISHED' and
          bad['training_score_s'] is None and not any(e['event']=='RING' for e in bad['events']),
          dict(status=bad['status'],end=bad['end']))
    for layout in (*LAYOUTS,'negative','delay','50'):
        scene=layout if layout in LAYOUTS else 'standard'
        src='pilot.c' if layout=='negative' else 'experiments/finish.c'
        opts=(['--latency','2','--drop-every','9','--noise','4','--blur','.3'] if layout=='delay'
            else ['--hz','50'] if layout=='50' else [])
        with redirect_stdout(io.StringIO()):
            r=run(parse(['--mode','user','--source',src,'--layout',scene,'--start','garage',
                '--driver-stop','--out',str(tmp/('stop_'+layout)),*opts]))
        d=r['driver_stop']
        raced=(r['status']=='FINISHED' and r['completed_laps']==2 and d['crossed'] and
               not r['contacts'] and not r['penalty_s'] and not r['route']['wheel_support']['missing_steps'])
        if layout=='negative':
            check('timing and driver stop are independent',raced and not d['stopped'] and
                 r['end']=='STOP_TIMEOUT' and d['speed_mps']>.10 and d['offset_mm']>400,d)
            continue
        check('camera counts 3 lines and C brakes / '+layout,raced and d['stopped'] and
             r['end']=='FINISHED' and 0<d['offset_mm']<50 and d['speed_mps']<.015 and
             .18<=d['after_s']<=1. and [v['count'] for v in d['confirmed']]==[1,2,3] and
             all(.1<b-a['time']<2 for a,b in zip(d['confirmed'],r['stripe_s'])),d)

def driver_tests(tmp):
    def drive(case,src='entry',layout='standard',extra=()):
        path=tmp/('drive_'+case)
        with redirect_stdout(io.StringIO()):
            r=run(parse(['--mode','user','--start','garage','--layout',layout,
                '--source','experiments/'+src+'.c','--driver-stop','--out',str(path),*extra]))
        return r,path
    def clean(name,r):
        d=r['driver_stop'];e=[q['event'] for q in r['events']]
        check(name,r['status']==r['end']=='FINISHED' and r['completed_laps']==2
              and e.count('RING')==6 and e.count('CROSS_STRAIGHT')==4 and e.count('CONE_INSIDE')==16
              and r['entry_count']==3 and r['exit_count']==2 and len(r['stripe_s'])==3
              and r['training_score_s'] is not None and not r['penalty_s'] and not r['contacts']
              and not r['route']['wheel_support']['missing_steps'] and d['stopped']
              and 0<d['offset_mm']<=50 and d['speed_mps']<.015
              and [q['count'] for q in d['confirmed']]==[1,2,3],
              dict(status=r['status'],score=r['training_score_s'],stop=d,
                   wheels=r['route']['wheel_support'],penalty=r['penalty_s']))
    for seed in (None,22001):
        for layout in SCENES:
            options=[] if seed is None else ['--course-seed',str(seed)]
            name=layout+('_'+str(seed) if seed is not None else '')
            r,path=drive(name,layout=layout,extra=options)
            clean('entry.c two laps, all elements and autonomous stop / '+name,r)
    r,path=drive('negative','finish','ring_entry')
    check('finishing and braking does not prove an entrance loop was taken',
          r['status']=='FINISHED' and r['driver_stop']['stopped'] and r['penalty_s']==60
          and [q['detail'] for q in r['events'] if q['event']=='MISS_RING']==['single','single']
          and sum(e['event']=='RING' for e in r['events'])==4,r['training_score_s'])
    bias=['--gyro-bias-dps','.3']
    mixed=bias+'--gyro-noise-dps .08 --wheel-noise .005 --latency 1 --noise 2 --blur .3 --drop-every 14'.split()
    r,path=drive('bias',extra=bias)
    check('gyro bias alone can prevent the first return',r['completed_laps']==0 and
          r['end']=='NO_PROGRESS' and r['training_score_s'] is None,r['stripe_s'])
    r,path=drive('calibrated','calibrated',extra=bias)
    clean('stationary offset calibration / bias',r)
    r,path=drive('mixed','calibrated',extra=mixed)
    check('after calibration drift can still prevent a second return',
          r['completed_laps']==1 and r['end']=='NO_PROGRESS' and
          r['training_score_s'] is None and r['exit_count']==1,r['stripe_s'])
    def decisions(path):
        with (path/'telemetry.csv').open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
        return [(int(q['frame_id']),float(q['return_dy_m']),int(float(q['pilot_mode'])))
            for i,q in enumerate(rows) if q['end_hits']=='4.0' and rows[i-1]['end_hits']!='4.0']
    rejected=decisions(path)
    check('mixed noise: consecutive camera detections but excessive return drift',
          len(rejected)==2 and rejected[-1][1]>.16 and rejected[-1][2]==9,rejected)
    r,path=drive('relock','relock',extra=mixed)
    clean('fit entrance midline / mixed noise',r)
    corrected=decisions(path)
    check('visual pose update reduced drift with the same return threshold',
          len(corrected)==2 and corrected[0]==rejected[0] and corrected[1][2]==5 and
          abs(corrected[1][1])<.16,corrected)
    with (path/'telemetry.csv').open(encoding='utf-8-sig') as f:
        anchors=[int(q['frame_id']) for q in csv.DictReader(f) if int(q['flags'])&(1<<23)]
    check('each successful short return has one visual update',len(anchors)==2,anchors)
    distances=[]
    for src,start in [('entry',4),('calibrated',5)]:
        r,path=drive('blackout_'+src,src,extra=['--blackout-at',str(start),'--blackout-for','.3'])
        with (path/'telemetry.csv').open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
        brake=rows[start*30:]
        travel=1000*(float(brake[-1]['x_m'])-float(brake[0]['x_m']))
        loss=r['route']['wheel_support']['total_missing_ms']
        distances.append(travel)
        check(src+' blackout locks out restart',
              r['end']=='NO_PROGRESS' and r['training_score_s'] is None and
              all(int(q['request_stop']) for q in brake[15:]) and
              (loss==0 if src=='calibrated' else loss>0),dict(mm=round(travel,2),loss_ms=loss))
    check('deceleration for support trades away stopping distance',0<distances[0]<distances[1]<170)
    r,path=drive('grade_negative',extra=['--ramp-deg','30','--save-every','1','--pick','158'])
    check('entry.c loses the straight road on a 30 degree crest',
          r['end']=='NO_PROGRESS' and r['completed_laps']==0 and r['training_score_s'] is None)
    fixed=tmp/'grade_replay'
    with redirect_stdout(io.StringIO()):
        compare(path/'replay.npz','experiments/grade.c',fixed,pick=(158,))
    with (path/'telemetry.csv').open(encoding='utf-8-sig') as f:first=list(csv.DictReader(f))
    with (fixed/'predictions.csv').open(encoding='utf-8-sig') as f:second=list(csv.DictReader(f))
    a=first[158];b=second[158]
    check('grade A/B uses identical raw RGB and all frame times',
          (path/'frames/f00158.png').read_bytes()==(fixed/'frames/f00158.png').read_bytes()
          and len(first)==len(second) and all(x['now_us']==y['now_us'] for x,y in zip(first,second)))
    check('same 30 degree frame, near edges replace a large far error',a['look']=='87' and b['look']=='107'
          and abs(float(a['residual_px']))>10 and abs(float(b['residual_px']))<.4
          and abs(float(b['far_error_px'])-float(a['error_px']))<.001,
          dict(old_px=float(a['error_px']),near_px=float(b['error_px'])))
    for degrees in ('25','30'):
        r,path=drive('near'+degrees,'grade',extra=['--ramp-deg',degrees])
        clean('near-edge driver and continuous three-wheel support / '+degrees+' deg',r)
        with (path/'telemetry.csv').open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
        lateral=max(abs(float(q['lateral_mm'])) for q in rows if q['area']=='ramp')
        check('slope pitch estimate, near rows and lateral error / '+degrees+' deg',
              lateral<5 and sum(q['look']=='107' and q['slope_mode']=='2.0' for q in rows)>25
              and max(float(q['nose_deg']) for q in rows)>float(degrees)-2,dict(peak_mm=lateral))
    r,path=drive('detour_negative','relock','detour',mixed)
    check('long return with drift can miss the entrance after passing once',
          r['status']=='FAIL' and r['completed_laps']==1 and 'PVC_IN_GAP' in r['failures']
          and 'gate_base_1' in r['contacts'] and 'gate_base_1' in r['route']['contact_s'],r['route']['contact_s'])
    r,path=drive('detour_home','home','detour',mixed)
    clean('long return, early visual alignment twice under mixed disturbances',r)
    with (path/'telemetry.csv').open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
    on=[float(u['x_m']) for k,u in enumerate(rows) if float(u['home_active']) and not float(rows[k-1]['home_active'])]
    off=[float(u['y_m']) for k,u in enumerate(rows) if not float(u['home_active']) and float(rows[k-1]['home_active'])]
    check('entrance fit starts at a distance and releases close to the axis',
          len(on)==len(off)==2 and max(on)<-1 and max(map(abs,off))<.015,dict(start_x=on,end_y=off))
    r,path=drive('both_peak','terrain','detour',mixed+['--ramp-deg','30'])
    clean('integrated C / long return, 30 degree slope, mixed disturbances',r)
    r,path=drive('both_var','terrain','ring_entry',mixed+['--course-seed','22002','--seed','6505'])
    clean('integrated C / entrance ring and independent noise seed',r)
    for n in (270,360,500):
        extra=['--gate-mm',str(n)]
        if n==270:extra+=['--height','.225','--pitch','26','--fovy','68']
        r,path=drive(f'portal{n}','door_low' if n==270 else 'door',extra=extra)
        clean(f'camera C / {n} mm portal with raised sill, two laps and autonomous stop',r)

def main():
    ap=argparse.ArgumentParser(description='QJTY physics, judge and C integration checks')
    ap.add_argument('--full',action='store_true',help='also drive two laps per layout with the guide and pilot, and test 30/50 Hz')
    ap.add_argument('--report',type=Path,help='optional path to save JSON checks')
    a=ap.parse_args()
    t0=time.perf_counter()
    with tempfile.TemporaryDirectory(prefix='qjty_test_') as folder:
        tmp=Path(folder)
        for seed in (None,22001,22002):
            for layout in SCENES:
                t=layout_test(layout,seed);j=mock_lap(t)
                check(layout+(' #'+str(seed) if seed is not None else '')+' judge accepts path',
                      j['status']=='FINISHED' and not j['penalty_s'])
        judge_tests()
        rgb,gray=physics()
        controller_tests(tmp,rgb,gray)
        integration(tmp)
        camera_log_tests(tmp)
        if a.full:
            full_physics(tmp)
            driver_tests(tmp)
    out=dict(mujoco=mj.__version__,python=sys.version.split()[0],full=a.full,passed=len(checks),checks=checks)
    if a.report:
        a.report.parent.mkdir(exist_ok=True,parents=True)
        write_json(a.report,out)
    print('PASS',len(checks),'checks in %.2f s'%(time.perf_counter()-t0))
if __name__=='__main__':main()

