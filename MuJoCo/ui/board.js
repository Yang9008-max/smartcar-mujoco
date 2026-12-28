'use strict';
const $=s=>document.getElementById(s),fmt=(x,n=3)=>Number.isFinite(x)?x.toFixed(n):'—';
const S=M.summary,C=M.config,A=S.metrics,N=S.sample_count,dt=S.period_us/1e6,clamp=(v,lo,hi)=>Math.min(hi,Math.max(lo,v));
const col=['#08765e','#cf6325','#445baa','#913b7d','#547d23'];
function unpack(a){let b=atob(a),u=new Uint8Array(b.length);for(let i=0;i<b.length;i++)u[i]=b.charCodeAt(i);return new Float32Array(u.buffer)}
const data=Object.fromEntries(Object.entries(RAW).map(([k,v])=>[k,unpack(v)]));
const sec=s=>fmt(s)+' s',idx=t=>clamp(Math.round(t/dt),0,N-1),at=t=>'<button data-time="'+t+'">'+sec(t)+'</button>';
let i=0;const v=k=>data[k][i],f=(k,n=3)=>fmt(v(k),n);
const config=C.battery,br=C.bridge,pcb=C.pcb;
$('subtitle').textContent=M.backend+'　·　'+C.label+'　·　'+fmt(S.elapsed_s)+' s 含发车与停车　·　'+N.toLocaleString()+' 个电气样本';
if(M.mass_test)$('subtitle').textContent+='　·　配重假设　下移 '+M.mass_test.shift_g+' g，重心降低 '+M.mass_test.lower_mm.toFixed(2)+' mm';
function stat(title,value,unit,note){return '<div class="stat"><span>'+title+'</span><b>'+value+' <em>'+unit+'</em></b><span>'+note+'</span></div>'}
$('stats').innerHTML=stat('电池电流峰值 · 2 ms',fmt(A.battery_A.max),'A','均值 '+fmt(A.battery_A.mean)+' · RMS '+fmt(A.battery_A.rms)+' A')+
 stat('母线最低',fmt(A.bus_V.min),'V','电池端最低 '+fmt(A.pack_V.min)+' V')+
 stat('摄像头端最低',fmt(A.camera_V.min),'V','5 V 支路最低 '+fmt(A.rail5_V.min)+' V')+
 stat('电池净消耗',fmt(S.net_mah,2),'mAh',fmt(S.net_wh,4)+' Wh · 峰值 '+fmt(S.peak_pack_w,1)+' W');
$('parts').textContent=config.capacity_mah.join(' / ')+' mAh　·　内阻 '+config.r0_mohm.join(' / ')+' mΩ　·　'+pcb.copper_um+' μm 铜　·　'+pcb.bulk_uf+' μF　·　'+br.pwm_hz/1000+' kHz';
function box(name,main,info,extra,cls=''){return '<div class="power '+cls+'"><h3>'+name+'</h3><strong>'+main+'</strong><span>'+info+'</span><small>'+extra+'</small></div>'}
function drive(k,name){
 let pwm=100*v(k+'_pwm');
 return box(name+' H 桥',f(k+'_bridge_A')+' A 输入','绕组 '+f(k+'_motor_A')+' A　·　PWM '+fmt(pwm,1)+'%','桥损 '+f(k+'_bridge_W')+' W　·　估计 '+f(k+'_junction_C',1)+' °C');
}
function tree(){
 $('src').innerHTML=box('串联电芯',f('cell1_V')+' / '+f('cell2_V')+' V','SOC '+f('soc1_pct',2)+' / '+f('soc2_pct',2)+'%','开路 '+f('ocv1_V')+' / '+f('ocv2_V')+' V')+
 box('电池端',f('pack_V')+' V　'+f('battery_A')+' A','端口 '+fmt(v('pack_V')*v('battery_A'),2)+' W','内损 '+f('battery_loss_W')+' W')+
 box('线束与主回路',f('connect_V')+' V 入板','正线 '+f('main_pos_mV',1)+' / 地 '+f('main_gnd_mV',1)+' mV','采样电阻 '+f('shunt_mV',2)+' mV')+
 box('母线 VBAT',f('bus_V')+' V','电容 '+f('cap_A')+' A','铜损合计 '+f('copper_W')+' W','dark');
 $('branches').innerHTML=drive('left','左后')+drive('right','右后')+
 box('风机',f('fan_A')+' A',f('fan_V')+' V · 下压力 '+f('fan_N',2)+' N','风机惯性与电压联动')+
 box('降压输入',f('buck_in_A')+' A',f('buck_in_V')+' V · 损耗 '+f('buck_W')+' W','估计 '+f('buck_C',1)+' °C');
 $('kcl').textContent='母线电流平衡　'+f('battery_A')+' A ≈ 左桥 '+f('left_bridge_A')+' ＋ 右桥 '+f('right_bridge_A')+' ＋ 风机 '+f('fan_A')+' ＋ 降压 '+f('buck_in_A')+' ＋ 电容 '+f('cap_A')+' A';
 $('loads').innerHTML=box('5 V 母线',f('rail5_V')+' V　'+f('rail5_A')+' A','两路编码器 '+fmt(1000*v('encoder_pair_A'),1)+' mA','其余流向舵机和 LDO')+
 box('转向舵机',f('servo_V')+' V　'+f('servo_A')+' A','负载 '+fmt(v('servo_torque_Nm')*1000,1)+' mN·m','按上一物理步的舵机力矩估算')+
 box('LDO → 3.3 V',f('rail33_V')+' V　'+f('rail33_A')+' A','输入 '+f('ldo_in_A')+' A　·　'+f('ldo_W')+' W','估计 '+f('ldo_C',1)+' °C')+
 box('相机与逻辑',f('camera_V')+' V 相机端','相机 '+fmt(1000*v('camera_A'),0)+' / 主控 '+fmt(v('mcu_A')*1000,0)+' mA','IMU '+fmt(1000*v('imu_A'),1)+' / 其他 '+fmt(1000*v('other33_A'),0)+' mA','highlight');
}
const groups=[
 ['电池与分支','A',{battery_A:'电池',left_bridge_A:'左桥',right_bridge_A:'右桥',fan_A:'风机',buck_in_A:'降压'}],
 ['电池至母线','V',{pack_V:'电池端',connect_V:'线束后',bus_V:'主母线',cap_V:'理想电容'}],
 ['电芯电压','V',{ocv1_V:'开路 1',ocv2_V:'开路 2',cell1_V:'端电压 1',cell2_V:'端电压 2'}],
 ['剩余电量','%',{soc1_pct:'电芯 1',soc2_pct:'电芯 2'}],
 ['电容充放电','A',{cap_A:'主电容'}],
 ['后轮电流','A',{left_motor_A:'左绕组',left_bridge_A:'左输入',right_motor_A:'右绕组',right_bridge_A:'右输入'}],
 ['后轮占空比','比例',{left_cmd_duty:'左请求',left_pwm:'左有效',right_cmd_duty:'右请求',right_pwm:'右有效'}],
 ['降压输出','V',{rail5_V:'5 V 支路',servo_V:'舵机端'}],
 ['5 V 负载','A',{rail5_A:'5 V 总计',servo_A:'舵机',ldo_in_A:'LDO',encoder_pair_A:'双编码器'}],
 ['逻辑供电','V',{rail33_V:'3.3 V 支路',camera_V:'摄像头端'}],
 ['3.3 V 负载','A',{rail33_A:'3.3 V 总计',camera_A:'相机',mcu_A:'主控',imu_A:'IMU',other33_A:'其他'}],
 ['电压降','mV',{main_pos_mV:'主正',main_gnd_mV:'主地',shunt_mV:'分流器'}],
 ['损耗','W',{copper_W:'PCB 铜箔',harness_W:'外部线束',battery_loss_W:'两节电芯',buck_W:'降压',ldo_W:'LDO'}],
 ['热响应','°C',{board_C:'PCB',left_junction_C:'左桥',right_junction_C:'右桥',buck_C:'降压',ldo_C:'LDO'}],
 ['电芯温度','°C',{cell1_C:'电芯 1',cell2_C:'电芯 2'}]
];
groups.forEach((g,j)=>$('channel').add(new Option(g[0]+' / '+g[1],j)));
const legends=labels=>labels.map((label,j)=>'<span class="legend" style="--ink:'+col[j]+'">'+label+'</span>').join('');

let shown=[0,N-1];
function graph(id,seq,lo,hi,unit,micro=false){
 const canvas=$(id),w=canvas.clientWidth,h=canvas.clientHeight,ratio=Math.min(2,window.devicePixelRatio||1);
 if(w<90||h<50)return;
 canvas.width=Math.round(w*ratio);canvas.height=Math.round(h*ratio);
 const g=canvas.getContext('2d');g.scale(ratio,ratio);
 let min=Infinity,max=-Infinity;
 for(let {y} of seq)for(let j=lo;j<=Math.min(y.length-1,hi);j++){min=Math.min(min,y[j]);max=Math.max(max,y[j])}
 const pad=(max-min)*.065||.01;max+=pad;min-=pad;
 const X=66,Y=15,W=w-X-23,H=h-44;
 const xa=micro?0:lo*dt,xb=micro?2e6/br.pwm_hz:hi*dt;
 const px=t=>X+W*(t-xa)/(xb-xa||1),py=v=>Y+H*(max-v)/(max-min);
 g.font='12px Segoe UI, sans-serif';g.textAlign='right';g.textBaseline='middle';g.fillStyle='#526e63';g.strokeStyle='#dbe6df';
 for(let j=0;j<=4;j++){
  let y=Y+j*H/4;g.beginPath();g.moveTo(X,y);g.lineTo(X+W,y);g.stroke();g.fillText(fmt(max-(max-min)*j/4,max-min<.1?4:max-min<10?2:1),X-7,y);
 }
 const ticks=clamp(Math.floor(W/100),2,10);g.textAlign='center';
 for(let j=0;j<=ticks;j++)g.fillText(fmt(xa+j*(xb-xa)/ticks,micro?1:xb-xa<2?3:2),X+j*W/ticks,h-11);
 g.fillText(micro?'μs':'s',X-28,h-11);
 g.save();g.beginPath();g.rect(X,Y-2,W+1,H+4);g.clip();
 seq.forEach(({x,y},k)=>{
  g.strokeStyle=col[k];g.lineWidth=1.65;g.beginPath();
  let last=Math.min(y.length-1,hi);
  if(!x&&last-lo>W*2){
   // Draw the trough and peak of each pixel in original time order, not a decimated mean.
   for(let j=lo;j<=last;){
    let e=Math.min(last+1,j+Math.max(1,Math.floor((last-lo)/W))),a=j,b=j;
    for(let n=j+1;n<e;n++){if(y[n]<y[a])a=n;if(y[n]>y[b])b=n}
    if(a>b)[a,b]=[b,a];
    g.lineTo(px(a*dt),py(y[a]));g.lineTo(px(b*dt),py(y[b]));j=e;
   }
  }else for(let j=lo;j<=last;j++)g.lineTo(px(x?x[j]:j*dt),py(y[j]));
  g.stroke();
 });
 if(!micro){
  const x=px(i*dt);g.strokeStyle='#0d3028';g.lineWidth=1.2;g.setLineDash([5,3]);g.beginPath();g.moveTo(x,Y);g.lineTo(x,Y+H);g.stroke();g.setLineDash([]);
  seq.forEach(({y},k)=>{g.fillStyle=col[k];g.strokeStyle='white';g.beginPath();g.arc(x,py(y[i]),4,0,2*Math.PI);g.fill();g.stroke()});
 }
 g.restore();
}
function plot(){
 const [,unit,keys]=groups[+$('channel').value];
 let n=+$('span').value||N*dt,points=Math.min(N,Math.round(n/dt)+1);
 let lo=clamp(i-Math.floor(points/2),0,N-points),hi=lo+points-1;shown=[lo,hi];
 const pairs=Object.entries(keys);$('legend').innerHTML=legends(pairs.map(([k,w])=>w+' '+f(k)+' '+unit));
 graph('trace',pairs.map(([k])=>({y:data[k]})),lo,hi,unit);
 $('ranges').innerHTML=pairs.map(([k,w])=>{let a=A[k];return '<tr><td>'+w+' / '+unit+'</td><td><b>'+f(k,4)+'</b></td>'+
  ['min','mean','rms','max'].map(m=>'<td>'+fmt(a[m],4)+'</td>').join('')+
  '<td>'+at(a.min_at_s)+'</td><td>'+at(a.max_at_s)+'</td></tr>'}).join('');
}
$('channel').onchange=$('span').onchange=plot;
$('trace').onclick=e=>{let [lo,hi]=shown;go(Math.round(lo+(hi-lo)*clamp((e.offsetX-66)/(e.currentTarget.clientWidth-89),0,1)))};
const pathName={main_pos:'电源主正',main_gnd:'电源主地',left_vm:'左桥输入',right_vm:'右桥输入',left_out:'左绕组',right_out:'右绕组',fan:'风机',buck_in:'降压输入',rail5:'5 V 主路',servo:'舵机',rail33:'3.3 V 主路',camera:'相机'};
function paths(){
 $('thermals').textContent='当前板温 '+f('board_C',2)+' °C　·　铜损均值 '+fmt(A.copper_W.mean)+' W　·　峰值 '+fmt(A.copper_W.max)+' W　·　环境 '+C.ambient_c+' °C';
 let maxLoss=Math.max(1e-6,...Object.values(S.paths).map(r=>r.loss_w));
 $('paths').innerHTML=Object.entries(S.paths).map(([k,r])=>{
  let a='trace_'+k+'_';
  return '<tr><td>'+pathName[k]+'</td><td>'+r.length_mm+' × '+r.width_mm+'</td><td>'+r.vias+'</td><td>'+fmt(r.resistance_20_mohm)+'</td><td>'+f(a+'mV',2)+'</td><td>'+fmt(r.peak_abs_drop_mv,2)+'</td><td>'+fmt(r.peak_abs_a)+'</td><td>'+fmt(r.rms_a)+'</td><td class="bar" style="--pct:'+r.loss_w/maxLoss*100+'%">'+fmt(1e3*r.loss_w,1)+'</td><td>'+f(a+'C',2)+'</td><td>'+fmt(r.peak_c,2)+'</td><td>'+fmt(r.rise_c,2)+'</td></tr>'}).join('');
}
const alarms={min_cell_v:['最低单节','V'],max_cell_v:['最高单节','V'],min_5_v:['5 V 与舵机最低','V'],min_33_v:['摄像头最低','V'],peak_pack_a:['电池绝对峰值','A'],max_bridge_c:['桥估计最高','°C'],max_trace_rise_c:['铜箔最大温升','K']};
$('alarms').innerHTML=Object.entries(S.alarm).map(([k,r])=>{
 let [name,u]=alarms[k];return '<tr><td>'+name+'</td><td>'+r.limit+' '+u+'</td><td class="'+(r.count?'bad':'good')+'">'+r.duration_ms+' ms</td><td>'+(r.count?at(r.first_s):'—')+'</td></tr>'}).join('');
$('energy').innerHTML='<h3>电量积分</h3>放电 '+fmt(S.discharge_mah)+' mAh　·　回流 '+fmt(S.returned_mah,5)+' mAh<br>起始 '+config.start_soc.map(a=>fmt(100*a,2)+'%').join(' / ')+' → 结束 '+S.end_soc_pct.map(a=>fmt(a,2)+'%').join(' / ')+'<br>能量取串联电池端电压与电流的乘积积分。<br><br><h3>双精度样本的最大绝对残差</h3>';
$('balance').textContent=Object.entries(S.validation).map(([k,a],j)=>['母线 KCL','5 V KCL','3.3 V KCL','主回路 KVL','电芯串联 KVL'][j]+' '+a.toExponential(2)+' '+(k.endsWith('_a')?'A':'V')).join('　·　');

const snames={steady:'直流核对',peak_pack:'电池峰值处',switching:'高脉动负载',in_phase:'两桥同相',small_cap:'220 μF / 50 mΩ',large_cap:'双倍容量 / 半 ESR',servo:'舵机电流最大',braking:'制动',lumped_peak:'集总对照 · 峰值',lumped:'集总对照 · 高脉动',long_loop:'馈线电感 × 2.5'};
const cache={};
function wave(k){
 if(!cache[k])cache[k]=Object.fromEntries(Object.entries(M.waves[k]).map(([q,a])=>[q,unpack(a)]));
 return cache[k];
}
function waveform(){
 if(!M.spice.length)return;
 const field=$('waveType').value;
 if(field==='phase')$('waveCase').value='switching';
 const k=$('waveCase').value,r=M.spice.find(item=>item.case===k),s=wave(k),u=field==='current'?'A':'V';
 let entries=field==='current'?[['电池',s.ibat],['主电容',s.bulk],['左桥',s.left],['右桥',s.right]]:
 [['母线',s.bus],['左桥端',s.lvm],['右桥端',s.rvm]];
 if(field==='phase'){
  const p=wave('in_phase');
  entries=[['右桥相位 '+fmt(100*br.right_phase,0)+'%',s.bus,s.us],['同相',p.bus,p.us]];
 }
 const seq=entries.map(([,y,x])=>({x:x||s.us,y}));
 graph('wave',seq,0,Math.max(...seq.map(a=>a.y.length))-1,u,true);
 $('wLegend').innerHTML=legends(entries.map(([nm])=>nm+' / '+u));
 let phrase=field==='phase'?'同相对照 '+fmt(M.spice.find(q=>q.case==='in_phase').ripple_pp_mV,2)+' mVpp':'电池峰值 '+fmt(r.battery_peak_A)+' A　·　电容 RMS '+fmt(r.cap_rms_A)+' A';
 $('wInfo').innerHTML='取自 '+at(r.t_s)+'　·　母线纹波 '+fmt(r.ripple_pp_mV,2)+' mVpp　·　'+phrase+'　·　横轴为局部时间';
 for(const a of $('waveRows').children)a.classList.toggle('active',a.dataset.case===k);
}
function setupSpice(){
 $('spLink').hidden=!M.spice.length;
 if(!M.spice.length)return;
 $('spice').hidden=false;
 for(let r of M.spice)$('waveCase').add(new Option(snames[r.case],r.case));
 $('waveCase').value='switching';
 $('waveRows').innerHTML=M.spice.map(r=>{
  let p='spice/'+r.case+'/';
  return '<tr data-case="'+r.case+'"><td><button data-wave="'+r.case+'">'+snames[r.case]+'</button></td><td>'+at(r.t_s)+'</td><td>'+fmt(r.ripple_pp_mV,2)+'</td><td>'+fmt(r.bus_min_V)+'</td><td>'+fmt(r.battery_peak_A)+'</td><td>'+fmt(r.cap_rms_A)+'</td><td>'+fmt(r.ground_peak_mV,2)+'</td><td><a href="'+p+'bus.cir">网表</a>　<a href="'+p+'last_10_cycles.csv">波形</a></td></tr>'}).join('');
 $('waveCase').onchange=()=>{if($('waveType').value==='phase')$('waveType').value='voltage';waveform()};
 $('waveType').onchange=waveform;waveform();
}
const names={reference:'参考板',soc95:'电量 95 / 94%',soc32:'电量 32 / 31%',soc15:'电量 15 / 14%',r0_x2:'两节内阻翻倍',narrow_main:'主正、主地宽 1 mm',thick_cu:'铜厚 70 μm',connector:'连接器 38 mΩ',warm_40:'环境 40 °C',servo_and_cam:'舵机与相机重载',latency20ms:'相机延迟 20 ms',servo8ms:'舵机延迟 8 ms',fan80:'风机下压力 × 0.8',gyro_noise:'陀螺偏置与噪声',drop:'每 25 帧丢一帧',tilt1deg:'俯角增加 1°',mu1:'摩擦系数 1',small_cap:'220 μF / 50 mΩ',stress:'低电量与高内阻组合',mix:'延迟、偏差与质量组合'};
function setupCases(){
 $('sweepLink').hidden=!M.sweep.length;
 if(!M.sweep.length)return;
 $('cases').hidden=false;
 $('passed').textContent=M.sweep.filter(r=>r.passed_all).length+' / '+M.sweep.length+' 组同时满足两圈各 ≥ 2 m/s、无罚时或碰撞、停车偏差小于 50 mm、无失载和持续滑移、无电气越限及 C 接口错误。';
 $('caseRows').innerHTML=M.sweep.map(r=>{
  if(!Object.hasOwn(names,r.case))return '';
  let issues=[];if(r.unloaded_wheel_ms)issues.push('失载');
  if(r.alarms)issues.push(...r.alarms.split(' ').map(a=>alarms[a]?.[0]||'越限'));
  if(Math.min(r.lap1_mps||0,r.lap2_mps||0)<2)issues.push('单圈不足');
  if(r.slip_events)issues.push('滑移');
  return '<tr><td><a href="../pcb_sweep/'+r.case+'.json">'+names[r.case]+'</a></td><td>'+fmt(r.time_s)+'</td><td>'+fmt(r.mean_mps)+'</td><td>'+fmt(r.min_bus)+'</td><td>'+fmt(r.cell_min_v)+'</td><td>'+fmt(r.peak_A)+'</td><td>'+fmt(r.copper_mean_w)+'</td><td>'+fmt(r.unloaded_wheel_ms,0)+'</td><td class="'+(r.passed_all?'good':'bad')+'">'+(r.passed_all?'通过':issues.join('、')||'查 CSV')+'</td></tr>'}).join('');
}
function go(n){
 i=clamp(n,0,N-1);$('cursor').value=i;$('clock').textContent=sec(i*dt);
 $('drive').href='dashboard.html#ms-'+Math.round(i*dt*1000);tree();plot();paths();
}
$('cursor').max=N-1;$('cursor').oninput=e=>go(+e.currentTarget.value);
$('next').onclick=()=>go(i+1);$('back').onclick=()=>go(i-1);
$('peak').onclick=()=>go(idx(A.battery_A.max_at_s));$('sag').onclick=()=>go(idx(A.bus_V.min_at_s));
$('brake').onclick=()=>go(M.brake);$('servo').onclick=()=>go(idx(A.servo_A.max_at_s));
document.addEventListener('click',e=>{
 let {time,wave}=e.target.dataset;
 if(time!==undefined){go(idx(+time));$('map').scrollIntoView()}
 if(wave){$('waveCase').value=wave;$('waveCase').onchange();$('spice').scrollIntoView()}
});
document.addEventListener('keydown',e=>{
 if(e.ctrlKey||e.metaKey||e.altKey||['INPUT','SELECT'].includes(e.target.tagName))return;
 if(['ArrowLeft','ArrowRight'].includes(e.key)){e.preventDefault();go(i+(e.key==='ArrowLeft'?-1:1)*(e.shiftKey?50:1))}
});
function hash(){let q=/^#ms-(\d+)$/.exec(location.hash);if(q)go(idx(+q[1]/1000));else if(!location.hash)go(idx(A.battery_A.max_at_s))}
setupSpice();setupCases();go(idx(A.battery_A.max_at_s));hash();
window.addEventListener('hashchange',hash);
window.addEventListener('resize',()=>{plot();waveform()});

