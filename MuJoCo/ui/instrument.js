(()=>{
'use strict';
const $=k=>document.getElementById(k),m=JSON.parse($('meta').textContent),raw=JSON.parse($('log').textContent);
$('log').remove();
const N=m.count,D=m.step_us/1e6,num=(x,k=3)=>x==null||!Number.isFinite(x)?'—':x.toFixed(k),pct=x=>x==null||!Number.isFinite(x)?'—':num(100*x,2)+'%',clamp=(v,a,b)=>Math.max(a,Math.min(v,b));
const run=m.run,g=m.gains,elec=m.electrics,W=['left','right','front'],names=['左后','右后','前轮'],U=m.slip.wheels,T=m.timing||{},cross=T.stripe_s||[],driver=m.driver_stop||{},mtr=m.timed_speed,cached={};
const series=k=>{
 if(cached[k])return cached[k];
 if(!raw[k])throw Error(k);
 const b=atob(raw[k]),a=new Uint8Array(b.length);
 for(let i=0;i<b.length;i++)a[i]=b.charCodeAt(i);
 delete raw[k];return cached[k]=k.endsWith('_ticks')?new Int32Array(a.buffer):new Float32Array(a.buffer);
};
const add=(p,t,c='',s='')=>{const a=document.createElement(t);if(c)a.className=c;a.textContent=s;p.append(a);return a};
let showImage=()=>{};
if(m.camera){
 const box=$('camera'),a=$('input').getContext('2d'),b=$('output').getContext('2d'),list=m.camera.rows;
 const packed=atob(m.camera.edges),arr=new Uint8Array(packed.length);
 for(let k=0;k<arr.length;k++)arr[k]=packed.charCodeAt(k);
 const edges=new Int16Array(arr.buffer);
 let current=-1,tile=-1,picture,ready=false;
 function draw(){
  if(!ready||current<0)return;
  const [frame,age,row,th,err,c,stage]=list[current];
  const n=current%64;
  a.drawImage(picture,(n%8)*188,Math.floor(n/8)*120,188,120,0,0,188,120);
  b.imageSmoothingEnabled=false;b.drawImage(a.canvas,0,0,376,240);
  b.fillStyle='#ffcb49';b.fillRect(0,row*2+1,376,1);
  ['#06cde7','#fb614b','#0b995b'].forEach((color,ch)=>{
    b.fillStyle=color;let start=current*360+120*ch;
    for(let j=0;j<120;j++){let q=edges[start+j];if(q>=0)b.fillRect(ch===2?q:q*2,j*2,3,2)}
  });
  if(err!=null){b.beginPath();b.arc((94+err)*2+1,row*2+1,4,0,Math.PI*2);b.fillStyle='#bbf791';b.fill();b.strokeStyle='#11352e';b.lineWidth=1.7;b.stroke()}
  $('stage').textContent=stage;
  $('vision').textContent='帧 '+frame+' · 图像延迟 '+num(age,0)+' ms · 阈值 '+(th<0?'—':th)+' · 偏差 '+num(err,2)+' px'
 }
 box.hidden=false;
 showImage=i=>{
  let j=series('sample')[i];if(j===current||j<0||j>=list.length)return;
  current=j;let k=Math.floor(j/64);
  if(k===tile){draw();return}
  tile=k;ready=false;picture=new Image();
  picture.onload=()=>{if(k===tile){ready=true;draw()}};
  picture.onerror=()=>{if(k===tile){$('vision').textContent='请把 camera 文件夹保留在回放页旁边';$('stage').textContent='未找到相机画面'}};
  picture.src='camera/'+String(k).padStart(4,'0')+'.png'
 };
}
const link=(p,file,s)=>{const a=add($(p),'a',p==='files'?'':'file',s);a.href=file;return a};
const parts=[m.backend.startsWith('ARM')?'ARM 指令仿真':'电脑原生 C',run.layout,m.source,run.hz?run.hz+' Hz 视觉':'直线台架', (1/D).toFixed(0)+' Hz 电控',N.toLocaleString('zh-CN')+' 点'];
if(m.transition)parts.push('路段衔接试验');
if(m.mass_test)parts.push('配重假设　下移 '+m.mass_test.shift_g+' g，重心降低 '+m.mass_test.lower_mm.toFixed(2)+' mm');
$('subtitle').textContent=parts.filter(Boolean).join('  ·  ');
let boardLink=null;if(elec?.board){boardLink=link('files','board.html','2S 电源与 PCB');link('raw','board_500hz.csv','PCB 支路 CSV');$('powerPanel').hidden=false}
if(m.files.includes('index.html'))link('files','index.html','视觉与赛道');
if(m.files.includes('drive.mp4'))link('files','drive.mp4','运行视频');
link('files','physics_500hz.csv','500 Hz 数据');
for(const [file,t] of [['telemetry.csv','视觉周期 CSV'],['power_500hz.csv','电气 CSV'],['instrument.json','统计与参数'],['slip_events.csv','滑移区间'],['motor_log.npz','原始矩阵'],['frames','关键帧']])if(m.files.includes(file))link('raw',file,t);
function stat(title,amount,unit,detail,warn=false,wide=false){
 const e=add($('summary'),'div',wide?'wide':'');add(e,'small','',title);
 const b=add(e,'b',warn?'warn':'',amount+' ');add(b,'i','',unit);add(e,'em','',detail)
}
let finished=m.status==='FINISHED'&&(T.splits_s||[]).length===run.laps;
const hi=m.slip.sustained_count,th=m.slip.threshold;
const maxR=Math.max(...W.map(k=>Math.abs(U[k].contact_ratio.value||0)));
if(run.hz)stat(finished?(run.laps===2?'两圈净用时':'单圈净用时'):'已完成整圈',finished?num(T.elapsed_s):String((T.splits_s||[]).length),finished?'s':'圈',finished?'训练罚时 '+num(T.penalty_s,1)+' s':'本次未完赛',!finished);
else stat('直线台架',num(N*D),'s','无视觉控制或计圈');
stat(mtr?'计时段车身均速':'全程车身均速',num(mtr?mtr.mean_mps:m.speed.body.mean,4),'m/s',mtr?'车身纵向积分 '+num(mtr.distance_m,2)+' m':'含起步与制动');
stat('全程车速峰值',num(m.speed.body.peak_abs),'m/s','≥ 4 m/s 累计 '+num(m.over4)+' s');
stat('持续滑移',hi,'段','纵滑峰值 '+pct(maxR),hi>0);
stat('左右后轮 PID',g.kp+' / '+g.ki+' / '+g.kd,'','限幅 ±'+g.max_torque+' N·m，积分 ±'+g.max_integral, false,true);
const view=$('measure');
add(view,'h2','','控制器与执行器');
const headline=add(view,'p'),sub=add(view,'p','muted');
const mapName=run.layout||'直道';
if(run.hz)add(view,'p','muted',m.tire==='rounded'?'圆弧胎面 · '+(run.fan_n||0)+' N 标称下压力':'圆柱胎面 · '+(run.fan_n||0)+' N 标称下压力');
if(elec)add(view,'p','muted','最低母线 '+num(elec.min_bus_v,2)+' V  ·  峰值电池电流 '+num(elec.peak_battery_a,2)+' A');
const peakSide=Math.max(...W.map(k=>Math.abs(U[k].lateral.value||0)));
$('threshold').textContent='同轮同方向连续 '+th.hold_ms+' ms，纵滑绝对值 ≥ '+Math.round(100*th.ratio)+'% 或横滑 ≥ '+Math.round(th.side_mps*1000)+' mm/s。低于 '+th.min_motion_mps+' m/s 不判纵滑。该判据用于训练。';
$('coverage').textContent='横滑峰值 '+num(peakSide*1000,2)+' mm/s。'+(m.support?'三轮未同时几何接触 '+m.support.total_missing_ms+' ms。':'')+'无载时长按每轮法向力单独统计。';
const table=(key,header,rows)=>{
 let t=$(key);t.replaceChildren();
 for(const [i,row] of [header,...rows].entries()){
   const tr=add(t,'tr');for(const s of row)add(tr,i?'td':'th','',String(s))
 }
};
table('peaks',['轮位','最大 |纵滑|','|横滑| mm/s','无载 ms'],W.map((k,i)=>[names[i],pct(Math.abs(U[k].contact_ratio.value??NaN)),num(1000*Math.abs(U[k].lateral.value??NaN),2),U[k].unloaded_ms]));
if(m.per_lap?.length){
 table('laps',['圈次','净用时 s','均速 m/s','峰值 m/s'],m.per_lap.map((a,j)=>[a.lap,num(T.splits_s[j]),num(a.mean_mps,4),num(a.max_mps)]));
 $('stop').textContent='过线时刻 '+cross.map(x=>num(x)).join(' / ')+' s。'+(driver.stopped?'线后 '+num(driver.after_s)+' s 确认停车，纵向偏移 '+num(driver.offset_mm,2)+' mm。':'未确认自主停车。')+'障碍接触 '+(m.contacts.length?m.contacts.join('、'):'无')+'。';
}else $('lapbox').hidden=true;
$('desc').textContent=run.hz?(m.source==='field_gray.c'||m.source==='race_gray.c'||m.source==='pcb_gray.c'?'本次使用 standard 场地预跑距离做速度规划，图像、IMU 和编码器决定实际控制动作。':m.source==='explore_gray.c'?'试跑版用眼前路宽和边缘调整速度，按本圈航位推算尝试连接断口。':'本页展示一次车载回放。')+'相机 '+run.hz+' Hz，流水线延迟 '+run.latency+' 帧。轮轴每转 '+g.counts_rev+' 计数，轮速滤波 '+num(1000*g.tau_speed,1)+' ms，微分滤波 '+num(1000*g.tau_d,1)+' ms。':'直线台架只跑编码器反馈，不计圈。';
$('note').textContent=elec?'已接入平均电压、反电势、电感、电池内阻和舵机延迟。电机、胎面、风扇和传感器参数均为待标定假设。力矩图可对比指令与实际施加量。':'本次直接施加轮端力矩。电池、电机电流和母线压降未参与计算。';
const C=['#007558','#af451d','#2467ac','#7940a7'];
const opts=[
 ['车身与编码器','m/s',[['body_mps','车身'],['enc_mps','编码器'],['ref_mps','目标']]],
 ['轮地纵滑','% ',W.map((k,i)=>[k+'_slip_ratio',names[i]]),100],
 ['轮地横滑','mm/s',W.map((k,i)=>[k+'_side_mps',names[i]]),1000],
 ['法向力','N',W.map((k,i)=>[k+'_load_N',names[i]])],
 ['陀螺仪','rad/s',['x','y','z'].map(k=>['gyro_'+k,k.toUpperCase()])],
 ['加速度计','m/s²',['x','y','z'].map(k=>['accel_'+k,k.toUpperCase()])],
 ['左右轮速','m/s',[['left_filt_mps','左后'],['right_filt_mps','右后'],['left_ref_mps','左目标'],['right_ref_mps','右目标']]],
 ['编码器增量','计数 / 2 ms',[['left_delta','左后'],['right_delta','右后']]],
 ['速度误差','m/s',[['left_err_mps','左后'],['right_err_mps','右后']]],
 ['后轮力矩','N·m',[['left_tau_Nm','左指令'],['right_tau_Nm','右指令'],...(elec?[['left_actual_Nm','左实际'],['right_actual_Nm','右实际']]:[])]],
 ...['left','right'].map((k,i)=>[names[i]+' PID 各项','N·m',['p','i','d','tau'].map((t,j)=>[k+'_'+t+'_Nm',['P','I','D','输出'][j]])]),
 ['前轮舵角','°',[['steer_rad','实际'],['steer_ref_rad','目标']],180/Math.PI],
 ...(elec?[['电流','A',[['left_A','左后'],['right_A','右后'],['battery_A','电池']]],['电池电压','V',[['bus_V','母线'],['adc_V','ADC']]],['电机 PWM','%',[['left_duty','左后'],['right_duty','右后']],100]]:[])
];
let index=m.top,span=0,from=0,to=N-1,playing=false,raf,lastTime,base,batch=[];
if(elec?.board)opts.push(
 ['供电电流','A',[['battery_A','电池'],['left_bridge_A','左桥'],['right_bridge_A','右桥'],['fan_A','风扇']]],
 ['电池与母线','V',[['pack_V','电池端'],['bus_V','板端']]],
 ['2S 单体','V',[['cell1_V','第一节'],['cell2_V','第二节']]],
 ['剩余电量','%',[['soc1_pct','第一节'],['soc2_pct','第二节']]],
 ['供电压降','mV',[['main_pos_mV','正极主干'],['main_gnd_mV','回流主干']]],
 ['5 V 供电','V',[['rail5_V','5 V 轨'],['servo_V','舵机']]],
 ['3.3 V 供电','V',[['rail33_V','3.3 V 轨'],['camera_V','相机']]],
 ['低压支路','A',[['rail5_A','5 V 轨'],['servo_A','舵机'],['rail33_A','3.3 V 轨']]],
 ['小信号电流','mA',[['mcu_A','主控'],['camera_A','相机'],['imu_A','IMU'],['encoder_pair_A','编码器']],1000],
 ['器件温度估算','°C',[['board_C','板温'],['ldo_C','LDO'],['buck_C','降压'],['right_junction_C','右桥']]],
 ['铜箔损耗','W',[['copper_W','12 段合计']]],['模拟下压力','N',[['fan_N','风扇']]]
);
const plots=[];
function paint(p){
 const box=p.host,w=box.clientWidth,h=box.clientHeight,r=Math.min(2,window.devicePixelRatio||1);
 if(!w)return;
 const c=p.canvas;c.width=w*r;c.height=h*r;
 const v=c.getContext('2d');v.scale(r,r);v.font='12px Segoe UI, sans-serif';
 const l=58,end=w-16,tw=end-l,dh=h-44,top=11;
 const xx=i=>l+(i-from)*tw/Math.max(1,to-from);
 p.x=xx;p.left=l;p.width=tw;
 let min=Infinity,max=-Infinity;
 for(const a of p.chan)for(let i=from;i<=to;i++){const q=a[i]*p.scale;if(q<min)min=q;if(q>max)max=q}
 if(min===Infinity){min=-1;max=1}
 if(min===max){min-=.05;max+=.05}
 const space=(max-min)*.065;max+=space;min-=space;
 const yy=q=>top+(max-q)*dh/(max-min);
 v.fillStyle='#546d66';v.textAlign='right';v.textBaseline='middle';
 for(let j=0;j<=4;j++){
  const q=min+(max-min)*j/4,y=yy(q);v.fillText(num(q,max-min<.08?4:max-min<1?3:max-min<6?2:1),l-7,y);
  v.strokeStyle='#dfeae3';v.beginPath();v.moveTo(l,y);v.lineTo(end,y);v.stroke()
 }
 const n=w>520?6:w>360?4:3;
 v.textAlign='center';v.textBaseline='bottom';
 for(let j=0;j<=n;j++){
  const k=from+(to-from)*j/n;v.textAlign=j===n?'right':j?'center':'left';
  v.fillText(num(k*D,(to-from)*D<1?3:(to-from)*D<=10?2:1)+'s',xx(k),h-4)
 }
 for(const time of cross){
  const k=time/D;if(k<from||k>to)continue;v.fillStyle='#c7c0a4';v.fillRect(xx(k),top,1.8,dh)
 }
 const step=Math.max(1,Math.ceil((to-from)/Math.max(1,tw)));
 p.chan.forEach((a,j)=>{
  v.strokeStyle=C[j];v.lineWidth=j===0?1.9:1.45;v.setLineDash(j>=2?[6,3]:[]);v.beginPath();let fresh=true;
  for(let k=from;k<=to;k+=step){
   let small=Infinity,big=-Infinity,kmin=-1,kmax=-1;
   for(let z=k;z<k+step&&z<=to;z++){
    let q=a[z];if(q<small){small=q;kmin=z}if(q>big){big=q;kmax=z}
   }
   if(kmin<0){fresh=true;continue}
   let first=Math.min(kmin,kmax),second=Math.max(kmin,kmax);
   if(fresh){v.moveTo(xx(first),yy(a[first]*p.scale));fresh=false}else v.lineTo(xx(first),yy(a[first]*p.scale));
   if(second!==first)v.lineTo(xx(second),yy(a[second]*p.scale))
  }
  v.stroke()
 });
 p.line.style.left=xx(index)+'px'
}
function graph(sel){
 const box=add($('charts'),'section','box'),strip=add(box,'div','strip'),label=add(strip,'h2'),list=add(strip,'select'),key=add(box,'div','legend');
 const host=add(box,'div','plot'),canvas=add(host,'canvas'),line=add(host,'div','cursor');
 const plot={box,host,canvas,line,sel};plots.push(plot);
 list.setAttribute('aria-label','选择图表 '+plots.length);
 opts.forEach(([n,u],i)=>{const opt=add(list,'option','',n+' · '+u);opt.value=i});list.value=sel;
 function change(){
  const [name,unit,columns,scale=1]=opts[+list.value];label.textContent=name;
  canvas.setAttribute('aria-label',name+' 折线图，单位 '+unit);plot.scale=scale;
  key.replaceChildren();plot.items=[];plot.chan=[];
  columns.forEach(([k,s],j)=>{const a=add(key,'span','',s);a.style.color=C[j];plot.items.push(add(a,'b'));plot.chan.push(series(k))});
  paint(plot);render(false)
 }
 list.onchange=change;change();
 host.addEventListener('pointerdown',ev=>{
   const x=ev.clientX-host.getBoundingClientRect().left;
   seek(from+(x-plot.left)/plot.width*(to-from))
 });
}
function windowAt(i,force=false){
 if(!span){if(!force&&from===0&&to===N-1)return;from=0;to=N-1}
 else{
  let count=Math.min(N-1,Math.round(span/D));
  if(!force && i>=from&&i<=to)return;
  from=clamp(i-Math.floor(count*.45),0,N-1-count);to=from+count
 }
 plots.forEach(paint)
}
function render(reframe=true){
 if(reframe)windowAt(index);
 showImage(index);
 const t=index*D,x=k=>series(k)[index],f=(k,d)=>num(x(k),d);
 $('slider').value=index;$('cursor').textContent=num(t)+' s';
 const label=(m.sections.filter(a=>a[0]<=t+.00001).pop()||[0,'直道'])[1];
 const lap=cross.filter(a=>a<=t).length;
 $('situation').textContent=label+(cross.length?'  ·  '+(!lap?'未计时':lap>run.laps?'已过终点':'第 '+lap+' 圈'):'');
 if(m.files.includes('index.html')&&x('frame_id')>=0){$('frame').href='index.html#frame-'+x('frame_id');$('frame').textContent='相机帧 '+x('frame_id')+' ↗'}
 headline.textContent='车身 '+f('body_mps')+' m/s   ·   轮速估计 '+f('enc_mps')+' m/s';
 sub.textContent='舵机 '+f('servo_us',0)+' μs   ·   轮角 '+num(x('steer_rad')*180/Math.PI,2)+'°';
 const fields=[['累计计数','ticks',0],['本次增量','delta',0],['目标 m/s','ref_mps'],['原始 m/s','raw_mps'],['滤波 m/s','filt_mps'],['误差 m/s','err_mps'],['P 项 N·m','p_Nm',4],['I 项 N·m','i_Nm',4],['D 项 N·m','d_Nm',4],['指令 N·m','tau_Nm',4]];
 if(elec)fields.push(['实际 N·m','actual_Nm',4],['电机电流 A','A',3]);
 table('motors',['信号','左后轮','右后轮'],fields.map(([s,k,d])=>[s,f('left_'+k,d),f('right_'+k,d)]));
 if(elec?.board){
  const pair=(n,k,u)=>[n,f(k),f(u)];
  table('supply',['节点','电压 V','电流 A'],[pair('电池端','pack_V','battery_A'),pair('5 V 轨','rail5_V','rail5_A'),pair('3.3 V 轨','rail33_V','rail33_A'),pair('舵机','servo_V','servo_A'),pair('摄像头','camera_V','camera_A')]);
  $('powerNote').textContent='风扇 '+f('fan_A',2)+' A  ·  板温 '+f('board_C',1)+' °C  ·  铜损 '+f('copper_W')+' W';
  $('openBoard').href='board.html#ms-'+Math.round(t*1000);boardLink.href=$('openBoard').href
 }
 $('power').textContent=elec?'母线 '+f('bus_V')+' V  ·  左右 PWM '+pct(x('left_duty'))+' / '+pct(x('right_duty')):'轮端力矩直接施加在后轮转轴。';
 table('imu',['信号','X','Y','Z'],['gyro_','accel_'].map((k,i)=>[i?'比力':'角速率',...['x','y','z'].map(d=>f(k+d))]));
 table('contact',['轮位','纵滑','横滑 mm/s','法向力 N'],W.map((k,i)=>[names[i],pct(x(k+'_slip_ratio')),num(x(k+'_side_mps')*1000,2),f(k+'_load_N',2)]));
 const warnings=[];
 W.forEach((k,i)=>{if(!x(k+'_load_N'))warnings.push(names[i]+'无载');else if(Math.abs(x(k+'_slip_ratio'))>=th.ratio||Math.abs(x(k+'_side_mps'))>=th.side_mps)warnings.push(names[i]+'瞬时越阈')});
 $('warning').textContent=warnings.join(' · ');
 plots.forEach(p=>{p.line.style.left=p.x(index)+'px';p.items.forEach((el,i)=>el.textContent=num(p.chan[i][index]*p.scale,Math.abs(p.scale)>1?2:4))})
}
function pause(){playing=false;cancelAnimationFrame(raf);$('play').textContent='播放'}
function seek(i){pause();index=clamp(Math.round(i),0,N-1);render()}
function animate(t){
 if(!playing)return;
 index=Math.min(N-1,base+Math.round((t-lastTime)*.001*Number($('rate').value)/D));render();
 if(index>=N-1)pause();else raf=requestAnimationFrame(animate)
}
function play(){
 if(playing){pause();return}
 if(index>=N-1)index=0;playing=true;base=index;lastTime=performance.now();$('play').textContent='暂停';raf=requestAnimationFrame(animate)
}
$('slider').max=N-1;$('slider').oninput=e=>seek(+e.target.value);$('play').onclick=play;
$('rate').onchange=()=>{base=index;lastTime=performance.now()};
$('window').onchange=e=>{span=+e.target.value;windowAt(index,true);render()};
$('prev').onclick=()=>seek(index-1);$('next').onclick=()=>seek(index+1);
document.addEventListener('keydown',e=>{
 if(e.target.closest('select,input'))return;
 if(e.key==='ArrowRight'||e.key==='ArrowLeft'){e.preventDefault();seek(index+(e.key==='ArrowRight'?1:-1)*(e.shiftKey?50:1))}
 if(e.key===' '&&!e.target.closest('button,a')){e.preventDefault();play()}
});
function jump(s,i){add($('marks'),'button','',s).onclick=()=>{seek(i);if(span)windowAt(index,true)}}
jump('起步',0);cross.forEach((q,i)=>jump(['计时开始','首圈结束','两圈结束'][i]||'过线',Math.ceil(q/D)));jump('车速峰值',m.top);
const times=W.map(k=>U[k].contact_ratio).filter(q=>q.t_s!=null).sort((a,b)=>Math.abs(b.value)-Math.abs(a.value));
if(times.length)jump('纵滑峰值',times[0].t_s/D);
const sideTimes=W.map(k=>U[k].lateral).filter(q=>q.t_s!=null).sort((a,b)=>Math.abs(b.value)-Math.abs(a.value));
if(sideTimes.length)jump('横滑峰值',sideTimes[0].t_s/D);
const gidx=m.sections.find(x=>x[1].includes('坡道'));if(gidx)jump('进入坡道',gidx[0]/D);
if(elec)jump('最低电压',series('bus_V').indexOf(series('bus_V').reduce((a,b)=>Math.min(a,b),Infinity)));
if(elec?.board)jump('电流峰值',series('battery_A').indexOf(series('battery_A').reduce((a,b)=>Math.max(a,b),-Infinity)));
if(m.gap?.length){
 const first=m.gap.filter(q=>!cross[1]||q[0]<cross[1]);
 for(const [t,mode,dock,relock] of first){
   const tag=({EXIT_LINE:'确认出口',TURN_BACK:'起舵',REACQUIRE:'回舵找入口',TRACK_ROAD:relock?'双边校正':'接回白路',OUTSIDE:dock?'入口拟合':'规划外绕'})[mode];
   if(tag)jump(tag,t/D)
 }
 link('raw','gap_trace.csv','断路推算 CSV')
}
jump('末次采样',N-1);
(elec?.board?[0,opts.findIndex(a=>a[0]==='供电电流'),1,4,5]:[0,1,4,5]).forEach(graph);
let timer;window.addEventListener('resize',()=>{clearTimeout(timer);timer=setTimeout(()=>{plots.forEach(paint);render()},80)});
const at=/^#ms-(\d+)$/.exec(location.hash);if(at)index=clamp(Math.round(+at[1]/1000/D),0,N-1);render();
})();
