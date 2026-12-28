'use strict';
const $=id=>document.getElementById(id), A=data.arr, S=data.summary, V=S.vision||S;
const replay=S.kind==='replay_only',N=A.frame_id.length,scale=Math.PI/180;
const current=$('index'), area=x=>data.area[x]||x,pilot=Object.keys(data.stages).length>0;
const empty=x=>x==null||!Number.isFinite(x);
const fmt=(x,k=2)=>empty(x)?'—':x.toFixed(k);
const signed=(x,k=2)=>empty(x)?'—':(x>0?'+':'')+fmt(x,k);
function create(parent,name,label,props={}){
 const item=document.createElement(name);
 if(label!=null)item.textContent=label;
 Object.assign(item,props);parent.appendChild(item);return item;
}
function file(parent,path,title){create(parent,'a',title,{href:path,className:'btn'});}
const verdicts={FINISHED:'完成训练',FAIL:'触发判罚',REVIEW:'须复核',PRACTICE:'局部练习',INCOMPLETE:'未完赛'};
const ends={TIME_LIMIT:'到达设定时长',NO_PROGRESS:'车辆停止移动',USER_QUIT:'手动结束',BOUNDARY:'越出场区或翻车',FAIL:'规则判罚',FINISHED:'终点过线'};
const reasons={CROSS_TURN:'十字未直行',PVC_IN_GAP:'在断路区压到非指定 PVC',CROSSINGS_NOT_CONFIRMED:'十字通行次数待核',PYLON_SEQUENCE_INCOMPLETE:'锥桶通行次序待核',PORTALS_NOT_CONFIRMED:'断路口次序待核',OUTSIDE_OR_OVERTURNED:'越界或倾覆',OUTSIDE_SIMULATED_ARENA:'离开训练场'};
function trans(text){return reasons[text]||(text.startsWith('OUTSIDE_CONE_')?'从锥桶 '+text.split('_').pop()+' 外侧绕行':text);}
const tags={ENTRY:'进入断口',EXIT:'驶离断口',STRIPE:'通过计时线',CROSS_STRAIGHT:'直过十字',CONE_INSIDE:'锥桶内侧',RING:'完成绕环',MISS_RING:'漏环 +30 s',REVIEW:'复核',WARN:'提醒',CONTACT:'接触',FAIL:'失败',FINISH:'完成',STOP_CHECK:'停车检查'};
ends.STOP_TIMEOUT='已过线，停车超时';tags.DRIVER_STOP='C 自主停稳';tags.DRIVER_MOVING='C 未停稳';
$('meta').textContent=replay?'固定输入回放   /   '+S.data:S.track+'    /    '+S.run.hz+' Hz    /    '+S.run.start;
$('name').textContent=S.source+' · '+(replay?'回放分析':data.mode[S.mode]||S.mode);
document.title=$('name').textContent+' · 曲径通幽';
const links=$('downloads');
file(links,data.table,'完整 CSV');
if(data.has_npz)file(links,'replay.npz','原始回放');
if(S.manual?.linked && data.has_labels)file(links,'labels.csv','标注 CSV');
if(S.manual && data.has_marks)file(links,'marked.png','标注图');
if(data.has_video)file(links,'drive.mp4','查看视频');
const vline=replay?'固定画面回放。速度和转角只表示 C 的请求，无法改变这条已录好的轨迹。':
 [verdicts[S.status],ends[S.end],S.completed_laps+' 圈',
 '通过计时线 '+S.stripe_s.length+' 次','罚时 '+S.penalty_s+' s',
 S.training_score_s!=null?'训练用时 '+fmt(S.training_score_s,3)+' s':'',
 S.contacts.length?'接触 '+S.contacts.join('、'):'未记录到碰障',
 ...S.failures.map(trans),...S.review.map(trans)].filter(Boolean).join('　·　');
$('status').textContent=vline;
if(!replay&&(['FAIL','REVIEW','INCOMPLETE'].includes(S.status)||S.end==='STOP_TIMEOUT'||S.contacts.length>0||S.penalty_s>0))$('status').className='note';
if(!replay&&S.config){
 const c=S.config,q=S.run;
 const opts=[c.mirror?'镜像':'原方向',c.borders?'有黑边':'无黑边',q.gate_mm?'门内宽高 '+q.gate_mm+' mm，缓坡 3 mm':c.gate?'教学宽门':'无门架',
   '宽 '+fmt(1000*c.width,0)+' mm','八字 R '+fmt(1000*c.eight_radius,0)+' mm','S 弯幅度 '+fmt(c.shift_s*1000,0)+' mm',
   '坡角 '+fmt(c.ramp_deg,1)+'°',c.bricks+' 砖，净距 '+fmt(1000*c.brick_gap,0)+' mm','照度系数 '+fmt(c.light,3),
   '相机高 '+fmt(c.height*1000,0)+' mm，俯角 '+fmt(c.pitch,1)+'°，竖向视场角 '+fmt(c.fovy,1)+'°'];
 const faults=[];
 if(q.latency)faults.push('延迟 '+q.latency+' 帧');
 if(q.drop_every)faults.push('每 '+q.drop_every+' 帧丢 1 帧');
 if(q.gain!=null&&q.gain!==1)faults.push('增益 ×'+q.gain);
 if(q.noise)faults.push('像素噪声 σ '+q.noise);
 if(q.blur)faults.push('模糊 σ '+q.blur+' px');
 if(q.shadow_band)faults.push('移动阴影');
 if(q.k1)faults.push('径向畸变 k1 '+q.k1);
 if(q.gyro_bias_dps)faults.push('陀螺零偏 '+signed(q.gyro_bias_dps)+'°/s');
 if(q.gyro_noise_dps)faults.push('角速度噪声 σ '+q.gyro_noise_dps+'°/s');
 if(q.wheel_scale!=null&&q.wheel_scale!==1)faults.push('轮速 ×'+q.wheel_scale);
 if(q.wheel_noise)faults.push('轮速噪声 σ '+q.wheel_noise+' m/s');
 if(q.blackout_at!=null)faults.push(q.blackout_at+' s 起黑屏 '+q.blackout_for+' s');
 $('settings').hidden=false;
 $('setupCaption').textContent='场地与传感器条件'+(q.course_seed!=null?' · 场地种子 '+q.course_seed:'')+(faults.length?' · '+faults.length+' 项扰动':'');
 $('simSettings').textContent=opts.join('，')+'。'+(faults.length?faults.join('，')+'。噪声种子 '+q.seed+'。':'');
 if(q.course_seed!=null||faults.length)$('settings').open=true;
}
const pairs=[['采样次数',V.samples.toLocaleString()],['有效输出率',fmt(V.valid_pct,1)+'%'],['可比样本数',V.comparable.toLocaleString()],['图像残差 P95',fmt(V.abs_px_p95)+' px']];
pairs.forEach(([title,value])=>create(create($('kpis'),'div',title),'strong',value));
$('context').textContent='有效输出由 C 标记。参考投影取拍照时刻的预期行驶分支，不考虑遮挡。'+
 (replay?'外部实拍图片没有投影标签。':(S.mode==='shadow'?'本次由已知路线的参考驾驶控制，成绩不能归给视觉程序。':S.mode==='manual'?'本次由键盘控制。':S.mode==='map'?'参考程序预先存有标准地图。':'本次使用 C 的行驶请求。')+
 ' 后轴绝对横偏 P95 为 '+fmt(S.route.p95_abs_lateral_mm)+' mm。'+(S.route.ref_changes?'参考分支切换 '+S.route.ref_changes+' 次，请复核几何误差。':''));
if(pilot)$('context').textContent+=' 该例通常在绕环和蓝布导航时主动停用中线。橙段包含计划内的接管时段。';
if(replay&&V.by_area.external){
 const raw=S.imported;
 const parts=['这是从文件读取的固定输入。'];
 if(raw){
   parts.push('读取 '+raw.images_read+' 张原图，重复使用 '+raw.duplicates+' 次，画面编号跳过 '+raw.skipped_ids+' 个。');
   parts.push(raw.recorded_sensors?'采用记录中的时间戳、轮速和陀螺仪。':'使用 '+raw.nominal_hz+' Hz 合成时钟，其他传感器置零。');
   if(raw.gray_samples)parts.push('其中 '+raw.gray_samples+' 次使用单色输入，RGB 为复制的灰度值。');
   if(!S.manual)parts.push(raw.labels?'有 '+raw.labels+' 行外部标注。只比较前瞻行有标注且 C 输出有效的点。':'无标注，不计算像素残差。');
 }else parts.push('使用 30 Hz 合成时钟，传感器置零。无标注，不计算像素残差。');
 $('context').textContent=parts.join('');
 configsLabel();
}
if(S.manual){
 const m=S.manual;
 $('context').textContent=(V.by_area.external?$('context').textContent:'固定输入回放。')+
  '只使用另给的 '+m.samples+' 个采样、'+m.rows+' 行标注。忽略原有投影。C 的前瞻行匹配 '+V.projected_samples+' 次，其中 '+V.comparable+' 次有有效输出。缺失、拒用和无标注都不计作零误差。';
 configsLabel();
}
function configsLabel(){
 for(const node of document.querySelectorAll('figcaption,th,#snapshots p,#breakdownIntro')){
   if(!node.childElementCount)node.textContent=node.textContent.replaceAll('参考投影','外部标注');
 }
 $('source').alt='读取的未叠加标记图像';
 $('lines').alt='C 输出的左右边和估计中点'+(V.projected_samples?'，紫色表示可用的外部标注':'');
 if(!V.projected_samples)$('lines').nextElementSibling.textContent='蓝为左边，红为右边，绿为中线。无外部标注。';
}
if(!replay && S.end==='FINISHED' && !S.driver_stop)$('context').textContent+=' 过线后由仿真器制动。';
if(!replay && S.route.wheel_support){
 const w=S.route.wheel_support;
 $('context').textContent+=' 以 '+w.step_ms+' ms 步长检查了 '+w.steps.toLocaleString()+' 个物理步。'+
 (w.missing_steps?'有 '+w.missing_steps+' 步未检测到三轮同时接地，最长连续 '+w.max_contiguous_ms+' ms。':'每一步均检测到三轮接地。');
}
let index=0,key='vision',localView=false,first=0,last=N-1;
current.max=N-1;
const configs={
 vision:['C 的偏差',V.by_area.external||S.manual?'外部标注':'几何投影','px',A.error_px,V.projected_samples?A.target_px:null],
 body:['后轴横偏','', 'mm',A.lateral_mm,null],
 steer:['C 请求','实际转角','°',A.request_rad.map(x=>x/scale),A.steer_deg],
 speed:['C 请求','车体速度','m/s',A.request_mps,A.speed_mps]
};
const retTab=$('tabs').querySelector('[data-key=inertial]');
if(A.inertial_y_m){
 retTab.hidden=false;
 configs.inertial=['里程计横移','起点估计的两道间距','m',A.inertial_y_m,A.portal_spacing_m];
 let end=0,joins=0;
 for(let i=0;i<N;i++){
   let label='';
   if(A.end_hits[i]===4&&A.end_hits[i-1]!==4)label='第 '+(++end)+' 次出口检查';
   if(A.flags[i]&(1<<23))label='第 '+(++joins)+' 次入口校正';
   if(label)create($('returnLinks'),'button',label).onclick=()=>{retTab.click();zoomTo(true,i);anchor(i,false);};
 }
}
const tabFor=name=>$('tabs').querySelector('[data-key='+name+']');
function transitions(name,visible,caption){
 let n=0;
 for(let i=0;i<N;i++){
  if(!visible(i)||(i>0&&visible(i-1)))continue;
  if(++n>8)break;
  create($('terrainLinks'),'button',caption+' '+n).onclick=()=>{
   tabFor(name).click();zoomTo(true,i);anchor(i,false);
  };
 }
}
if(A.nose_deg && A.slope_mode.some(Boolean)){
 tabFor('near').hidden=tabFor('nose').hidden=false;
 const active=i=>!!(A.flags[i]&(1<<24));
 configs.near=['近场行 107','原前瞻行 87','px',A.error_px.map((e,i)=>active(i)?e:null),A.far_error_px.map((e,i)=>active(i)?e:null)];
 configs.nose=['C 估计','模型实际','°',A.nose_deg,A.pitch_deg?.map(v=>-v)];
 transitions('near',active,'近场接管');transitions('nose',i=>A.slope_mode[i]===2,'下坡');
}
if(A.home_active && A.home_active.some(Boolean)){
 tabFor('home').hidden=false;
 configs.home=['双边估计','模型实际','mm',A.home_y_m.map(v=>empty(v)?null:1000*v),
   A.y_m?.map((y,i)=>A.home_active[i]||A.home_rows[i]?1000*y:null)];
 transitions('home',i=>A.home_active[i],'长断路找入口');
}
function atTime(t){
 let lo=0,hi=N-1;
 while(hi>lo){const mid=Math.floor((lo+hi)/2);if(A.now_us[mid]<t)lo=mid+1;else hi=mid;}
 if(lo>0&&Math.abs(A.now_us[lo-1]-t)<Math.abs(A.now_us[lo]-t))lo--;
 return lo;
}
function zoomTo(enabled,i){
 localView=enabled&&A.now_us[N-1]-A.now_us[0]>3000000;
 $('zoom').hidden=A.now_us[N-1]-A.now_us[0]<=3000000;
 $('zoom').setAttribute('aria-pressed',String(localView));
 $('zoom').textContent=localView?'返回全程':'放大当前 3 秒';
 first=0;last=N-1;
 if(localView){
   const t=Math.max(A.now_us[0],Math.min(A.now_us[N-1]-3000000,A.now_us[i]-1500000));
   first=Math.min(atTime(t),i);last=Math.max(atTime(t+3000000),i);
 }
}
zoomTo(false,0);
$('zoom').onclick=()=>{zoomTo(!localView,index);draw();};
function anchor(i,scroll=true){
 if(i<0)return;
 if(localView)zoomTo(true,i);
 select(i);
 if(scroll)$('trace').scrollIntoView({block:'start'});
}
function extremum(key,arr){
 let best=-1,peak=-1;
 if(arr)arr.forEach((n,i)=>{if(!empty(n)&&Math.abs(n)>peak){peak=Math.abs(n);best=i;}});
 $(key).disabled=best<0;$(key).onclick=()=>anchor(best,false);
}
extremum('maxerr',A.residual_px);extremum('maxbody',A.lateral_mm);
$('maxbody').hidden=replay;
const firstStop=A.request_stop.findIndex(x=>x!==0);
$('firststop').disabled=firstStop<0;$('firststop').onclick=()=>anchor(firstStop,false);
let longest=0,loss=-1,run=0;
A.valid.forEach((x,i)=>{run=x?0:run+1;if(run>longest){longest=run;loss=i-run+1;}});
$('lost').disabled=loss<0;$('lost').onclick=()=>anchor(loss,false);
$('lost').textContent='最长无偏差段 · '+V.longest_invalid_samples+' 次';
const plot=$('plot'),ctx=plot.getContext('2d');
let box={};
function draw(){
 const w=plot.clientWidth,h=plot.clientHeight;
 if(!w)return;
 const px=Math.min(2,window.devicePixelRatio||1);
 plot.width=w*px;plot.height=h*px;ctx.scale(px,px);
 const [leg1,leg2,unit,a,b]=configs[key];
 $('legA').textContent='━ '+leg1+' / '+unit;
 $('legB').textContent=b?'┄ '+leg2:'';
 let m=.1,nonnegative=key==='speed';
 for(const ys of [a,b])if(ys)for(let j=first;j<=last;j++)if(!empty(ys[j])){
    if(ys[j]<-.002)nonnegative=false;
    m=Math.max(m,Math.abs(ys[j]));
 }
 const tick=Math.pow(10,Math.floor(Math.log10(m))-1);
 m=Math.ceil(m/tick)*tick;
 const x0=54,y0=15,x1=w-9,y1=h-36,t0=A.now_us[first],dt=Math.max(1,A.now_us[last]-t0);
 const single=first===last;
 const x=i=>single?(x0+x1)/2:x0+(A.now_us[i]-t0)/dt*(x1-x0),y=v=>y0+(nonnegative?1-v/m:.5-v/(2*m))*(y1-y0);
 const css=getComputedStyle(document.documentElement),color=n=>css.getPropertyValue(n);
 box={x0,x1,t0,dt};
 ctx.font='12px "Microsoft YaHei", sans-serif';ctx.textBaseline='middle';ctx.textAlign='right';ctx.lineWidth=1;
 for(let j=-2;j<=2;j++){
   const v=nonnegative?m*(j+2)/4:m*j/2, yy=y(v);ctx.beginPath();ctx.strokeStyle=color(v===0?'--sub':'--line');ctx.moveTo(x0,yy);ctx.lineTo(x1,yy);ctx.stroke();
   ctx.fillStyle=color('--sub');ctx.fillText(fmt(v,m<4?2:m<40?1:0),x0-8,yy);
 }
 ctx.fillStyle=color('--orange');
 for(let i=first;i<=last;i++)if(!A.valid[i])ctx.fillRect(single?x0:x(i),y1+3,single?x1-x0:Math.max(1,(i===last?x1:x(i+1))-x(i)),5);
 const ticks=w<400?2:4;
 ctx.fillStyle=color('--sub');
 if(single){
   ctx.textAlign='center';
   ctx.fillText('单帧  '+fmt(t0/1e6,3)+' s',x(first),y1+23);
 }
 for(let j=0;!single&&j<=ticks;j++){
   ctx.textAlign=j===0?'left':j===ticks?'right':'center';
   ctx.fillText(fmt((t0+dt*j/ticks)/1e6,dt<1e7?2:1)+'s',x0+(x1-x0)*j/ticks,y1+23);
 }
 for(const [ys,col,dash] of [[b,'--purple',[5,3]],[a,'--action',[]]]){
   if(!ys)continue;
   ctx.strokeStyle=color(col);ctx.lineWidth=1.7;ctx.setLineDash(dash);
   ctx.beginPath();let on=false;
   for(let j=first;j<=last;j++){
     if(empty(ys[j])){on=false;continue;}
     if(on)ctx.lineTo(x(j),y(ys[j]));else ctx.moveTo(x(j),y(ys[j]));
     on=true;
   }
   ctx.stroke();
   if(!empty(ys[index])){
     ctx.beginPath();ctx.arc(x(index),y(ys[index]),4,0,Math.PI*2);ctx.fillStyle=color(col);ctx.fill();
   }
 }
 ctx.setLineDash([]);ctx.lineWidth=1.4;ctx.strokeStyle=color('--ink');
 ctx.beginPath();ctx.moveTo(x(index),y0);ctx.lineTo(x(index),y1+8);ctx.stroke();
}
function select(i){
 index=Math.max(0,Math.min(N-1,i));current.value=index;i=index;
 if(localView && (i<first||i>last))zoomTo(true,i);
 $('now').textContent=fmt(A.now_us[i]/1e6,3)+' s　·　帧 '+A.frame_id[i]+'　·　'+area(A.area[i]);
 let list=[
 ['帧龄',fmt(A.age_ms[i],1)+' ms'],
 ['前瞻行 / 阈值',A.look[i]+' / '+(A.threshold[i]<0?'—':A.threshold[i])],
 ['左边 / 右边',[A.left[i],A.right[i]].map(v=>v<0?'—':v).join(' / ')],
 ['偏差',A.valid[i]?signed(A.error_px[i])+' px':'未采用'],
 ['置信度',A.valid[i]?fmt(A.confidence[i]):'—'],
 ['参考 / 残差',signed(A.target_px[i])+' / '+signed(A.residual_px[i])],
 ['C 请求',A.request_stop[i]?'停车':fmt(A.request_mps[i])+' m/s'],
 ['C 请求舵角',signed(A.request_rad[i]/scale,1)+'°']
 ];
 if(!replay)list.push(['实发 / 当前速度',fmt(A.command_mps[i])+' / '+fmt(A.speed_mps[i])],
 ['实际舵角',signed(A.steer_deg[i],1)+'°'],['后轴横偏',signed(A.lateral_mm[i],1)+' mm']);
 const flags=['斑马','砖','宽','截边','疑似断路'].filter((s,k)=>A.flags[i]&(1<<k));
 list.push(['候选',flags.length?flags.join(' · '):'—']);
 if(pilot)list.push(['程序阶段',data.stages[A.flags[i]]]);
 if(['finish.c','entry.c','calibrated.c','relock.c','grade.c','home.c','terrain.c','door.c','door_low.c','board_gray.c'].includes(S.source)){
   const waiting=A.flags[i]&((1<<14)|(1<<21));
   list.push(['已确认的斑马线',waiting?'—':(A.flags[i]>>>16)&3]);
 }
 if(A.inertial_y_m){
   $('returnInfo').hidden=false;
   const dy=A.return_dy_m[i]*1000,dx=A.return_dx_m[i]*1000;
   const test=A.end_hits[i]===4&&A.end_hits[i-1]!==4;
   const update=A.flags[i]&(1<<23);
   const outside=A.pilot_mode[i]===8;
   const msg=test&&outside?'出口已连续确认 4 帧，沿长断路外绕。此处跳过短断路的横纵向误差检查。':
      test?'出口已连续确认 4 帧。横向差 '+signed(dy,1)+' mm，限 160 mm。纵向差 '+signed(dx,1)+' mm，限 220 mm。'+
      (A.pilot_mode[i]===9?'本次放弃掉头，进入停车保护。':'进入短断路回转。'):
      outside?'正在外绕。观察车头能否及时找到入口两侧。':
      update?'用两侧实测边缘重新估计入口位姿。此时横移相对入口中线计算。':
      A.flags[i]&(1<<21)?'车库静止采样，等待校零。':'只在短断路出口连续确认 4 帧时比较两道间距和横移。';
   $('returnText').className=(test&&A.pilot_mode[i]===9?'note':'hint')+' pad';
   $('returnText').textContent=msg+' 当前零偏估计 '+signed(A.imu_offset_dps[i],4)+'°/s，横移 '+signed(A.inertial_y_m[i],3)+' m'+
      (outside||!A.portal_spacing_m[i]?'。':'，间距 '+signed(A.portal_spacing_m[i],3)+' m。')+
      (A.end_m[i]>0?' 图像测距 '+fmt(A.end_m[i],3)+' m，连续确认 '+A.end_hits[i]+' 帧。':'');
   if(test)list.push(['出口检查',A.pilot_mode[i]===9?'保护停车':A.pilot_mode[i]===8?'外绕':'掉头']);
 }
 if($('terrainLinks').childElementCount){
   $('terrainInfo').hidden=false;
   let msg='点下方按钮跳到判断开始处。留空表示该帧没有通过筛选。';
   if(A.nose_deg){
     list.push(['车头仰角估计',signed(A.nose_deg[i],1)+'°']);
     if(A.flags[i]&(1<<24)){
      const good=!empty(A.error_px[i]);
      msg='坡道近场判断。第 87 行附近的原估计 '+signed(A.far_error_px[i])+' px。'+
       (good?'改用第 107 行附近双边 '+signed(A.error_px[i])+' px。':'近场双边不足，暂时保向。')+
       '两处观察距离不同。请分别对照各自前瞻行的参考值。';
     }
   }
   if(A.home_active && (A.home_active[i]||A.home_rows[i])){
     msg=A.home_rows[i]?'入口双边有 '+A.home_rows[i]+' 行参与拟合，估计后轴横向位置 '+signed(A.home_y_m[i]*1000,1)+' mm，相对航向 '+signed(A.home_angle_deg[i],1)+'°。':'本帧没有新双边测量，短时由轮速和陀螺仪外推。';
     msg+=A.home_active[i]?' 正在沿入口中线对正。':' 等待连续证据。';
     if(A.y_m)list.push(['入口相对横移',signed(A.y_m[i]*1000,1)+' mm']);
   }
   $('terrainText').textContent=msg;
 }
 const info=$('picked');info.replaceChildren();create(info,'h3',area(A.area[i]));
 list.forEach(([k,v])=>{const div=create(info,'div');create(div,'span',k);create(div,'span',v);});
 $('prev').disabled=i===0;$('next').disabled=i===N-1;
 if(data.snaps.length)nearestShot();
 draw();
}
for(const b of $('tabs').children){
 if(replay&&b.dataset.key==='body'){b.hidden=true;continue;}
 b.onclick=()=>{key=b.dataset.key;for(const btn of $('tabs').children)btn.setAttribute('aria-pressed',String(btn===b));draw();};
}
$('tracehint').textContent=(N===1?'只有一张图，圆点表示该帧的输出。':data.stride>1?'长记录每 '+data.stride+' 个样本显示一次。完整统计看 CSV。':'点击曲线或拖动滑杆。')+
 ' 前瞻行的参考列取 94。'+(V.projected_samples?'图像残差为 C 输出减参考。':'没有参考值，无法计算图像残差。')+
 '留空表示无对应测量。'+(replay?'':' 后轴横偏按预期路线计算，断路区对照的是练习路线。');
function point(e){const f=Math.max(0,Math.min(1,(e.clientX-plot.getBoundingClientRect().left-box.x0)/(box.x1-box.x0)));select(atTime(box.t0+f*box.dt));}
plot.onpointerdown=e=>{plot.setPointerCapture(e.pointerId);point(e);};
plot.onpointermove=e=>{if(plot.hasPointerCapture(e.pointerId))point(e);};
current.oninput=()=>select(Number(current.value));$('next').onclick=()=>select(index+1);$('prev').onclick=()=>select(index-1);
window.addEventListener('resize',draw);
Object.entries(V.by_area).forEach(([name,d])=>{
 const row=create($('breakdown'),'tr');const btn=create(create(row,'td'),'button',area(name));const first=A.area.indexOf(name);
 btn.disabled=first<0;btn.onclick=()=>anchor(first);
 [d.samples,fmt(d.valid_pct,1)+'%',d.projected_samples,d.comparable,fmt(d.abs_px_p50),fmt(d.abs_px_p95)].forEach(q=>create(row,'td',q));
});
let visibleShot=-1;
function nearestShot(){
 const t=A.now_us[index];
 let k=0;
 for(let j=1;j<data.snaps.length;j++)
   if(Math.abs(data.snaps[j][1]-t)<Math.abs(data.snaps[k][1]-t))k=j;
 $('which').value=String(k);shot(k,true);
}
function shot(k,nearest){
 const [id,t,label]=data.snaps[k],base='frames/'+encodeURIComponent(id);
 const diff=t-A.now_us[index];
 $('snaptime').classList.toggle('other',!!diff);
 const relation=diff?(nearest?'最近的已存截图':'手选截图')+'，比曲线选点'+(diff<0?'早':'晚')+fmt(Math.abs(diff)/1e6,3)+' s':'与曲线为同一次采样';
 $('snaptime').textContent=fmt(t/1e6,3)+' s　·　'+label+'　·　'+relation;
 if(k===visibleShot)return;
 visibleShot=k;
 $('source').src=base+'.png';$('lines').src=base+'_lines.png';
 const n=$('files');n.replaceChildren();
 create(n,'button','定位到曲线').onclick=()=>anchor(atTime(t));
 for(const [s,text] of [['.pgm','PGM'],['.png','原图'],['_rows.csv','逐行数据']])file(n,base+s,text);
}
if(data.snaps.length){
 $('snapshots').hidden=false;
 $('near').hidden=false;
 $('near').onclick=()=>{nearestShot();$('snapshots').scrollIntoView({block:'start'});};
 data.snaps.forEach(([id,t,label],k)=>create($('which'),'option',fmt(t/1e6)+' s　'+label,{value:k}));
 $('which').onchange=()=>shot(Number($('which').value),false);
}
if(S.events?.length){
 $('events').hidden=false;
 S.events.forEach(e=>{
   const msg=fmt(e.time,2)+' s　'+(tags[e.event]||e.event)+' '+trans(e.detail||'');
   create($('eventlist'),'button',msg).onclick=()=>anchor(atTime(e.time*1e6));
 });
}
if(S.driver_stop){
 const d=S.driver_stop;
 $('parking').hidden=false;
 $('stopresult').className='pad '+(d.stopped?'hint':'note');
 $('stopresult').textContent=d.crossed?
  (d.stopped?'C 已自主停稳。':'C 未在检查窗口内停稳。')+'末次过线后 '+fmt(d.after_s,3)+' s，后轴相对斑马线中心 '+signed(d.offset_mm,1)+' mm，车速 '+fmt(d.speed_mps,4)+' m/s。计时在过线时结束，停车单独检查。':
  '车辆未完成规定的过线次数，停车检查未启动。';
 function go(txt,i){
   create($('stoplinks'),'button',txt).onclick=()=>{$('tabs').querySelector('[data-key=speed]').click();zoomTo(true,i);anchor(i);};
 }
 for(const z of d.confirmed||[])go('第 '+z.count+' 次识别 · #'+z.frame,atTime(z.time*1e6));
 if(d.crossed)go('裁判计时结束',atTime(S.stripe_s[S.stripe_s.length-1]*1e6));
 go('最后一帧',N-1);
}
$('tabs').firstElementChild.click();select(0);
function toFrame(){
 const target=/^#frame-(\d+)$/.exec(location.hash);
 if(!target)return;
 const i=A.frame_id.indexOf(Number(target[1]));
 if(i>=0){
   if(A.inertial_y_m&&(A.end_hits[i]===4||(A.flags[i]&(1<<23))))retTab.click();
   if(configs.near&&(A.flags[i]&(1<<24)))tabFor('near').click();
   if(configs.home&&A.home_active[i])tabFor('home').click();
   if(S.driver_stop?.crossed && A.now_us[i]/1e6>S.stripe_s[S.stripe_s.length-1]-2)$('tabs').querySelector('[data-key=speed]').click();
   zoomTo(true,i);anchor(i);
 }
}
toFrame();window.addEventListener('hashchange',toFrame);

