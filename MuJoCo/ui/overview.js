'use strict';
const $=id=>document.getElementById(id),R=data.results,make=(p,tag,msg,props={})=>{
 const n=document.createElement(tag);if(msg!=null)n.textContent=msg;Object.assign(n,props);p.append(n);return n;
};
const fmt=(x,p=2)=>x==null?'—':Number(x).toFixed(p);
const signed=x=>x==null?'—':(x>0?'+':'')+fmt(x);
const percent=x=>fmt(x,1)+'%';
const table=(body,fields)=>{const row=make($(body),'tr');for(const f of fields)make(row,'td',f);return row;};
const link=(p,url,title)=>make(p,'a',title,{href:url});
const openAnalysis=(row,folder,title)=>link(make(row,'td'),'reports/'+folder+'/index.html',title+' ↗');
const desc={
 ring_entry:'入口 42 cm 处是斑马线，1.25 m 处进右环。近处条纹和远处岛心会同时入画。此处换成 entry.c 驾驶。',
 standard:'标准练习场覆盖直道、弯道、S 弯、坡道、砖阵、单环、十字、八字、锥桶、斑马线和一处双断口。图中车辆从左下角出发。',
 compact:'缩短各元素之间的连接直道，八字半径取 50 cm。主赛道接近预赛尺度，左侧另留发车和回转区域。',
 edged:'黑色边缘、较低光照和 11 cm 的砖间净距同时出现。参考驾驶先绕右环，再绕左环。入口启用教学门架。',
 mirror:'场地沿车库方向翻转。砖阵数量、八字半径和 S 弯幅度都变了，适合检查方向符号。',
 detour:'从 3.38 m 外出发。两个断口的最短连线穿过多段 PVC。绿线先往外绕，再沿蓝布回到入口。',
 ring_exit:'先遇到八字，最后才是单环。环岛与直道的白色并集结束后，距 2 号口只剩约 26 cm，适合测出环和断口检测的切换。'
};
let active='standard';
function layout(k){
 active=k;
 $('supportNote').hidden=k!=='detour';
 const line=$('path').checked,m=data.links[k],folder=k==='ring_entry'?'entry':data.pilot[k],r=R[folder];
 for(const b of $('layouts').children)b.setAttribute('aria-pressed',String(b.dataset.key===k));
 $('map').src=$('full').href='reports/media/'+k+(line?'_path':'')+'.jpg';
 $('annotation').textContent=line?'绿线为第一圈后轴实测轨迹，黄点为两个断口。'+(k==='detour'?'橙色虚线是会压到其他路段的错误捷径。':'')+'车载相机看不到这些标记。':'模型俯视图，未叠加轨迹和方向标记。';
 $('layoutInfo').textContent=desc[k]+' 路宽 '+Math.round(m.w*100)+' cm，红砖 '+m.bricks+' 块。按参考中心线走一圈约 '+fmt(m.travel,1)+' m，含蓝布上的 '+fmt(m.gap,1)+' m。';
 $('phase').textContent=r.source+'　·　'+r.completed_laps+' 圈　·　训练用时 '+fmt(r.training_score_s)+' s　·　罚时 '+r.penalty_s+' s　·　碰障 '+r.contacts.length+' 个';
 $('xml').href='scenes/'+k+'/track.xml';$('analysis').href='reports/'+folder+'/index.html';
}
const ringCount=r=>r.events.filter(e=>e.event==='RING').length;
for(const b of $('layouts').children){
 b.onclick=()=>layout(b.dataset.key);
 if(b.dataset.key==='ring_entry')continue;
 const folder=data.pilot[b.dataset.key],r=R[folder];
 openAnalysis(table('tracks',[b.textContent,fmt(r.training_score_s,3),ringCount(r),r.penalty_s,r.contacts.length,fmt(r.route.p95_abs_lateral_mm),r.route.wheel_support.total_missing_ms]),folder,'查轨迹');
}
$('path').onchange=()=>layout(active);layout(active);

const hints={
 f00488:'单边法本帧把直道方向当作绕环方向。路应向左，却给了向右的偏差。环口需要结合所处阶段和历史方向选边，不能见到一条边就内移半个路宽。',
 f00239:'砖块遮挡了部分白路，基础扫线把砖边当成路沿。试着先区分砖与蓝布，同时保留独立的障碍物标记。',
 '00_start':'车库和入口之间是蓝布。应先判断入口的身份和方向，近处缺少双边时不能随便给出直行指令。',
 '01_zebra':'同一行连续多次黑白跳变。普通扫线容易在条纹上停下来，计圈还需要时序防重。',
 '02_ramp':'坡面改变前瞻距离。固定路宽表和水平地面投影在这里都可能产生系统误差。',
 '03_crest':'越过坡顶时，后面的道路可能被挡住。俯仰角改变也会让同一行对应不同的地面距离。',
 '04_bricks':'将红色区域临时合并进可见路面可以辅助估计路宽。障碍物仍有实体体积，控制层要另算车宽与安全余量。',
 '05_turn':'转弯时，远端的一侧路沿会离开图像。试着比较地面法线偏移和直接在图像里平移的差异。',
 '06_single':'直道与圆环相切。入口既可能看见直行白路，也可能看见向侧面展开的白路。',
 '07_s':'同一帧里近处和远处可能向不同方向弯。尝试同时观察多行，而非只调一个追踪点。',
 '08_cross':'横向白路看着很宽。先保持进入十字前的方向，寻找对面的出口。',
 '09_eight':'选择绕左环或右环需要单独决策。不能把开口处最宽的白色区域当成唯一答案。',
 '10_switch':'记录累计转角和已绕的环，避免反复进入同一环。左右顺序可以选择。',
 '11_exit':'路面突然终止不是普通拐弯。比较终止边缘、俯仰角和历史帧，防止把坡顶当成断口。',
 '12_gap':'空地上没有道路中线可对照。此时用可靠的其他定位信息保持方向，或者减速停车。',
 '13_return':'重入前检查入口方向、宽度、连续帧和避障通道。见到白色并不充分。'
};
const cases=$('cases');
data.photos.forEach((x,i)=>make(cases,'option',x.title,{value:i}));
function showPair(k){
 const p=data.photos[(k+data.photos.length)%data.photos.length],a=p.values[0];
 cases.value=String(data.photos.indexOf(p));
 $('frameTitle').textContent='标准场　/　参考驾驶　·　帧 '+a.frame_id+'　·　'+fmt(a.now_us/1e6,3)+' s　·　前瞻行 '+a.look+'　·　向右为正';
 const host=$('photos');host.replaceChildren();
 for(let i=-1;i<2;i++){
  const d=p.values[Math.max(0,i)],box=make(host,'figure'),cap=make(box,'figcaption');
  const url='reports/'+p.files[Math.max(0,i)]+(i<0?'.png':'_lines.png');
  const title=i<0?'相机原图':i===0?'基础扫线　user.c':'单边估计　edges.c';
  const zoom=make(box,'a',null,{href:url});make(zoom,'img',null,{src:url,alt:title});box.appendChild(cap);
  make(cap,'b',title);
  const text=i<0?(a.target_px!=null?'参考偏差 '+signed(a.target_px)+' px':'无可比投影'):!d.valid?'本帧无有效偏差':
    '输出 '+signed(d.error_px)+' px　'+(d.residual_px!=null?'残差 '+signed(d.residual_px):'无可比投影');
  make(cap,'span',text);
 }
 $('pairHint').textContent=hints[p.key];
 const files=$('frameLinks');files.replaceChildren();
 if(p.lab)link(files,'../../从这里开始.html#lab/sim/'+p.lab,'在实验室重算').className='btn primary';
 link(files,'reports/'+p.files[0]+'.pgm','原始 PGM').className='btn';
 link(files,'reports/'+p.files[0]+'_rows.csv','基础逐行 CSV').className='btn';
 link(files,'reports/'+p.files[1]+'_rows.csv','单边逐行 CSV').className='btn';
}
$('before').onclick=()=>showPair(+cases.value-1);$('after').onclick=()=>showPair(+cases.value+1);cases.onchange=()=>showPair(+cases.value);
showPair(0);
$('metricIntro').textContent='同一段 '+data.total.toLocaleString()+' 帧双圈录像，两份 C 程序各自输出有效的样本不同。取两者同时有效且有投影的 '+data.common.n.toLocaleString()+' 帧再比较，可减少样本选择的影响。P95 取绝对图像残差的第 95 百分位。';
['replay_baseline','replay_edges'].forEach((key,i)=>{
 const v=R[key];openAnalysis(table('allResults',[v.source,percent(v.valid_pct),v.comparable,fmt(v.abs_px_p95,3),fmt(data.common.p95[i],3)]),key,'按时间检查');
});
for(const [k,v] of Object.entries(R.replay_baseline.by_area)){
 const w=R.replay_edges.by_area[k];table('regions',[data.area[k]||k,v.samples,percent(v.valid_pct),percent(w.valid_pct),fmt(v.abs_px_p95),fmt(w.abs_px_p95)]);
}
const video=$('movie');
const description={
 entry:'entry.c 在看到斑马线时同时寻找封闭岛心。首圈与次圈都进入右环，第三次接近斑马线后自主减速停车。第 54 帧的改动和原版失败轨迹见下方。',
 pilot_30:'pilot.c 根据车载图像识别路沿、岛心和断口。蓝布上按估计的两道间距掉头。阶段名由程序上报，紫色参考线仅供观察。',
 pilot_detour:'长断路的两个口朝向相同。pilot.c 用这一圈轮速和 IMU 推算出的行驶轨迹检查外侧通道，绕开其他白路，未使用门架的方位信号。',
 map_30:'map_demo.c 预存了标准场路径。行驶中用编码器、陀螺仪和路沿修正位置。这个对照程序只适用于预先量过的场地。'
};
function pickMovie(key){
 const r=R[key],url='reports/'+key+'/drive.mp4';
 video.pause();video.onloadedmetadata=null;
 if(video.getAttribute('src')!==url){
   video.poster='reports/media/movie_'+key+'.jpg';video.src=url;video.load();
 }
 $('mp4').href=url;$('driver').textContent=description[key];$('cueList').replaceChildren();
 for(const button of $('movies').children)button.setAttribute('aria-pressed',String(key===button.dataset.key));
 $('movieText').textContent='30 Hz 跑完 '+r.completed_laps+' 圈，共绕环 '+ringCount(r)+' 次。训练用时 '+fmt(r.training_score_s,2)+' s，罚时 '+r.penalty_s+' s，接触障碍物 '+r.contacts.length+' 个。';
 data.jumps[key].forEach(([title,t])=>{
  const b=make($('cueList'),'button',title);
  b.onclick=()=>{
   const target=t/r.run.video_rate,seek=()=>{video.onloadedmetadata=null;video.currentTime=Math.min(target,video.duration-.05);video.pause();};
   if(video.readyState>0)seek();else{video.onloadedmetadata=seek;video.load();}
   for(const button of $('cueList').children)button.setAttribute('aria-pressed',String(button===b));
  };
 });
}
for(const b of $('movies').children)b.onclick=()=>pickMovie(b.dataset.key);
pickMovie('pilot_30');
video.onplay=()=>{for(const b of $('cueList').children)b.removeAttribute('aria-pressed');};
function entrance(k){
 const old=k==='entry_original',r=R[k];
 for(const b of $('entrance').children)b.setAttribute('aria-pressed',String(b.dataset.key===k));
 $('entrymap').src='reports/media/ring_entry'+(old?'_skip':'')+'_path.jpg';
 $('entrylink').href='reports/'+k+'/index.html#frame-54';
 $('entryresult').className=(old?'note':'hint')+' pad';
 $('entryresult').textContent=(old?'原版在出现条纹时暂停找环，第一、二圈各漏一次单环。':'新版同时查条纹和岛心。第 54 帧收到第 4 次右环证据，开始减速接近切点。')+
  '共绕环 '+ringCount(r)+' 次，罚时 '+r.penalty_s+' s。两圈用时 '+fmt(r.elapsed_s,3)+' s，加罚后 '+fmt(r.training_score_s,3)+' s。';
}
for(const b of $('entrance').children)b.onclick=()=>entrance(b.dataset.key);
entrance('entry_original');
for(const key of ['pilot_30','pilot_50','map_30','map_50']){
 const x=R[key];
 openAnalysis(table('fullRace',[x.source+'  '+x.run.hz+' Hz',x.stripe_s.map(v=>fmt(v,3)).join(' / '),fmt(x.training_score_s,3),fmt(x.route.p95_abs_lateral_mm),x.contacts.length]),key,'看曲线');
}
for(const [key,caption] of [['pilot_30','基准 · 29 cm / 29°'],['mono_30','只使用灰度图、轮速和惯导'],['lagged','延迟 2 帧、每 9 帧丢 1 帧、加噪和模糊'],['faded','移动阴影、加噪、降增益和模糊'],['old_cal','32 cm / 33° · 沿用旧标定'],['new_cal','32 cm / 33° · 更新标定']]){
 const x=R[key];
 openAnalysis(table('variants',[caption,x.status==='FINISHED'?'完成两圈':'未完赛',ringCount(x),percent(x.vision.valid_pct),fmt(x.training_score_s,3)]),key,'看细节');
}
const stopKeys={standard:'标准场',edged:'黑边密砖',mirror:'镜像',compact:'紧凑',detour:'长断路',ring_exit:'出环接断口',delay:'标准 · 延时丢帧与加噪',50:'标准 · 50 Hz',negative:'原 pilot.c · 无自主停车'};
const offsets=Object.keys(data.pilot).map(k=>R['stop_'+k].driver_stop.offset_mm);
for(const k of [...Object.keys(data.pilot),'50','delay','negative']){
 const x=R['stop_'+k],s=x.driver_stop;
 openAnalysis(table('parks',[stopKeys[k],s.confirmed?s.confirmed.length+' 次':'无计数',fmt(x.training_score_s,3),fmt(s.after_s,3),signed(s.offset_mm),s.stopped?'停稳':'超时']),'stop_'+k,'看曲线');
}
$('parkSummary').textContent='六套场地都完成两圈并自主停稳。后轴停在斑马线中心之后 '+fmt(Math.min(...offsets),1)+'～'+fmt(Math.max(...offsets),1)+' mm，仍在 100 mm 长的胶带范围内。原程序在标准场多走了 '+fmt(R.stop_negative.driver_stop.offset_mm/1000,2)+' m 仍未停稳。';
$('straight').textContent='初始向左偏 40 mm，基础程序根据相机纠偏。3 秒后，后轴横偏为 '+signed(R.user_straight.route.final_lateral_mm)+' mm。';
const stops=data.runs.map(x=>x.offset),steps=data.runs.reduce((sum,x)=>sum+x.steps,0);
$('suiteSummary').textContent='同一份 entry.c 又跑了七个固定场地和七个变式。共 '+stops.length+' 次双圈闭环，零罚时、零碰障，后轴停在计时线中心之后 '+fmt(Math.min(...stops),1)+'～'+fmt(Math.max(...stops),1)+' mm。变式在原模板内改变朝向、路宽、坡度、砖阵和光照等条件。';
const xp=data.experiments,failed=xp.mixed[1],passed=xp.relock[1];
$('driftText').textContent='第二圈，校零版已识别出口，但轮速和惯导推算的横移与两道间距相差 '+fmt(Math.abs(failed.dy),1)+' mm，超过 160 mm 检查门限。给它加上入口双边拟合，每圈用直道校正一次位姿，第二次检查时相差 '+fmt(Math.abs(passed.dy),1)+' mm。门限保持不变。';
for(const [k,f,title] of [['mixed',failed.frame,'停车保护'],['relock',passed.frame,'校正后通过']]){
 link($('driftLinks'),'reports/fault_'+k+'/index.html#frame-'+f,title+' · #'+f).className='btn';
}
for(const [k,title] of [['bias','陀螺恒偏 +0.3°/s'],['calibrated','同一恒偏，静止校零'],['mixed','混合扰动，静止校零'],['relock','同样条件，重见入口后校正'],['wheel','两个轮速读数放大 2%'],['noise','陀螺和轮速白噪声'],['blackout','短时全黑，立即制动'],['smooth','短时全黑，逐步减速']]){
 const r=R['fault_'+k];
 const row=table('faults',[title,r.source,r.completed_laps,ringCount(r),r.training_score_s==null?'未完赛':fmt(r.training_score_s,3),fmt(r.route.wheel_support.total_missing_ms,0)]);
 const frame=(k==='mixed'||k==='relock')?xp[k][1].frame:xp[k]?.frame;
 link(make(row,'td'),'reports/fault_'+k+'/index.html'+(frame!=null?'#frame-'+frame:''),'看记录 ↗');
}
$('blackText').textContent='黑屏持续 0.3 秒。两种做法均锁存停车。立即制动后向前行驶约 '+fmt(xp.blackout.mm,1)+' mm，有 '+fmt(R.fault_blackout.route.wheel_support.total_missing_ms,0)+' ms 未同时检测到三轮接地。逐步减速后继续行驶约 '+fmt(xp.smooth.mm,1)+' mm，三轮保持接地。这是低速直道实验，实车要另测停车距离。';
const [pivot,roll]=data.wheels.runs;
$('wheelSummary').textContent='0.40 秒后，只打舵的前叉转到 '+fmt(pivot.steer_deg)+'°，后轴只移动 '+fmt(pivot.rear_displacement_mm)+' mm。直行时，前轮随车转到 '+fmt(roll.front_rpm,0)+' 转/分。前轮滚动轴上的电机力矩始终为 0。';
if(location.hash==='#wheels')$('wheels').open=true;
for(const [i,id] of ['farValue','nearValue'].entries()){
 const p=data.crest.values[i];
 $(id).textContent='左 '+p.left+'，右 '+p.right+'。偏差 '+signed(p.error_px)+' px，参考 '+signed(p.target_px)+' px，残差 '+signed(p.residual_px)+' px。';
}
const offsets2=data.terrain.map(x=>x.offset),steps2=data.terrain.reduce((s,x)=>s+x.steps,0);
for(const n of [270,360,500]){
 for(const tag of ['base',n===270?'low':'door']){
  const key='gate'+n+'_'+tag,r=R[key];
  const tr=table('gateRows',[n+' mm',Math.round(r.config.height*1000)+' mm',r.source,
      r.completed_laps,fmt(r.training_score_s),fmt(r.driver_stop.offset_mm,1)]);
  openAnalysis(tr,key,tag==='base'?(n===270?'撞横梁':'未量出两路间距'):'通过并停车');
 }
}
$('stressSummary').textContent='terrain.c 合并了坡道、短断路和长断路处理。在两组共 '+offsets2.length+' 次受扰动的独立运行里，每场走完两圈、绕环六次、零罚时，停车后轴越线 '+fmt(Math.min(...offsets2),1)+'～'+fmt(Math.max(...offsets2),1)+' mm。用 B → 5 或 B → 6 可以测自己的程序。';
$('tests').textContent='本机通过 '+data.verified+' 项自动检查。另有 entry.c 的 '+stops.length+' 场与 terrain.c 的 '+offsets2.length+' 场记录，合计 '+(steps+steps2).toLocaleString()+' 个 2 ms 物理步均检测到三轮接地。模型尺寸、摩擦和相机仍需用实车测量。';

