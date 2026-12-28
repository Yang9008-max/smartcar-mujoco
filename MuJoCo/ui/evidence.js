'use strict';
const $=id=>document.getElementById(id),put=(id,val)=>$(id).textContent=val;
const unpack=s=>Uint8Array.from(atob(s),c=>c.charCodeAt(0));
const f=60/Math.tan(61*Math.PI/360),theta=29*Math.PI/180;
const s=Math.sin(theta),c=Math.cos(theta),h=.28955,x0=.092;
const px=192,cx=376,bottom=480;
const palette=[[16,33,36],[28,77,135],[237,239,226],[213,78,46],[47,214,139],[255,189,64]];
const types=['未处理','背景或暗区','路面候选','红色候选','左侧闭合岛心','右侧闭合岛心'];
const mm=x=>(1000*x).toFixed(0)+' mm',angle=x=>(x>0?'+':'')+x.toFixed(1)+'°';
const desc={
 single:['单环','为什么车要先走直，再开始左转','一片被白路包围的蓝色','先在第 10 到 75 行找连在一起的暗区。碰到搜索边界的整片背景被排除。再把每个封闭区域展开到地面，用大小、长宽差和横向位置筛选。','环心刚被认出来时，切点还在前方。若立即打满舵，车会提早离开直道。连续观测达到门限后，程序才进入接近环岛的阶段。'],
 eight:['八字','同一帧里为什么有两个目标','左右圆环需要分开计数','左、右封闭区在地面上有相近的前向距离。对两侧分别投票，用各自的横向半径加约半个路宽，估计要走的圆环中线半径。','本例在两侧都确认后先走左环。根据陀螺仪累计转角换向，第二个环结束后回到原航向。顺序可选。'],
 cross:['十字','整片白色也可能没有可用中线','宽区两边都超出画面','横向的白路连通了整行，左右边界都不在视野内。把画面两端当路边会得到一个精确但没有依据的中点。','前瞻位置没有可靠双边或单边时，保留最近一次接近直行的航向。回到正常宽度后再用视觉纠偏。这里的宽区只是一条线索。'],
 brick:['红砖','红砖为什么还被算到路面里','估计路沿与检查障碍分开做','若直接用亮度区分白路和背景，砖块靠近中线的一面可能被当成路沿。示例用颜色比例将红色区域标出来，在估计宽度时临时并入路面。','红色区域仍是实体障碍。示例依靠车宽和居中通过这组砖，换成更宽的车或更大的横偏，必须另算通行余量。'],
 zebra:['斑马线','如何区分斑马线和普通丢线','一行出现多次亮暗跳变','程序从左向右统计路面与暗区的切换。一行跳变超过 9 次就暂时不用于扫线，至少 3 行满足时置条纹候选位。','候选标志会连续出现很多帧。真实计圈需要去抖和出入场状态，本仿真的判罚使用独立的几何过线计时。'],
 entry:['车库','起步时为什么没有近处路边','先找两段相邻的白路','车还在蓝布上，近处没有路沿。示例假设发车方向已对准入口。在远处用两段白色区域的宽度、位置和多行间距，估计平行断口的中心距。','这只是一个假设。驶到出口时，还要把本圈轮速和陀螺仪推算的方向、纵向位置和横移量与它核对。'],
 exit:['出口','怎么判断白路是真的到头了','横向终止线连续出现','在画面中央用 7 列分别从近处往远处找白到暗的边界，要求至少 6 列位置相近。结合陀螺仪和连续观测的距离一致性，排除弯道和单列断裂。','标准场的两个断口平行，进出方向相反。确认后先直行一段，再按估计中心距的一半设定回转半径。'],
 gap:['蓝布回转','蓝布上该不该把偏差填成零','暂时把控制交给轮速和角速度','此时没有道路中线，程序主动将 valid 置零。积分陀螺仪得到转过的角度，轮速提供已走距离。图像仍在采集。','没有可靠偏差与偏差等于零含义不同。控制需要知道无效的原因，并限制允许无引导行驶的范围。'],
 return:['重新入轨','重新见到白路就算找回了吗','近处连续稳定后再接管','画面中已经有白路。但在第 101 到 114 行中，只有少数行在参考列附近找到连续白色区。此时仍在按回转后的目标航向行驶。','短距离掉头后，程序要求至少 11 行符合近处条件并满足里程限制，再切回路沿循迹。超出接管窗口仍未满足就停车。']
};
const keys=evidence.cases.map(q=>q.key);
let a,rgb,gray,labels,images,selected;
function elt(name,host,msg){
 const t=document.createElement(name);if(msg!=null)t.textContent=msg;host.append(t);return t;
}
types.forEach((t,i)=>{
 const e=elt('span',$('legend'));const b=elt('span',e);b.className='chip';b.style.background='rgb('+palette[i].join(',')+')';e.append(t);
});
function toGround(u,v){
 const dv=v-59.5,k=h/(f*s+dv*c);
 return [x0+(f*c-dv*s)*k,(94-u)*k,k];
}
function toImage(x,y){
 const depth=c*(x-x0)+h*s;
 return [94-f*y/depth,59.5+f*(h*c-(x-x0)*s)/depth];
}
function bitmap(w,h){
 const e=document.createElement('canvas');e.width=w;e.height=h;return e;
}
function raster(w,h,fn){
 const e=bitmap(w,h),g=e.getContext('2d'),im=g.createImageData(w,h);
 for(let y=0;y<h;y++)for(let x=0;x<w;x++){
  const q=fn(x,y),k=(y*w+x)*4;
  im.data[k]=q[0];im.data[k+1]=q[1];im.data[k+2]=q[2];im.data[k+3]=255;
 }
 g.putImageData(im,0,0);return e;
}
function build(){
 const raw=raster(188,120,(u,v)=>{let k=(v*188+u)*3;return rgb.subarray(k,k+3);});
 const seg=raster(188,120,(u,v)=>palette[labels[v*188+u]]);
 const top=raster(752,480,(i,j)=>{
   const [u,v]=toImage((bottom-j)/px,(cx-i)/px).map(Math.round);
   return palette[(u>=0&&u<188&&v>=10&&v<120)?labels[v*188+u]:0];
 });
 const g=top.getContext('2d');g.lineWidth=1;
 for(let x=cx%48;x<753;x+=48){g.fillStyle=x===cx?'#e3742a':'rgba(97,142,153,.52)';g.fillRect(x,0,x===cx?3:1,480);}
 for(let y=0;y<480;y+=48){g.fillStyle='rgba(97,142,153,.52)';g.fillRect(0,y,752,1);}
 for(const [X,Y,rad] of [[a.z.xL,a.z.yL,a.z.rL],[a.z.xR,a.z.yR,a.z.rR]]){
   if(X<=0)continue;
   const x=cx-Y*px,y=bottom-X*px;
   g.setLineDash([12,7]);g.lineWidth=4;g.strokeStyle='#132e31';
   g.beginPath();g.arc(x,y,rad*px,0,Math.PI*2);g.stroke();g.setLineDash([]);
   g.lineWidth=5;g.beginPath();g.moveTo(x-11,y);g.lineTo(x+11,y);g.moveTo(x,y-11);g.lineTo(x,y+11);g.stroke();
 }
 if(a.key==='exit'){g.fillStyle='#f75f2a';g.fillRect(cx-60,bottom-a.z.end*px,120,5);}
 return {rgb:raw,labels:seg,ipm:top};
}
function mark(id,x,y){
 const b=$(id),g=b.getContext('2d');g.imageSmoothingEnabled=false;
 g.drawImage(images[id],0,0,752,480);
 if(x<0||y<0||x>=752||y>=480)return;
 for(const [color,w] of [['#102e29',8],['#fff',4]]){
  g.strokeStyle=color;g.lineWidth=w;
  g.beginPath();g.arc(x,y,14,0,Math.PI*2);g.stroke();
  g.beginPath();g.moveTo(x-25,y);g.lineTo(x-11,y);g.moveTo(x+11,y);g.lineTo(x+25,y);g.moveTo(x,y-25);g.lineTo(x,y-11);g.moveTo(x,y+11);g.lineTo(x,y+25);g.stroke();
 }
}
function change(){
 const u=+$('u').value,v=+$('v').value,k=v*188+u,[x,y,q]=toGround(u,v),label=labels[k];
 mark('rgb',4*u+2,4*v+2);mark('labels',4*u+2,4*v+2);
 const gx=cx-y*px,gy=bottom-x*px;
 mark('ipm',v<10?-1:gx,gy);
 put('coord','('+u+', '+v+')');put('color',rgb.slice(k*3,k*3+3).join(' ')+'  /  '+gray[k]);
 put('type',types[label]);put('x',v<10?'—':mm(x));put('y',v<10?'—':(y>0?'+':'')+mm(y));
 const outside=gx<0||gx>=752||gy<0||gy>=480;
 put('warning',v<10?'前 10 行不参与本例的平地投影。':outside?'该像素的投影在右侧显示范围之外。':label===3?'砖顶高于路面。平面投影只用于分析误差，不能作为砖顶的准确位置。':'图上三个白圈对应同一个采样点。深色虚线圆与十字只在检测到符合条件的封闭区域时显示。');
 const m=$('calc');m.replaceChildren();
 if(v>=10){
  elt('p',m,'每列对应的横向距离 k = 289.55 ÷ [101.86 × sin(29°) + ('+v+' − 59.5) × cos(29°)] ≈ '+(q*1000).toFixed(3)+' mm/px。');
  elt('p',m,'X = 92 + [101.86 × cos(29°) − ('+v+' − 59.5) × sin(29°)] × k ≈ '+mm(x)+'。');
  elt('p',m,'Y = (94 − '+u+') × k ≈ '+mm(y)+'。向左为正，图像偏差则是向右为正。');
 }else elt('p',m,'将行号调到 10 或更大，再查看计算步骤。');
}
function locate(u,v){
 $('u').value=Math.round(u);$('v').value=Math.round(v);change();
}
function choose(key){
 if(!keys.includes(key))key=keys[0];
 selected=key;a=evidence.cases[keys.indexOf(key)];
 rgb=unpack(a.rgb);gray=unpack(a.g);labels=unpack(a.labels);
 const [label,title,head,reason,take]=desc[key],z=a.z;
 Array.from($('pick').children).forEach(b=>b.setAttribute('aria-pressed',String(b.dataset.key===key)));
 put('title',title);put('meta','第 '+a.i+' 帧　·　'+a.t.toFixed(3)+' s　·　30 Hz');
 put('headline',head);put('reason',reason);put('take',take);
 $('time').href='reports/pilot_30/index.html#frame-'+a.i;
 const m=$('statistics');m.replaceChildren();
 function stat(tag,value){const p=elt('p',m);elt('span',p,tag);elt('b',p,value);}
 if(key==='single'||key==='eight'){
  stat('左侧 / 右侧票数',z.voteL+' / '+z.voteR);
  stat('左环心 X，Y',mm(z.xL)+'，'+mm(z.yL));
  if(z.xR)stat('右环心 X，Y',mm(z.xR)+'，'+mm(z.yR));
  stat('累计估计中线半径',mm(z.radius));
  stat('预计距切点',mm(z.remain));
 }else if(key==='brick')stat('搜索范围内红色像素',z.red+' 个');
 else if(key==='zebra')stat('高跳变行',z.stripe+' 行');
 else if(key==='cross')stat('中部左右同时出框',z.wide+' 行');
 else if(key==='entry'){stat('本帧中心距',mm(z.seen));stat('多帧中心距',mm(z.spacing));}
 else if(key==='exit'){stat('确认次数',z.hits);stat('距白路尽头',mm(z.end));stat('回转目标半径',mm(z.radius));}
 else if(key==='gap')stat('目标半径',mm(z.radius));
 stat('近处连续白色区',z.bottom+' / 14 行');
 stat('本帧可用偏差',a.valid?a.error.toFixed(2)+' px':'未采用');
 stat('舵角请求，左正',angle(a.steer));
 images=build();locate(a.u,a.v);
}
for(const key of keys){
 const b=elt('button',$('pick'),desc[key][0]);b.dataset.key=key;
 b.onclick=()=>{if(location.hash==='#'+key)choose(key);else location.hash=key;};
}
for(const id of ['rgb','labels','ipm']){
 const b=$(id);
 function sample(e){
  const rect=b.getBoundingClientRect(),x=(e.clientX-rect.left)/rect.width,y=(e.clientY-rect.top)/rect.height;
  if(id!=='ipm')return locate(Math.floor(x*188),Math.floor(y*120));
  const [u,v]=toImage((bottom-480*y)/px,(cx-752*x)/px);
  if(u<0||u>187||v<10||v>119){put('warning','这块网格没有车载图像支持，请选白路或彩色区域。');return;}
  locate(u,v);
 }
 b.onpointerdown=e=>{b.setPointerCapture(e.pointerId);sample(e);};
 b.onpointermove=e=>{if(b.hasPointerCapture(e.pointerId))sample(e);};
}
$('u').oninput=$('v').oninput=change;
$('reset').onclick=()=>locate(a.u,a.v);
window.addEventListener('hashchange',()=>choose(location.hash.slice(1)));
put('verified','程序按时间顺序重算 '+evidence.total.toLocaleString()+' 帧，核对帧号、状态标志、偏差与驾驶请求。这里展示其中九帧，便于检查算法的每个判断。');
choose(location.hash.slice(1));
