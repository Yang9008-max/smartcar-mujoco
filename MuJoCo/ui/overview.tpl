<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>曲径通幽 · MuJoCo 视觉与循迹</title><style>
/*THEME*/
.hero{display:flex;align-items:flex-end;gap:18px;justify-content:space-between;flex-wrap:wrap}
.hero h1{margin:6px 0 7px}
.hero .small{max-width:670px}
.fields{display:grid;grid-template-columns:1.48fr 1fr;gap:24px;align-items:start}
.fields>*{min-width:0}.fields img{border-radius:12px;width:100%;aspect-ratio:4/3;object-fit:cover}
.picture{position:relative;display:block}
.picture .pin{position:absolute;bottom:10px;right:10px;color:white;background:#122c2ae0;border-radius:18px;padding:4px 12px;font-size:13px}
.specs{display:grid;grid-template-columns:1fr 1fr;gap:7px 20px;margin-top:12px;font-size:14px}
.specs>span{display:flex;justify-content:space-between;gap:8px;text-align:right;border-bottom:1px solid var(--line);padding:6px 0}
.specs>span span{color:var(--sub)}
.on{font-size:14px;cursor:pointer;display:flex;align-items:center;gap:7px}
.on input{width:17px;height:17px;accent-color:var(--action)}
.wrap{display:flex;flex-wrap:wrap;gap:6px 18px;align-items:center}
.shots{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:12px}
.shots figure{border-radius:12px;background:var(--bg);overflow:hidden}
.shots img{width:100%;image-rendering:pixelated;aspect-ratio:188/120}
.shots figcaption{padding:11px 13px 14px}
.shots b{color:var(--ink);display:block;font-size:16px}
.legend{font-size:14px;color:var(--sub)}
.legend span{white-space:nowrap}
.legend i{display:inline-block;height:11px;width:11px;border-radius:12px;margin:0 6px 0 0}
#pairHint{min-width:0}.watch{display:grid;grid-template-columns:1.4fr 1fr;gap:22px;align-items:start}
.watch video{width:100%;border-radius:12px;background:#082722}
.watch>:last-child{min-width:0}
.watch h3{margin-top:12px}
#cueList button{padding:6px 11px;font-size:13px}
#movieText{margin:12px 0}
#watch .buttons a{font-size:14px}
.guide{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:22px}
.guide article{border-top:3px solid var(--action);padding-top:12px}
.guide h3{margin-bottom:8px}
.guide p{font-size:15px}.guide a{display:inline-block;margin-top:10px}
h2 .tag{margin-right:10px;font-size:16px}
#phase{font-size:14px}
#cases{max-width:100%}
@media(max-width:950px){
 .fields{grid-template-columns:1.35fr 1fr;gap:15px}.specs{grid-template-columns:1fr;gap:2px}
 .specs>span{padding:3px 0}.watch{grid-template-columns:1.1fr 1fr}
}
@media(max-width:760px){
 .fields,.watch,.guide{grid-template-columns:minmax(0,1fr);gap:16px}
 .shots{grid-template-columns:1fr 1fr}
 .shots figure:first-child{grid-column:1/-1}
 .shots figure:first-child img{max-height:230px;object-fit:contain;background:var(--deep)}
 .shots figcaption{font-size:13px;padding:9px}.shots b{font-size:14px}.specs{grid-template-columns:1fr 1fr}
 #cueList button{padding:7px 11px}
}
@media(max-width:480px){.shots,.specs{grid-template-columns:1fr}.shots figure:first-child img{max-height:none}}
</style></head>
<body>
<header><div class="navin"><div><span class="logo">22</span><b>曲径通幽　/　仿真记录</b></div>
<nav><a href="#circuit">场地</a><a href="#compare">逐帧对照</a><a href="#watch">两圈视频</a><a href="#own">接入 C</a><a href="相机识别过程.html">相机识别过程 ↗</a><a href="../../从这里开始.html">视觉实验室 ↗</a></nav></div></header>
<main>
<div class="hero">
<div><p class="tag">MUJOCO　/　视觉与循迹</p><h1>三轮车怎样看路、选路和回到入口</h1>
<p class="small">六套常规场和一道入口加试，按第 22 届公开规则设计。绿线来自摄像头、轮速和 IMU 闭环驾驶，实际布局以现场为准。</p></div>
<div class="buttons"><a class="btn" href="../../从这里开始.html#course/sim">运行说明</a><a class="btn" href="相机识别过程.html">点选像素</a><a class="btn" href="#challenge">第七场漏环</a><a class="btn" href="#drift">断口定位</a><a class="btn primary" href="#watch">看两圈演示 ↓</a></div>
</div>
<section class="box pad" id="gap-return">
<div class="titlebar"><div><p class="tag">断路回程　/　灰度视觉、轮速与陀螺仪</p>
<h2>两个断口必须平行吗？</h2></div><a class="btn primary" href="reports/transfer/slant_native/断口慢放.mp4">看 12 秒慢放</a></div>
<p class="small">专项细则没有规定两口必须平行。这里把出口转了 15°，沿入口方向错开 45 cm，检查它怎样重找到白路。下方的七张场地仍是独立的基础练习。</p>
<div class="buttons"><a class="btn" href="reports/transfer/angled_exits/断口对照.png">8 组断口</a>
<a class="btn" href="reports/transfer/slant_native/dashboard.html#ms-27470">斜口逐帧复盘</a>
<a class="btn" href="reports/transfer/entry_guard/误判复盘.png">十字误判</a>
<a class="btn" href="reports/transfer/pcb_native/dashboard.html">标准场两圈</a>
<a class="btn" href="reports/transfer/pcb_native/board.html">2S 供电与 PCB</a>
<a class="btn" href="../../从这里开始.html#course/gapnav">回程 C 算法</a>
<a class="btn" href="reports/transfer/车载C移植包.zip">下载 C 源码包</a></div>
</section>
<section id="circuit" class="box">
<div class="titlebar"><div class="buttons" id="layouts" aria-label="选择训练场地">
<button data-key="standard">标准场</button><button data-key="compact">紧凑场</button><button data-key="edged">黑边密砖</button><button data-key="mirror">镜像场</button><button data-key="detour">长断路绕行</button><button data-key="ring_exit">出环接断口</button>
<button data-key="ring_entry">加试 · 入口接单环</button>
</div><label class="on"><input type="checkbox" id="path" checked>叠加实际轨迹</label></div>
<div class="fields pad">
<figure>
<a class="picture" id="full" href="reports/media/standard_path.jpg" target="_blank" rel="noopener"><img id="map" src="reports/media/standard_path.jpg" alt="场地鸟瞰和已跑轨迹"><span class="pin">放大查看 ↗</span></a>
<figcaption id="annotation">绿线为第一圈后轴轨迹，黄点为两个断口。相机图像里没有这些标记。</figcaption>
</figure>
<div>
<a class="picture" href="reports/media/car.jpg"><img src="reports/media/car.jpg" alt="带前轮转向机构、两个后轮、镜头与相机支架的三轮智能车"></a>
<h3 class="pad">两后轮驱动，单前轮转向并自由滚动</h3>
<p class="small pad">这是<a href="../官方文件/03-曲径通幽提问与回答.html#q11-37">允许的方案之一</a>。前轮没有驱动电机。也可保留 <a href="../官方文件/03-曲径通幽提问与回答.html#q12-41">F 车原装万向轮</a>，见<a href="../官方文件/03-曲径通幽提问与回答.html#q12-43">更正说明</a>。</p>
<div class="specs">
<span><span>轴距</span>164 mm</span><span><span>两胎内侧净距</span>141 mm</span><span><span>整车</span>0.938 kg</span><span><span>相机高度</span>290 mm</span>
<span><span>俯角</span>29°</span><span><span>分辨率</span>188 × 120</span>
</div>
<p class="small pad">后轮中心距 162 mm，胎宽各 21 mm。按 <a href="../官方文件/03-曲径通幽提问与回答.html#q12-95">12 月第 95 问</a> 用<a href="../官方文件/插图/171081120-02.png">图中蓝线 B</a> 核对 120 mm 下限。</p>
</div>
</div>
<div class="hint pad" id="layoutInfo" aria-live="polite"></div>
<details class="pad" id="wheels"><summary>前轮的前进动力从哪来？看舵角、滚速和驱动矩</summary>
<p class="pad">两台后电机驱动后轮，车身带前叉向前。舵机绕竖直轴摆前叉，轮胎绕横轴自由滚动。在启动菜单按 W 可以复测。</p>
<p class="hint pad" id="wheelSummary"></p>
<video class="pad" style="width:100%" controls playsinline preload="none" poster="reports/media/前轮慢放封面.jpg" src="reports/media/前轮随动慢放.mp4" aria-label="16 秒慢放，核对前叉转向和前轮随车滚动"></video>
<p class="small pad">前 4 秒只打方向。接着直行、左转、右转，各 4 秒。看右上角浅绿色轮辐。<a href="reports/media/前轮随动慢放.mp4">单独播放</a> · <a href="reports/media/前轮动力与转向.png">查看静态标注和读数</a></p>
<div class="buttons pad"><a class="btn" href="reports/media/wheel_test.csv">每 2 ms 的关节实测</a><a class="btn" href="reports/media/wheel_test.json">模型与间隙</a><a class="btn" href="../../从这里开始.html#course/rules">规则与前驱答疑冲突</a></div></details>
<div class="titlebar pad"><div class="small" id="phase"></div><div class="buttons"><a class="btn" id="xml">查看模型</a><a class="btn" id="analysis">查看本次分析</a></div></div>
<p class="note pad" id="supportNote" hidden>切换到<a href="reports/detour/index.html">知道路线的参考驾驶</a>，上限 0.84 m/s 时，相机采样检测到一次两轮接地。<a href="reports/detour_slow/index.html">降至 0.75 m/s</a> 后，30 Hz 采样未见异常，500 Hz 的接触记录仍捕捉到 2 ms。上方图示的 pilot.c 另作统计。</p>
<details class="pad"><summary>查看同一份 pilot.c 在六套场地的两圈成绩</summary>
<div class="tbl"><table><thead><tr><th>练习场</th><th>训练用时 / s</th><th>完成绕环</th><th>罚时 / s</th><th>接触障碍</th><th>后轴偏差 P95 / mm</th><th>不足三轮接地 / ms</th><th>分析</th></tr></thead><tbody id="tracks"></tbody></table></div>
<p class="small pad">同一模型与相机标定，车库已对准入口。程序没有预存整场路线。允许的两种断路布置、可见环岛形状和传感器误差范围都是练习假设。<a href="../../从这里开始.html#course/pilot">读完整假设和处理步骤</a></p></details>
</section>
<section id="compare" class="box">
<div class="titlebar"><h2><span class="tag">01</span>同一帧，两种 C 算法</h2>
<div class="buttons"><button id="before" aria-label="上一张">←</button><select id="cases" aria-label="选择对照场景"></select><button id="after" aria-label="下一张">→</button></div></div>
<p class="small pad" id="frameTitle"></p>
<div class="shots pad" id="photos"></div>
<div class="wrap legend pad"><span><i style="background:#10b1d4"></i>左沿</span><span><i style="background:#f55644"></i>右沿</span><span><i style="background:#0d8e47"></i>实测中点</span><span><i style="background:#af4fe1"></i>预期分支投影</span><span><i style="background:#e8ac1c"></i>前瞻行</span><span>亮绿圆点为本帧的估计</span></div>
<p class="note pad" id="pairHint" aria-live="polite"></p>
<div class="buttons pad" id="frameLinks"></div>
<div class="buttons pad"><a class="btn" href="reports/media/第488帧对照.png">看第 87 行灰度曲线</a><a class="btn" href="相机识别过程.html#single">看 pilot.c 怎样提前辨认单环</a><a class="btn" href="相机识别过程.html#eight">点选八字环岛的像素</a></div>
<h3 class="space">先看有效率，再看哪些帧真正能比较</h3>
<p id="metricIntro" class="small pad"></p>
<div class="tbl"><table><thead><tr><th>程序</th><th>有效输出率</th><th>可比帧</th><th>各自 P95 / px</th><th>共同帧 P95 / px</th><th>回放结果</th></tr></thead><tbody id="allResults"></tbody></table></div>
<p class="small pad">残差是程序偏差减去几何投影偏差。紫色虚线按预期路线投到相机里，可能穿过遮挡物。投影不会传入 C。蓝布上没有 PVC 参考的帧只记录输出。</p>
<details class="pad"><summary>按路段看两种算法的差异</summary>
<div class="tbl"><table><thead><tr><th>区域</th><th>采样数</th><th>基础有效率</th><th>单边有效率</th><th>基础 P95 / px</th><th>单边 P95 / px</th></tr></thead><tbody id="regions"></tbody></table></div></details>
</section>
<section id="watch" class="box">
<div class="titlebar"><h2><span class="tag">02</span>车库出发，两圈后重新过线</h2><a id="mp4" href="reports/pilot_30/drive.mp4">打开 MP4 ↗</a></div>
<div class="buttons pad" id="movies" aria-label="选择两圈演示"><button data-key="pilot_30">相机驾驶 · 标准场</button><button data-key="pilot_detour">相机驾驶 · 长断路</button><button data-key="entry">入口接环 · 自主停车</button><button data-key="map_30">预存地图 · 标准场</button></div>
<div class="watch pad"><video id="movie" controls playsinline muted preload="metadata" poster="reports/media/movie_pilot_30.jpg" src="reports/pilot_30/drive.mp4"></video>
<div>
<p id="driver"></p>
<p class="hint" id="movieText"></p>
<p class="small">视频以 6 倍速播放。点击下方路段定位，在播放器中暂停观察。</p>
<div class="buttons pad" id="cueList"></div>
</div></div>
<h3 class="space">相机驾驶和已测绘驾驶在标准场上的表现</h3>
<div class="tbl"><table><thead><tr><th>程序与频率</th><th>计时线 / s</th><th>训练用时 / s</th><th>后轴偏差 P95 / mm</th><th>碰障</th><th>检查</th></tr></thead><tbody id="fullRace"></tbody></table></div>
<p class="small pad">默认用第 1 至第 3 次过线的间隔加罚时，同时保存两个分段。表中四项过线后由仿真器制动。入口接环录像另由 C 主动制动。实际计时办法须查赛区通知。</p>
<div class="titlebar space" id="challenge"><h3>第七场　有斑马线就不找环，会怎样？</h3><div id="entrance" class="buttons"><button data-key="entry_original">原版 · 漏环</button><button data-key="entry">改进 · 两种证据同时找</button></div></div>
<div class="split pad">
<figure><img style="width:100%;image-rendering:pixelated;border-radius:9px" src="reports/entry/frames/f00054.png" alt="入口相机拍到近处条纹和远处右环"><figcaption>两版的第 54 帧完全相同。看下方的条纹和右上方被白路围住的暗区。</figcaption></figure>
<figure><img id="entrymap" style="width:100%;border-radius:9px" src="reports/media/ring_entry_skip_path.jpg" alt="入口接环加试第一圈的实际行驶路线"><figcaption>看左下角，判断这次经过入口后有没有去绕右环。</figcaption></figure>
</div>
<p id="entryresult" class="hint pad" aria-live="polite"></p>
<div class="buttons pad"><a id="entrylink" class="btn" href="reports/entry_original/index.html#frame-54">查看这次的第 54 帧</a><a class="btn" href="../../从这里开始.html#code/entry">读改动</a><a class="btn" href="reports/entry/drive.mp4">播放第七场 MP4</a></div>
<p class="pad" id="suiteSummary"></p>
<div class="buttons pad"><a class="btn" href="reports/seven/index.html">七场原版 · B 3</a><a class="btn" href="reports/seven_22001/index.html">七场变式 · B 4 · 种子 22001</a></div>
<h3 class="space" id="brake">关掉仿真器代刹，车还能停在线上吗？</h3>
<p class="pad">按 T 测试。<code>finish.c</code> 在原算法上加了条纹检测、计圈和自主制动。接近同一条斑马线时，每帧都可能看见黑白跳变。经过断路重新入轨后才允许再次累计。</p>
<div class="buttons pad"><a class="btn primary" href="reports/stop_standard/index.html#frame-6166">第三次确认条纹 · #6166</a><a class="btn" href="reports/stop_standard/index.html#frame-6200">实际过线 · #6200</a><a class="btn" href="reports/stop_negative/index.html">原版超过两秒未停车</a><a class="btn" href="../../从这里开始.html#code/finish">读计圈代码</a></div>
<p class="hint pad" id="parkSummary"></p>
<details class="pad"><summary>看六场停车位置、50 Hz、延时和反例</summary>
<div class="tbl"><table><thead><tr><th>场地和条件</th><th>C 确认条纹</th><th>两圈用时 / s</th><th>过线后观测 / s</th><th>距中心 / mm</th><th>停车</th><th>原始记录</th></tr></thead><tbody id="parks"></tbody></table></div>
<p class="small pad">距离沿行驶方向计算，后轴越过胶带中心为正。计时结束后，程序继续控制至请求停车且低速保持约 0.18 秒，或到两秒检查上限。过线和停车分别验收。此项是练习标准。</p></details>
<h3 class="space">同一套程序，换相机与输入条件</h3>
<div class="tbl"><table><thead><tr><th>实验</th><th>结果</th><th>已绕环</th><th>有效输出率</th><th>训练用时 / s</th><th>检查</th></tr></thead><tbody id="variants"></tbody></table></div>
<p class="small pad">有效输出率只表示该时刻采用了图像偏差。主动绕环、蓝布接管等阶段可以没有偏差输出。旧标定实验保留了未完赛的原始记录。</p>
<h3 class="space" id="drift">连续四帧看见断口，为什么车还停了？</h3>
<p class="pad" id="driftText"></p>
<div class="buttons pad" id="driftLinks"></div>
<p class="small pad">混合扰动包含 +0.3°/s 零偏、0.08°/s 陀螺噪声、0.005 m/s 轮速噪声、延迟一帧、每 14 帧丢 1 帧、图像噪声和模糊。两次采用相同种子，在第一次重见入口后轨迹开始不同。</p>
<div class="tbl"><table><thead><tr><th>标准场实验</th><th>代码</th><th>圈数</th><th>绕环</th><th>用时 / s</th><th>不足三轮接地 / ms</th><th>检查</th></tr></thead><tbody id="faults"></tbody></table></div>
<p class="note pad" id="blackText"></p>
<div class="buttons pad"><a class="btn" href="../../从这里开始.html#code/calibrated">读校零与减速</a><a class="btn" href="../../从这里开始.html#code/relock">读入口直线拟合</a><a class="btn" href="../../从这里开始.html#course/faults">重做实验</a></div>
</section>
<section id="terrain" class="box">
<div class="titlebar"><h2>坡顶把直道看成了弯道</h2><a href="../../从这里开始.html#course/terrain">实验步骤 ↗</a></div>
<p class="pad">30° 坡顶，远处的白路已经落到坡背。先在启动菜单选 V → 5，把同一张原图交给两版程序。第 158 帧两边都找到了，为什么打错了方向？</p>
<div class="shots pad">
<figure><a href="reports/ramp30_base/index.html#frame-158"><img loading="lazy" src="reports/ramp30_base/frames/f00158.png" alt="第 158 帧的坡顶原图"></a><figcaption><b>01　原图</b>前景还有一段连续的白路。</figcaption></figure>
<figure><a href="reports/ramp30_base/index.html#frame-158"><img loading="lazy" src="reports/ramp30_base/frames/f00158_lines.png" alt="原程序第 87 行叠线"></a><figcaption><b>02　原程序 · 第 87 行</b><span id="farValue"></span></figcaption></figure>
<figure><a href="reports/ramp30_replay/index.html#frame-158"><img loading="lazy" src="reports/ramp30_replay/frames/f00158_lines.png" alt="同帧新程序第 107 行叠线"></a><figcaption><b>03　固定回放 · 第 107 行</b><span id="nearValue"></span></figcaption></figure>
</div>
<p class="small pad">每个残差都对照自己的前瞻行。另开闭环后，两台车会驶向不同位置。原程序在 30° 坡停车，近场版通过了 20°、25°、30° 三次两圈测试。</p>
<div class="buttons pad"><a class="btn" href="reports/media/第158帧对照.png">灰度与叠线对比</a><a class="btn" href="reports/ramp30_near/index.html#frame-165">单独看 30° 闭环</a><a class="btn" href="../../从这里开始.html#code/grade">读 grade.c</a></div>
<h3 class="space">长断路第二次回来，入口偏到了画面一侧</h3>
<p class="pad">同样的混合扰动下，只靠惯导接近入口会碰到门座。新程序提前在图像里找入口的两条白路边缘，连续确认后再沿中线对正。这里对比两次独立驾驶。</p>
<div class="buttons pad"><a class="btn" href="reports/detour_mixed/index.html#frame-8047">第二次返回时偏出</a><a class="btn" href="reports/detour_homing/index.html#frame-8077">入口双边拟合</a><a class="btn" href="../../从这里开始.html#code/home">读 home.c</a></div>
<p class="hint pad" id="stressSummary"></p>
<div class="buttons pad"><a class="btn primary" href="reports/terrain_peak/index.html">七场 · 30° 坡加干扰</a><a class="btn" href="reports/terrain_mixed/index.html">七场变式 · 更换噪声</a><a class="btn" href="../../从这里开始.html#code/terrain">读 terrain.c</a></div>
</section>
<section id="gate" class="box">
<div class="titlebar"><h2>门柱为什么会干扰找路</h2><a href="../../从这里开始.html#course/gates">看第 26 行的推导 ↗</a></div>
<p class="pad">门是可选的训练条件。主菜单按 G 选尺寸，把原车和修正版分别开一遍。按 V → 6 固定原车的 91 帧输入，只比较两个程序的判断。</p>
<div class="pad" style="display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,330px),1fr));gap:20px">
<figure><a href="reports/media/小门与相机高度.png"><img style="width:100%" src="reports/media/小门与相机高度.png" alt="同一扇 270 mm 门前的两种机位"></a><figcaption>两台车的宽度都是 186.1 mm。高机位会撞横梁，换低机位后还要更新 C 里的相机标定。</figcaption></figure>
<figure><a href="reports/gate_compare/f00042_compare.png"><img style="width:100%" src="reports/gate_compare/f00042_compare.png" alt="中门第 42 帧两份程序对照"></a><figcaption>点击放大。由第 94 列向左搜索，跨过第 72 列细门柱，再看第 22～52 列。两版在这帧给出的中心距不同。</figcaption></figure>
</div>
<div class="tbl"><table><thead><tr><th>门净宽高</th><th>镜头高</th><th>程序</th><th>圈数</th><th>用时 / s</th><th>过线后停距 / mm</th><th>检查</th></tr></thead><tbody id="gateRows"></tbody></table></div>
<p class="small pad">保留了原程序的三次失败记录。三种尺寸均采用 3 mm 缓坡门槛。门柱、横梁参与碰撞，未模拟电磁信号或激光对射。</p>
<div class="buttons pad"><a class="btn" href="reports/gate_replay_terrain/index.html#frame-42">原程序回放</a><a class="btn" href="reports/gate_replay_door/index.html#frame-42">越过细段继续查找</a><a class="btn" href="../../从这里开始.html#code/door">读 door.c</a><a class="btn" href="../官方文件/05-电磁门技术标准.html">尺寸原表</a></div>
</section>
<section id="own" class="box">
<div class="titlebar"><h2><span class="tag">03</span>把驾驶权交给自己的 C 程序</h2><a href="../../从这里开始.html#course/port">接口和单位 ↗</a></div>
<p class="pad">在 MuJoCo 文件夹双击 <b>启动仿真.cmd</b>。按 P 观察相机驾驶，选 V 逐帧对照。按 E 生成 <code>controller/mine.c</code>，修改并保存后重新选下面的实验。每次单独保存数据和分析结果。</p>
<div class="guide space">
<article><h3>先按 7　只换视觉</h3><p>使用同一批录好的相机帧，排除行驶轨迹变化的干扰。检查最严重的误判与第一处丢线。</p><a href="reports/replay_edges/index.html">看单边法的回放</a></article>
<article><h3>再按 3　直道纠偏</h3><p id="straight"></p><a href="reports/user_straight/index.html">看偏差和实发舵角</a></article>
<article><h3>最后按 5　整车闭环</h3><p>现在 C 请求才决定车往哪里走。基础程序在车库会因无可靠双边而停车。先解决起步、砖阵、环岛和断路。</p><a href="reports/user_lost/index.html">看基础程序在砖前停车</a></article>
</div>
<p class="hint space" id="tests"></p>
<p class="small pad">第 11 版模型给前轮留出了转向净空。对照修改前后的 <a href="reports/geometry_repeat.csv">28 场逐项核对表</a>。控制记录排除了电脑的程序执行耗时。</p>
<div class="buttons pad"><a class="btn" href="reports/import_example/index.html">R 1 · 用 24 帧原始字节做一次回放</a><a class="btn" href="../../从这里开始.html#course/camera_log">导入自己的相机数据</a></div>
<div class="buttons pad"><a class="btn" href="reports/manual_example/marked.png">L · 自己点两侧路沿</a><a class="btn" href="reports/manual_example/index.html">只比较有标注的行</a><a class="btn" href="reports/media/前轮动力与转向.png">W · 前轮如何滚动</a></div>
<div class="buttons pad"><a class="btn primary" href="reports/comparison/index.html">B · 批量对比结果</a><a class="btn" href="../../从这里开始.html#code/user">读 user.c</a><a class="btn" href="../../从这里开始.html#code/edges">读 edges.c</a><a class="btn" href="../../从这里开始.html#code/pilot">读 pilot.c</a><a class="btn" href="../../从这里开始.html#course/rules">逐条对照规则</a><a class="btn" href="视觉与仿真上手指南.pdf">上手指南 PDF</a><a class="btn" href="reports/media/场地与三轮车.jpg">场地和小车说明图</a></div>
</section>
</main>
<footer>训练仿真　/　尚未实车标定　·　<a href="../官方文件/02-曲径通幽比赛任务细则.html">赛题细则</a>　·　<a href="../官方文件/03-曲径通幽提问与回答.html">曲径通幽答疑</a>　·　<a href="reports/verification.json">自动检查记录</a></footer>
<script>const data=/*DATA*/;
/*CODE*/
</script></body></html>
