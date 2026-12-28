<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>车载相机怎样辨认环岛 · 曲径通幽</title>
<style>
/*THEME*/
h1{font-size:clamp(24px,3.1vw,35px)}
#pick{margin:20px 0 0}
#pick button{flex:1 0 auto}
#frames{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:12px}
#frames figure{display:flex;flex-direction:column;gap:8px}
canvas{width:100%;height:auto;cursor:crosshair;border-radius:7px;image-rendering:pixelated}
#frames b{font-size:15px}
#frames figcaption{font-size:13px;padding:0}
.chip{display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:6px}
.legend{display:flex;flex-wrap:wrap;gap:12px;margin:14px 0}
#sample{font-variant-numeric:tabular-nums;background:var(--deep);color:white;display:flex;align-items:flex-start;gap:14px;flex-wrap:wrap;justify-content:space-between;padding:16px 18px;border-radius:9px}
#sample span{display:block;font-size:13px;color:#bcdbcc}#sample strong{font-size:17px;font-weight:600}#sample>div{min-width:100px}
#sample>div:nth-child(3) strong{color:var(--mint)}
.rowctrl{display:grid;grid-template-columns:1fr 1fr auto;gap:24px;margin:15px 0}
.rowctrl label{display:grid;align-items:center;grid-template-columns:55px 1fr;gap:8px;font-size:14px}
#story{display:grid;grid-template-columns:1.15fr 1fr;gap:26px}
#story p{margin-top:9px}
#statistics{border-left:1px solid var(--line);padding-left:23px}
#statistics p{display:flex;align-items:flex-start;justify-content:space-between;gap:17px;font-size:15px}
#statistics span{color:var(--sub)}#statistics b{text-align:right;font-size:16px}
#meta{font-size:14px;color:var(--sub);font-variant-numeric:tabular-nums}
#calc{font-size:14px;margin-top:10px}
#calc p{overflow-wrap:anywhere;padding:5px 0}
@media(max-width:840px){#frames{grid-template-columns:1fr 1fr}#frames figure:last-child{grid-column:1/-1;width:min(100%,420px);margin:auto}#story{grid-template-columns:1fr;gap:10px}#statistics{padding:0;border:none}}
@media(max-width:560px){#frames{grid-template-columns:1fr}#pick button{font-size:13px;padding:8px}#sample strong{font-size:15px}.rowctrl{grid-template-columns:1fr;gap:4px}.legend{gap:8px}#frames figure:last-child{width:100%}}
</style></head>
<body>
<header><div class="navin"><div><span class="logo">22</span><b>曲径通幽　/　相机识别过程</b></div>
<nav><a href="打开仿真报告.html">回到仿真报告</a><a href="../../从这里开始.html#course/pilot">读算法讲解</a><a href="../../从这里开始.html#code/pvision">读视觉 C 代码</a></nav></div></header>
<main>
<div class="titlebar"><h1>从一帧像素到转向决策</h1><a id="time" class="btn" href="reports/pilot_30/index.html">定位到实测曲线 ↗</a></div>
<p class="small pad">选路段，点图中任意位置或拖动列与行。三个视图同时标出同一像素。数据来自车载相机和 C 程序，场地坐标未参与识别。</p>
<div id="pick" class="buttons" aria-label="查看不同路段"></div>
<section class="box">
<div class="titlebar"><h2 id="title"></h2><div id="meta"></div></div>
<div class="pad" id="frames">
<figure><b>01　相机原图</b><canvas id="rgb" width="752" height="480" aria-label="彩色车载图，点击或通过下方滑杆查看像素"></canvas><figcaption>188 × 120 像素，左上是原点。向右列号增大。</figcaption></figure>
<figure><b>02　C 程序分出的区域</b><canvas id="labels" width="752" height="480" aria-label="参考代码的逐像素类别"></canvas><figcaption>颜色来自程序内部的分类结果，黑条为未处理区。</figcaption></figure>
<figure><b>03　按地面距离展开</b><canvas id="ipm" width="752" height="480" aria-label="按相机标定将类别映射到地面"></canvas><figcaption>向上是车前方，网格间距 25 cm。圈线标出本帧估计。</figcaption></figure>
</div>
<div class="legend small" id="legend"></div>
<div id="sample" aria-live="polite">
<div><span>列 u，行 v</span><strong id="coord"></strong></div>
<div><span>RGB / 灰度</span><strong id="color"></strong></div>
<div><span>当前分类</span><strong id="type"></strong></div>
<div><span>距后轴向前 X</span><strong id="x"></strong></div>
<div><span>车身左向 Y</span><strong id="y"></strong></div>
</div>
<div class="rowctrl">
<label for="u">列 u<input id="u" type="range" min="0" max="187" step="1" value="94"></label>
<label for="v">行 v<input id="v" type="range" min="0" max="119" step="1" value="87"></label>
<button id="reset">回到观察点</button>
</div>
<p class="small" id="warning"></p>
</section>
<section class="box" id="story">
<div><h2 id="headline"></h2><p id="reason"></p><p class="hint" id="take"></p></div>
<div id="statistics"></div>
</section>
<section class="box">
<h2>跟着一行像素算</h2>
<p class="pad">默认俯角 29°，相机位于后轴前方 92 mm。镜头到模拟路面的有效高度约 289.55 mm，焦距约 101.86 px，参考列 94。先根据行号确定尺度，再把左右相对列差换成毫米。</p>
<div id="calc"></div>
<p id="verified" class="small pad"></p>
<div class="buttons pad"><a class="btn primary" href="../../从这里开始.html#lab/sim/ring">换成只扫一条路边会怎样</a><a class="btn" href="../../从这里开始.html#ipm">自己试四点标定</a><a class="btn" href="reports/pilot_30/drive.mp4">看两圈视频</a></div>
</section>
</main>
<footer>面向视觉练习的教学场景　·　平地投影无法恢复被遮住的路面，也无法准确测量砖顶和坡顶。</footer>
<script>const evidence=/*DATA*/;
/*CODE*/
</script></body></html>
