<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>曲径通幽 · 车载数据回放</title>
<style>
*{box-sizing:border-box}
:root{color-scheme:light;--ink:#102f29;--dim:#536d66;--dark:#10372f;--green:#006d54;--mint:#baf69b;--bg:#eff4f0;--line:#d8e4dc;--orange:#b04820}
body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.55 "Segoe UI","Microsoft YaHei",sans-serif;font-variant-numeric:tabular-nums}
header{background:var(--dark);color:white}
main,header>div{width:min(1420px,96%);margin:auto;padding:23px 0}
header>div{display:flex;align-items:center;gap:20px;flex-wrap:wrap}
h1,h2,h3,p{margin:0}h1{font-size:25px;letter-spacing:.03em}h2{font-size:18px}h3{font-size:15px}
header p{color:#c3dfd1;font-size:14px}
.logo{padding:6px 12px;border-radius:11px;background:var(--mint);color:var(--ink);font-size:24px;font-weight:750}
nav,.tools,.jump,.legend,.strip{display:flex;flex-wrap:wrap;align-items:center;gap:8px}
nav{margin-left:auto}nav a{color:var(--mint);background:#244940}
a{color:var(--green);text-decoration:none}a:hover{text-decoration:underline}
button,select,nav a,.file{padding:8px 13px;font:inherit;font-size:14px;background:#f5f9f6;border-radius:9px;border:1px solid var(--line);color:var(--ink);cursor:pointer}
nav a{color:white;background:#244940;border:1px solid #47655c}
button:hover,select:hover,.file:hover{background:#e3f1e6}
button:focus-visible,select:focus-visible,a:focus-visible,input:focus-visible{outline:3px solid #e4a33a;outline-offset:3px}
.accent,.accent:hover{background:var(--green);color:white}
.layout{display:grid;grid-template-columns:minmax(0,1.86fr) minmax(352px,1fr);gap:16px;align-items:start}
.box,.summary{background:white;border-radius:16px;padding:19px 22px;box-shadow:0 1px 2px #12302309;margin-bottom:15px}
.summary{display:grid;grid-template-columns:1.05fr 1.1fr 1.04fr 1.1fr 1.35fr;gap:20px}
.summary small{color:var(--dim);font-size:14px;display:block}
.summary b{display:block;font-size:28px;line-height:1.5;color:var(--green)}
.summary b i{font-size:15px;font-style:normal;font-weight:500}
.summary em{font-style:normal;font-size:14px}
.side{font-size:14px}
table{border-collapse:collapse;width:100%;font-size:14px}
th,td{text-align:right;font-weight:500;padding:6px 2px;border-bottom:1px solid var(--line)}
th{color:var(--dim);font-size:13px}
tr:last-child td{border-bottom:none}
th:first-child,td:first-child{text-align:left}
td:first-child,.muted,footer{color:var(--dim)}
strong{color:var(--green)}
#cursor{font-weight:700;font-size:24px;min-width:106px}
#slider{width:100%;margin:13px 0;accent-color:var(--green);cursor:pointer}
#window{margin-left:auto}
.jump{margin-top:10px}
.jump button{padding:6px 11px;font-size:13px}
.strip{justify-content:space-between;gap:8px;margin-bottom:5px}
.plot{position:relative;height:192px;margin-top:7px;cursor:crosshair;touch-action:pan-y}
canvas{width:100%;height:100%;display:block}
.cursor{width:1px;position:absolute;top:5px;bottom:29px;background:#132a25;pointer-events:none}
.legend{min-height:24px;font-size:14px;gap:7px 18px}
.legend span:before{content:"";width:12px;height:4px;border-radius:2px;background:currentColor;display:inline-block;vertical-align:3px;margin-right:6px}
.legend b{font-size:15px;padding-left:6px}
#situation{font-size:15px;font-weight:650;color:var(--green)}
.side h2,.side h3{margin:2px 0 8px}
.side h3{margin-top:17px}
.hint{font-size:13px;color:var(--dim);margin-top:10px}
#measure{background:#163a32;color:white}
#measure strong{color:var(--mint)}
#measure h2{font-weight:600}
#measure .muted{color:#bcdacc}
#measure b{font-size:17px}
#measure p{margin:6px 0}
#warning{color:var(--orange);font-weight:600}
#summary .warn{color:var(--orange)}
.cameraPair{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.cameraPair canvas{image-rendering:pixelated;aspect-ratio:188/120;background:#1d292a;height:auto}
.cameraPair h3{margin-bottom:8px}
#lensline{margin-top:10px;display:flex;align-items:center;justify-content:space-between;flex-wrap:wrap}
@media(max-width:500px){.cameraPair{grid-template-columns:1fr}}
details summary{cursor:pointer;font-size:16px;font-weight:600}
details p{margin:9px 0}
footer{font-size:13px}
[hidden]{display:none!important}
@media(max-width:980px){.layout{grid-template-columns:1fr}.summary{grid-template-columns:repeat(3,1fr)}.plot{height:210px}nav{margin-left:0}}
@media(max-width:650px){.summary{grid-template-columns:1fr 1fr;gap:14px}.summary b{font-size:24px}.box,.summary{padding:14px 13px}h1{font-size:21px}header>div{gap:10px}.logo{font-size:19px}.legend{gap:5px 12px}.tools{gap:6px}#window{margin-left:0}td,th{font-size:13px}.wide{grid-column:1/-1}#cursor{font-size:19px}button,select{min-height:40px;padding:7px 10px}.plot{height:180px}}
</style>
</head>
<body>
<header><div><div class="logo">22</div><div><h1>曲径通幽 · 车载数据回放</h1><p id="subtitle">正在读取本地记录</p></div><nav id="files"></nav></div></header>
<main>
<section class="summary" id="summary" aria-label="本次测量结果"></section>
<div class="layout">
<div>
<section class="box">
<div class="strip"><span id="cursor"></span><span id="situation"></span><a id="frame"></a></div>
<input id="slider" type="range" min="0" max="1" value="0" step="1" aria-label="仿真时间，每步两毫秒">
<div class="tools">
<button id="play" class="accent">播放</button><button id="prev">−2 ms</button><button id="next">+2 ms</button>
<select id="rate" aria-label="播放速度"><option value=".1">0.1 倍速</option><option value="1" selected>1 倍速</option><option value="4">4 倍速</option></select>
<select id="window" aria-label="时间窗口"><option value="0">看全程</option><option value="10">看 10 秒</option><option value="2">看 2 秒</option><option value=".2">看 200 ms</option></select>
</div>
<div class="jump" id="marks"></div>
</section>
<section id="camera" hidden class="box">
<div class="cameraPair"><div><h3>相机原始灰度图</h3><canvas id="input" width="188" height="120" aria-label="控制器收到的相机画面"></canvas></div>
<div><h3>C 逐行扫描结果</h3><canvas id="output" width="376" height="240" aria-label="左边、右边、中线与前瞻位置"></canvas></div></div>
<div id="lensline"><strong id="stage"></strong><span id="vision"></span></div>
<p class="hint">青色为左边，红色为右边，绿色为检测中点，黄线为前瞻行。砖区保向与环岛动作期间，图像中点可能偏离车辆选定的路线。</p>
</section>
<div id="charts"></div>
</div>
<aside class="side">
<section class="box" id="measure"></section>
<section class="box" id="powerPanel" hidden><div class="strip"><h2>2S 电源与 PCB</h2><a id="openBoard" href="board.html">查看支路分析 ↗</a></div>
<table id="supply"></table><p id="powerNote" class="hint"></p></section>
<section class="box"><h2>后轮 · 编码器和驱动</h2><table id="motors"></table><p id="power" class="hint"></p>
<h3>六轴 IMU</h3><table id="imu"></table><p class="hint">角速率为 rad/s，比力为 m/s²。静置时竖直轴通常接近 +9.81。</p>
<h3>轮地接触</h3><table id="contact"></table><p id="warning"></p>
<p class="hint" id="threshold"></p></section>
<section class="box"><h2>滑移峰值与接地</h2><table id="peaks"></table><p class="hint" id="coverage"></p></section>
<section class="box" id="lapbox"><h2>计时线与车身均速</h2><table id="laps"></table><p id="stop" class="hint"></p></section>
</aside>
</div>
<details class="box" open><summary>怎么读这次数据</summary>
<p id="desc"></p><p id="note"></p>
<p>车身速度取后轴中点沿车身纵向的分量。编码器速度取两个后轮的滤波轮速均值。转弯时，内外轮速度不同很正常。逐轮滑移由轮胎与路面接触点的相对速度计算，未给控制器读取。</p>
<p>纵滑百分比低速时不显示，轮胎失去法向支撑时也不显示。正值表示轮缘相对路面向后滑，负值常见于制动。缺测和零值有不同含义。</p>
<p>横轴为仿真秒数。点击图线或拖动进度条定位，左右方向键步进 2 ms，按住 Shift 步进 100 ms。全程缩略绘制保留每个像素区间的极值，读数使用对应的原采样。过线记录来自裁判时间插值。</p>
<div class="tools" id="raw"></div></details>
<footer>训练场仿真结果 · 本页使用同目录原始日志生成，浏览器断网也能回放。控制板和轮胎尚需实测标定。</footer>
<noscript>请用本机浏览器打开并启用 JavaScript，或直接查看目录中的 physics_500hz.csv。</noscript>
</main>
<script type="application/json" id="meta">@@META@@</script>
<script type="application/json" id="log">@@DATA@@</script>
<script>@@JS@@</script>
</body>
</html>
