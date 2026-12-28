<!doctype html>
<html lang="zh-CN"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>单次运行分析 · 曲径通幽</title>
<style>
/*THEME*/
#plot{width:100%;height:255px;cursor:crosshair;touch-action:pan-y}
#inspector{display:grid;grid-template-columns:minmax(0,1fr) 260px;gap:26px}
#inspector>div{min-width:0}
#now{font-size:14px;font-weight:650}
aside{padding:18px 20px;border-radius:13px;background:var(--deep);color:white;align-self:start}
aside h3{color:var(--mint);margin-bottom:6px}
aside div{display:flex;justify-content:space-between;gap:8px;font-size:14px;border-bottom:1px solid #294f48;padding:7px 0;line-height:1.5;text-align:right}
aside div span:first-child{color:#b9d1c8}
aside div:last-child{border:0}
.detail{margin-top:10px}.snapset img{width:100%;border-radius:10px;image-rendering:pixelated}
#legend{font-size:14px;display:flex;flex-wrap:wrap;gap:15px}
#legA{color:var(--action)}#legB{color:var(--purple)}
h1{font-size:clamp(25px,3vw,34px)}
#status{font-size:15px}
#which{max-width:100%}
#snaptime{margin-top:12px;font-weight:600}
#snaptime.other{color:var(--warm)}
#events .buttons{max-height:400px;overflow:auto}
@media(max-width:820px){#inspector{grid-template-columns:minmax(0,1fr)}#plot{height:215px}}
</style></head><body>
<header><div class="navin"><div><span class="logo">22</span><b>曲径通幽　/　运行分析</b></div>
<nav><a href="#trace">逐帧检查</a><a href="#areas">分路段统计</a><a href="summary.json">查看 JSON</a></nav></div></header>
<main>
<div class="tag" id="meta"></div>
<div class="titlebar"><h1 id="name"></h1><div class="buttons" id="downloads"></div></div>
<section class="box">
<div id="status" class="hint"></div>
<div class="kpis" id="kpis"></div>
<p id="context" class="small pad"></p>
<details id="settings" class="pad" hidden><summary id="setupCaption">查看训练条件</summary>
<p id="simSettings" class="small pad"></p></details>
<div id="parking" class="pad" hidden><h3>过线后的独立停车检查</h3><p id="stopresult" class="pad"></p><div class="buttons pad" id="stoplinks"></div></div>
</section>
<section class="box" id="trace">
<div class="titlebar"><h2>沿时间找问题</h2>
<div class="buttons" id="tabs"><button data-key="vision">图像偏差</button><button data-key="body">车身偏差</button><button data-key="steer">转向</button><button data-key="speed">速度</button><button data-key="inertial" hidden>两道横移</button><button data-key="near" hidden>远近两行</button><button data-key="nose" hidden>车头仰角</button><button data-key="home" hidden>对准入口</button></div></div>
<div id="inspector" class="pad"><div>
<div id="legend"><b id="legA"></b><b id="legB"></b><span>底部橙段为本帧无有效偏差</span><button id="zoom" aria-pressed="false">放大当前 3 秒</button></div>
<canvas id="plot" aria-label="本次实验随时间变化的曲线，可点击查看或使用下方滑杆逐帧选择"></canvas>
<div class="titlebar"><output id="now" for="index"></output><span class="buttons"><button id="prev">前一帧</button><button id="next">后一帧</button></span></div>
<input type="range" id="index" min="0" value="0" aria-label="按时间选择控制采样">
<div id="returnInfo" hidden><p class="hint pad" id="returnText"></p><div class="buttons pad" id="returnLinks"></div></div>
<div id="terrainInfo" hidden><p class="hint pad" id="terrainText"></p><div class="buttons pad" id="terrainLinks"></div></div>
<div class="buttons"><button id="maxerr">最大图像残差</button><button id="lost">最长连续失效</button><button id="maxbody">最大车身偏差</button><button id="firststop">首次请求停车</button><button id="near" hidden>看最近的截图</button></div>
</div><aside id="picked" class="tabular"></aside></div>
<p class="small pad" id="tracehint"></p>
</section>
<section class="box" id="snapshots" hidden>
<div class="titlebar"><h2>保存下来的相机帧</h2><select id="which" aria-label="保存的帧"></select></div>
<div class="small" id="snaptime"></div>
<div class="split snapset pad">
<figure><img id="source" alt="未叠加标记的 RGB 图像"><figcaption>相机原图　188 × 120</figcaption></figure>
<figure><img id="lines" alt="C 输出的左右边、估计中点和紫色参考投影"><figcaption>蓝为左边，红为右边，绿为中线，紫色虚线为参考投影</figcaption></figure>
</div>
<div class="titlebar pad"><div class="buttons" id="files"></div></div>
</section>
<section class="box" id="areas">
<h2>哪些路段最容易失效</h2>
<p class="small pad" id="breakdownIntro">点路段名定位第一次出现。P95 是绝对图像残差的第 95 百分位，仅统计有输出且有参考投影的样本。没有可比帧时留空。</p>
<div class="tbl"><table><thead><tr><th>画面所在路段</th><th>采样数</th><th>有效输出率</th><th>有参考投影</th><th>可比帧</th><th>中位数 / px</th><th>P95 / px</th></tr></thead><tbody id="breakdown"></tbody></table></div>
</section>
<section class="box" id="events" hidden><h2>过线与判罚</h2><p class="small">点击事件定位当时的控制输出，图像选取已保存的最近截图。记录按仿真时间排列，训练判罚不代表官方裁定。</p><div class="buttons pad" id="eventlist"></div></section>
</main>
<footer>曲径通幽 · MuJoCo 视觉与循迹　/　图像右偏为正，车身相对参考线左偏为正，舵角左转为正。</footer>
<script>const data=/*DATA*/;
/*CODE*/
</script></body></html>
