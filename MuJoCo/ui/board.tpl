<!DOCTYPE html>
<html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>2S 供电与 PCB · 曲径通幽</title>
<style>
*{box-sizing:border-box}html{scroll-padding-top:86px}body{margin:0;background:#f1f4ef;color:#183b34;font:15px/1.62 "Segoe UI","Microsoft YaHei",sans-serif;font-variant-numeric:tabular-nums}
a{color:#11685b;text-underline-offset:4px;text-decoration-thickness:1px}a:hover{color:#963d11}h1,h2,h3,p{margin:0}h1{font-size:clamp(25px,3.4vw,39px);letter-spacing:.03em;line-height:1.32;margin:.18em 0}h2{font-size:21px;line-height:1.42}h3{font-size:16px}p,.note{color:#566e66}small,.mini{font-size:13px}small{color:#61756e}main,header>div,.control>div,footer{width:min(1400px,96%);margin:auto}main{display:grid;gap:16px;padding:16px 0}
header{background:#10372f;color:#f5fbeb;padding:25px 0 18px}header p{color:#cfe2d3}header small,.tag{color:#baf69b;font-weight:600;letter-spacing:.11em}header a{color:#fff}header a:hover{color:#baf69b}
.row{display:flex;align-items:center;gap:8px 15px;flex-wrap:wrap}.split{justify-content:space-between}.grid{display:grid;gap:12px;grid-template-columns:repeat(4,minmax(0,1fr))}.stat{border-left:2px solid #79a896;padding-left:15px;line-height:1.3}.stat b{font-size:clamp(22px,2.4vw,31px);display:block;font-weight:600;color:#f7ffec}.stat span{font-size:13px;color:#c6ded2}.stat em{font-size:16px;font-style:normal}.stats{margin-top:22px}
button,select,.btn{border-radius:6px;border:1px solid #b8cdc3;background:#fff;color:#14584e;text-decoration:none;cursor:pointer;padding:6px 11px;font:inherit;font-size:14px;line-height:1.5}button:hover,select:hover,.btn:hover{border-color:#0b6859;color:#0b6859;background:#f0fbf0}button.chosen,.hot{background:#126255;color:white;border-color:#126255}button.chosen:hover,.hot:hover{background:#014a40;color:#fff}
:focus-visible{outline:3px solid #d9792b;outline-offset:2px}.control{position:sticky;z-index:8;top:0;background:#fcfdfa;border-bottom:1px solid #cfddd4;padding:10px 0;box-shadow:0 2px 11px #2446360a}.control>div{display:flex;align-items:center;gap:9px;flex-wrap:wrap}input[type=range]{accent-color:#137968;flex:1;min-width:140px;cursor:pointer}#clock{font:700 21px Consolas,monospace;min-width:108px}
section{background:#fff;border:1px solid #dce6dc;border-radius:11px;padding:19px 22px;min-width:0;display:grid;gap:13px;grid-template-columns:minmax(0,1fr)}.k{color:#43866a;font-size:13px;letter-spacing:.08em;margin-right:10px;font-weight:600}.source{display:grid;grid-template-columns:1fr .93fr 1.06fr 1.06fr;gap:20px}.power{position:relative;border:1px solid #cbded3;border-radius:9px;padding:12px 14px;background:#f6faf6;min-width:0;display:flex;flex-direction:column;justify-content:center}.power strong{color:#115f54;font-weight:650;font-size:20px;display:block;line-height:1.45}.power span{color:#465f55;font-size:14px}.source .power+.power:before{content:'→';position:absolute;right:calc(100% + 2px);color:#598973;font-size:17px}.power.dark{background:#16483f;color:#fff;border-color:#16483f}.power.dark strong{color:#cbf9a9}.power.dark small,.power.dark span{color:#e1eee5}.branches,.rails{position:relative;padding-top:14px}.branches:before,.rails:before{content:'';position:absolute;top:0;left:12.5%;width:75%;height:1px;background:#92b9a4}.branches>.power:before,.rails>.power:before{content:'';position:absolute;top:-15px;left:50%;height:14px;border-left:1px solid #92b9a4}.power.highlight{background:#fef6e9;border-color:#edd6b2}.power.highlight strong{color:#964517}.power small{margin-top:4px}.caption{padding:6px 10px;color:#365f4e;background:#ebf4ee;border-radius:5px;overflow-wrap:anywhere}.graph{display:block;width:100%;height:186px;touch-action:pan-y}.inspect{cursor:crosshair}#trace{height:235px}.legend{display:inline-flex;gap:6px;align-items:center}.legend:before{content:'';height:3px;width:19px;background:var(--ink);border-radius:2px}
.scroll{overflow:auto}table{border-collapse:collapse;width:100%;white-space:nowrap;font-size:14px}th,td{padding:8px 11px;text-align:right;border-bottom:1px solid #e7eee8}thead th{background:#eef4ef;color:#496657;font-weight:600}tbody tr:hover,tbody tr.active{background:#f3faed}th:first-child,td:first-child{text-align:left}td button{font-size:13px;padding:3px 8px}.bad{color:#a3431c;font-weight:650}.good{color:#126255;font-weight:650}.bar{background:linear-gradient(90deg,#e0eee0 var(--pct),transparent var(--pct))}.lines{display:grid;grid-template-columns:1.1fr 1fr;gap:20px}
[hidden]{display:none!important}footer{padding:3px 0 30px;color:#64766b}noscript{display:block;padding:22px;font-size:18px;background:#fff4dd}
@media(max-width:960px){.grid,.source{grid-template-columns:1fr 1fr;gap:9px}.source .power+.power:before,.branches:before,.branches>.power:before,.rails:before,.rails>.power:before{display:none}.branches,.rails{padding:0}.lines{grid-template-columns:1fr}.control{position:static}html{scroll-padding-top:10px}.power span{font-size:13px}section{padding:15px}.stat{margin-top:6px}}
@media(max-width:530px){main,header>div,.control>div,footer{width:95%}.power{padding:9px}.power strong{font-size:16px}.power span,.power small{font-size:12px}.power h3{font-size:14px}section{padding:12px}.row{gap:8px}h2{font-size:19px}button,select,.btn{font-size:13px;padding:6px}.control input{order:9;flex-basis:100%}.stats{margin-top:10px}.stat{padding-left:9px}.stat b{font-size:21px}}
</style>
<body>
<header><div>
<div class="row split"><small>曲径通幽　/　MUJOCO　　电气回放</small><nav class="row mini"><a href="#map">供电路径</a><a href="#plots">波形</a><a href="#copper">铜箔</a><a href="#check">告警</a><a id="spLink" href="#spice">开关纹波</a><a id="sweepLink" href="#cases">工况</a></nav></div>
<h1>2S 电池与参考板</h1><p id="subtitle">电路使用假设参数。所有电流为仿真量，温度为热模型估计。</p>
<div class="grid stats" id="stats"></div></div></header>
<noscript>预览器阻止了脚本。请用 Edge 或 Chrome 打开本机的 board.html，也可以直接查看 board_500hz.csv。</noscript>
<div class="control"><div>
<output id="clock">0.000 s</output><button id="back" title="左方向键">−2 ms</button><input aria-label="仿真时刻" type="range" min="0" step="1" id="cursor"><button id="next" title="右方向键">+2 ms</button>
<button id="peak">电流峰值</button><button id="sag">母线最低</button><button id="brake">制动</button><button id="servo">舵机峰值</button><a class="btn hot" id="drive" href="dashboard.html">同刻看车与相机 ↗</a></div></div>
<main>
<section id="map"><div class="row split"><h2><span class="k">01</span>沿供电路径看电流</h2><small id="parts"></small></div>
<div class="source" id="src"></div><div class="grid branches" id="branches"></div>
<div class="caption" id="kcl"></div>
<h3>5 V 分支与 3.3 V 负载</h3><div class="grid rails" id="loads"></div>
<p class="mini">电池正电流代表放电，母线电容正电流代表充电。电机绕组电流与 H 桥母线电流分开显示。这里是 2 ms 步长的等效量，PWM 周期内的电流见开关纹波。</p></section>
<section id="plots"><div class="row split"><h2><span class="k">02</span>电压、电流与热响应</h2><div class="row"><select id="channel" aria-label="波形组"></select><select id="span" aria-label="显示时长"><option value="0">完整运行</option><option value="5">5 秒</option><option value=".5">500 ms</option><option value=".1">100 ms</option></select></div></div>
<div id="legend" class="row mini"></div><canvas id="trace" class="graph inspect" aria-label="所选物理量的时序波形"></canvas>
<div class="scroll"><table><thead><tr><th>信号</th><th>光标值</th><th>全程最小</th><th>均值</th><th>有效值</th><th>最大值</th><th>最小值时刻</th><th>最大值时刻</th></tr></thead><tbody id="ranges"></tbody></table></div>
<p class="mini">点击曲线或表中的时刻定位。电气统计含发车和停车，计圈只使用三次过线之间的记录。全程图保留每个像素时窗内的峰谷。</p></section>
<section id="copper"><div class="row split"><h2><span class="k">03</span>铜箔、过孔与温升</h2><a href="paths.csv">下载路径统计 CSV</a></div>
<div id="thermals" class="caption"></div>
<div class="scroll"><table><thead><tr><th>路径</th><th>长 × 宽 mm</th><th>并联孔</th><th>20 °C mΩ</th><th>当前 mV</th><th>峰值 mV</th><th>峰值 A</th><th>RMS A</th><th>均损 mW</th><th>当前 °C</th><th>最高 °C</th><th>温升 K</th></tr></thead><tbody id="paths"></tbody></table></div>
<p class="mini">主正、主地分别计算，其余路径长度含回路。铜损使用电流平方，绕组侧按区间内的 RL 积分。支路表中的电流 RMS 以 2 ms 样本计算。结温和温升采用集总热阻、热容，无法代替实板热测试。</p></section>
<section id="check"><h2><span class="k">04</span>参考阈值与守恒检查</h2>
<div class="lines"><div class="scroll"><table><thead><tr><th>检查量</th><th>阈值</th><th>越限时长</th><th>首次</th></tr></thead><tbody id="alarms"></tbody></table></div><div><div id="energy"></div><p class="mini" id="balance"></p></div></div>
<p class="mini">阈值来自本次 circuit.json，只用于筛选仿真工况。欠压告警不模拟保护板断电。未触发也不能证明实物满足额定指标。</p></section>
<section id="spice" hidden><div class="row split"><h2><span class="k">05</span>ngspice 开关纹波</h2><div class="row"><select id="waveCase" aria-label="开关工况"></select><select id="waveType" aria-label="开关波形"><option value="voltage">母线与桥端电压</option><option value="current">电池与电容电流</option><option value="phase">母线纹波对比</option></select></div></div>
<div id="wLegend" class="row mini"></div><canvas id="wave" class="graph" aria-label="最后两个 PWM 周期"></canvas>
<p class="caption" id="wInfo"></p><div class="scroll"><table><thead><tr><th>开关测试</th><th>取样时刻</th><th>母线 mVpp</th><th>母线最低 V</th><th>电池峰值 A</th><th>总电容 RMS A</th><th>主地峰值 mV</th><th>资料</th></tr></thead><tbody id="waveRows"></tbody></table></div>
<p class="mini">选取若干 2 ms 工作点，把电机平均绕组电流固定为脉冲负载。图示末两个周期，统计覆盖末十周期。局部去耦与寄生参数均为假设，未包含完整 MOS 管、反向恢复或实板提取。<a href="spice/checks.csv">全部测量值</a>　<a href="spice/parasitics.json">寄生参数</a></p></section>
<section id="cases" hidden><div class="row split"><h2><span class="k">06</span>相同 C 程序下的工况对照</h2><a href="../pcb_sweep/results.csv">完整工况 CSV</a></div>
<p id="passed"></p><div class="scroll"><table><thead><tr><th>工况（电脑原生 C）</th><th>两圈 s</th><th>均速 m/s</th><th>母线最低 V</th><th>单节最低 V</th><th>电流峰值 A</th><th>铜损 W</th><th>失载轮时长 ms</th><th>结果</th></tr></thead><tbody id="caseRows"></tbody></table></div>
<p class="mini">失载按三轮分别累计后相加。未通过的判据可点开原始结果查看，车轮失载与持续滑移是两项不同的检查。</p></section>
</main>
<footer><div class="row"><a href="dashboard.html">行驶与视觉</a><a href="board_500hz.csv">500 Hz 电气 CSV</a><a href="electrical.json">全程统计</a><a href="circuit.json">本次电路参数</a><a href="board_log.npz">双精度原始数据</a></div></footer>
<script>const M=@@META@@, RAW=@@DATA@@;
@@JS@@
</script></body></html>
