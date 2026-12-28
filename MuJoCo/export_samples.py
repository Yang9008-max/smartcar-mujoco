"""将教学帧打包为本地 JS，使学习页以 file:// 打开时也能读 PGM。"""
from pathlib import Path
import base64,json
from track import HERE

spec=[
 ('straight','直道偏 4 cm','user_straight/frames/00_start','为什么车在左，图中道路却偏右？',
  '第 87 行两边是 45 和 163，中点 104。减参考列 94 得 +10 px，周围九行加权后约 +9.98 px，前轮向右。'),
 ('brick','砖阵 #239','replay_baseline/frames/f00239','白路变窄时，仍然有两条可信的边吗？',
  '第 239 帧是基础程序在两圈回放中绝对残差最大的一帧。切换二值底图，看看被当成边线的那一处究竟是路沿还是红砖。'),
 ('ring','单环 #488','replay_baseline/frames/f00488','在环口只看到一条边，该向哪边补？',
  '基础程序没有输出。另一份 edges.c 根据右边补线，给出 +13.04 px，但当前绕环分支的几何投影为 −37.95 px。对照报告中的彩色图，看右沿属于哪条路。'),
 ('turn','弯道','shadow_30/frames/05_turn','两条边都要看得见，才能过弯吗？',
  '先开八邻域看边缘去向，再对照 edges.c。单边补线需要用方向和路宽约束，在同一行简单平移半个路宽会出错。'),
 ('zebra','斑马线','shadow_30/frames/01_zebra','连续多行跳变意味着什么？','把前瞻行拖过斑马线。先排除条纹区域，再考虑用上方和下方的路沿补线。'),
 ('ramp','上坡','shadow_30/frames/02_ramp','平地量出的路宽还适用吗？','把测到的宽度记下来，和坡顶帧的同一行对照。'),
 ('crest','坡顶','shadow_30/frames/03_crest','看不到前路时，能不能用平面投影？','坡顶后的道路可能被遮住。加大前瞻范围不保证得到更多有用信息。'),
 ('cross','十字','shadow_30/frames/08_cross','横向白路和前方出口怎样分开？','上下一起看，测量是否有方向一致的出口。十字的转向不能只由最长白列决定。'),
 ('eight','八字入口','shadow_30/frames/09_eight','看到两个相似的开口时要选择哪个？','两个环都要绕。运动历史会改变所需的下一条路径，一张图不能告诉你前面已经绕过哪个环。'),
 ('switch','八字换环','shadow_30/frames/10_switch','下一次回到切点时，是换环还是出环？','对比八字入口图。把视觉证据和累计转角、已完成环数分开保存。'),
 ('exit','出口','shadow_30/frames/11_exit','白路终止还是单纯丢线？','找沿前进方向一致的终止边缘。还要排除斑马、暗区和坡顶后遮挡。'),
 ('gap','断路区','shadow_30/frames/12_gap','蓝布上没有路沿，失效信号怎么用？','在断路区找入口、估位和控制不能依赖最后一帧误差。不要把不存在的测量填成零。'),
 ('return','重新入轨','shadow_30/frames/13_return','看见一段白路就能交还控制吗？','连续确认身份、方向、双边、路宽、时间和通道安全。用断路接管页试一次短暂误检。')]
def export():
    entries=[]
    for key,title,stem,question,note in spec:
        path=HERE/'reports'/stem
        raw=path.with_suffix('.pgm').read_bytes()
        header=b'P5\n188 120\n255\n'
        if not raw.startswith(header) or len(raw)!=len(header)+188*120:raise ValueError(path)
        entries.append(dict(key=key,title=title,question=question,note=note,
                            pixels=base64.b64encode(raw[len(header):]).decode()))
    dest=HERE.parent.parent/'学习页'/'simframes.js'
    if not dest.parent.exists():raise FileNotFoundError('This optional exporter requires the full learning directory.')
    dest.write_text('window.SIMFRAMES='+json.dumps(entries,ensure_ascii=False)+';\n','utf8')
    print(len(entries),'raw grayscale examples',dest)
if __name__=='__main__':export()
