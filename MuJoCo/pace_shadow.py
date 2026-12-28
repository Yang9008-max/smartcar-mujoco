"""拿同一帧原始灰度图，单独比较两种阈值对赛道终点判定的影响。"""
from pathlib import Path
import csv
from PIL import Image,ImageDraw
import numpy as np
from board_port import NativePort,build,PACE
from pace_suite import ROOT,read
from pace_profiles import PRESETS
from measure import write_json
from transfer_figures import page
from gap_figure import D,G,A,M,W,B
from replay import clips

def review(root=ROOT/'illumination'):
    base=root/'fast';updated=root/'shade'
    ports=[NativePort(build(name=PACE,defines=PRESETS[tag])) for tag in ('fast','shade')]
    with (base/'telemetry.csv').open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
    i=next(i for i,r in enumerate(rows) if int(r['flags'])&16 and float(r['t_s'])>1.8)
    sample=next(v for j,v in enumerate(clips(base/'replay.npz')) if j==i)
    g=sample[1]
    va,vb=[p.probe(g) for p in ports]
    assert va.threshold==int(rows[i]['threshold']) and vb.threshold==70
    assert va.flags&16 and not vb.flags&16 and int(rows[i]['flags'])&16
    s,t=[read(d/'summary.json') for d in (base,updated)]
    assert s['end']=='NO_PROGRESS' and t['end']=='FINISHED' and t['completed_laps']==2
    assert s['run']['shadow_band'] and t['run']['shadow_band'] and s['run']['gain']==t['run']['gain']==.85
    stats=dict(frame_id=int(sample[3].frame_id),t_s=float(rows[i]['t_s']),middle_pixels=int(((g>=76)&(g<=105)).sum()),
               old=int(va.threshold),new=int(vb.threshold),old_gap=int(bool(va.flags&16)),new_gap=int(bool(vb.flags&16)),
               changed_pixels=int(((g>vb.threshold)&(g<=va.threshold)).sum()),
               shade_s=t['elapsed_s'],p95_mm=t['route']['p95_abs_lateral_mm'])
    write_json(root/'probe.json',stats);print(stats)
    Image.fromarray(g).save(root/'gray.png')
    im,d,text,box=page(1640,838,'一道阴影为什么像断口？','同一帧灰度图    /    单帧调用两次 C 扫线')
    text(40,173,f"仿真第 {stats['t_s']:.2f} 秒    ·    第 {stats['frame_id']} 帧    ·    在 188 × 120 的图像里，有 {stats['middle_pixels']:,} 个像素的灰度落在 76 至 105。",21,M)
    for j,(label,img,subtitle,color) in enumerate([
        ('原始灰度图',g,'路面连续，画面中有一条斜向暗带。',D),
        ('默认阈值  %d'%va.threshold,(g>va.threshold)*240,'中心出现暗区，程序报告疑似断口。',A),
        ('暗光试验阈值  %d'%vb.threshold,(g>vb.threshold)*240,'暗带内大部分白路保留，不再报断口。',G)]):
        x=32+530*j;box(x,208,514,446)
        text(x+22,245,label,24,color,True)
        crop=Image.fromarray(img.astype('uint8')).convert('RGB').resize((470,300),Image.Resampling.NEAREST)
        if j:
            draw=ImageDraw.Draw(crop)
            for col in range(70,119,8):
                row=114
                while row>39 and img[row,col]:row-=1
                if row<45 or row>104 or (img[row-15:row+1,col]>0).sum()>1:continue
                u=(col+.5)*2.5;v=(row+.5)*2.5
                draw.ellipse((u-4,v-4,u+4,v+4),fill='#ee8042')
        im.paste(crop,(x+22,276))
        text(x+20,612,subtitle,19,color,True)
    text(40,702,'橙点是从近处向上找出的七列白路终点。单帧只提出候选，车上还要检查连续多帧和里程一致性。',21,D)
    text(40,748,f"两次完整仿真分别用各自的相机画面。默认参数停在计时线附近，暗光参数跑完两圈用时 {t['elapsed_s']:.3f} 秒，后轴横向偏差 P95 达 {t['route']['p95_abs_lateral_mm']:.1f} mm。",20,M)
    text(40,790,'单帧对照只改阈值。两圈试验还降低了弯道速度并增加刹车距离。实际相机的曝光、底色和障碍物灰度需要重新采样。',19,M)
    im.save(root/'阴影与断口.png')
if __name__=='__main__':review()

