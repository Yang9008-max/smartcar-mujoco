"""Measure the actual three-wheel MJCF, including the battery and camera mount.

All lengths returned in millimetres. Does not need a renderer or advance the car.
For this fork, rotating its entire planar envelope around the steering axis gives
a conservative bound for every steering angle, including the limits.
"""
from pathlib import Path
import argparse
import json
import mujoco as mj
import numpy as np
from build_scene import build,load_model
from track import SCENES,Track,config_for,HERE

G=mj.mjtGeom
def extent(kind,size,rotation):
    """Axis-aligned half extents of a primitive in chassis coordinates."""
    a=np.abs(rotation[:,2])
    if kind==G.mjGEOM_BOX:return np.abs(rotation)@size
    if kind==G.mjGEOM_CYLINDER:return size[0]*np.sqrt(np.maximum(0.,1.-a*a))+size[1]*a
    if kind==G.mjGEOM_CAPSULE:return size[0]+size[1]*a
    if kind==G.mjGEOM_SPHERE:return np.full(3,size[0])
    if kind==G.mjGEOM_ELLIPSOID:return np.linalg.norm(rotation*size,axis=1)
    raise ValueError(f'车身含尚未支持的几何类型 {kind}，请先确定其外廓')

def measure_chassis(m):
    """Measure at neutral steer with the chassis upright. Never mutate live data."""
    d=mj.MjData(m)
    d.joint('steer').qpos[0]=0
    mj.mj_forward(m,d)
    root=m.body('chassis').id
    fork=m.body('front_fork').id
    rot=d.xmat[root].reshape(3,3).T
    def local(v):return rot@(v-d.xpos[root])
    pivot=local(d.joint('steer').xanchor)[:2]
    if abs((rot@d.joint('steer').xaxis)[2])<.999999:
        raise ValueError('当前转向包络只适用于竖直转轴')
    lo=np.full(3,np.inf);hi=-lo
    sweep_lo=lo[:2].copy();sweep_hi=hi[:2].copy()
    wheel={};geoms=0
    for i in range(m.ngeom):
        b=int(m.geom_bodyid[i])
        if m.body_rootid[b]!=root:continue
        geoms+=1
        p=local(d.geom_xpos[i])
        size=m.geom_size[i]
        R=rot@d.geom_xmat[i].reshape(3,3)
        e=extent(m.geom_type[i],size,R)
        lo=np.minimum(lo,p-e);hi=np.maximum(hi,p+e)
        name=m.geom(i).name
        if name in ('left_tire','right_tire','front_tire'):
            if m.geom_type[i]!=G.mjGEOM_CYLINDER or abs(R[1,2])<.999999:
                raise ValueError('此版测量要求轮胎为正向安装的圆柱')
            wheel[name[:-5]]=(p,size)
        while b not in (root,fork):
            b=int(m.body_parentid[b])
        if b==fork:
            # Enclose each local rectangle in a disk about the vertical pivot.
            r=np.linalg.norm(np.abs(p[:2]-pivot)+e[:2])
            low=pivot-r;high=pivot+r
        else:
            low=p[:2]-e[:2];high=p[:2]+e[:2]
        sweep_lo=np.minimum(sweep_lo,low);sweep_hi=np.maximum(sweep_hi,high)
    l,r,f=(wheel[k] for k in ('left','right','front'))
    centers=abs(l[0][1]-r[0][1])
    net=centers-l[1][1]-r[1][1]
    wheelbase=abs(f[0][0]-(l[0][0]+r[0][0])/2)
    mm=lambda x:round(float(x)*1000,6)
    diam={n:mm(2*size[0]) for n,(_,size) in wheel.items()}
    span=list(map(mm,hi-lo))
    envelope=list(map(mm,sweep_hi-sweep_lo))
    checks=dict(inside_clearance_120=mm(net)>=120,wheelbase_150=mm(wheelbase)>=150,
                diameters_below_70=max(diam.values())<70,steering_envelope_below_250=max(envelope)<250)
    return dict(geoms=geoms,rear_center_distance_mm=mm(centers),
                tire_widths_mm={n:mm(2*size[1]) for n,(_,size) in wheel.items()},
                tire_diameters_mm=diam,inside_clearance_mm=mm(net),wheelbase_mm=mm(wheelbase),
                neutral_lwh_mm=span,steering_lw_upper_mm=envelope,checks=checks,ok=all(checks.values()))

def main():
    parser=argparse.ArgumentParser(description='按模型实测两胎内侧净距、轴距、轮径和车身投影')
    which=parser.add_mutually_exclusive_group()
    which.add_argument('--layout',choices=(*SCENES,'all'),default='standard')
    which.add_argument('--xml',type=Path,help='指定本项目的场景文件，保留相邻的 surface.png')
    parser.add_argument('--out',type=Path,help='另存测量 JSON')
    args=parser.parse_args()
    files=({args.xml.stem:args.xml} if args.xml else
           {k:build(Track(config_for(k)),HERE/'scenes'/k) for k in (SCENES if args.layout=='all' else [args.layout])})
    result={}
    for key,path in files.items():
        q=result[key]=measure_chassis(load_model(path))
        print(key,'PASS' if q['ok'] else 'CHECK','净距',q['inside_clearance_mm'],'轴距',q['wheelbase_mm'],
              '轮径',q['tire_diameters_mm'],'直行长宽高',q['neutral_lwh_mm'],'转向长宽上界',q['steering_lw_upper_mm'],'mm')
    if args.out:
        args.out.parent.mkdir(parents=True,exist_ok=True)
        args.out.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf8')
    return 0 if all(q['ok'] for q in result.values()) else 1

if __name__=='__main__':raise SystemExit(main())
