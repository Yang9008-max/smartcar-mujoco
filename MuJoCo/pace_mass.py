"""独立的质量分布试验。只在创建该次 MuJoCo 模型时生效，不改场地文件或相机。"""
from contextlib import contextmanager
from unittest.mock import patch
import numpy as np
import mujoco as mj
import build_scene
import engine

# 两个位置都在车身坐标系。水平位置都与车身惯性中心的 x、y 坐标相同。
# 做的是相等质量的位置置换，取一个点质量近似，不声明有这款成品配件。
HIGH_Z=.245
LOW_Z=.020

def relocate(model,grams):
    """保持总质量和偏航惯量，按平行轴定理更新质心、滚转及俯仰惯量。"""
    if not 0<=grams<=25:raise ValueError('参考模型只做 0 至 25 g 的假设试验')
    k=model.body('chassis').id
    mass=float(model.body_mass[k])
    com=model.body_ipos[k].copy()
    inertia=model.body_inertia[k].copy()
    if not (np.allclose(model.body_iquat[k],[1.,0.,0.,0.]) and
            np.allclose(com,[.055,0.,.032]) and np.isclose(mass,.75) and
            np.allclose(inertia,[.0035,.0041,.0046])):
        raise ValueError('此试验只适用于现有参考模型，不能套用到新的整车惯量')
    car=float(model.body_subtreemass[k])
    moved=grams*.001
    def height():
        d=mj.MjData(model)
        mj.mj_forward(model,d)
        return float(d.subtree_com[k,2]-d.xpos[k,2])
    original=height()
    if moved:
        z=com[2]
        dz=moved*(LOW_Z-HIGH_Z)/mass
        change=moved*((LOW_Z-z)**2-(HIGH_Z-z)**2)-mass*dz*dz
        new=inertia.copy()
        new[0:2]+=change
        if new.min()<=0 or new.sum()<=2*new.max():raise ValueError('惯量不满足刚体条件')
        model.body_ipos[k,2]=z+dz
        model.body_inertia[k,:]=new
        mj.mj_setConst(model,mj.MjData(model))
    after=height()
    if (abs(original-after-moved*(HIGH_Z-LOW_Z)/car)>1.e-9 or
            abs(model.body_subtreemass[k]-car)>1.e-12 or model.body_inertia[k,2]!=inertia[2]):
        raise AssertionError('质量或平行轴复核失败')
    return dict(car_kg=car,group_kg=mass,shift_g=grams,from_z_m=HIGH_Z,to_z_m=LOW_Z,
                chassis_com_before_m=com.tolist(),chassis_com_after_m=model.body_ipos[k].tolist(),
                inertia_before_kg_m2=inertia.tolist(),inertia_after_kg_m2=model.body_inertia[k].tolist(),
                whole_car_com_above_axle_before_m=original,whole_car_com_above_axle_after_m=after,
                lower_mm=1000*(original-after))

@contextmanager
def fixture(grams):
    """桌面单场串行使用。在此 with 块之外始终使用原始车辆。"""
    meta={}
    def load(path):
        m=build_scene.load_model(path)
        meta.update(relocate(m,grams))
        return m
    with patch.object(engine,'load_model',load):
        yield meta

