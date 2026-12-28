"""生成可单独编译的 C 对照版本。保留原版的源码与指纹以便重复已有成绩。"""
from pathlib import Path
from tempfile import TemporaryDirectory
import hashlib,shutil
from board_port import SRC,LAB,PACE,build
from pace_profiles import PRESETS,recorded
from pace_mass_suite import OUT,stamp
from pace_suite import read
from measure import write_json
DIR=Path(__file__).resolve().with_name('pace_window')
ROOT=OUT/'transition'
NAME='transition_v1'

def key():
    h=hashlib.sha256(stamp().encode())
    for f in (Path(__file__),DIR/'entry.c',DIR/'transition.h'):h.update(f.read_bytes())
    return h.hexdigest()

def make_sources(base):
    """把三处 C 改动写入新目录，可供直接阅读和单独交叉编译。"""
    if base.exists() and any(base.iterdir()):raise ValueError('需要空的导出目录')
    tree=base/'MuJoCo'/'controller'
    for f in sorted(SRC.rglob('*.[ch]')):
        dest=tree/f.relative_to(SRC)
        dest.parent.mkdir(exist_ok=True,parents=True)
        shutil.copyfile(f,dest)
    vision=base/'vision_lab';vision.mkdir()
    for n in ('vision.h','vision.c'):shutil.copyfile(LAB/n,vision/n)
    # 1. 延长计时线旁已有环岛候选的采样窗口，保持四票判据。
    shutil.copyfile(DIR/'entry.c',tree/'experiments/entry.c')
    shutil.copyfile(DIR/'transition.h',tree/'transition.h')
    def alter(src,old,new):
        p=tree/src
        code=p.read_text('utf8')
        if code.count(old)!=1:raise RuntimeError('源码结构变化，请先核对 '+src)
        p.write_text('#include "transition.h"\n'+code.replace(old,new),encoding='utf8')
    # 2. 坡道回平时，与视觉证据足够的单边遮挡处理交接。
    alter('explore_gray.c','if(closed>=4 && narrow<.76f && fabsf(w)<.44f && !explore.stage)',
        '''int edge_ok=qj_side_visible(explore.stage,slope.nose,closed,narrow,w,
                       obs.end_m || obs.transverse || obs.stripe);
    if(closed>=4 && narrow<.76f && fabsf(w)<.44f && edge_ok)''')
    # 3. 在前序动作冷却期内遇到坡脚时，更早降低目标车速。
    alter(PACE,'return PACE_CLIMB;','return qj_approach_grade(PACE_CLIMB,p.path,p.ban_until);')
    write_json(base/'version.json',dict(name=NAME,build=key(),defines={k:list(PRESETS[k]) for k in ('reserve','balance')}))
    return tree

def compile_port(profile='balance',arm=False,reports=(),extra_source=None,dest=None):
    if profile not in ('balance','reserve'):raise ValueError(profile)
    with TemporaryDirectory(prefix='qj_turn_') as tmp:
        tree=make_sources(Path(tmp))
        if extra_source:
            with (tree/PACE).open('a',encoding='utf8') as f:f.write('\n'+extra_source+'\n')
        return build(arm=arm,name=tree/PACE,gray=True,defines=('QJ_SPORT_SIM=1',*PRESETS[profile],*reports),dest=dest)

def replay_build(folder,arm=False,reports=()):
    """控制源码及编译常量与当时不一致时，拒绝将复算结果贴到旧记录。"""
    name=read(folder/'pace_profile.json')['name']
    meta=read(folder/'transition.json')
    if (meta['name']!=NAME or meta['build']!=key() or meta['profile']!=name or
        recorded(folder)!=PRESETS[name]):raise ValueError('衔接试验记录与当前源码不一致')
    return compile_port(name,arm,reports)

