"""打包可独立编译的衔接版 C 源码。只复制本次算法与板级接口的依赖。"""
import argparse,hashlib,json,shutil,subprocess,sys,tempfile,zipfile
from pathlib import Path
from export_board import CORE,FILES,HERE
from pace_transition_driver import ROOT,key,make_sources
from pace_suite import read
from measure import write_json

NAMES=('reserve','balance')
ZIP=ROOT/'衔接版C源码.zip'
CONTROLLER=[n for n in FILES if n.startswith('controller/')]+['controller/transition.h']
INPUT=['controller/pace_gray.c',*CORE,'turn_meter.c']
OPTS=['-std=c99','-O2','-Werror','-Wextra','-Wall','-ffp-contract=off','-fno-math-errno',
      '-DQJ_GRAY_ONLY=1','-DQJ_SPORT_SIM=1','-Icontroller','-I../vision_lab']
ARCH=['-mcpu=cortex-m7','-mthumb','-mfpu=fpv5-sp-d16','-mfloat-abi=hard']
README="""# 曲径通幽 · 路段衔接试验

这份 C99 源码用于在电脑上研究灰度循迹。两种参数都启用了仿真速度。没有板级初始化、急停电路、元件实测、完整硬件保护和可烧录固件。不能用它直接带实车上赛道。初次接真实电机时，回到主移植包中的低速 board_gray.c，先断开动力核对接口。

## 在电脑上检验

把文件解压，进入 MuJoCo，在能找到 GCC 的 PowerShell 里执行下面两行。

    gcc '@reserve.rsp' controller/port/smoke.c -lm -o check.exe
    .\\check.exe

同理换成 '@balance.rsp' 测另一组参数。执行成功时程序安静退出，退出码为 0。smoke.c 只检查输入输出、混控和软件看门狗。两圈仿真仍在完整项目中运行。不要把所有 C 文件逐个加入编译，pace_gray.c 已包含其余算法。保留上一级 vision_lab 目录的相对位置。

## 从图像到转向

- controller/pace_gray.c 是唯一的高速控制入口。controller/port/board.h 定义图像、传感器和左右轮命令接口。controller/port/example.c 演示调用顺序。
- controller/experiments/entry.c 在计时线确认后，允许原有环岛候选在有限距离内继续获得图像证据。保持四票要求。
- controller/transition.h 用坡道状态、IMU 与路面遮挡行数提前启用单边修正。另一个函数只在前序动作的冷却距离内降低坡脚速度上限。调用在 explore_gray.c 和 pace_gray.c。
- turn_meter.c 是离线校核用的轮速和陀螺仪计算示例。它不参与转向。
- reserve 用于原车的练习试验。balance 参数更激进，仿真时还把等效 20 g 质量从高处移到底盘。配重变化只在仿真模型中施加，编译常量不会改变机械结构。两套完整的宏见上一级 version.json，示例命令已包含在 rsp 文件中。

在原项目的 MuJoCo 目录可用以下命令精确复现入口接环、坡后砖块两场对照。日志写入独立目录。

    .\\.venv\\Scripts\\python.exe pace_transition.py --profile balance --relocate-g 20 --layout ring_entry
    .\\.venv\\Scripts\\python.exe pace_transition.py --profile balance --relocate-g 20 --layout compact --course-seed 36110
"""

def sources(out):
    if out.exists() and (not out.is_dir() or any(out.iterdir())):raise ValueError('导出目录应为空')
    out.mkdir(exist_ok=True,parents=True)
    dest=out/'MuJoCo'
    with tempfile.TemporaryDirectory() as s:
        base=Path(s)
        make_sources(base)
        for n in CONTROLLER:
            (dest/n).parent.mkdir(exist_ok=True,parents=True)
            shutil.copyfile(base/'MuJoCo'/n,dest/n)
        shutil.copytree(base/'vision_lab',out/'vision_lab')
        shutil.copyfile(base/'version.json',out/'version.json')
    cfg=read(out/'version.json')
    assert cfg['build']==key()
    for n in ('turn_meter.c','turn_meter.h'):shutil.copyfile(HERE/n,dest/n)
    for name in NAMES:
        args=[*OPTS,*['-D'+d for d in cfg['defines'][name]],*INPUT]
        (dest/(name+'.rsp')).write_text('\n'.join(args)+'\n',encoding='ascii')
    (out/'README.md').write_text(README,encoding='utf8')
    return dest/'controller'

def package(verify_inputs=False):
    with tempfile.TemporaryDirectory() as tmp:
        temp=Path(tmp)
        base=temp/'source'
        sources(base)
        archive=temp/'src.zip'
        files=sorted(x for x in base.rglob('*') if x.is_file())
        with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as z:
            for f in files:z.write(f,f.relative_to(base).as_posix())
        extract=temp/'check'
        with zipfile.ZipFile(archive,'r') as z:
            assert z.testzip() is None
            z.extractall(extract)
        for f in files:assert f.read_bytes()==(extract/f.relative_to(base)).read_bytes()
        cwd=extract/'MuJoCo'
        result=dict(build=key(),archive_sha256=hashlib.sha256(archive.read_bytes()).hexdigest(),
                    files=len(files),profiles={})
        def call(*cmd):subprocess.run(cmd,cwd=cwd,check=True,timeout=100)
        for name in NAMES:
            resp='@'+name+'.rsp'
            call('gcc',resp,'controller/port/smoke.c','-lm','-o','check.exe')
            call(str(cwd/'check.exe'))
            call('arm-none-eabi-gcc',*ARCH,resp,'-c','controller/port/example.c')
            res=dict(native_smoke=True,cortex_m7_objects=True)
            if verify_inputs:
                call('gcc',resp,'-shared','-static-libgcc','-Wl,--export-all-symbols','-lm','-o',name+'.dll')
                # 子进程退出后即可释放 Windows 的动态库文件句柄。
                tests=('practice',) if name=='reserve' else ('entry','bricks','entry_36113','standard')
                proc=subprocess.run([sys.executable,str(Path(__file__).resolve()),'--dll',str(cwd/(name+'.dll')),*tests],
                                    cwd=HERE,text=True,encoding='utf8',capture_output=True,timeout=250)
                if proc.returncode:raise RuntimeError(proc.stderr)
                res['replay']=json.loads(proc.stdout)
            print(name,res,flush=True)
            result['profiles'][name]=res
        assert result['build']==key()
        ROOT.mkdir(exist_ok=True,parents=True)
        shutil.copyfile(archive,ZIP)
        write_json(ROOT/'export_verified.json',result)
        print(ZIP,flush=True)

def verify_library(lib,names):
    from unittest.mock import patch
    from verify_pace import replay
    library=Path(lib)
    data={}
    with patch('pace_transition_driver.replay_build',return_value=library):
        for n in names:
            folder=ROOT/'replay'/n
            cfg=read(folder/'transition.json')
            assert cfg['profile']==library.stem and cfg['build']==key()
            r=replay(folder)
            assert max(r['max_wheel_diff'],r['max_angle_diff'])<.0001
            data[n]=r
    print(json.dumps(data))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--verify-inputs',action='store_true',help='用解压源码编译的 DLL 复算五次完整采集')
    p.add_argument('--dll',nargs='+',help=argparse.SUPPRESS)
    a=p.parse_args()
    if a.dll:verify_library(a.dll[0],a.dll[1:])
    else:package(a.verify_inputs)

