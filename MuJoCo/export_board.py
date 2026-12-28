"""Package a clean portable C tree, extract and compile it before publishing."""
import argparse,subprocess,tempfile,zipfile,json,shutil
from pathlib import Path
from pace_profiles import PRESETS
HERE=Path(__file__).resolve().parent
CORE=['controller/port/board.c','controller/port/speed_pid.c','controller/port/drive_voltage.c','../vision_lab/vision.c']
FILES=['controller/'+s for s in ('board_gray.c','pcb_gray.c','field_gray.c','race_gray.c','explore_gray.c','pace_gray.c','pilot.c',
       'pilot_vision.h','pilot_gap.h','smartcar.h','cycle.h')]
FILES+=['controller/experiments/'+s+'.c' for s in 'terrain home relock calibrated grade entry finish'.split()]
FILES+=['controller/port/'+s for s in 'board.c board.h profile.h straight_vision.h speed_pid.c speed_pid.h drive_voltage.c drive_voltage.h example.c smoke.c'.split()]
FILES+=['从仿真到实车.md','断路怎么走.md','提速.md','提速复测.md','电源与PCB.md','power/reference_2s.json','power/parasitics.json']
FILES+=['stop_lab.c','turn_meter.h','turn_meter.c','pace_profiles.py','pace_mass.py','配重提速.md']
INFO="""# 曲径通幽 · 车载 C 移植包

本包是算法和接口示例。未提供单片机启动、外设初始化、中断、驱动保护和可烧录镜像。模拟电机与几何参数都要实测后替换。配套说明中的图表、视频和大型日志请在原项目中查看。

## 先验证接口

从解压出的 MuJoCo 文件夹运行以下命令。电脑运行 smoke.exe 时不接硬件。

    gcc -std=c99 -O2 -Wextra -Wall -ffp-contract=off -fno-math-errno -DQJ_GRAY_ONLY=1 -Icontroller -I../vision_lab controller/board_gray.c ../vision_lab/vision.c controller/port/board.c controller/port/speed_pid.c controller/port/drive_voltage.c controller/port/smoke.c -lm -o smoke.exe

## 接入工程

保留 MuJoCo 和 vision_lab 的相对位置。只把上述清单中的源文件加入工程，去掉 smoke.c，换成自己的任务代码。example.c 是任务顺序示例。board_gray.c 引入的其他 .c 不可重复编译。不要启用 fast-math。移植时确保视觉缓冲区在算法返回前一直有效。

1. 静止、驱动关闭时初始化配置。测量相机安装、左右脉宽、轴距、轮距、轮半径、编码器计数和方向，再替换 profile.h 与 QJCal。
2. 按定时器时间戳把图像、陀螺、比力和轮速送入 qj_step。跨任务使用完整、不可撕裂的指令快照。
3. 定时读两个轮子的增量，调用 qj_speed_step 和 qj_voltage。用 ADC 读到的母线电压。桥的 PWM 极性、刹车或滑行方式要与驱动器匹配。
4. 初次运行前，保持电机禁用，逐个验证急停、看门狗、过流过温、低压、失帧、传感器异常和误启动保护。真实的保护阈值由实物硬件决定。示例只做软件检查。
5. race_gray.c、field_gray.c、pcb_gray.c、explore_gray.c 和 pace_gray.c 为仿真对照源码。它们带有高速设置，仅供电脑试验。默认移植入口是低速 board_gray.c。
6. pace_presets.json 保存速度实验的编译常量。每项对应一个 -D 选项。仅供电脑仿真。pace_profiles.py 是原工程的参数与调用示例，离开完整仿真项目不能独立运行。stop_lab.c 是黑屏试验的独立模块，没有接入默认主循环。
7. turn_meter.c 和 turn_meter.h 用轮速与陀螺仪估算车身运动，供赛后核对。把 turn_meter.c 加入工程，向 qj_turn_meter 传入 SCInput、静止零偏和结果缓冲。返回位说明见头文件。该函数不修改输出指令。balance 只是另一组速度常量，配重试验对模型的改动只在电脑上执行。

先核对断路怎么走.md。短断路半圆分支有很强的几何前提。任何一项速度、航时、功耗、位置精度都未在目标主板上实测。
"""
def export(out):
    out.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory() as s:
        tmp=Path(s);zip_path=tmp/'src.zip'
        with zipfile.ZipFile(zip_path,'w',zipfile.ZIP_DEFLATED) as z:
            z.writestr('README.md',INFO)
            z.writestr('MuJoCo/pace_presets.json',json.dumps(PRESETS,indent=2))
            for filename in FILES:
                p=HERE/filename
                z.write(p,'MuJoCo/'+filename)
            for name in ('vision.h','vision.c'):z.write(HERE.parent/'vision_lab'/name,'vision_lab/'+name)
        with zipfile.ZipFile(zip_path) as z:z.extractall(tmp/'test')
        wd=tmp/'test'/'MuJoCo'
        flags=['-std=c99','-O2','-Wall','-Wextra','-Werror','-ffp-contract=off','-fno-math-errno','-DQJ_GRAY_ONLY=1','-Icontroller','-I../vision_lab']
        def run(*args):subprocess.run(args,cwd=wd,check=True,timeout=90)
        for driver in ('board_gray.c','pcb_gray.c','explore_gray.c','pace_gray.c'):
            opts=flags+(['-DQJ_SPORT_SIM=1'] if driver!='board_gray.c' else [])
            src=['controller/'+driver,*CORE]
            run('gcc',*opts,*src,'turn_meter.c','controller/port/smoke.c','-lm','-o','smoke.exe')
            run(str(wd/'smoke.exe'))
            run('arm-none-eabi-gcc','-mcpu=cortex-m7','-mthumb','-mfpu=fpv5-sp-d16','-mfloat-abi=hard',
                 *opts,'-c',*src,'turn_meter.c','controller/port/example.c')
            print(driver,'host smoke OK, Cortex-M7 objects OK')
        for name in PRESETS:
            opts=flags+['-DQJ_SPORT_SIM=1']+['-D'+n for n in PRESETS[name]]
            run('gcc',*opts,'-fsyntax-only','controller/pace_gray.c','stop_lab.c')
            run('arm-none-eabi-gcc','-mcpu=cortex-m7','-mthumb','-mfpu=fpv5-sp-d16','-mfloat-abi=hard',
                *opts,'-c','controller/pace_gray.c','stop_lab.c')
        print('Simulation profiles and stop experiment compile OK')
        shutil.copyfile(zip_path,out)
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=HERE/'reports/transfer/车载C移植包.zip')
    export(p.parse_args().out)

