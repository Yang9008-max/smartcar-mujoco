"""Console launcher. Every new experiment uses its own timestamped directory."""
from pathlib import Path
from datetime import datetime
import os,shutil,sys,subprocess,webbrowser

HERE=Path(__file__).resolve().parent
MINE=HERE/'controller'/'mine.c'
MIXED='--gyro-bias-dps .3 --gyro-noise-dps .08 --wheel-noise .005 --latency 1 --noise 2 --blur .3 --drop-every 14'.split()
MENU="""
  曲径通幽   /   MuJoCo 三轮车                 188 × 120

  J   跑车与实时仪表    2 m/s 两圈、视觉提速、自己的 C、调 2S 电池和 PCB 参数、PID
  D   看结果和回放      提速图解、最新相机、IMU、编码器、打滑、供电与温升
  P   相机识路两圈      1～6 场用 pilot.c，第 7 场用 entry.c 自主停车
  T   相机计圈和停车    finish.c 自己找第 3 次斑马线并减速，或测自己的 C
  1   对照已测绘路线    预存标准场路线，map_demo.c 驾驶，4 倍速
  2   找出丢线的原因    参考驾驶，自己的 C 只处理图像
  3   测直道纠偏        向左偏 4 cm 起步，自己的 C 接管，3 秒
  4   练习单边循迹      从弯道前出发，运行示例 edges.c
  5   从车库实测        自己的 C 控制全车，记录两圈和判罚
  6   键盘驾驶          W / X 加减速，A / D 转向，C 回正，B 刹车
  7   固定输入回放      用自己的 C 跑标准场前 560 帧，不改变车的轨迹
  V   双程序逐帧对照    第 488 帧、灰度曲线、自己的程序与示例
  R   导入外部画面      24 帧格式样例，或测自己的 188 × 120 原图和传感器
  K   直道路宽标定      估计新镜头的远近像素宽度，回放改动前后
  L   先标中点再测代码  在放大的原图上点两边，按 Q 生成像素误差报告
  W   看前轮如何滚动    只打方向、直行、左转、右转，核对仿真关节和力矩
  G   过门与识别门柱    三种门宽，比较原车、修正方案与自己的程序
  B   批量验证自己的 C  同帧与局部、六场整圈，或七场整圈加自主停车
  F   故障与难点对照    零偏、延迟、黑屏、30° 坡或带噪声的长断路
  8   检查环境和示例    运行快速回归测试
  9   打开仿真导览      赛道、提速、识别与复测
  E   打开代码所在目录  第一次使用时从 user.c 复制一份 mine.c
  Q   退出
"""
def own_file():
    if not MINE.exists():
        with MINE.open('xb') as f:f.write((MINE.parent/'user.c').read_bytes())
        print('已创建',MINE)
    return str(MINE)

def layout_choice():
    from track import SCENES
    print('  1 标准    2 黑边密砖    3 镜像    4 紧凑    5 绕行长断路    6 出环接断口    7 入口接单环')
    while True:
        x=input('选择场地 [1]  ').strip() or '1'
        if x in tuple(str(k+1) for k in range(len(SCENES))):return SCENES[int(x)-1]

def browse(path):
    if not path.exists():print('未找到',path);return
    if os.name=='nt':os.startfile(str(path))
    else:webbrowser.open(path.as_uri())

def command(key,layout,source):
    if key=='1':return ['--mode','map','--rate','4']
    if key=='P' and layout=='ring_entry':return command('T',layout,'experiments/entry.c')
    if key=='P':return ['--mode','user','--source','pilot.c','--start','garage','--layout',layout,'--rate','4']
    if key=='T':return ['--mode','user','--source',source,'--start','garage','--layout',layout,'--rate','4','--driver-stop','--duration','480']
    if key=='2':return ['--mode','shadow','--source',source,'--layout',layout,'--rate','3']
    if key=='3':return ['--mode','user','--source',source,'--start','straight','--offset','.04','--duration','3','--rate','.6','--save-every','1']
    if key=='4':return ['--mode','user','--source','edges.c','--start','bend','--duration','6','--rate','.75','--save-every','1']
    if key=='5':return ['--mode','user','--source',source,'--start','garage','--layout',layout,'--duration','480','--rate','2','--save-every','1']
    if key=='6':return ['--mode','manual','--source',source,'--layout',layout,'--duration','480']
    raise ValueError('bad selection')

def job(args):
    # No shell expansion. On Windows subprocess also avoids a stale loaded DLL after editing.
    return subprocess.run([sys.executable,'-X','utf8',*args],cwd=HERE).returncode

def fault_command(test,src,layout='standard'):
    mixed=MIXED
    config={'1':['--gyro-bias-dps','.3'],'2':mixed,
            '3':['--blackout-at','5' if src in ('experiments/calibrated.c','experiments/relock.c') else '4','--blackout-for','.3'],
            '4':['--ramp-deg','30'],'5':mixed,'6':[*mixed,'--ramp-deg','30']}
    picks={'1':[2922,2950],'2':[2965,3143,6026,6027],'3':[119,120,122,130,149,150,156,161],
           '4':[150,158,165,173,186,200,209,260,288,305],
           '5':[4077,4090,4105,4125,4147,4165,8008,8025,8048,8078,8097,8108,8118],
           '6':[180,190,200,230,300]}
    return [*command('T','detour' if test=='5' else layout,src),*config[test],
            *(k for i in picks[test] for k in ('--pick',str(i)))]

def gate_command(size,source,low=False):
    if size not in (270,360,500):raise ValueError('unknown aperture')
    lens=['--height','.225','--pitch','26','--fovy','68'] if low else []
    return [*command('T','standard',source),'--gate-mm',str(size),*lens,
            *(k for i in (42,85,161,190) for k in ('--pick',str(i)))]

def read_path(prompt):
    return input(prompt).strip().strip('"').strip("'")

def import_command():
    print('  1 跑 24 帧样例和随附标注    2 读自己的图像目录或连续灰度字节    3 读已保存的 NPZ')
    kind=input('选择 [1]  ').strip() or '1'
    if kind=='1':
        return ['import_log.py','examples/gray8/gray8.bin','--sensors','examples/gray8/sensors.csv',
                '--labels','examples/gray8/labels.csv','--source','user.c']
    if kind not in ('2','3'):return
    path=read_path('粘贴文件或目录路径，留空返回  ')
    if not path:return
    if kind=='3':return ['replay.py',path,'--source',own_file(),'--pick','0','--overlay-every','100']
    print('  要求 188 × 120，灰度每帧 22560 字节。图像目录按文件名中的数字排序。')
    args=['import_log.py',path,'--source',own_file()]
    sensor=read_path('传感器 CSV 路径，没有则按回车  ')
    if sensor:
        args+=['--sensors',sensor]
        if input('如果重复帧只存一次图像，输入 Y，其他情况按回车  ').strip().upper()=='Y':
            args+=['--fresh-only']
    else:args+=['--hz',input('图像帧率 [30]  ').strip() or '30']
    label=read_path('标注 CSV 路径，没有则按回车  ')
    if label:args+=['--labels',label]
    return args

def data_menu():
    f=sorted((HERE/'runs').glob('*/看相机提速.html'),key=lambda t:t.stat().st_mtime)
    latest=sorted((HERE/'runs').glob('*/dashboard.html'),key=lambda t:t.stat().st_mtime)
    print('  1 提速对照图  2 坡后遇砖  3 复测结果  4 最新相机回放  5 最新仪表')
    k=input('选择 [1]  ').strip() or '1'
    if k in ('4','5'):
        found=f if k=='4' else latest
        if found:browse(found[-1])
        else:print('请先用 J → J → 1 生成本地报告。')
        return
    if k in ('1','2','3'):
        browse(HERE/'reports/pace'/('提速对照.png','mass/transition/坡后遇砖.png','mass/transition/场地复核.png')[int(k)-1])

def instrument_menu():
    print('  1 目标均速 2 m/s，标准练习场，使用预跑距离、2S 和参考板')
    print('  2 七场任选，通用灰度低速验证，直接施加力矩')
    print('  3 用自己的 mine.c 练习直道纠偏    4 用自己的 mine.c 从车库出发')
    print('  5 ARM 指令模拟跑标准场（运行较慢） 6 自选左右轮共同 PID 增益')
    print('  7 标准场带 2S 参考板，保存原速视频和每一帧，不弹运行窗口')
    print('  8 加载自己的 2S JSON    9 手动调整电量、容量、内阻、线宽和电容')
    print('  A 斜向断口试验，无预跑速度表    B 任选练习场和场地种子，无预跑速度表')
    print('  C 标准场提速试验，灰度预判弯道、十字和环岛，2S，无预跑速度表')
    print('  D 练习参数，任选场地    E 标准场 50 Hz    F 标准场附着系数 0.75')
    print('  G 无风机试验    H 直道限速 3.30 m/s    I 移动阴影与低照度')
    print('  J 路段衔接试验，原车练习参数    K 路段衔接试验，假设 20 g 移到底盘')
    sel=input('选择运行方式 [1]  ').strip().upper() or '1'
    if sel not in tuple('123456789ABCDEFGHIJK'):return
    script='pid_run.py'
    params=['--sport','--pcb']
    if sel=='C':params=['--pace','--duration','141']
    if sel in ('D','E','F','G','H','I'):
        script='pace_profiles.py'
        params=['--duration','141','--profile']
        if sel=='D':params+=['reserve','--layout',layout_choice()]
        if sel=='E':params+=['slow_camera','--hz','50']
        if sel=='F':params+=['low_grip','--mu','.75']
        if sel=='G':params+=['no_fan','--fan-n','0']
        if sel=='H':params+=['capped']
        if sel=='I':params+=['shade','--shadow-band','--gain','.85']
    if sel in ('J','K'):
        script='pace_transition.py'
        params=['--profile','reserve'] if sel=='J' else ['--profile','balance','--relocate-g','20']
        params+=['--layout',layout_choice()]
        seed=input('场地种子，回车沿用所选练习场  ').strip()
        if seed:params+=['--course-seed',seed]
    if sel=='A':
        deg=input('出口相对原方向转角 / 度 [-15]  ').strip() or '-15'
        offset=input('出口沿入口方向的错位 / m [-0.45]  ').strip() or '-0.45'
        params=['--explore','--exit-deg',deg,'--exit-dx',offset,'--duration','141']
    if sel=='B':
        params=['--explore','--layout',layout_choice(),'--duration','141']
        seed=input('场地种子，回车沿用所选练习场  ').strip()
        if seed:params+=['--course-seed',seed]
    if sel=='2':params=['--layout',layout_choice()]
    if sel in ('3','4'):
        params=['--source',own_file(),'--pcb','--hz','100']
        if sel=='3':params+=['--start','straight','--offset','.04','--duration','3']
        else:
            print('  原始 mine.c 没写出库逻辑。自己的程序要能识别发车、两圈和停车。')
            params+=['--layout',layout_choice()]
    if sel=='5':params+=['--arm']
    if sel=='6':
        from wheel_control import Setting
        text=input('输入 Kp Ki Kd，空格隔开 [0.33 2.5 0.0005]  ').strip()
        try:
            kp,ki,kd=map(float,(text or '0.33 2.5 0.0005').split());Setting(kp,ki,kd).gains()
        except ValueError:
            print('请给出三个有限的非负数。');return
        params+=['--kp',str(kp),'--ki',str(ki),'--kd',str(kd)]
    folder=HERE/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_instrument')
    if sel in ('8','9'):
        from board_options import choose
        try:
            options=choose(folder,sel=='9')
        except (OSError,ValueError) as e:
            print('参数无法使用',e);return
        if not options:return
        params+=options
    params+=['--snapshots','--save-every','1']
    if sel=='7':params+=['--video','--video-rate','1','--video-fps','25']
    elif sel in ('8','9'):print('  正在后台跑两圈，结束后打开电源报告。')
    else:
        params+=['--live','--hold','--rate','1' if sel!='2' else '2']
        print('  空格暂停或继续，N 单帧，S 保存，Q 退出。终点按空格或 Q 写出回放。')
    if job([script,*params,'--out',str(folder)]):
        print('运行失败，请看上方报错。');return
    print('本次结果保存在',folder)
    if sel in ('8','9') and (folder/'board.html').exists():browse(folder/'board.html')
    elif sel in ('J','K') and (folder/'看相机提速.html').exists():browse(folder/'看相机提速.html')
    elif (folder/'dashboard.html').exists():browse(folder/'dashboard.html')
    elif folder.exists():browse(folder)

def main():
    from simulate import parse
    from track import SCENES
    if '--check' in sys.argv:
        import numpy, scipy, mujoco, imageio_ffmpeg, PIL, cv2
        from interface import Controller
        for layout in SCENES:
            for key in '123456PT':parse([*command(key,layout,'user.c'),'--live','--snapshots','--hold'])
        for test in '123456':
            for c in ('user.c','experiments/calibrated.c'):parse(fault_command(test,c))
        for n in (270,360,500):
            for c in ('terrain','door','door_low'):
                parse(gate_command(n,'experiments/'+c+'.c',c=='door_low'))
        print('MuJoCo',mujoco.__version__,'|',len(SCENES),'layouts | C:',*(Controller(src).file.name for src in ('user.c','pilot.c','experiments/finish.c','experiments/entry.c','experiments/calibrated.c','experiments/relock.c','experiments/grade.c','experiments/home.c','experiments/terrain.c','experiments/door.c','experiments/door_low.c')))
        return
    while True:
        print(MENU)
        key=input('选择 [P]  ').strip().upper() or 'P'
        if key=='Q':break
        if key=='J':instrument_menu();continue
        if key=='D':data_menu();continue
        if key=='E':own_file();browse(MINE.parent);continue
        if key=='9':browse(HERE/'打开仿真报告.html');continue
        if key=='W':
            folder=HERE/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_wheels')
            if not job(['wheel_test.py','--out',str(folder)]):browse(folder/'前轮动力与转向.png')
            continue
        if key=='L':
            path=read_path('回放 NPZ 路径，回车练习 24 帧灰度样例  ') or 'reports/import_example/replay.npz'
            old=read_path('续标时粘贴之前的 labels.csv，首次直接回车  ')
            folder=HERE/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_labels')
            args=['mark_lines.py',path,'--source',own_file(),'--out',str(folder)]
            if old:args+=['--load',old]
            print('按 W / X 选行，左键点两个边缘，空格下一帧，S 存进度，Q 保存并运行。')
            ret=job(args)
            if (folder/'index.html').is_file():browse(folder/'index.html')
            elif ret:print('本次未生成报告。已完成的标注可到目录中查看。',folder)
            continue
        if key=='K':
            print('  用正对、居中、平地直道的 188 × 120 原图。只采纳路宽候选，不会改写 mine.c。')
            path=read_path('原图、图像目录或 NPZ 路径，回车返回  ')
            if not path:continue
            folder=HERE/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_width')
            status=job(['calibrate_width.py',*([path] if path else []),'--replay','--out',str(folder)])
            if not status:
                print('原程序和新标定的报告分别位于 before 和 after。')
                browse(folder)
            continue
        if key=='8':job(['verify.py']);continue
        if key=='B':
            print('  1 固定录像和八组局部练习，A 为 user.c，B 为 mine.c')
            print('  2 用 mine.c 在全部六个场地从车库出发，每场最多 480 仿真秒')
            print('  3 用 mine.c 在七个场地跑两圈，再检查是否自主计圈停车')
            print('  4 按种子改变七个场地的布置，检查 mine.c 的两圈和停车')
            print('  5 七场混合扰动加 30° 坡    6 七场变式加另一组噪声，统一检查自主停车')
            selection=input('选择测试范围 [1]  ').strip() or '1'
            if selection not in ('1','2','3','4','5','6'):continue
            folder=HERE/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_batch')
            args=['batch.py','--source',own_file(),'--out',str(folder)]
            args+=['--compare','user.c'] if selection=='1' else ['--suite','race' if selection=='2' else 'finish']
            if selection in ('5','6'):args+=['--stress','peak' if selection=='5' else 'mixed']
            if selection in ('4','6'):
                default='22001' if selection=='4' else '22002'
                seed=input(f'场地种子 0～4294967295 [{default}]  ').strip() or default
                if not seed.isdecimal() or len(seed)>10 or int(seed)>=2**32:
                    print('需要范围内的整数。');continue
                args+=['--course-seed',seed]
            if job(args):print('部分实验未完成，请查看对应日志。')
            if (folder/'index.html').is_file():browse(folder/'index.html')
            continue
        if key=='V':
            print('  1 基础 vs 单边    2 单边 vs 自己    3 进阶驾驶录像 vs 自己    4 外部 NPZ vs 自己')
            print('  5 陡坡第 158 帧    6 门柱第 42 帧（第 26 行）')
            choice=input('选择对照 [1]  ').strip() or '1'
            if choice=='1':args=['--frame','488']
            elif choice=='2':args=['--a','edges.c','--b',own_file(),'--frame','488']
            elif choice=='3':args=['reports/pilot_30/replay.npz','--a','pilot.c','--b',own_file(),'--frame','548']
            elif choice=='4':
                path=read_path('NPZ 文件路径，按回车用 24 帧样例  ') or 'reports/import_example/replay.npz'
                args=[path,'--a','user.c','--b',own_file(),'--frame','0']
            elif choice=='5':args=['reports/ramp30_base/replay.npz','--a','experiments/entry.c','--b','experiments/grade.c','--frame','158']
            elif choice=='6':args=['reports/gate360_base/replay.npz','--a','experiments/terrain.c','--b','experiments/door.c','--frame','42','--row','26']
            else:print('请输入 1～6。');continue
            print('程序从头顺序处理原始帧，几秒后可拖动定位。A / D 逐帧，J 下一处分歧，S 保存，Q 返回。')
            job(['view_frames.py',*args]);continue
        if key not in list('1234567PTFRG'):print('请输入菜单中的编号。');continue
        layout=layout_choice() if key in '256PT' else 'standard'
        src=own_file() if key in '23567' else 'user.c'
        if key=='G':
            print('  1 小门 270 mm    2 中门 360 mm    3 大门 500 mm    均含 3 mm 门槛')
            size=input('选择门 [2]  ').strip() or '2'
            if size not in ('1','2','3'):continue
            n=(270,360,500)[int(size)-1]
            print('  1 原车 terrain.c（失败对照）    2 跳过细门柱并减速    3 自己的 mine.c')
            choice=input('选择程序 [2]  ').strip() or '2'
            if choice not in ('1','2','3'):continue
            low=n==270 and choice!='1'
            src=own_file() if choice=='3' else 'experiments/'+('terrain' if choice=='1' else 'door_low' if low else 'door')+'.c'
            print('  机位为 225 mm / 26° / 68°' if low else '  机位为 290 mm / 29° / 61°')
            gargs=gate_command(n,src,low)
        if key=='F':
            print('  1 陀螺 +0.3°/s    2 混合扰动    3 行驶中全黑 0.3 秒    4 标准场 30° 坡')
            print('  5 长断路加混合扰动    6 任一场 30° 坡加混合扰动')
            test=input('实验 [2]  ').strip() or '2'
            if test not in ('1','2','3','4','5','6'):continue
            if test=='6':layout=layout_choice()
            variants={'4':('entry','grade','terrain'),'5':('relock','home','terrain'),
                      '6':('entry','relock','terrain')}.get(test,('entry','calibrated','relock'))
            print('  '+'    '.join(f'{i} {n}.c' for i,n in enumerate(variants,1))+'    4 自己的 mine.c')
            default='2' if test in ('4','5') else '3'
            choice=input(f'程序 [{default}]  ').strip() or default
            if choice not in ('1','2','3','4'):continue
            src=own_file() if choice=='4' else 'experiments/'+variants[int(choice)-1]+'.c'
            if test=='3':print('黑屏从第 4 秒开始，校零和入口校正示例因静止采样 1 秒，改在第 5 秒。')
        if key=='T':
            print('  1 计圈停车示例 finish.c    2 自己的 mine.c    3 条纹与环并行 entry.c    4 综合版 terrain.c')
            if layout=='ring_entry':print('  本场选 1 可以复现漏环加罚，选 3 看修复。')
            choice=input('选择程序 [1]  ').strip() or '1'
            if choice not in ('1','2','3','4'):continue
            src=own_file() if choice=='2' else 'experiments/'+{'1':'finish','3':'entry','4':'terrain'}[choice]+'.c'
        folder=HERE/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_'+key)
        if key=='R':
            args=import_command()
            if not args:continue
        elif key=='7':
            print('逐帧回放。载入 560 帧样例，车的位置保持不变。')
            args=['replay.py','--source',src,'--overlay-every','100']
        else:
            if key=='5':print('未改的 mine.c 只会基础循迹，在车库没有可靠双边，停下是预期现象。')
            print('空格暂停或继续，N 单步，S 保存，Q 结束并写报告。最后一帧按空格或 Q 返回菜单。')
            params=gargs if key=='G' else fault_command(test,src,layout) if key=='F' else command(key,layout,src)
            args=['simulate.py',*params,'--live','--hold','--snapshots']
        ret=job([*args,'--out',str(folder)])
        if ret:print('本次运行未完成，请查看上一段报错。');continue
        print('结果保存在',folder)
        if input('按回车打开本次分析，输入 M 回到菜单  ').strip().upper()!='M':
            f=folder/'index.html';browse(f if f.exists() else folder)
if __name__=='__main__':
    try:main()
    except (KeyboardInterrupt,EOFError):print()

