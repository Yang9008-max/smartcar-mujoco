# 曲径通幽 · MuJoCo 摄像头与循迹

> 公开版请从[快速开始](../README.md)运行。下文部分操作描述完整本地实验环境，未附带的大型录像和仪表可在本机生成。

**第一次提速**　[先看参数怎么选](提速复测.md)　·　逐帧看刹车　·　[27 组复测](reports/pace/速度参数对照.png)　·　[动力与速度分布](reports/pace/动力与速度分布.png)　·　[阴影与断口](reports/pace/illumination/阴影与断口.png)

双击 [启动仿真.cmd](启动仿真.cmd)，按 J → D → 1 跑练习参数，按 J → C 跑快速参数。J → J → 1 跑完后可用 D → 4 看相机回放。

用后轮编码器和 IMU 对照 S 弯里的视觉判断　·　[配重、弯速与漏环](配重提速.md)　·　[重心与圈速对照](reports/pace/mass/重心与圈速.png)

[看计时线后多出的三票](reports/pace/mass/window/四帧看漏环.png)　·　[砖块如何带偏中点](reports/pace/mass/transition/坡后遇砖.png)　·　[路段衔接的 C 代码与 82 场验证](路段衔接.md)

**提速仿真**　[两圈 54.27 秒到 49.61 秒的过程](提速.md)　·　[速度对照图](reports/pace/提速对照.png)　·　[用六帧看懂视觉调速](reports/pace/standard/视觉调速.png)　·　提速版回放　·　2S 数据

![标准场实际轨迹、三轮车和车载帧](reports/media/场地与三轮车.jpg)

这里有两项可以分开验收的任务。第一项是从相机原图得到能信任的偏差，第二项是让这个偏差真的改变车的轨迹。先给两版程序喂**完全一样的帧**，再让它们分别开车，能少走很多弯路。

## 前轮从哪里得到动力

两台后电机带动后轮。地面对后轮的牵引使车架前进，前叉带着前轮轴向前走，接触处的摩擦力使前轮绕横轴滚动。舵机只摆前叉。当前模型的 `steer` 是绕竖轴的转向关节，`front_spin` 是自由滚动关节，两个后轮分别有一个电机。

11 月第 37 问 允许这种结构，舵机须从限定配件选。12 月第 37 问 和 第 43 问 又说明可以保留被动万向轮。若考虑给前轮加行进电机，先看 [两处相反的答复](规则对照.md)。仿真里没有这个电机。

用菜单 **W** 运行 [关节试验](wheel_test.py)。四组各 0.40 秒，舵角用 0.26 秒渐变。只打舵时前叉转到 +16.94°，后轴位移 0.03 mm。直行时后轮轮缘约 0.595 m/s，前轮约 0.596 m/s，而前轮滚动轴的驱动矩为 0。左转时左后轮 0.524 m/s，右后轮 0.656 m/s。前轮速度和电机力矩只供仿真诊断，不传给参赛 C 算法。

16 秒关节慢放　·　[图解与读数](reports/media/前轮动力与转向.png)　·　800 条采样　·　执行器与轮胎净空

## 直接运行

在文件管理器双击本目录的 **启动仿真.cmd**。本机的 Python、MuJoCo 和 C 编译环境已验证过。启动脚本会切换到自己的目录，路径含中文也可以。Codex 或微信的网页预览可能禁止脚本或播放视频，建议在资源管理器中用 Edge 或 Chrome 打开报告，或直接读同目录的 Markdown。

| 第一次建议按 | 你能看到什么 | 谁控制车辆 |
| --- | --- | --- |
| P | **先选 7**，看完整视频。1～6 由仿真器代刹，7 由 C 自主停车 | 1～6 用 [pilot.c](controller/pilot.c)，7 用 [entry.c](controller/experiments/entry.c)。均无预存路线 |
| T | 选场地再选 1 跑 [finish.c](controller/experiments/finish.c)，2 跑自己的 `mine.c`，3 跑 `entry.c`，4 跑 [综合版](controller/experiments/terrain.c) | 末次过线后最多观察两秒。[第七场](打开仿真报告.html#challenge) 选 1 漏环加 60 秒，选 3 同时找环和计圈 |
| K | 直接回车，用学长公开的 188 × 120 实拍 BMP 校路宽，或输入你拍的居中直道 | 标定前 和 标定后 只改变宽度，不修改自己的程序 |
| R | 1 24 帧输入样例，2 图片或灰度流，3 NPZ。可以附带传感器与人工标注 | [实拍回放与标定](实拍回放.md)。样例用 user.c，2 和 3 用 mine.c |
| W | 观察两个后轮和转向舵机的分工 | 固定四组指令，输出图和逐步记录 |
| G | [门柱与路沿](门柱与路沿.md)，先选 270、360、500 mm，再选原版、修正版或自己的 C | 原版用默认相机，修正版及自己的 C 在 270 mm 门使用低机位 |
| L | 连按两次回车练习标注。左键点两条边，右键直接点中线，Q 保存后测 `mine.c` | 点选示范 · 只评有标注的点 |
| V | 选 5 跳到 [第 158 帧坡顶](reports/media/第158帧对照.png)，选 6 看第 42 帧门柱。同一份无损录像，两版叠线和灰度剖面，支持倒拖和导出 | 固定轨迹，显示两份程序各自的判断 |
| 9 | 总览、七套练习场、原始帧、双算法和视频 | 已保存的结果，不启动仿真 |
| 1 | 车库出发、坡道、砖阵、单环、十字、八字、断路、重新过线 | 提前量过此场地的 [map_demo.c](controller/map_demo.c) |
| E | 在 `controller` 里创建自己的 `mine.c`，以后不会覆盖 | 复制基础版 [user.c](controller/user.c)，只需改副本 |
| 7 | 在 4,686 帧固定输入中找最大残差和第一次丢线 | 录好的轨迹，程序只产生请求 |
| B | 1 同帧和八组局部，2 六场整圈，3 七场与自主停车，4 按种子改变七场参数 | 菜单验证 `mine.c`。随附七场报告用 `entry.c`，变式种子 22001 |
| B → 5 / 6 | 七场 30° 坡加混合扰动 或 场地变式和另一组噪声 | 菜单调用自己的程序。两份参考成绩来自 `terrain.c` |
| F → 4 / 5 / 6 | 陡坡、长断路漂移、任意场 30° 坡加扰动 | [两次失败与修复](陡坡与长断路.md)。选 4 测自己的 C |
| F | 1 陀螺零偏，2 混合干扰，3 行驶中黑屏。再选程序 1～4 | [断口定位与故障实验](断口定位与故障实验.md)。F → 2 → 2 复现保护停车，F → 2 → 3 看校正，选 4 用自己的 C |
| 3 | 偏左 4 cm 发车，3 秒内看偏差和舵角如何变化 | `mine.c` 实际控制 |
| 4 | 入弯只见单边时如何走 | [edges.c](controller/edges.c) 实际控制 |
| 2 | 选任一场地，参照驾驶跑两圈，同时测试自己的视觉 | 仿真器按已知几何控制，忽略 `mine.c` 驾驶请求 |
| 5 | 从车库测整车，统计绕环、碰障、罚时 | `mine.c` 实际控制 |
| 6 / 8 | 键盘驾驶 / 快速检查环境与原始示例 | 手动 / 自动测试 |

**未改的基础版选择 5 会停下来。** 在车库前方，底部没有可用的左右路沿。控制层看到连续拒用后主动停车。先选 3 观察正确的正负号，再试 4 和 7。若要看相机驾驶、两圈计时和自主停车，选 P → 7。想和预存地图作对照，再选 1。

**V 的按键**　选择 1 对照基础版和单边版，2 换上自己的算法，3 换成进阶程序跑出的 6,199 帧，4 导入其他 NPZ，5 看陡坡，6 从门柱第 26 行开始。拖动上方进度条，A / D 逐帧，空格播放或暂停，W / X 选行，C 跟随右侧程序的前瞻行，J 找下一处有效性不同或偏差相差超过 4 px 的样本。门柱实验还比较两路间距估计，差超过 5 cm 也会停下。按 1 或 2 找各自最大绝对残差，G 切灰度显示，R 显隐参考投影，S 保存两组数据，Q 返回。G 只改变显示。要验证纯灰度算法，使用下方的 mono.c。

**窗口操作**　空格暂停或继续，N 单步，S 保存当前图、叠线、逐行 CSV 和面板，Q 结束并生成报告。手动模式还可用 W / X 加减速，A / D 调舵角，C 回正，B 刹车。最后一帧按空格或 Q 返回。键盘仅对仿真窗口生效。

每次试验都会在 `runs/日期_时间_模式/` 下另建一个目录。打开里面的 `index.html`，点击最长失效段、最大残差或第一次停车。选“放大当前 3 秒”检查细节。截图有明确时间，未保存该采样时显示最近的截图和时间差。命令行指定同名 `--out` 会重写同名结果，留档时请用新目录。

## 给 RM 电控同学的第一帧

打开 仿真直道。这辆车被放在中线左侧 40 mm，摄像头看到的路在右侧。

1. 在第 87 行找到左边 45 和右边 163，中点 104。相机参考列用直道标定为 94.0，单行误差是 **+10 px**。
2. [vision.c](../vision_lab/vision.c) 再融合上下共 9 行，得到约 **+9.98 px**。控制层请求约 **−0.0834 rad**。图像向右为正，舵角向左为正。
3. 实测曲线 里，后轴横偏从 +40 mm 降至 3 秒后的约 +1.03 mm。该段随后经过坡面，建议同时看俯仰和图像偏差。
4. 换到 单环第 488 帧。程序即使找到了右沿，也可能沿着直道走错分支。先解决“这条边属于谁”，再考虑控制增益。

## 场地和小车

七套模型均为 MuJoCo 可加载的 MJCF。每个 `scenes/场地名/` 下的 `track.xml`、`surface.png` 和 `track.json` 分别给出刚体与相机、赛道贴图和尺寸地标。复制模型至少保留前两份同目录。代码已处理部分 Windows 版本直接加载中文绝对路径失败的问题。

| `--layout` | 一圈参考长度，含断路 | 用途 |
| --- | ---: | --- |
| [standard](scenes/standard/track.json) | 55.07 m | 无黑边、5 块交错红砖、八字先左后右、无门架 |
| compact | 41.87 m | 预赛尺度、45 cm 路宽、50 cm 八字半径、压缩直道 |
| [edged](scenes/edged/track.json) | 54.99 m | 黑边、低照、砖间净距 11 cm、反向换环、入口门架 |
| mirror | 54.72 m | 左右镜像、4 砖、53 cm 八字半径 |
| detour | 69.77 m | 发车离入口 3.38 m，断口直连穿过其他路段，需绕蓝布 |
| ring_exit | 56.32 m | 先八字后单环，半径 50 cm 的单环接近出口，净直道约 26 cm |
| ring_entry | 54.66 m | 入口斑马线后紧接右环，再上坡。专练多个元素同帧可见 |

这里的先后次序指参考驾驶。判罚允许先绕任意一侧。场外参考路径不会印在赛道上。官方答疑说明现场布局另定，见 12 月第 47 问。

物理模型有自由车身、两个后轮电机、前轮转向关节、三只可滚动的轮胎、重力、摩擦、坡面高度场以及实体砖块、锥桶。一次控制之后用 MuJoCo 推进，不直接改车身位姿。相机固定在车上，俯仰和横滚来自车身。模型还提供车后、俯视、场地斜视和车体特写相机。

在 F → 4 → 1 和 F → 4 → 2 比较 30° 坡顶。同一份 `entry.c` 在原场地通过，换陡坡会偏向旁边一条白带。V → 5 固定画面看它选错了哪一行。再用 F → 5 → 1 和 F → 5 → 2 检查第二次长断路回归。[看完整对照](打开仿真报告.html#terrain)

## 命令行速查

在本目录打开 PowerShell。当前电脑直接用项目内解释器，避免系统默认 Python 指向应用商店。

```powershell
$p = ".\.venv\Scripts\python.exe"
& $p launch.py --check
& $p simulate.py --mode user --source pilot.c --start garage --layout standard --live --rate 4 --hold --snapshots
& $p simulate.py --mode user --source experiments/finish.c --start garage --driver-stop --snapshots
& $p simulate.py --mode user --source experiments/entry.c --start garage --layout ring_entry --driver-stop --live --rate 4 --hold --snapshots
& $p batch.py --source experiments/entry.c --suite finish --course-seed 22001 --strict
& $p simulate.py --mode user --source experiments/mono.c --start garage --snapshots
& $p view_frames.py --a user.c --b edges.c --frame 488
& $p batch.py --source edges.c --compare user.c
& $p simulate.py --mode map --live --rate 4 --hold --snapshots
& $p simulate.py --mode user --start straight --offset .04 --duration 3 --live --hold --save-every 1
& $p simulate.py --mode user --source edges.c --start bend --duration 6 --live --hold
& $p simulate.py --mode shadow --source edges.c --layout detour --speed .75 --snapshots
& $p replay.py --source edges.c --pick 488
& $p verify.py
```

| 参数 | 用法 |
| --- | --- |
| `--mode user` | 默认从直道出发。加 `--start garage` 才进行完整比赛计时。按 C 返回的车速和舵角行驶 |
| `--mode shadow` | 只测视觉。参考驾驶掌握练习场路线，用户函数也会运行，结果记入请求列 |
| `--mode map` | 仅标准场、固定车库，预存路径，实时读取相机、编码器和陀螺仪。先验路径可查 [make_prior.py](make_prior.py) |
| `--mode manual --live` | 用键盘复现某一段误判，S 保存 |
| `--start` | `garage entry straight ramp bricks bend single s_curve cross_s cross_e eight gap`。局部练习不出整场分 |
| `--offset .04 --angle -4` | 初始后轴向左偏 4 cm，车头向右偏 4°。数值只改变起点 |
| `--duration 60 --hz 30 --laps 2` | 仿真秒、取图与控制频率、目标圈数。默认 300 秒、30 Hz、两圈。物理步长固定 2 ms |
| `--pause --live --hold` | 首帧暂停，结束时保留最后一帧。加 `--rate 3` 加快显示，算力不足时可能达不到指定倍速 |
| `--snapshots --save-every 1` | 按地标保存截图，并保存每个控制周期的无损回放。设为 20 只取每第 20 次，不能重现完整时序 |
| `--pick 488 --pick 239` | 额外保存指定控制采样的原图、叠线和逐行结果。编号从 0 开始。若启用延迟或丢帧，采样编号可能与画面编号不同 |
| `--video --video-rate 6 --video-fps 20` | 生成无声 MP4 诊断面板，模拟时间以约 6 倍速播放。时间测量以 CSV 为准 |
| `--latency 2 --drop-every 9` | 让图像延迟两个周期，每第 9 次复用旧帧。IMU 和编码器仍是本周期数据 |
| `--noise 5 --gain .85 --blur .6 --k1 -.12 --shadow-band` | 加噪、增益、模糊、径向畸变、移动阴影。`--seed 2207` 控制噪声 |
| `--course-seed 22001` | 在当前场地模板中重抽朝向、门架、边线、路宽、环半径、S 弯、砖阵、光照和坡角等。使用同一种子比较两次改动，单次报告可展开具体条件 |
| `--gyro-bias-dps .3 --gyro-noise-dps .08` | 给 Z 轴读数加固定偏差和独立白噪声。参数为 °/s，C 接口仍是 rad/s |
| `--wheel-scale 1.02 --wheel-noise .005` | 两轮线速度放大 2%，分别添加标准差 0.005 m/s 的噪声 |
| `--blackout-at 4 --blackout-for .3` | 仿真 4 秒起，新帧内容全黑，持续 0.3 秒。与复用旧帧不同 |
| `--height .27 --pitch 27 --fovy 64` | 相机高度 m、俯角和垂直视场角，换相机后需复标 |
| `--width .45 --bricks 5 --brick-gap .10 --ramp-deg 23` | 路宽、砖数、前后净距、坡角。按参数生成独立场地，保留原模型 |
| `--gate --borders --light .8 --fan-n 1` | 门架、黑边、场景照度和竖直下压力的练习选项。`--no-gate --no-borders` 关闭 |
| `--driver-stop` | 限 `--mode user --start garage`。末次过线后仍由程序决定车速，检查是否停稳。第三次识别 与 未停车反例 |
| `--stall-seconds 3` | 非手动模式超过 3 秒没有累计到 25 mm 位移就结束。`--no-stall-stop` 可只按时长停止。此项为调试保护 |

## 重新安装与排错

- 本地已配置独立 Python 3.12、MuJoCo 3.17.0 和依赖。`.runtime` 与 `.venv` 只用于当前电脑。复制给队友时用干净的项目副本，保留相邻的 `../vision_lab/vision.c` 和 `vision.h`。不需要复制虚拟环境、`build` 和 `runs`。
- 新电脑先装 64 位 MinGW-w64 GCC，并确认 `gcc --version` 可用。安装 uv 或带 `py.exe` 的 Python 3.12，再执行 `.\setup.cmd`。脚本会按 [requirements.txt](requirements.txt) 建局部环境。第一次安装需要联网。
- 如果只想看结果，文件夹里的报告、原图、CSV 和 MP4 均可离线查看。实际仿真需要图形驱动支持 OpenGL。若出现黑屏或 GLFW 错误，先从本机桌面运行，检查驱动和远程桌面限制。
- 在本目录运行 `& $p build_scene.py --layout all` 可重建七套模型。更改生成器或在外部修改贴图时请备份已有结果。`& $p verify.py --full` 检查七套场地和七个变式、两种采样率、灰度相机、延迟、阴影及传感器故障，修改原始示例或标定会影响断言。
- 参考环境说明见 [MuJoCo Python 接口](https://mujoco.readthedocs.io/en/stable/python.html) 和 [MJCF 模型格式](https://mujoco.readthedocs.io/en/stable/XMLreference.html)。这里的车宽、摩擦、轮速响应和相机参数是练习初值，尚未测过你们的车。

