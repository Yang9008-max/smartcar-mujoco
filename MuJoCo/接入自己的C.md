# 把自己的视觉和循迹代码放进 MuJoCo

**断路回程**　[两个断口一定平行吗](断路怎么走.md)　·　[8 组断口仿真](reports/transfer/angled_exits/断口对照.png)　·　斜口逐帧回放　·　斜口慢放　·　一次误判的来龙去脉

**两圈与上板**　灰度相机、IMU、编码器和 PID　·　[总览图](reports/transfer/pcb_native/两圈总览.png)　·　[移植步骤](从仿真到实车.md)　·　车载 C 移植包

**2S 电池和参考 PCB**　电流、压降与温升　·　[更换参数](电源与PCB.md)。仪表请用浏览器打开并保留旁边的文件夹。

[回到仿真说明](README.md)　·　[头文件](controller/smartcar.h)　·　[初始版本](controller/user.c)　·　[单边版本](controller/edges.c)　·　结果示例

## 先改一行，确认改动确实传到了车上

1. 在文件管理器中双击本目录的 `启动仿真.cmd`，输入 **E**，得到 `controller/mine.c`。也可以在 PowerShell 运行下面的命令，已有副本会保留。
2. 找到 `sc_control` 里的 `u->speed_mps=.62f;`，临时改为 `.40f` 后保存。先把视觉保持原样。
3. 按 **3**。运行结束后打开新目录的 `telemetry.csv`。看第一行 `request_mps` 与 `command_mps` 都应为 0.40，车体实测 `speed_mps` 从接近零逐渐升高。改回 0.62，检查车跑过的距离有没有改变。
4. 只换 `sc_vision`，按 **7** 固定输入。最后再按 **5** 让自己的 C 从车库发车。

```powershell
$p = ".\.venv\Scripts\python.exe"
if (-not (Test-Path -LiteralPath .\controller\mine.c)) {
    Copy-Item -LiteralPath .\controller\user.c -Destination .\controller\mine.c
}
& $p interface.py --source mine.c
& $p view_frames.py --a edges.c --b mine.c --frame 488
& $p batch.py --compare user.c --source mine.c
& $p replay.py --source mine.c --pick 488
& $p simulate.py --mode user --source mine.c --start straight --offset .04 --duration 3 --save-every 1 --live --hold
```

只编译自己写的代码或已经审阅并信任的依赖。C 动态库与仿真运行在同一进程，数组越界也可能让整个进程退出。每次启动按源文件和同目录头文件内容重新判断是否编译，无需手动重启 IDE。

## 你写的三个入口

| 函数 | 何时调用 | 责任 |
| --- | --- | --- |
| `sc_reset` | 每次新试验开始时 | 清空计时器、上一帧编号、惯导积分、历史边、绕环状态 |
| `sc_vision` | 每个控制周期 | 输入相机灰度、RGB 和传感器，输出可用性、偏差、阈值、实测边、参考行 |
| `sc_control` | 同周期紧接视觉之后 | 根据观察输出后轴中心速度、前轮转角、停车标志。可用自己的状态机 |

一次调用的顺序是**相机曝光 → 模拟延时或丢帧 → 调用 C → 记录诊断数据 → 电机与舵机响应 → 物理积分 → 下一次曝光**。如果没有配置延时，默认认为本周期完成计算并立即下发。计算花费的 PC 墙钟时间不会自动加到仿真时间中。

下面是换成自己视觉函数时的适配写法。假定已有 `line_fit`，返回值 1 表示测量可信。请使用你自己的实现，其他接口继续沿用副本。它只是接口示意，实际可运行版见 [user.c](controller/user.c)。

```c
extern int line_fit(const uint8_t *gray, int w, int h, int row, float *center);

void sc_vision(const uint8_t g[SC_H][SC_W],
               const uint8_t rgb[SC_H][SC_W][3],
               const SCInput *in, SCVision *v)
{
    (void)rgb;
    v->look_y = 87;
    if ((uint32_t)(in->now_us - in->capture_us) > 90000u) return;
    float x = 0.0f;
    if (!line_fit(&g[0][0], SC_W, SC_H, v->look_y, &x)) return;
    if (!(x >= 0.0f && x <= SC_W - 1)) return;
    v->valid = 1;
    v->error_px = x - 94.0f;
    v->confidence = 1.0f;
    v->mid2[v->look_y] = (int16_t)(2.0f*x + 0.5f);
}
```

建议把算法写成可独立测试的 C 函数。板子将来只负责传入缓冲区、时间戳和传感器读数。上车时把 PC 主循环、文件读写和动态库去掉，改用实际采集回调和控制周期；原车电机指令需要按自己的舵机中位、减速比、打角和转向安装重新换算。

## 输入字段

坐标系为车身 X 向前、Y 向左、Z 向上。图像左上角是 (0,0)，列向右、行向下。从 C 访问第 y 行第 x 列写 `gray[y][x]`。输入只读，有效期仅限本次调用，若需跨帧使用请自己复制必要数据。

| 字段 | 单位及含义 |
| --- | --- |
| `gray[120][188]` | 连续的 `uint8_t`，0 黑 255 白。灰度由本帧 RGB 转换 |
| `rgb[120][188][3]` | 最后一维依次为 R、G、B。注意 OpenCV 的默认读图顺序常为 B、G、R |
| `frame_id` | 曝光帧号，丢帧时可能重复。重复帧可显示，不要重复推进视觉状态 |
| `capture_us / now_us` | 曝光与本次控制时间，32 位无符号微秒，使用无符号差求帧龄 |
| `dt` | 上次控制到本次控制的秒数。30 Hz 时按 16、17 个 2 ms 物理步交替，实际间隔可为 32 或 34 ms |
| `left_mps / right_mps` | 车轮角速度乘标称半径，m/s。受轮胎压缩、转向和滑移影响 |
| `gyro_x/y/z` | 车体角速度 rad/s，Z 正表示左转 |
| `accel_x/y/z` | 加速度计比力 m/s²，平放静止 Z 约 +9.81 |
| `steer_rad` | 实际前轮打角 rad，左正 |
| `beacon_valid / beacon_rad` | 仅门架打开时给出入口相对方位角，左正。理想方向提示，默认标准场关闭 |

C 接口没有世界坐标、车身真值航向、当前位置属于哪个元素、轨道中线、进度、碰撞判定或评分。回放文件另外保存了投影和路段供评估器读。控制程序不应从报告、场景 JSON 或 Python 读取这些字段。`map_demo.c` 为明确使用先验路线的单独示例。

## 单独看自己的每一帧

新镜头第一次上电后，先用 **K** 在平直、居中的原图上检查像素路宽，用 **R → 2** 带入图像文件或灰度字节流、控制时间和实测轮速。再用 **V → 4** 比较同一个 NPZ。见 [实拍回放与标定](实拍回放.md)。

双击 `启动仿真.cmd`，输入 V，再选 2。左边是原图，中间是单边算法，右边是自己的程序。按 J 寻找两版判断不同的时刻，按 S 同时保存两份叠线、原图、逐行 CSV 和当前面板。左右算法都从第 0 帧复位并按顺序运行，所以倒拖进度条不会把历史状态弄乱。选 3 时，原图来自 `pilot.c` 驾驶的标准场录像。不同录像的帧号不能直接互换。

B 的第一项会在 4,686 帧录像上比较两份算法，再各自驾驶左偏、右偏、入弯、密砖、十字、单环、延迟丢帧和全黑画面八组局部场景。第二项用自己的程序测试六场两圈。第三项加上入口接环的第七场，同时检查自主停稳。第四项再改变场地参数。默认种子 22001 可复现随附变式。每组从独立的进程开始。每项默认最长 300 秒实际时间，程序异常时保留日志和已经得到的结果。查看 一次批量实验。

**怎样让修改可比较**　给每个版本选同一场地、相机、场地种子和噪声种子。先用 7 看固定帧，再用 3 做直道，最后运行 七场 和 七场变式。菜单 B 调用 `mine.c`，下面的命令用 `entry.c` 示范。加 `--strict` 会在任一场漏环、罚时、碰障、未停稳、三轮接地异常或停车位置超出练习范围时返回非零退出码。

```powershell
$p = ".\.venv\Scripts\python.exe"
& $p batch.py --suite finish --source experiments/entry.c --strict
& $p batch.py --suite finish --source experiments/entry.c --strict --course-seed 22001
& $p batch.py --suite finish --source mine.c --compare experiments/entry.c --strict --course-seed 22001
```

在 [断口实验](断口定位与故障实验.md) 中，F → 2 → 4 可直接给自己的代码添加一帧延时、周期掉帧、噪声和零偏。只改变给 C 的读数，不改变物理接触参数。`calibrated.c` 和 `relock.c` 在控制结束后另外输出内部估计，你的程序只需原有三个函数。

## 先把图像问题与车模问题分开

- **V → 5** 用完全相同的第 158 帧比较远处和近处搜线。跳回原图核实每个端点。**L** 可以先手工标路，再对照自己的 C。没有标注的行不算残差，详见 [实拍回放](实拍回放.md)。
- **W** 单独看后轮驱动和前叉转角。单前轮的滚动方向由舵机控制，滚速由车身运动和接触决定。两后轮电机分别控制。当前 C 接口给后轴中点纵向速度和一个舵角，不能直接发两路独立 PWM。转弯时物理层自动分配左右目标轮速。
- **T → 场地 → 2** 测自己的整车，选 4 看综合示例。**F → 4 / 5 / 6** 练陡坡、长断路或叠加扰动，再选程序 4 测自己。**B → 5 / 6** 用同一份程序连跑七个场地。结果分别与 30° 坡 和 另一批变式 对照。
- 看 [陡坡与长断路](陡坡与长断路.md) 时区分三种量。`look` 是本次用的像素行。`nose_deg` 和 `home_y_m` 来自示例 C 的估计。`pitch_deg` 和 `y_m` 由观察器写入日志，只能离线检验，控制代码收不到。

## 输出字段和正负号

| 写入位置 | 约定 |
| --- | --- |
| `valid` | 1 才有可用偏差。不可用时写 0，由控制层决定降速、接管或停车 |
| `look_y` | 0～119，程序实际观察的行。改变前瞻时同时改这个值，评估器据此选取几何投影 |
| `error_px` | 路中心列减 94，向右为正。若你用别的控制量，可在送回这里前换算成这个约定 |
| `confidence` | 建议 0～1。可以先用实测行占比，不能直接解释成正确概率 |
| `left[y] / right[y]` | 实测边界列，缺失为 −1，不能拿图像边框充数 |
| `mid2[y]` | 中心列乘 2，保留半像素。双边中点可直接填 `left+right`。缺失为 −1 |
| `flags` | 位 1 斑马、2 红砖、4 过宽、8 截边、16 疑似断口，可按位或组合。仅为视觉候选。进阶例另用高位标记内部阶段，见 [进阶说明](视觉驾驶.md) |
| `threshold` | 记录前瞻行的阈值，没用阈值时保留 −1 |
| `speed_mps` | 后轴中心速度 m/s。模型指令限制 −1～2.2，轮速和力矩还有独立限制 |
| `steer_rad` | 前轮目标角 rad，向左为正，限制 ±0.59 |
| `stop` | 置 1 覆盖速度目标为零，仍需经过制动过程 |

**最容易接反的地方**　图上的路在右边，`error_px > 0`。车应向右打角，`steer_rad < 0`。后轴在路左侧时，日志的 `lateral_mm > 0`。换成反向行驶时要重新检查几何和镜头方向。

[bridge.c](controller/bridge.c) 在每次调用前把边线与中点全设为 −1，其他字段清零，默认前瞻行 87。调用方会拒绝非有限值和越界前瞻行。进入控制代码前，视觉函数要自己保证数组索引合法。

给定速度 v、舵角 δ、后轮中心距 B = 0.162 m、轴距 L = 0.164 m，左轮目标为 v × (1 − B tan δ / 2L)，右轮目标为 v × (1 + B tan δ / 2L)。这里使用后轮**中心距**做运动学计算。验车时按轮胎**内侧净距**测量，是 141 mm。轮缘速度再除以后轮半径 0.0315 m，才能送给模型里的轮速执行器。前轮横轴没有速度命令。公式见 [engine.py](engine.py) 的 Vehicle.advance，测量看 [W 实验](reports/media/前轮动力与转向.png)。

若你们最后采用被动万向轮，保留像素处理、图像标注和回放部分。控制接口要按实车重新映射到双轮速度，重新测最小转弯半径、低速转向和回正。这里跑出的舵角和完赛时间只描述主动转向方案。

## 平地相机的尺度从哪里来

模型的针孔相机相对后轴中心前移 0.092 m，高约 0.290 m，向下俯 29°。分辨率 188 × 120，垂直视场角 61°，故焦距约 101.86 px。理想几何投影的主点是 (93.5, 59.5)，C 示例的直道参考列按阈值分割实测取 94.0。

设 `d = y - 59.5`，角度转弧度，焦距为 `f`，俯角为 `a`，高度为 `h`。在水平路面，可按下面三步把目标像素转成车身坐标。

```text
m_per_px = h / (f * sin(a) + d * cos(a))
forward  = 0.092 + (f * cos(a) - d * sin(a)) * m_per_px
left     = (94.0 - x) * m_per_px
```

第 87 行前视约 0.39 m，横向约 3.95 mm/px。直道的 +10 px 大致对应目标在车身右边 4 cm。只在分母为正且离地平线有足够余量时使用。斜坡、俯仰、径向畸变和不同安装高度都会改变结果。请先在 四点标定实验 用独立点检查误差。

## 现有工程怎么接

```powershell
$p = ".\.venv\Scripts\python.exe"
& $p simulate.py --mode shadow --source ".\controller\mine.c" --layout mirror --live --rate 3
& $p simulate.py --mode user --source mine.c --start garage --snapshots --save-every 1
& $p simulate.py --mode user --source mine.c --start straight --duration 5 --latency 2 --noise 6 --drop-every 8
& $p replay.py reports\shadow_30\replay.npz --source mine.c --pick 488 --pick 239
& $p view_frames.py reports\pilot_30\replay.npz --a pilot.c --b mine.c --frame 548
& $p batch.py --source mine.c --suite race
& $p simulate.py --mode user --source mine.c --start garage --driver-stop --snapshots
```

多个源文件可在命令后重复加入 `--extra "D:\实际工程\line_fit.c"`。默认自动编译 `bridge.c`、相邻 `vision_lab/vision.c` 和用户文件，额外模块不要重复定义同名函数。已编好的 64 位动态库可用 `--lib`，需保持 [smartcar.h](controller/smartcar.h) 的结构布局以及 `sc_abi / sc_start / sc_step` 三个导出。可以先在 [interface.py](interface.py) 看结构长度校验。

不想开物理仿真时，用 `replay.py` 读录好的 NPZ，或传入一张 188 × 120 的 PGM、PNG、JPG、BMP 或同尺寸原图文件夹。文件夹按文件名排序，建议用补零编号，只放未叠线原图。单独图片没有几何标签，自动给 30 Hz 时钟和零传感器，不能据此计算真实误差。RGB 相机和灰度相机能力不同，灰度图复制三通道不会恢复颜色信息。

图像录像超过 256 帧时分块写入 NPZ。用 [recording.py](recording.py) 的 `chunks` 逐块读，或直接运行 [view_frames.py](view_frames.py)。使用 `--a-extra` 和 `--b-extra` 给左右算法分别附加源文件。批量测试用 `--extra` 添加待测模块，`--compare-extra` 添加对照模块。

## 过线之后别让仿真器替你停车

通常的整场模式会在计时结束后接管制动。要检查自己代码是否会停车，在菜单按 **T** 选场地，接着选 **2**。也可在命令末尾加 `--driver-stop`。程序不会收到计时线或裁判结果。检查 `summary.json` 中的 `driver_stop`，同时看 `telemetry.csv` 的 `request_mps / request_stop / command_mps / speed_mps`。

- `crossed` 表示裁判确认最后一次过线。在看到斑马线时立刻刹停，可能还没有过线。
- `stopped` 表示过线后的约 2 秒内，C 请求停车或速度目标绝对值小于 0.015 m/s，同时实测车速绝对值小于 0.015 m/s，连续至少 0.18 秒。检查按控制周期执行。超时写 `STOP_TIMEOUT`，圈速另存。为了训练，另看后轴是否停在长 100 mm 的胶带范围内。
- `offset_mm` 表示结束时后轴到中心的纵向距离，向前为正。超时仍在移动时，这个量不代表最终停车位置。
- 对照示例 [finish.c](controller/experiments/finish.c) 只在正常路面累计条纹观测，穿过断路再解锁。先默认跑两圈。若改为一圈练习，示例的 `Z_PASSES` 也需从 3 改为 2，裁判的 `--laps` 不会传入 C。

## 判断你的改动有没有进步

- 先看 `records → request_* → command_* → 实际速度和舵角` 这条链。只有 `user` 和 `map` 模式把 C 的请求送到执行器，延时缓冲填充期、停车及限幅可能改变请求。
- 将同一批原帧分别回放给两个版本。统计有效率、共同可比帧的残差、首次失效、最大连丢和最差帧。拒绝困难帧的算法可能拥有特别漂亮的残差。
- 再用左右各 4 cm 起步闭环，记录末端偏差、最大偏差、是否撞砖和是否失控。最后用没调过的镜像或黑边场，叠加延时与亮度变化。
- `controller_us` 是本机调用开销，包括 C 接口和两步算法。不能由它推算 TRAVEO 的执行时间。实车单独测 DMA 完帧、控制更新、舵机响应和最坏帧龄。

