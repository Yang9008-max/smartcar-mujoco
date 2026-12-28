# 曲径通幽 · SmartCar MuJoCo

面向全国大学生智能汽车竞赛「曲径通幽」的非官方三轮车练习项目。用 C99 处理 188 × 120 灰度图、IMU 和左右后轮编码器，在 MuJoCo 中验证闭环循迹。支持七种练习布局，以及断口错位、坡道、门柱、砖块、环岛和照明扰动。

![三轮车、仿真赛道和相机视角](MuJoCo/reports/media/场地与三轮车.jpg)

## 跑第一圈

在 Windows 安装 Python 3.12 或 uv，以及 64 位 MinGW-w64 GCC。确认 gcc 在 PATH 中。首次安装依赖需要联网。

~~~powershell
git clone https://github.com/Yang9008-max/smartcar-mujoco.git
cd smartcar-mujoco/MuJoCo
.\setup.cmd
.\启动仿真.cmd
~~~

- 按 **J → J → 1**，场地种子回车留空。使用原车练习参数，静止校零后从车库出发。空格暂停，N 单步，终点按空格或 Q 保存。
- 按 **D → 4** 看本机最近生成的逐帧回放，按 **D → 5** 看仪表。图像、传感器、判罚和电源记录都在本机 runs 目录。
- 按 **E** 创建自己的 controller/mine.c。先按 3 测直道纠偏，再按 5 测闭环。
- 只想练视觉，可以进入 [vision_lab](vision_lab) 运行 build.cmd，用 GCC 即可。

### 无交互复测

在 MuJoCo 目录下运行以下 PowerShell 命令。每次模拟自动保存到新目录。

~~~powershell
$p = ".\.venv\Scripts\python.exe"
& $p verify.py
& $p pace_transition.py --profile reserve --layout standard
& $p pace_transition.py --profile balance --relocate-g 20 --layout compact --course-seed 36110
& $p verify.py --full
~~~

ARM 指令复算另需 arm-none-eabi-gcc、unicorn 和 pyelftools。电路专项复核可选 ngspice。日常仿真不需要这些工具。实物数据导入见[实拍回放](MuJoCo/实拍回放.md)。

## 从像素到电机

| 想看什么 | 从这里开始 |
|---|---|
| 灰度分割与找中线 | [像素到偏差](01-像素到偏差.md) · [追边与标定](02-追边与标定.md) · [C 实现](vision_lab/vision.c) |
| 断路与入环 | [元素与断路](03-元素与断路.md) · [回程定位](MuJoCo/断路怎么走.md) · [路段衔接](MuJoCo/路段衔接.md) |
| 前瞻与弯速 | [提速实验](MuJoCo/提速.md) · [调速代码](MuJoCo/controller/pace_gray.c) · [配重实验](MuJoCo/配重提速.md) |
| 轮速控制与供电 | [速度 PID](MuJoCo/controller/port/speed_pid.c) · [2S 电池与参考 PCB](MuJoCo/电源与PCB.md) |
| 接入自己的控制器 | [接口手册](MuJoCo/接入自己的C.md) · [移植注意事项](MuJoCo/从仿真到实车.md) |
| 赛道与车模 | [场地生成](MuJoCo/track.py) · [物理模型](MuJoCo/build_scene.py) · [裁判程序](MuJoCo/judge.py) |

## 实验结果

标准练习场，标称 3 N 风机、2S 参考板、100 Hz 相机和 500 Hz 轮速环。单前轮转向且自由滚动，双后轮分别驱动。

| 控制配置 | 两圈用时 | 计时均速 |
|---|---:|---:|
| 原自主循迹 | 54.267 s | 2.022 m/s |
| 原车练习参数 | 50.705 s | 2.164 m/s |
| 原车快速参数 | 49.606 s | 2.213 m/s |
| 等效下移 20 g 并提高弯速 | 49.165 s | 2.232 m/s |

![单边遮挡导致中线偏移的对照](MuJoCo/reports/pace/mass/transition/坡后遇砖.png)

[82 场复测图](MuJoCo/reports/pace/mass/transition/场地复核.png) · [逐场结果 CSV](MuJoCo/reports/pace/mass/transition/checks.csv) · [完整使用说明](MuJoCo/README.md)

上述数据来自仿真。低重心方案假设有 20 g 可下移 225 mm。七个未参与调参的新种子里，两版都能完成七场，其中六场通过全部检查。实车需重新测量相机标定、抓地力、制动距离、执行时间和电气参数。练习布局与判罚以本项目定义为准，正式参赛请核对组委会最新文件。

## 发布范围

采用 [MIT 许可证](LICENSE)。第三方依赖按各自许可证使用。保留技术资料的出处链接，未打包官方附件、其他团队源码、第三方实拍图或视频。教学文档中部分完整实验记录仅在本地生成。两份长录像样例各截取开头 560 帧，完整闭环请运行上述复测命令。原始数据专项分析脚本需要对应实验的完整输出。

请勿将高速仿真参数直接用于通电实车。先在动力断开的情况下验证急停、限流、看门狗和传感器失效处理。
