# 在电脑上跑通第一帧

这套 C99 代码与离线学习页使用同一套计算函数。主程序只读文件和模拟帧，没有外设依赖。可直接用编辑器单步，看第 64 行的种子怎么变成一个误差。

## Windows，先跑再改

在本目录打开 PowerShell。已经安装 GCC 且能从命令行找到它时运行下面几条。每次改完 C 重新执行构建脚本。

```powershell
.\build.cmd
.\build\demo.exe --scene straight --shift 12 --csv straight12.csv
.\build\demo.exe --scene shadow
.\build\demo.exe --scene shadow --mode bands
.\build\demo.exe --scene s_curve --look 42
.\build\demo.exe --scene gap
```

脚本会编译两个本地程序，先跑测试，然后列出默认 13 帧。看到 `TRACK` 才读误差。第二条命令的结果应包含 `L= 59 R=152 seen=9/9 TRACK` 和 `+12.000`。第三、四条用相同图像比较全局与分带阈值。第五条应输出 `+11.600`。断路应给 `PARTIAL`、`NA`。

如提示找不到 gcc，可用 `Get-Command gcc` 确认命令位置。若使用已安装的 MSYS2 UCRT64，可在其终端进入此目录运行下方两条编译命令。在 macOS、Linux 也可用 GCC 或 Clang。

```sh
gcc -std=c99 -O2 -Wall -Wextra -pedantic vision.c scenes.c demo.c -o demo
gcc -std=c99 -O2 -Wall -Wextra -pedantic vision.c scenes.c trace.c ground.c handoff.c width_fit.c tests.c -o tests
./tests
./demo --scene right --look 64
```

## 把一张实拍图给 C

1. 在扫线实验里选“实拍 · 直道”，恢复默认。也能打开自己的 BMP、PNG、JPEG 或暂停浏览器支持的本地视频。页面在本机处理，不上传图像。
2. 导出 PGM，把 `frame.pgm` 放到本目录。PGM 是无压缩的灰度图，本实验只收 P5、188 × 120、最大值 255、紧接 22,560 字节灰度。推荐文件名用英文。不要把 JPG 改名成 PGM。
3. 运行下面两次，观察同一批像素因路宽参数变化而产生的差别。第二组数值只对内置直道例图有意义。

```powershell
.\build\demo.exe --pgm frame.pgm --csv before.csv
.\build\demo.exe --pgm frame.pgm --far 91 --near 188 --csv after.csv
```

4. 用文本编辑器比较第 64 行附近，先定位由下往上**第一次**测错的行。若页面只是换了参考列、前瞻或阈值，导出的灰度像素不会记录这些设置，命令行须传相同参数。原图重新缩放、解码或转灰度可能改变像素，优先复用页面导出的 PGM。

## 命令参数

| 选项 | 默认 | 含义 |
| --- | --- | --- |
| `--scene` | 全部 | 选一帧，名称见下方 |
| `--pgm FILE` | 无 | 单张图，与场景二选一 |
| `--look 28..110` | 64 | 图像行号向下增加，前瞻带还有上下各 4 行 |
| `--mode auto / fixed / bands` | auto | 分别为全局大津、固定阈值、分带大津，三选一 |
| `--threshold 0..255` | 130 | 仅固定阈值模式使用。只有大于该值才算白 |
| `--far 4..188` 和 `--near 4..188` | 52 和 146 | 第 24、114 行预期白路宽，单位 px |
| `--ref2 0..374` | 187 | 参考列乘 2，93.5 px 填 187 |
| `--shift -60..60` | 0 | 合成场景横移，正数向右 |
| `--light -255..255` | 0 | 合成场景亮度偏置，结果限制在 0～255 |
| `--csv OUT.csv` | 关闭 | 必须选择单帧，写到指定路径，会覆盖同名文件 |

合成帧名称按顺序为 `straight`、`right`、`left`、`s_curve`、`shadow`、`cross`、`gap`、`brick`、`ring`、`zebra`、`side_track`、`black`、`white`。

CSV 按第 114 到第 24 行逆序输出。`kind` 依次为 0 未搜索，1 双边实测，2 仅见左侧，3 仅见右侧，4 无可信亮段，5 过宽，6 过窄或跳变。`left/right` 的 −1 表示没有该测量。`mid_x2` 是中点乘 2，−1 表示没有中点。单边估计只能帮助下一行找种子。本帧 `seen` 只数前瞻带中的双边实测行，至少 6 条且前瞻中心行必须实测。

## 单步路线

- [demo.c](demo.c) 里在 `report` 下断点，确认一帧数据的来源。第一次用直道，第二次改成断路。
- [vision.h](vision.h) 看输入输出，再进 [vision.c](vision.c) 的 `analyze`。先跳过阈值细节，在 `measure` 里观察种子、预期宽度和连续失败计数，最后看 `fuse`。
- [width_fit.c](width_fit.c) 在居中直道图上估计第 24 和 114 行宽度。打开 [导入与标定](../MuJoCo/实拍回放.md) 了解裁边、异常行与图像零点的区别。
- [scenes.c](scenes.c) 写你自己的坏帧。[tests.c](tests.c) 新增断言，优先防住把无效误差当 0 的错误。
- [trace.c](trace.c) 是有序轮廓示例，[ground.c](ground.c) 是四点地面变换，[handoff.c](handoff.c) 只核验人工证据。它们由测试程序和浏览器调用，命令行 demo 只演示扫线。
- 文件名、注释和编码以本目录文件为准。学习页中的源码是整理时快照，编辑后看本地源文件。

