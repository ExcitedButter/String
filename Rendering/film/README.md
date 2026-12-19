# STRING 影片渲染手册

[六段分镜对照页](index.html) · [项目影片](https://excitedbutter.github.io/STRING_web/) · [Cycles 单帧工具](shot.py) · [全部渲染入口](../README.md)

下载仓库后，用浏览器打开 `Rendering/film/index.html`。选择一个场景，左边看材质，右边看物理量。两个窗口取自同一段短片的不同时间。点画面播放或暂停，用 ±1 逐帧检查。默认读取官网短片，也可选择本地同版 MP4。GitHub 文件预览只显示源码。

**想从已有场景出图**，从下方的 [Blender 实例](#blender) 开始。**想复核一次接触**，先看 [逐帧回放](#replay)，把相机、源帧和读数对齐，再切换显示方式。

## 六段原片

下面的帧号来自独立短片，第一帧为 F0。三列分别是推荐的材质观察帧、诊断读数开始帧和推荐的物理场观察帧。项目宣传片另有剪辑时钟。

| 官网短片 | 总帧数 | 材质 | 读数开始 | 物理场 | 颜色的含义 |
| --- | ---: | ---: | ---: | ---: | --- |
| [纸飞机](https://excitedbutter.github.io/STRING_web/media/w2/air.mp4?v=e315a033267f) | 393 | 146 | 236 | 315 | 相对示踪浓度 |
| [倒水](https://excitedbutter.github.io/STRING_web/media/w2/liquid.mp4?v=0534b4a09c19) | 335 | 124 | 212 | 268 | 粒子速度的模长 |
| [洗牌](https://excitedbutter.github.io/STRING_web/media/w2/cards.mp4?v=a6a37efa2563) | 360 | 134 | 192 | 288 | 每个节点的合接触力 |
| [面包](https://excitedbutter.github.io/STRING_web/media/w2/bread.mp4?v=61df0d4a40c0) | 361 | 134 | 252 | 289 | 历史断邻比例 |
| [捏雪](https://excitedbutter.github.io/STRING_web/media/w2/snow.mp4?v=d46a0fbfd854) | 341 | 127 | 212 | 273 | 相对堆积密度 |
| [竖琴](https://excitedbutter.github.io/STRING_web/media/w2/harp.mp4?v=1690bae11542) | 552 | 205 | 344 | 442 | 弦偏离静止中心线的距离 |

六段共 2,342 帧，均为 1280 × 720、30 fps、H.264、YUV 4:2:0，网页短片没有音轨。以下参数出自这组短片的场景脚本和分镜配置。各任务目录提供相关后端和实验，能重放的内容以各自 README 为准。

### 纸飞机 · 体积与薄壳

用侧视机位把出风口、风束和纸边放在同一画面，给深灰色出风口单独补光。按帧重建示踪体积，写入 OpenVDB。密度决定消光，另一通道存储相对浓度。先用红色示踪显示气流走向，F234 换成浓度场。保留纸面三角网格和轮廓，F236 加入法向、气动力与重力的比较。

这段慢放中，输出帧 `f` 对应的仿真时间是 `1.06 + (f − 234) / 360` 秒，适用范围为 F234–392。浓度、风速和气动力分别读各自通道。检查流固耦合残差还需要求解器日志。见 [AERO](../../String_World/AERO/README.md)。

### 倒水 · 透射表面与球形粒子

在玻璃两侧布置明暗反射面。让高光沿杯口走，焦点跟随液柱落点。外观镜头显示连续液面，诊断镜头复用玻璃、灯和相机，改为按保存的位置实例化球。粒子脚本的默认显示半径为 0.34 mm，按 `clamp(|v| / 1.5 m·s⁻¹, 0, 1)` 归一化速度。

检查杯壁时，分别读有符号距离和穿越记录。涡量图取沿轴线的 5 mm 薄片，在 2 mm 网格上统计。展示半径会影响轮廓，不能据此调整碰撞半径。[移液特写](../pipette_pour/README.md) 可用来检查玻璃与液面的分层。

### 洗牌 · 薄壳的双面接触图

用低机位保留白色牌边和每张牌之间的缝隙，手腕保持在画面上沿。两只手下的 54 张牌先显示印刷材质。对每个节点的接触力 `F` 使用固定对数范围 `0.02–3 N`，计算 `clamp(log(F / 0.02) / log(3 / 0.02), 0, 1)`。低于下限的值取最低色。先处理仿真节点，再用插值权重映射到细分网格，正反面共用标量。

左下的侧视图展示禁入区，右下曲线给出最小间距。应同时检查间距、接触厚度和边面相交。颜色饱和时从原场读取峰值。见 [shuffle](../../tasks/shuffle/README.md)。

### 面包 · 细粒表面和切缝损伤

外皮和内部使用不同的颗粒颜色。用静止状态下建立的邻域权重驱动细粒，保持碎屑与原轨迹对齐。跟着刀口移动相机，给切缝留侧光。诊断图对历史断邻比例设 0.40 的色标上限，按断邻比例 0.015–0.07 渐入，在离切面 14–24 mm 处渐出，让未切区域保留原材质。

分开记录切深、刀上合力和断邻比例。原检查中有少量碎屑与刀具几何重叠，不能由此图断言穿透量为零。见 [bread](../../tasks/bread/README.md)。

### 捏雪 · 随材料移动的微细节

白色漫反射雪团放在深色台面上。用静止材料坐标固定颗粒纹理和细碎高光。显示层对静止部分复用上一帧的位置、半径和朝向，对受手推动的部分跟随保存的粒子状态，保留掉落散粒。相对密度场揭示掌间压实，剖面显示掌面附近的运动。

从原记录读法向间隙变化、滑移和塑性体积比。做动量对照时写明随手移动的粒子选择规则。显示层的筛选会改变边界外观，不能把渲染表面当成接触检测。见 [MPM](../../String_World/MPM/README.md)。

### 竖琴 · 细管、位移和音频时钟

沿弦的采样中心线扫出八边形截面的细管，先保留各弦的本色，再按 `|x − x₀|` 着色。短片渲染脚本默认以 6 mm 为上限。木质背景与细线保持亮度差，拨弦时让指尖和弦的分离点清晰可见。

形状记录为 50 Hz，短片默认从源帧 36 开始，输出帧 `f` 对应源位置 `36 + 50 f / 30`。音高从高采样率声学信号估计，用 `√(T/μ)/(2L)` 比较基频，另查固定端漂移。30 fps 画面只能展示运动包络。见 [harp](../../tasks/harp/README.md) 和 [弦模态计算](../../String_World/Audio/string_modes.py)。

<a id="replay"></a>
## 选择合适的镜头

| 要回答的问题 | 做法 | 入口 |
| --- | --- | --- |
| 动作是否对齐 | 从同一状态读取根位姿、关节和物体变换。固定机位检查起始、接触、释放三帧，再绕物查看遮挡。 | [MuJoCo / Blender 回放](../replay/README.md) · [WebGL 2](../mesh_view.js) |
| 夹爪在什么时候接触 | B00–B11 近景按全景、器材、接触、回景组织。B12 保留整机和局部两路机位，用帧号关联夹持力。 | [B12 离线查看器](../../tasks/B12/README.md) |
| 穿衣时腋下是否起皱 | 正面检查袖口、肩线和图案，再从侧下方检查腋下夹层。微弱织物法线负责纹理，褶皱轮廓来自双层网格和形变缓存。用同一帧关掉法线贴图复看几何。 | [布料任务](../../tasks/cloth/README.md) · 下方 `fabric` 配置 |
| 透明仪器内的红液是否变色 | 固定红液透射材质、吸收参数和曝光。把反光、自由液面和容器边界分层查验。保留 Sharpa 手、台面和背景。速度伪彩单独出诊断版。 | [B13](../../tasks/B13/README.md) · 下方 `glass` 配置 |
| 运动中是否丢球或滑脚 | 全景跟踪身体、双脚和篮筐，侧机位查离手和入框。跨机位复用源帧与球轨迹。慢放时同时标注素材帧率和播放倍速。 | [basketball](../../tasks/basketball/README.md) · [宣传片片段](https://excitedbutter.github.io/STRING_web/?chapter=olympics) |
| 手部接触或声音如何对应画面 | 触觉图用相同手指和时间戳映射到手部近景。声音先按源事件落在音频采样点，再和视频复用。保留环境拟音与求解器声学输出的区别。 | [触觉](../tactile/README.md) · [声音](../audio/Audio_for_Embodied_Manipulation.md) |
| 多个方法怎样公平对比 | 固定每列含义、镜头和裁切。先列人类示范、仿真、实机，再标每项试验次数、成功率和耗时。动作阶段可以对齐，统计值必须来自独立记录。 | [Results](https://excitedbutter.github.io/STRING_web/?chapter=results) |

### 宣传片如何组合这些镜头

- [Real Application](https://excitedbutter.github.io/STRING_web/?chapter=deployment) 的双机位示例在 1920 × 1080 画布上留出 120 px 标题区，下方放 1920 × 960 的画面。两路窗口取同一源帧，局部强调只改变右侧裁切。
- [Simulator Self-Evolution](https://excitedbutter.github.io/STRING_web/?chapter=self-evolution) 先显示约束和失败读数，再显示候选代码与重跑结果。用 [String Agent 的 `--film` 模式](../../String_Agent/docs/SOLVER_EVOLUTION.md#reproduce-the-four-chains) 可现场生成三轮代码，重画弦链并试听四个模态。四组简化弦链是教学检查，不能从图中的通过标记推断真实机器人表现。
- [Agent](https://excitedbutter.github.io/STRING_web/?chapter=agent) 把动作和求解记录并排放置。标注跟随源事件，代码窗口和界面动画使用剪辑时间。
- [Results](https://excitedbutter.github.io/STRING_web/?chapter=results) 将三路视频缩到同样的 416 × 234 窗口，按 3、3、3、1 分页展示十项任务。结尾[实机总览](https://excitedbutter.github.io/STRING_web/?chapter=rollout)再并排播放。
- 第 23 版母片用 9,538 个 30 fps 画面，音频每帧对应 1,600 个 48 kHz 采样点。用整数帧号和采样点剪辑，最后再换算成秒。B00–B11 合辑混用 24 和 25 fps，用 120,000 Hz 视频时基，分别每帧走 5,000 和 4,800 个时钟单位。

<a id="blender"></a>
## Blender 单帧实例

在仓库根目录运行。以下命令使用 Blender 4.3 的后台进程和 CPU。先输出一张带有已知线性梯度的色带，检查灯光和色彩管理。色带只是校准图。

```sh
export SW_OUT="$HOME/string-results"
blender -b --factory-startup --disable-autoexec --python-exit-code 1 \
  -P Rendering/film/shot.py -- --swatch --profile preview
```

打开 `$SW_OUT/Rendering/preview-00001.png`。对自己的场景选一个有相机的帧。以下示例假定已设置 `SCENE` 为该文件的路径，且其中有名为 `Deck` 的网格，基础网格上有逐点浮点属性 `contact_N`。

```sh
blender -b --disable-autoexec "$SCENE" --python-exit-code 1 \
  -P Rendering/film/shot.py -- --profile tile --frame 193 \
  --out "$SW_OUT/Rendering/deck.png"
blender -b --disable-autoexec "$SCENE" --python-exit-code 1 \
  -P Rendering/film/shot.py -- --profile tile --frame 193 \
  --field Deck contact_N 0.02 3 --log --out "$SW_OUT/Rendering/contact.png"
```

先确认源帧到 Blender 帧的偏移。若 Blender 从 1 开始且每帧直接对应，F192 才是 Blender 第 193 帧。脚本复用灯光、物体变换与相机，临时替换所选网格的材质，不回写工程。它只读取已有属性，不运行仿真。体积、粒子筛选、邻域插值和局部损伤遮罩由具体场景准备。每次指定一个新文件，输出必须在仓库外。

| 配置 | 像素 | 采样上限 | 自适应阈值 | 总反弹 / 漫反射 / 光泽 / 透射 | 用途 |
| --- | --- | ---: | ---: | --- | --- |
| `preview` | 640 × 360 | 32 | 0.08 | 10 / 3 / 8 / 10 | 机位和色带 |
| `tile` | 1280 × 720 | 128 | 0.03 | 16 / 3 / 8 / 16 | 六段短片的通用起点 |
| `still` | 1920 × 1080 | 256 | 0.02 | 24 / 3 / 8 / 24 | 单幅材质检查 |
| `film` | 1920 × 1200 | 128 | 0.03 | 16 / 3 / 8 / 16 | 保留上下各 60 px 裁切余量 |
| `focus` | 1920 × 1080 | 28 | 0.042 | 10 / 2 / 3 / 9 | 仪器与夹爪近景 |
| `fabric` | 1920 × 1080 | 10 | 固定 | 4 / 1 / 2 / 4 | 织物与轮廓 |
| `glass` | 1920 × 1080 | 14 | 固定 | 13 / 2 / 4 / 12 | 多层玻璃和红液 |

前四组使用 Cycles、AgX Medium High Contrast 和 OpenImageDenoise。后三组保留场景色彩管理。全部输出单帧 RGB PNG，关闭运动模糊和合成器。可用 `--width 640 --samples 8` 快速看图。原片有镜头级调整，这些配置给出可复用的起点。要复现具体镜头，还需要对应的几何、贴图、缓存和相机。

新建相机时，可从水平 36 mm 传感器、50 mm 镜头和 f/4 开始，焦平面落在交互位置。先锁机位检查接触，再加推拉。标量用同一组场景线性 RGB 色标，整段固定量程。对数映射要求下限大于零。需要定量比较时，读数据文件中的值，照明和色彩变换会改变屏幕上的颜色。

## 用同一画面比较声音

[落球和桌面物体](../../tasks/AUDIO.md#task-index)用两组镜头回答不同问题。正面镜头遮住落点，同一组的所有声音都配这一条画面。核对镜头从上方或侧面拍每次运动，用来确认落点或掉落顺序。先听正面版，再打开对应的核对版。

[双视角脚本](../audio/paired_views.py)只渲染一次共同的正面画面。[听音对照](../audio/stereo.sh)直接复制视频流，分别静音、把左右声道的平均值送到两耳，或交换左右声道。检查时可逐包比较视频，解码后确认静音样本全为零、单声道版左右一致。交换版还需要与原声交叉比对，避免误将原声当成交换结果。

以下命令使用仓库自带的落球视频，需要 FFmpeg。给 `SW_OUT` 选一个新的外部目录即可在 CPU 上试用。

```sh
export SW_OUT="$HOME/string-results/listening"
bash tasks/selfdrop/stage_page.sh
```

在 `$SW_OUT/selfdrop/out_ablation/` 中对照后缀为 `_mute`、`_mono` 和 `_swap` 的三个文件。原片位于 [selfdrop/out](../../tasks/selfdrop/out/)，带房间声学模型和机器人画面的版本分别写到 `out_phys_ablation` 和 `out_robot_ablation`。

## 合成与检查

1. 保存无标题底片和源帧映射。把状态、相机、物理量、影片帧号和播放倍速放在同一张表。
2. 从同一状态生成材质图和诊断图。相机保持一致时才做逐像素比较。单独叠加曲线和文字，避免遮住接触点。六段短片右侧放数值与趋势，左下通常放约束或剖面。
3. 在断点检查前一帧、当前帧和后一帧。用源数据检查端点、速度、间隙或手指接触。用图像检查遮挡、纹理漂移、玻璃黑边和闪烁。
4. 从第一帧连续编号的 30 fps 无声 PNG 序列可按下列命令编码。若源片从 F1 开始，修改 `-start_number`。已有音轨、混合帧率和慢放段需要按各自的时钟单独处理。

```sh
ffmpeg -n -framerate 30 -start_number 0 -i "$SW_OUT/frames/%04d.png" \
  -c:v libx264 -preset slow -crf 20 -pix_fmt yuv420p -movflags +faststart \
  -an "$SW_OUT/film.mp4"
ffprobe -v error -select_streams v:0 -count_frames \
  -show_entries stream=width,height,avg_frame_rate,nb_read_frames,pix_fmt \
  -of default=nw=1 "$SW_OUT/film.mp4"
ffmpeg -v error -xerror -i "$SW_OUT/film.mp4" -f null -
```

对照预期帧数、时长和首尾画面。短片脚本对无卡片底片使用 CRF 14，网页短片默认 CRF 20。如果还要剪辑，保留原序列，避免把网页压缩版当作新的渲染输入。
