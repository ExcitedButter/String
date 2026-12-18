# O01 Basketball Olympics

[人形任务目录](../README.md) · [String World 的人形入口](../../../String_Agent/docs/HUMANOID.md) · [关节输入与模型](../O01_basketball/README.md)

三项分解、一次连续进攻、一次一对一。体前换手和胯下换手放在同一个分解任务中，逐项打分。五项均由静态 G1 EDU 模型生成。只用代码和离线拟合参数生成关节动作，没有加载 SONIC、Metaphor 或学习策略。所有结果限于特定仿真工况。

| ID | 内容 | 时长 | 前进 | 迈步 | 完整回弹 |
| --- | --- | ---: | ---: | ---: | ---: |
| [O01.olympics.run](#run) | 小步慢跑运球 | 3.86 s | 1.705 m | 9 | 7 |
| [O01.olympics.change](#change) | 行进中右到左体前、左到右胯下 | 3.28 s | 1.535 m | 7 | 6 |
| [O01.olympics.pullup](#pullup) | 运球减速、收球、腾空跳投 | 5.56 s | 0.885 m | 6 | 4 |
| [O01.olympics.chain](#chain) | 四个动作一气完成 | 9.52 s | 2.773 m | 14 | 12 |
| [O01.olympics.duel](#duel) | 晃开原创 37 号后急停跳投 | 9.52 s | 2.773 m | 14 | 12 |

## 运行与复核

从仓库或源码包根目录运行。环境使用 Python 3.11、NumPy 2.4.6、SciPy 1.17.1、PyYAML、MuJoCo 3.7.0、Node.js 18.19.1 和 `@mujoco/mujoco` 3.7.0。代码使用单线程 BLAS。求解器路径默认是本树的 `String_World`，可用 `SW_SOLVER` 指定。请用绝对路径设置 `H4D_PYTHON`、`MJ_WASM`、`SW_OUT` 和 `O01_MODEL`。分别对应 Python、JavaScript 包目录、仓库外的新结果目录和未添加初态的 O01-B.xml。源码包默认带 `inputs/O01-B.xml`，可省略 `O01_MODEL`。

模型 SHA-256 为 `c53dc65e16f6013a1f25ec2039a496724e8e1da1fc542185c7cf7a1d2cbeaf5f`。这个版本使用 B 型腕件和双 Sharpa W02。重新标定不同机器人时应同时复查执行器、关节顺序和接触参数。入口不会覆写已有目录。

```bash
bash Objects/humanoid/olympics.sh all
suite="$SW_OUT/O01/olympics/all"
bash Objects/humanoid/olympics.sh verify "$suite"
bash Objects/humanoid/olympics.sh verify "$suite" --replay-court "$SW_OUT/paired-check"
bash String_Agent/harness.sh humanoid trace "$suite/chain/trial" right_shoulder_pitch_joint 1635
bash String_Agent/harness.sh humanoid trace "$suite/duel/guard/trial" left_shoulder_pitch_joint 3659
"$H4D_PYTHON" -B Objects/humanoid/O01_olympics/test_olympics.py
```

也可用 `bash Objects/humanoid/basketball.sh olympics all`。单项运行时把 `all` 改为下文任一短名，结果写入 `$SW_OUT/O01/olympics/<短名>/<短名>`，用上一级目录复核。输入与路径由任务清单绑定。源码或本次执行目录移动后应从源码包重新生成。

## 控制与数据

[play.py](play.py) 从未加初态的模型启动，整合 [G1 行进与投篮编译器](../O01_basketball/drive.py)、[本组接触与动作计划](olympic_motion.py) 和 [运动参数](olympic_design.json)。每台机器人每 2 ms 发一组 71 维关节角指令，单位 rad。G1 的 12 个腿轴、3 个腰轴、14 个臂轴和每只手的 21 个指轴共用这一时钟。执行器每 0.25 ms 根据位置、速度误差更新限幅 PD 力矩，8 步换一条指令。

动作代码用脚步时序和足底受力中心预览生成骨盆、屈膝、转腰、肩肘和手掌参考。逆运动学求关节角，逆动力学估算力矩，接触仿真用于离线拟合局部修正，部分参数细到单次采样。生成的参考轨迹不直接控制物理状态。初态之后，球、骨盆和网绳由求解器推进。无逐帧改位、吸附、视频姿势驱动或对手实时决策。上一代 drive-coupled 有额外的球位反馈，这组五项仅在关节 PD 环内使用反馈。换手与投篮按预先生成的计划定时执行。

[人形模块](../../../String_Agent/h4d/humanoid) 管理输入、命名关节、运行和数值复核。任务代码负责篮球运动与验收。每次生成静态带单个 home 的 scene.xml、actions.npz、generation.json、task.json、execution.json 和 verification.json。trial 下的 trajectory.npz 保留 500 Hz 的姿态、速度、指令和边界力矩，support.npz 记录 4 kHz 的足底、关节与力矩，contacts.json 记录接触。score.json 包括运动、球路、腾空、踝机构和判据。suite.json 汇总已选的任务。

[olympic_checks.py](olympic_checks.py) 以独立复核的轨迹计分。每次完整回弹都要从手到地再到手，相邻拍间距在 0.20 和 0.70 s 之间。检查双脚与击球时间重叠、关节运动、非手部触球、空中速度和旋转、躯干姿态、支撑漂移、限速、踝连杆工作区和估算电机力矩。踝部检查是拟合机构的数值估算。该试验没有实机载荷或关节安全认证。更换编译环境、初态、球压或动作参数后需重新验收。

<a id="run"></a>
## O01.olympics.run

用 `bash Objects/humanoid/olympics.sh run`。从 [run.json](../O01_basketball/run.json) 编译慢跑和右手运球，采用本组路线初态。至少交替迈 9 步，前进超过 1.60 m，至少五次双脚离地超过 25 ms，7 拍回手并减速。速度和腾空幅度有限。

<a id="change"></a>
## O01.olympics.change

用 `bash Objects/humanoid/olympics.sh change`。先从静止执行 730 条接近指令，独立复核后保留该时刻的位置和速度，作为本项第零帧。随后 6 拍、至少 7 步。体前右到左和胯下左到右必须连续完成，两个窗口各前进超过 0.15 m。检查球相对两踝连线的位置、穿过时的高度、接手冲量与腿部间距。详细几何见 [score_exchange.py](../O01_basketball/score_exchange.py)。短项时钟比整套早 1.46 s。

<a id="pullup"></a>
## O01.olympics.pullup

用 `bash Objects/humanoid/olympics.sh pullup`。使用从静止计算并复核的 1,980 条接近指令后的动态初态。再运球 4 拍、至少 5 步。收球前 0.59 s 骨盆前向速度应超过 0.30 m/s，收球时绝对值低于 0.12 m/s。双手开始承载的时差小于 25 ms，举球期间两手共同承载的时间占比大于 70%。出手时双脚须离地，腾空超过 100 ms，足底净空峰值超过 20 mm。向下过筐时球心偏差小于 50 mm、无碰圈碰板，并在落地后站稳。短项时钟比整套早 3.96 s。

<a id="chain"></a>
## O01.olympics.chain

用 `bash Objects/humanoid/olympics.sh chain`。共 4,760 条指令和 38,080 个连续物理步。只用一次初态。至少 14 次交替迈步，前进超过 2.55 m，跑动中至少三次双脚离地超过 25 ms，完成 12 拍和两次指定换手，随后通过急停、起跳、空中出手、穿网和站稳检查。体前和胯下期间分别前进约 244 mm 和 239 mm。胯下时球心穿过脚踝平面的高度约 303 mm。500 Hz 样本中最近腿部间距约 6.1 mm，4 kHz 接触记录未发现腿触球。

<a id="duel"></a>
## O01.olympics.duel

用 `bash Objects/humanoid/olympics.sh duel`。进攻指令与整套相同。由 [defense_motion.py](defense_motion.py) 独立生成后撤、向错误一侧横移、转身和伸手动作。37 号为原创人形防守者。进攻与防守分别通过人形模块的 WASM 执行和独立原生数值复核。防守分支为 `guard/trial`，ID 为 `O01.olympics.duel.guard`。

[match_court.py](match_court.py) 还将两台浮动机器人、一个球与 36 段柔性网绳放进同一原生 MuJoCo 场景。它复制关节、执行器、碰撞体以及全部 14 条固定肌腱约束，打开双方之间及球对防守者的碰撞，按 142 列控制量重新积分。双人场景没有第二套 WASM 求解。验收时将同场状态与两个单机求解交叉比对。两侧无身体接触是本次设计的预期结果。

[guard_checks.py](guard_checks.py) 检查防守后撤和交替落脚、反向横移、突破、转体与举手时序。在两人最近处和出手时均要求防守者仍在有效距离内。每个 0.25 ms 物理步检查碰撞和最近距离，距离记录上限为 250 mm，凸体查询退化时采用保守的包围体下界。复核文件为 match.json、guard/score.json 和 paired 下的 scene.xml、trajectory.npz、report.json。验收需要无碰撞，最近间隙大于 35 mm，并用双人场景的真实球位再次检查过筐。防守时机为预编排，不声称战术泛化或自主对抗。

## 技术参考

- [NBA 体前变向接急停跳投](https://www.nba.com/watch/video/allen-iverson-crossover-and-pull-up-jumper-vs-bulls-in-1997)与[胯下运球](https://www.nba.com/watch/video/2017/10/11/0011700060-bos-cha-play-3)
- [Jr. NBA 行进换手](https://jr.nba.com/basketball-practice-plans/rookie/page/10/)和[起跳脚步](https://jr.nba.com/basketball-practice-plans/mvp/page/7/)

只参考一般技术顺序和脚步要点。没有合入球员影像、人脸或真人动作捕捉轨迹。
