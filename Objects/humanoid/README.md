# 人形短任务 · O01

[人形模块](../../String_Agent/docs/HUMANOID.md) 是 String World harness 的浮动基座入口。这些篮球任务共用 Unitree G1 EDU 29 轴、两只 Sharpa W02 各 21 轴和同一个静态 O01-B.xml。原来的双臂和手部工作台保持原样。

| 任务 | 生成器 | 主要检查 |
| --- | --- | --- |
| O01.olympics.run | [慢跑运球](O01_olympics/README.md#run) | 支撑交替、跑动腾空、7 拍回手 |
| O01.olympics.change | [行进双换手](O01_olympics/README.md#change) | 右到左体前，左到右胯下，每次都继续前进 |
| O01.olympics.pullup | [急停跳投](O01_olympics/README.md#pullup) | 减速、双手收球、腾空出手、入网和着地 |
| O01.olympics.chain | [连续整套](O01_olympics/README.md#chain) | 同一初态、12 拍、14 步、两次换手、跳投 |
| O01.olympics.duel | [一对一](O01_olympics/README.md#duel) | 原创 37 号横移、回防、举手，同场 142 轴验算 |
| O01.drive-coupled | [29 轴运球反馈](O01_basketball/README.md#o01drive-coupled-29-轴运球反馈) | 走跑中同时更新双腿、腰和双臂，接着收球、举球、跳投、落地并恢复平衡 |
| O01.drive-control | [全身反馈](O01_basketball/README.md#o01drive-control-全身反馈) | 观测球、骨盆和腰腿，在运球、举球、投篮、着地和恢复中逐段修正目标，保留右臂组与固定参考组 |
| O01.drive | [行进运球接跳投](O01_basketball/drive.py) | 从行走变为慢跑，收球后起跳投篮，检查手球接触、蹬地、穿网、落地和站稳 |
| O01.drive-response | [行进投篮的反馈实验](O01_basketball/drive_response.py) | 只改变球的初始位置，对照定时执行和按延迟球位姿修正右臂的效果 |
| O01.gather | [行进运球后双手收球](O01_basketball/gather.py) | 在同一个有篮网的场景中迈步、加速、减速、收球并持稳，单独检查双手承载 |
| O01.advance | [走跑变速运球](O01_basketball/advance.py) | 在一次连续仿真中换步、加速、腾空和回手 |
| O01.walk | [行走运球](O01_basketball/build.py) | 步态、手球接触、落地、脚底载荷和全身关节 |
| O01.run | [慢跑运球](O01_basketball/build.py) | 短暂腾空、球的接触与回弹、全身状态 |
| O01.crossover | [体前换手](O01_basketball/exchange.py) | 双向换手、球从膝前经过、接球冲量 |
| O01.between | [胯下换手](O01_basketball/exchange.py) | 球穿过两踝之间的竖直面、低于骨盆、无腿部碰撞 |
| O01.shot | [定点投篮](../humanoid_shot/README.md) | 持球、出手、过筐与 71 轴伺服，支持定时、直接发送和出手后屈膝缓冲 |

## 执行

运行五条[篮球 Olympics](O01_olympics/README.md) 时，用 `bash Objects/humanoid/olympics.sh all`。也可只运行 `run`、`change`、`pullup`、`chain` 或 `duel`。这组动作使用预先编译的关节计划和执行器 PD 反馈。

在仓库根目录运行 [basketball.sh](basketball.sh)。设置 `H4D_PYTHON`、`MJ_WASM`、`O01_MODEL` 和外部结果目录 `SW_OUT`。依赖版本与模型哈希见[运球说明](O01_basketball/README.md)。独立源码包包含 `inputs/O01-B.xml`，在包内运行可省略 `O01_MODEL`。

```bash
bash Objects/humanoid/basketball.sh drive-coupled 42
bash Objects/humanoid/basketball.sh drive-control 7
bash Objects/humanoid/basketball.sh drive
bash Objects/humanoid/basketball.sh drive hold
bash Objects/humanoid/basketball.sh drive-feedback 7
bash Objects/humanoid/basketball.sh advance
bash Objects/humanoid/basketball.sh gather
bash Objects/humanoid/basketball.sh gather stable
bash Objects/humanoid/basketball.sh gather hold
bash Objects/humanoid/basketball.sh walk
bash Objects/humanoid/basketball.sh run
bash Objects/humanoid/basketball.sh crossover
bash Objects/humanoid/basketball.sh between
bash Objects/humanoid/basketball.sh shot
bash Objects/humanoid/basketball.sh shot direct
bash Objects/humanoid/basketball.sh shot cushioned
```

每个任务从自己的初态开始。通用入口 `bash String_Agent/harness.sh humanoid` 负责模型检查、执行和凭据复核。输出在 `$SW_OUT/O01/<动作>`，投篮目录为 `shot-scheduled`、`shot-direct` 或 `shot-cushioned`。重跑同一变体时使用新的 `SW_OUT`。查看 `task.json` 所绑定的动作、`trial/trajectory.npz` 中的仿真状态与 `verification.json` 中的数值复核。投篮评分见 `evidence/check.json`，运球见 `score.json`。

## 行进接跳投

建议先运行 `drive`。在 `setup/trial` 中，独立的准备仿真从静止走到双脚支撑。主任务从这一时刻的姿态和速度开始，开场时同时调整机器人和球在场地中的水平位置。单次积分 8.90 秒，行进中换步 12 次，球回到手中 9 次。双手收球、膝髋下沉、起跳、右手出球、落地和篮网运动共享连续状态。上层按时序执行。生成方法和评分见[动作说明](O01_basketball/README.md#o01drive-行进运球接跳投)。

`drive hold` 使用相同起点和指令，额外重复最后一个目标 3,000 次。球仍可碰到地面和机器人。首轮投篮后的回弹接触记录在 `score.json` 的 `post_bounce_hand_contacts`。这一复测只要求额外 6 秒站稳。

查看出手时的右肘。第 3353 条指令覆盖仿真时间 6.706 至 6.708 秒，最后一次指尖接触结束于 6.7075 秒。

```bash
PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m h4d.humanoid.actions trace \
  "$SW_OUT/O01/drive/trial" right_elbow_joint 3353
```

## 在运球中加入反馈

在静态模型上运行 `drive-feedback 7` 会先生成 `drive` 的名义场景和动作。实验将初始球心沿三个轴分别平移约 +0.125、+0.397、+0.276 毫米。9 次运球中，每次在指定时刻读取 4 帧仿真球位姿，用单独的动力学模型预测接触，在允许的时间窗内改动右臂 7 个目标角。其余 64 轴、收球和跳投沿用原计划。全部关节始终有本体角度和速度反馈。一次预测需要数秒主机时间，运行时仿真时钟会等待，不能视作实时或实机控制。

种子 7 的反馈实验通过了跨后端复核及 21 项动作检查。按下列命令可追溯 3.300 秒的右肘修正量和 8 个连续力矩。要检查如何从基础动作生成局部模型，见[标定与对照](O01_basketball/README.md#o01drive-response-标定与对照)。

```bash
PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m h4d.humanoid.actions trace \
  "$SW_OUT/O01/drive-feedback-7/trial" right_elbow_joint 1650
```

`drive-fixed 7` 使用相同的初始偏移和观测窗口，保持原始指令。这一对照超出跨后端误差限制，预期返回非零退出码，不产生有效任务评分。单例不能估计成功率。

另测的 20 对初态在原网绳下都未通过完整验收。详情和评分修订记录见[扩展试验](O01_basketball/README.md#扩展试验与评分边界)。用 `drive-net-feedback 5` 和 `drive-net-fixed 5` 检查网绳初触参数的影响。该对照使用单独的输出目录，也保留全部失败项。

## 从动作设计到力矩

这里用代码和离线拟合的参数生成 action。没有加载 SONIC、Metaphor 或其它预训练控制策略。运动规划层指定脚落点、重心移动、手掌方向和触球时间。逆运动学、逆动力学与接触搜索给出每隔 2 毫秒的 71 轴目标角。部分换手和投篮的拟合参数细到单个采样点。任务配置与机器人型号相关，不能直接移植给另一种人形机器人。

每个目标保持 8 个仿真子步。每隔 0.25 毫秒，仿真中的执行器按 `clip(kp × (目标角 − 实际角) − kd × 角速度, 下限, 上限)` 重新计算驱动力矩。仿真根据这些力矩、重力、脚底和球的接触求出实际动作。输入不允许指定骨盆或球的轨迹。脚底载荷供评分和离线改进使用。

想追踪某次下发的 action，可以从仓库或独立包的根目录执行以下命令。先完成下节的反馈组试验。

```bash
PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m h4d.humanoid.actions trace \
  "$SW_OUT/O01/advance-feedback/trial" right_shoulder_pitch_joint 2787
```

以第 2787 条指令为例，编号从 0 开始。5.574 秒时，右肩俯仰的原计划为 −5.029°，经过球位修正的目标为 −3.844°。更新前仍生效的是上一条已下发指令。保持当前关节角和角速度不变，更新目标前后的力矩从 +0.156 变为 −2.064 N·m。结果中还包含独立后端实算的 8 个子步，以及本次修正用到的观测时间。新的人形任务可以通过[通用编译接口](../../String_Agent/docs/HUMANOID.md)提供稀疏关节关键帧。

## 双手收球与延长保持

看完整收球动作请运行 `gather stable`。变速运球、停步、最后一拍、双手承接和转腕在一次 8.21 秒的仿真中完成。输出目录为 `$SW_OUT/O01/gather-stable`。要复核第 7 秒左肩的指令、实际角度和力矩，运行

```bash
PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m h4d.humanoid.actions trace \
  "$SW_OUT/O01/gather-stable/trial" left_shoulder_roll_joint 3500
```

`gather hold` 在转腕后保持最后一个目标，再积分 12 秒。检查 `$SW_OUT/O01/gather-hold/score.json` 的 `extension` 和 `extension_checks`。仍用原来的 71 个限幅驱动器。无上层球位反馈，因而不能保证初态变化后仍然成功。

`gather` 保留 7.41 秒的初版对照。这个版本通过了短时间收球检查，但原目标继续不变时约 1.72 秒后球就脱手。两个改进版的动作参数、接触检查与测试范围见[收球说明](O01_basketball/README.md#行进运球后双手收球)。

## 落地缓冲

`shot cushioned` 先从静态模型编译定时投篮，再按[八个时间点的参数](O01_basketball/soft_shot.json)调整双侧髋、膝和踝的十个目标角。修改仅覆盖出手后 1.212 至 1.606 秒。上身指令、PD 参数、场地与球的物理设置保持一致。请检查[生成及测量脚本](O01_basketball/soft_shot.py)和每次运行的 `generation.json`、`evidence/landing.json`。

下表是标准初态的仿真结果。过筐时球心距筐心约 9.54 毫米。两次球的运动记录一致。双脚法向合力的观测区间为仿真 1.21 至 1.85 秒。合力首次超过 80 N 后，累计低于 4 N 的时间用于描述触地后再度失去支撑的情况。

| 生成方式 | 瞬时峰值 | 20 毫秒滑动平均峰值 | 触地后近零载荷时间 |
| --- | ---: | ---: | ---: |
| 定时投篮 | 5534 N | 1899 N | 61.25 毫秒 |
| 定时投篮加缓冲 | 2436 N | 880 N | 0 毫秒 |

这些是单一工况下的仿真接触力。软件验证没有覆盖真机冲击载荷。

## 关节反馈与球观测

每种动作都由代码根据该模型的拟合参数编译出关节位置目标。执行器用位置和速度反馈计算力矩。行走、慢跑、基础变速与投篮的上层按时序执行。换手任务在生成指令时还会读取延迟的仿真球位姿，在预设时间窗内修正相应手臂。标准运行逐条重放生成的指令，随后复核观测、修正和整段状态。

O01.advance 有一个成对的偏移试验。它们沿用同一任务和评分，初始球心相对标准位置偏移约 0.44 毫米。先运行反馈组，再运行固定组。

```bash
bash Objects/humanoid/basketball.sh advance-feedback
bash Objects/humanoid/basketball.sh advance-fixed
```

在所测环境中，固定组中途丢球，运球评分返回 1。保留这一失败结果，用于定位问题。两组的 `policy-receipt.json` 都应能核对，固定组的 `changed_axes` 为空。该对照仅适用于记录的仿真条件。球观测来自延迟的仿真位姿，尚未验证实机传感器或真实时间预算。
