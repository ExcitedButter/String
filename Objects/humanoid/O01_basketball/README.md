# O01 篮球 · 人形短任务

同一个浮动基座的人形机器人执行行进运球、双手收球、原地换手和行进后跳投。行走时逐步换脚。小步慢跑时，脚底法向载荷出现双脚均为零的时间段。走跑变速时从行走过渡到慢跑，期间右手持续运球。每种动作都从唯一初态开始，自由球只受模型中的重力、空气动力和原生碰撞影响。

## 模型和控制器

几何以 [Unitree G1 EDU](https://www.unitree.com/g1/) 的 29 轴模型与双 [Sharpa W02](https://www.sharpa.com/pages/w02) 为基础，两侧各 21 个手指关节，使用 B 版自定义腕部连接件。采用以米、千克、秒、弧度为单位的右手坐标系，X 向篮筐，Y 向机器人左侧，Z 向上。篮球碰撞体是半径 0.120 米、质量 0.600 千克的等效球。训练场视觉外壳不参与本任务的脚底与球碰撞。

[build.py](build.py) 由静态模型和 [walk.json](walk.json)、[run.json](run.json) 中适配该模型的参数重新生成控制序列。运行时无需读入旧的状态轨迹。算法为离线规划加位置伺服，未加载人体动作生成器或学习策略。

1. [gait.py](gait.py) 生成左右脚落点、支撑权重、摆脚轨迹和躯干节律。慢跑采用垂直加速度积分设计腾空段。
2. [kinematics.py](kinematics.py) 对腿、手臂求逆运动学。[policy.py](policy.py) 在移动躯干坐标下同步手掌落点、法向、拍球速度、护球手与手指。
3. [通用规划工具](../../../String_Agent/h4d/humanoid/planning.py) 计算全身逆动力学与压力中心修正，从期望姿态、速度和力矩算出位置目标。预先通过接触仿真拟合的稀疏脉冲调整右臂，慢跑还包含最后收腕与轻拍的修正。
4. [人形模块](../../../String_Agent/docs/HUMANOID.md) 把 500 Hz 指令交给 String World Robotics。两次独立积分分别使用 Node.js 中的 MuJoCo WebAssembly 3.7.0 和同版本的 Python 原生库，物理步长 0.25 毫秒。基础版采用关节 PD 反馈和上层时序控制。球观测版的控制周期和复核过程见下文。

### O01.drive-coupled 29 轴运球反馈

在[仓库根目录配好环境](#在仓库根目录复现)后，运行 `bash Objects/humanoid/basketball.sh drive-coupled 42`。默认球位为 42，输出在 `$SW_OUT/O01/drive-coupled-42`。每次从静态模型开始，生成 1.32 秒的准备运动和 8.90 秒的行进投篮。没有加载 SONIC、Metaphor、人体动作片段或学习策略。实际运行会等待预测计算，尚未实机验证。

[drive_coupled.py](drive_coupled.py) 复用下一节的参考、举球、出手和腰腿恢复控制。变化集中在前九拍。每拍用最新四帧球位姿估计速度与自旋，在控制器自己的模型中预演触球。控制器接收名义初态、观测历史和已发出的目标，不接收球位种子或改动过的场景。每次上层更新申请五个关节组，列顺序为左腿 6、右腿 6、腰 3、左臂 7、右臂 7。双手各 21 个手指关节继续执行接触计划。

[dribble_body.py](dribble_body.py) 把右臂的响应矩阵与额外 22 轴在三个时点的响应组合起来。右臂沿用 [drive_response.json](drive_response.json) 的五或六个时点。新增响应存于 [dribble_body.json](dribble_body.json)。误差项覆盖球心、球速、自旋、骨盆、身体关节和相应速度。使用[权重配置](drive_coupled.json)做带正则项的最小二乘求解，把候选投影到关节范围和速度限制内。每拍最多比较一次原计划和五次修正，按实际预演代价选择。下一次接球的简化反弹推演只供诊断，配置中 `receive` 为零。各拍共享已更新的预测状态。

| 阶段 | 从观测到指令 |
| --- | --- |
| 运球 | 9 个窗口均允许按球位姿调整全部 29 个身体轴。每个窗口的最新观测早于下发起点 10 ms |
| 举球和投篮 | 2 个窗口修正右臂的间距与出手，通过自由飞行预演选择投篮动作 |
| 落地与恢复 | 双踝缓冲选择 1 次，随后根据骨盆与关节历史对 15 个腰腿轴做 60 次有限时域调节 |
| 每个物理步 | 全部 71 轴均由限幅关节 PD 驱动。球、篮网和骨盆不写入中间姿态 |

记录在 `plan.npz`、`synth/actions.npz`、`synth/observations.json`、`decisions.json` 和 `policy-receipt.json`。前两个数组均为 4,450 × 71 的弧度目标，差值是反馈修正。所有控制方式采用相同的独立积分、数值核对与任务检查。开发球位 42、50 通过 21 项检查，7 未通过数值核对，未计任务分。上述三个开发样例不估计总体成功率。单拍最大修正可从 `group_peaks_rad` 读取，单位为弧度。

在仓库根目录执行以下命令可复算九组新增的 80 × 66 响应矩阵，并追溯第六拍的左肩目标。标定输入来自本次重新生成的名义场景与指令。使用同一 MuJoCo 版本和单线程 BLAS。

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH="$PWD/String_Agent"
task=Objects/humanoid/O01_basketball
d="$SW_OUT/O01/drive-coupled-42"
"$H4D_PYTHON" -B "$task/calibrate_dribble_body.py" "$d/nominal" "$task/drive_response.json" --compare "$task/dribble_body.json"
"$H4D_PYTHON" -B -m h4d.humanoid.actions trace "$d/trial" left_shoulder_yaw_joint 1379
```

### O01.drive-control 全身反馈

环境与模型见[在仓库根目录复现](#在仓库根目录复现)。使用新的 `SW_OUT` 目录，按需分别执行三行。最后一行在球位 7 只完成三次回弹，预期以非零状态退出。

```bash
bash Objects/humanoid/basketball.sh drive-control 7
bash Objects/humanoid/basketball.sh drive-control-arm 7
bash Objects/humanoid/basketball.sh drive-control-fixed 7
```

[drive_control.py](drive_control.py) 先调用下节的基础规划器，再给初始球心的三个分量各加一个由种子决定、范围为 ±0.5 毫米的偏移。三组共用 [drive_control.json](drive_control.json) 给出的举球、随挥、落地参考和 36 段网绳的初触参数 `solimp="0 0.88 0.0024"`。网绳差异见[敏感性实验](#网绳接触敏感性)。不得把这三组与原网绳的 `drive` 当成单因素对照。

动作由代码生成。步态、重心与手部的时间关系在名义计划中确定，躯干为各肢体提供同一运动参考。运行时 [drive_coach.py](drive_coach.py) 在 72 个指定时刻接收历史观测，所有执行器每 0.25 毫秒重新计算一次限幅 PD 力矩。未加载 SONIC、Metaphor、策略网络或人体动作片段。实际记录的控制量为 4,450 行、71 列的关节位置目标。球和骨盆轨迹由动力学求解。

| 何时更新 | 观测与处理 | 哪些目标可以改 |
| --- | --- | --- |
| 运球的 9 个窗口 | 用历史球心和 wxyz 估计速度、自旋和位置偏差，由 [drive_predictor.py](drive_predictor.py) 预演接触 | 右臂 7 轴 |
| 6.500 秒 | [lift_control.py](lift_control.py) 预测球到头部和腕部的间距。原举球满足要求时保留，否则比较至多 13 个候选 | 右臂 7 轴 |
| 6.634 秒 | 预演 14 个出球方案及球的独立飞行，比较过圈位置、净空和关节速度 | 右臂 7 轴 |
| 6.856 秒 | 从延迟的骨盆与腰腿读数出发，[contact_choice.py](contact_choice.py) 比较 20 个着地方案的踝负荷和恢复姿态 | 双踝 4 轴，其余 11 轴保持参考 |
| 7.020 至 8.820 秒，每隔 30 毫秒 | [body_control.py](body_control.py) 将当前姿态与速度偏差、上一段修正输入有限时域线性二次调节器，60 次更新，最后回到参考 | 双腿 12 轴、腰 3 轴 |

右臂观测含 4 帧球位姿，腰腿观测是一帧 43 维读数。最新测量比窗口起点早 10 毫秒，请求比起点早 6 毫秒。每次求解时仿真等待主机，最长一次在球位 7 上约 9.92 秒。控制器内部的预测模型独立于正式试验。预测模型可根据自己已收到的观测校正初值，正式试验在初始化后只接收目标角。走跑阶段的腰腿按参考和底层 PD 执行，上层腰腿修正从出手后开始。传感器只含模拟读数，尚未验证真机或实时执行。

球位 7 为开发示例。全身组走跑 2.351 米，收球前有 12 个交替步和 9 次回弹，6.70725 秒出手，球心在约 7.50962 秒向下过圈，偏心 18.3 毫米。只开右臂时同样命中。加入腰腿修正后，结束时骨盆速度从 3.88 降到 3.43 毫米/秒，着地单步峰值从 2,301 升到 2,416 牛。单例不能证明冲击降低。球位 11 的全身组没有通过双后端数值门槛，保留原始记录，不授予任务分数。

用 `condition.json` 检查种子和球位，用 `synth/observations.json` 和 `decisions.json` 查看测量与预测，`synth/plan.bin` 和 `trial/targets.bin` 均为按行存放的小端 float64。完整执行后 `policy-receipt.json` 给出指令和状态复核，`score.json` 另报物理任务结果。可按[全身反馈入口](../../../String_Agent/docs/HUMANOID.md#全身反馈入口)追踪某个目标。重新生成原始 `drive` 后可从其静态场景和动作复算落地恢复表与 60 组增益。

```bash
bash Objects/humanoid/basketball.sh drive
"$H4D_PYTHON" -B Objects/humanoid/O01_basketball/calibrate_stance.py "$SW_OUT/O01/drive/trial" --workers 5
(cd Objects/humanoid/O01_basketball && "$H4D_PYTHON" -B -m unittest discover -p 'test*.py')
```

### O01.drive 行进运球接跳投

运行 `bash Objects/humanoid/basketball.sh drive`。 [drive.py](drive.py) 和 [drive_motion.py](drive_motion.py) 从 G1 与双 W02 静态模型生成任务。目标是走跑变速运球后双手接球、起跳投篮，落地后恢复平衡。所有目标按时序执行，底层 71 轴持续做限幅 PD。

1. 先重新编译变速运球和收球。在独立的 `setup` 目录从静止仿真前 660 条指令，取 1.32 秒时双脚着地的状态。将机器人和球同时平移约 (+0.414, −0.016) 米，保持相对位置与速度，作为主场景唯一的初态。准备过程不计入主镜头。主任务没有再设状态。
2. 在 `jump` 中重新编译缓冲版投篮。把主任务的前 2,790 个运球与收球目标，同投篮程序从第 20 个控制周期起的 1,660 个目标衔接。收球后先用双手相对球心的 4 个校正点对齐手掌。支撑期与蹬地期分别用两套腿部逆解样条，配合 23 组双臂姿态、速度补偿、肩部承载修正和 0.23 秒的重心过渡。
3. [drive.json](drive.json) 中的 `release` 另含 35 轴共 4,786 个逐采样增量。它们来自离线接触试算，调节推球方向、手指离球次序与球旋转。投篮基础程序另有自己的拟合修正。出手后按 8 组腿部参数、髋膝和踝部脉冲调整落地，再回到站姿。运行不读取历史状态文件。更换模型、步长或接触参数需重新拟合。
4. [score_drive.py](score_drive.py) 在复核准备仿真和主仿真后，用 4 kHz 接触与关节信号、500 Hz 球体和自由骨盆状态评分。至少 12 步交替、9 次回手和 2 米前移。回手包含最后一次双手接球。两手初触相差小于 25 毫秒，持球段两手同时加载的时间占比大于 70%。出手需位于超过 100 毫秒且双脚净空超过 20 毫米的腾空段，要求右手最后离球、后旋、穿圈、离网且不碰篮板或篮圈。
5. [drive_checks.py](drive_checks.py) 对无接触的球路做空气动力复算，并由连杆雅可比核算双踝力矩。惯量修正是对模型的敏感性估算。仿真中的行进慢跑为短暂双脚离地的小步动作。测试未验证硬件实时性、感知噪声或任意初态成功率。

使用 `drive hold` 测试额外 6 秒站稳，结果在 `drive-hold`。收球后的首次落地结束本次投篮评分，若球先落地后过圈，投篮仍判失败。回弹后的触手事件另列，防止把投进后偶然返回的球误作另一次出手。运行 `python -B -m unittest test_drive` 可在此目录检查这些边界。

### O01.drive-response 标定与对照

从仓库根目录执行 `bash Objects/humanoid/basketball.sh drive-feedback 7`。结果写入 `$SW_OUT/O01/drive-feedback-7`。另一次运行可用 `drive-fixed 7` 关闭观测修正，用同一个种子生成同一处球心偏移。偏移范围为每轴 ±0.5 毫米。种子只进入场景生成和复核，控制器读取名义模型、名义目标、响应参数和观测。两次执行都保留关节 PD。

1. [calibrate_response.py](calibrate_response.py) 在未偏移的场景中按原指令积分。对每个时间窗用两侧各 0.000012 弧度的样条扰动做中心差分，得到手臂目标对球、骨盆与身体姿态和速度的局部响应。前八次各有 35 个参数，第九次有 42 个。离线标定共 653 个短预测，预先存储了 9 个 80 维目标和对应矩阵。
2. [drive_predictor.py](drive_predictor.py) 用此前已下发的目标推进自己的模型。每次只接收仿真球心和四元数连续 4 帧，间隔 2 毫秒。最新一帧早于执行 10 毫秒，早于请求 4 毫秒。估计位置、线速度和角速度误差时只更新内部预测模型。实际仿真继续由力矩和接触推进。
3. 先预测原计划，再做至多三轮有正则项的最小二乘修正。每轮预测一段右臂动作，选择加权误差最小的候选。输出限定在第 43 至 49 列，编号从 0 开始。每次修改都保留首尾目标并限制速度。收球和投篮时不再使用球位上层反馈。
4. [drive_response.py](drive_response.py) 与通用 harness 核对观测时序、控制器重算、下发指令、仿真状态和未授权轴。数值复核失败时不做任务评分。复核通过后沿用 `drive` 的 21 项动作要求。用 `condition.json` 看初始偏移，`decisions.json` 看每轮预测误差，`synth/capture.json` 看主机耗时，`policy-receipt.json` 看重放一致性。

种子 7 的预测实验中，共 894 个周期与基础动作存在差异。右肘在 3.300 秒时改动最大，约 −0.128°。此例完成 9 次回手和跳投。固定组在相同初态下超出跨后端力矩误差限制，无法评分。这里使用高精度、无噪声的仿真观测。请求至执行有 6 毫秒仿真时间，求解和通信耗费数秒实际时间。

按照下节配置环境并完成 `drive-feedback 7` 后，可用下列命令从头验证标定数据。默认只报告误差，指定 `--output` 可另外写一个新的 JSON 文件。

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 \
  "$H4D_PYTHON" -B Objects/humanoid/O01_basketball/calibrate_response.py \
  "$SW_OUT/O01/drive-feedback-7/nominal" --workers 5
```

#### 扩展试验与评分边界

在原网绳参数下，另测了种子 301 至 320 的 20 对初态。实验原型传输最近的 80 帧球位姿，其中只有最后 4 帧参与预测。本入口只传参与计算的 4 帧。固定组通过数值复核 17 次，均在 2 至 4 次回手后失败。预测组通过数值复核 4 次，这 4 次都达到 9 次回手，随后有速度、触身、踝部负荷或落地恢复失分。两组均为 0/20 完整通过。无法通过数值复核的样本未打动作分。开发用的种子 7 未计入这 20 对。

复核保留了初评记录。原评分器在种子 301 的预测组把同一物理步的出手和足底时间计算成两个相邻浮点值，少取了一次载荷。现按整数物理步选择连续 2,400 个落地样本。双手收球从先触球的一只手起算，原来的 25 毫秒时间差要求不变。后一个修正影响种子 314 和 317 的运球序列与双手评分，未改变两组中任何一次的整体结论。

#### 网绳接触敏感性

`drive-net-feedback 5` 和 `drive-net-fixed 5` 是独立的材料对照。参照 [MuJoCo 对接触阻抗的定义](https://mujoco.readthedocs.io/en/stable/modeling.html#impedance)，[drive_net.py](drive_net.py) 将 36 段网绳的 `solimp` 从 `0.65 0.88 0.008` 改为 `0 0.88 0.0024`，让刚接触时的约束作用从较低值逐步上升。保持绳段几何、质量、摩擦、关节、编织拉索、时间步、篮球、机器人和控制器不变。该配置用于接触离散化敏感性研究，未经实物网绳标定，不替代原始实验。

种子 5 的预测组在两种网绳下产生了相同的全身指令，状态在 7.536 秒才首次出现差异。新的网绳通过数值复核，最终骨盆速度仍高于 0.025 米/秒，动作未通过。原网绳组超出数值门槛。使用 `python -B -m unittest test_drive test_drive_response` 回归测试网绳修改范围、观测窗口、接球次序和落地边界。

### 行进运球后双手收球

[gather.py](gather.py) 调用同一个变速运球生成器，再根据 [gather.json](gather.json) 改变最后一次拍球。两个七轴控制点调整右掌，腰部俯仰与双手闭合按时间平滑过渡，双臂在 97 个拟合时刻指定 14 轴关节角。三次样条经过关节角和目标变化率检查。双脚的支撑转换继承自变速动作。全段有 3705 个 2 毫秒指令周期，固定时序，没有使用上层球位反馈。被动篮架和篮网从第一帧就在场。动作以双手持球结束。

[score_gather.py](score_gather.py) 从接触记录区分连续拍球和接球。左右手的首次有效接球时间差应小于 60 毫秒，接到球后还要继续超过 1 秒。在最后 0.8 秒里，两手法向力都超过 0.2 N 的采样占比须大于 70%，每手累计法向冲量须超过 1.5 N·s。还检查腾空、步序、运球覆盖的步数、支撑期脚底漂移、球高、末速度和本体 29 轴速度上限。接触存在多个手指受力点，法向力之和不可直接当作沿竖直方向的支撑力。

[sustain.py](sustain.py) 从同一组目标生成 `stable` 和 `hold`。从 6.90 秒开始，根据 [sustain.json](sustain.json) 的七组双臂增量，在 0.44 秒内共同转动掌心。增量由围绕球心转动的手掌目标和双臂逆运动学离线拟合得到。腕部与手掌按自由关节动力学响应。开发时有一个姿势会让左上臂碰到躯干，已通过改变左肩冗余关节的逆解消除。自碰检查保持启用。 `stable` 共 4105 条指令。 `hold` 在原序列后追加 6000 条相同指令。

[score_hold.py](score_hold.py) 要求保留短任务的全部检查，并核对最后 12 秒的目标逐轴不变。两个手部载荷均超过 0.2 N 的子步占比应大于 98%，不能有额外的球体碰撞或机器人自碰。延长段中球心相对起点移动应小于 30 mm、速度小于 0.10 m/s、高度大于 0.95 m。每脚载荷应持续大于 5 N，足底测量点水平位移小于 4 mm。球心位置和速度以 500 Hz 检查，接触及足底以 4000 Hz 检查。

### 一次走跑变速

[advance.py](advance.py) 从 [advance.json](advance.json) 和静态模型编译 O01.advance。前四个单步周期为 0.466 秒，随后为 0.402、0.344 秒，再到每步 0.300 秒。抬脚、支撑时间、躯干前倾、压力分配与护球臂同步变化。运球有独立的 0.498 秒节拍，右掌追随移动中的下一处接球点。上层离线设计使用接触仿真预测下一次回手位置并拟合右臂脉冲。配置保存每个脉冲的两组 7 轴偏移与三组踝部微调，不依赖旧的动作表。各步和球的反弹在同一物理世界中连续演化。

## 体前和胯下换手

[exchange.py](exchange.py) 从 [crossover.json](crossover.json) 或 [between.json](between.json) 读取站距、左右脚前后错位、骨盆侧移、腰部转动、掌面、手指和冲击修正参数。它复用投篮模块的支撑、逆动力学、关节限幅和联动计算。参数经过针对该模型的离线拟合，部分修正细到单个控制采样点。运动没有从旧状态文件中读取。左右两只手交替主导，每次换手包括送球、落地和另一手接球。

[score_exchange.py](score_exchange.py) 检查交替方向、每次换手的整个球路和双脚稳定性。每次球的横向位移须大于 0.36 米，接手时球心高于 0.40 米且接手冲量大于 0.22 N·s。体前换手过身体中线时球心应在膝前超过一个球半径。胯下换手时球心须穿过双踝连线所在的竖直面，穿越点在连线的 22% 到 78% 之间，球顶低于骨盆至少 0.10 米。两种任务都要求至少五次双向交替的有效换手。脚、腿、连接件或躯干与球的任何正法向载荷都记为失败。

## 延迟球位姿反馈

[respond.py](respond.py) 先计算标称计划，再用 [pose_control.py](pose_control.py) 与 [harness 反馈接口](../../../String_Agent/h4d/humanoid/feedback/__init__.py) 生成当次动作。以控制采样序号 k 表示新指令开始的时刻。

* 最晚一帧球位姿取自 k−5。到 k−3 时发出请求。从最后观测到新动作相隔 10 毫秒，指令预留 6 毫秒的仿真时间。模拟器等主机返回才继续，主机耗时写入 `synth/capture.json`。
* 每个观测只有球心三坐标和 wxyz 四元数。通过已有帧拟合重力下的球心、线速度和旋转速度。初始从静止释放时使用已知初速。回调看不到未来位置、接触力、随机种子或试验偏移。
* 控制器把相对参考的误差乘以离线拟合的局部接触响应逆矩阵，得到 7 轴的分段三次样条修正。变速版使用 [advance_feedback.json](advance_feedback.json)。时间窗预先指定，修正经过位置与变化率限制，保留其余 64 轴目标。指令以单精度量化后交给关节驱动器。
* 生成后，现有 `humanoid run` 以相同初态重放收到的指令，原生库独立复算。随后 `respond.py check` 从已复核轨迹提取同一批过去观测，重算每次决策，逐字节比较动作与整段状态。球位姿是模拟信号，未经过真实相机或图像跟踪。

## 在仓库根目录复现

使用外部模型 `O01-B.xml`，其 SHA-256 为 `c53dc65e16f6013a1f25ec2039a496724e8e1da1fc542185c7cf7a1d2cbeaf5f`。源码包将它放在 `inputs/`，也可通过 `O01_MODEL` 指向相同文件。验证环境为 Python 3.11，NumPy 2.4.6，SciPy 1.17.1，MuJoCo 3.7.0，Node.js 和 `@mujoco/mujoco` 3.7.0。先设定外部结果根目录 `SW_OUT` 与含 `mujoco.js`、`mujoco.wasm` 的包目录 `MJ_WASM`。

```bash
export H4D_PYTHON="$(command -v python)"
export SW_SOLVER="$PWD/String_World"
task=Objects/humanoid/O01_basketball
model="${O01_MODEL:-$PWD/inputs/O01-B.xml}"
bash Objects/humanoid/basketball.sh drive
bash Objects/humanoid/basketball.sh drive hold
bash Objects/humanoid/basketball.sh advance
bash Objects/humanoid/basketball.sh gather
bash Objects/humanoid/basketball.sh gather stable
bash Objects/humanoid/basketball.sh gather hold
bash Objects/humanoid/basketball.sh crossover
bash Objects/humanoid/basketball.sh between
bash Objects/humanoid/basketball.sh advance-feedback
for action in walk run; do
  D="$SW_OUT/O01/$action"
  "$H4D_PYTHON" -B "$task/build.py" "$model" "$action" "$D"
  bash String_Agent/harness.sh humanoid inspect "$D/task.json"
  bash String_Agent/harness.sh humanoid run "$D/task.json" "$D/trial"
  bash String_Agent/harness.sh humanoid verify "$D/trial"
  "$H4D_PYTHON" -B "$task/score.py" "$D/trial" > "$D/score.json"
done
```

使用新的输出目录。每个任务生成带初态的场景、命名关节位置目标和绑定各文件哈希的任务清单。试验目录保存状态、法向载荷、力矩和独立积分误差。直接更换机型、质量、摩擦、时间步长或控制参数需重新拟合并复测。动作对接触数值敏感，跨平台逐字节一致性没有保证。

## 评分范围

[score.py](score.py) 先复核试验记录，再独立检查脚、球和机器人。至少 5 个交替迈步、运球时间覆盖至少 5 步、前移超过 0.90 米。有效接触冲量超过 0.08 N·s，同一侧相邻 35 毫秒内的接触合并为一次。手和地面必须连续交替，至少 5 次回到手中。行走与慢跑用 10 毫秒和 1 毫米的双脚腾空阈值区分，慢跑要求至少 3 段。逐个脚底接触点在持续受力大于 5 N 期间测量最大水平漂移。三种动作均要求小于 10 毫米，保持直立和结束平稳。另检查七组关节的活动幅度与 G1 本体关节的 10 rad/s 附加限值。详细阈值见脚本。原地换手的空间和接触评分见上文。投篮与实机适用性另行验证。


O01.advance 在以上检查之外还要求 2.30 秒内至少走四步且无有效腾空，3.00 到 5.40 秒至少三次双脚腾空。0.60 到 2.20 秒的平均骨盆前向速度应超过 0.20 m/s，3.50 到 4.90 秒的平均值应再增加 0.12 m/s 以上。两个阶段各有至少四次拍球，运球期间至少十二步、十次回手，前移至少两米。这里的腾空是按脚底几何与接触力共同判定的小幅离地。


对照的初始偏移及失败返回码见[任务入口](../README.md)。也可在新目录中用 `respond.py generate "$model" advance "$D" --offset-mm X Y Z` 指定偏移，追加 `--fixed` 禁用修正。运行上述 inspect、run、verify 后，执行 `respond.py check "$D"` 与 `score.py "$D/trial"`。两个 Python 脚本都位于 `$task`。每个动作从独立的初态开始，不把原地换手拼入走跑的仿真。
