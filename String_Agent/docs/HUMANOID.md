# Humanoid 短任务

从 `String_Agent/harness.sh humanoid` 进入。这个模块面向已定义模型的有限时长仿真，通用代码在 `h4d/humanoid/`。现有 `new` 命令仍默认使用 `human_object_transfer` 和双臂 YAM box、Sharpa 工作台。两种入口共享 `h4d.runner` 的进程管理、超时、输入输出记录和完整性复核。

## 新建人形短任务

在仓库或独立包根目录中执行。将 `SW_OUT` 设为仓库外的输出目录。下列两种写法任选一种，均创建专用草稿，默认使用 `setups/unitree_g1_w02.json`。不传场景时不会读取其他任务的模型、动捕或轨迹。需要自己的机器人时加 `--rig "$RIG"`。

```bash
bash String_Agent/harness.sh new "$SW_OUT/my-task" --object-id my-task --profile humanoid_short
# 相同入口的简写
bash String_Agent/harness.sh humanoid new "$SW_OUT/my-task" --task-id my-task
```

也可以直接提供包含唯一 home 初态的独立 MJCF。以下示例使用新目录。准备 Python、Node.js、MJ_WASM 和 SW_SOLVER 后，把 `SCENE` 设为与该关节表配套的模型。独立包的静态 O01-B.xml 尚无初态，篮球任务会自行完成初始化。不要把静态模型直接当作已初始化的场景。

```bash
export SW_SOLVER="$PWD/String_World"
bash String_Agent/harness.sh humanoid new "$SW_OUT/new-g1" --task-id new-g1 --scene "$SCENE"
cd "$SW_OUT/new-g1"
bash harness.sh humanoid prepare . rev01
bash harness.sh humanoid inspect rev01/program/task.json
bash harness.sh humanoid run rev01/program/task.json trial01
bash harness.sh humanoid verify trial01
bash harness.sh humanoid trace trial01 left_ankle_pitch_joint 9
```

有场景时先按模型的 home 控制目标生成 100 个周期的保持模板，控制周期取接近 2 ms 的整数物理步。它只用于检查接口，不能保证平衡。也可以同时传 `--keys "$KEYS"` 提供下文的关节关键帧文件。没有场景时，先按 TASK.md 放入 scene.xml，prepare 才会根据模型展开保持模板。

草稿里的 task.json 记录意图和验收标准。编辑 keys.json 后，prepare 把 rig.json、scene.xml 和展开后的 keys.json 保存到新版本的 inputs 目录，生成 program/actions.npz 和 program/task.json。后者才是可执行的清单。修改草稿后用 rev02 和 trial02 保留两次结果。compile 命令适用于已经单独保存且不会再修改的源文件。输入与控制代码发生变化时旧运行的 verify 会拒绝通过。每次实验的任务评分由任务侧提供。

用 `harness.sh` 或安装后的 `h4d` 进入新建和编译命令。旧的 `python -m h4d` 仍保留执行接口和原迁移流程，已记录的仿真继续校验同一份执行代码。

## 从模型到关节目标

`setups/unitree_g1_w02.json` 登记自由骨盆、关节分组、测量点、左右脚接触几何。29 个本体轴加上每手 21 个手指轴，共 71 轴。分组用关节名绑定，执行时按模型关节顺序重排。替换为不同人形机器人时可以自带 rig，至少需要两条腿和两条手臂，加装灵巧手时再登记相应关节。合成测试覆盖了另一套四轴极简模型。

控制器产生的是以弧度为单位的关节位置目标。模型从唯一的 `home` 初态开始，之后只接收目标。驱动器按自身的位置误差和速度计算 PD 力矩，并执行模型给出的限幅。动力学积分求出根部、关节和其它自由物体的运动。目标文件只允许 `joints`、`targets_rad`、`dt_s` 三个数组。额外的根位姿、球轨迹或力通道均会被拒绝。

`h4d.humanoid.from_keyframes` 可对静止端点关节姿态做五次插值，适合简单动作。复杂动作可调用 `planning.inverse_dynamics`、`pressure_correction`、`position_targets` 和 `rate_project` 做离线设计。压力预览假设平地和不旋转的参考骨盆。真实积分中骨盆可以自由转动。O01 的落脚点、手掌逆解、优化后的接触脉冲和评分保留在任务目录。O01 的动作由程序和拟合参数生成，未加载 SONIC、Metaphor 或其它神经网络权重。基础动作在运行前生成全段指令。需要物体反馈时，可以先在相同的物理会话中逐段生成指令，再核验和复算。

### 运行完整的篮球短任务

`bash Objects/humanoid/basketball.sh drive` 会从静态模型编译 4,450 行目标。独立运行的准备仿真先求出初始位置和速度。主任务 `O01.drive` 使用一次初始化，后续 35,600 个物理步连续完成走跑运球、双手收球、起跳、单手出球和落地。追加 `hold` 会按相同设置从头跑，并额外保持最后一个关节目标 6 秒。主任务使用上层定时目标和关节 PD，不读取运行中的球位姿来修改指令。任务源码、离线拟合参数与评分位于 [O01_basketball](../../Objects/humanoid/O01_basketball/README.md#o01drive-行进运球接跳投)。

关节目标的生成、仿真数值复核和任务评分各有记录。检查 `generation.json`、`verification.json` 和 `score.json`。在需要核对出手时，完成任务后运行以下命令。第 3353 条指令覆盖 6.706 至 6.708 秒，包含最后一次右手接触结束的时刻。

```bash
PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m h4d.humanoid.actions trace \
  "$SW_OUT/O01/drive/trial" right_elbow_joint 3353
```

从项目根目录执行 `bash Objects/humanoid/basketball.sh gather stable` 可以查看完整的行进运球和收球示例。检查输入模型和环境变量的步骤见[篮球任务](../../Objects/humanoid/README.md)。最后一次拍球、腰部调整、双臂接球和手指闭合由任务侧编译。通用模块只接收关节目标，也能用于其它物体。

## 全身反馈入口

走路或慢跑时，让一个球位姿观测窗口同时更新双腿、腰和双臂，运行 [O01.drive-coupled](../../Objects/humanoid/O01_basketball/README.md#o01drive-coupled-29-轴运球反馈)。使用和其它篮球任务相同的环境，在仓库根目录执行以下命令。第六拍的最新观测在 2.694 秒，2.704 秒开始更新目标。下面两条查询分别显示左肩和左踝怎样响应这一次运球。

```bash
bash Objects/humanoid/basketball.sh drive-coupled 42
export PYTHONPATH="$PWD/String_Agent"
d="$SW_OUT/O01/drive-coupled-42/trial"
"$H4D_PYTHON" -B -m h4d.humanoid.actions trace "$d" left_shoulder_yaw_joint 1379
"$H4D_PYTHON" -B -m h4d.humanoid.actions trace "$d" left_ankle_roll_joint 1422
```

五组关节通过通用协议的 `groups` 按顺序申请。前九个窗口每次接收 4 × 7 的球位姿历史，返回该段各控制周期的 29 列关节目标。观测源与驱动组独立，故踝关节也可以标成 `object_feedback`。下方的 `body` 传感器只在落地阶段使用。球、骨盆和所有非驱动自由度全程由求解器积分。

在仓库根目录用 `bash Objects/humanoid/basketball.sh drive-control 7` 生成和验证一段走跑运球、收球、跳投与落地的动作。用 `drive-control-arm 7` 只启用右臂修正，用 `drive-control-fixed 7` 只执行同一参考动作。三者都保留底层 PD，采样时刻、初始球位及球网相同。详见[任务与对照](../../Objects/humanoid/O01_basketball/README.md#o01drive-control-全身反馈)。

通用协议在 [feedback/whole_body.py](../h4d/humanoid/feedback/whole_body.py)。任务传入 `generate(folder, rig=..., scene=..., plan=..., object_name=..., policy=...)`。策略提供 `windows` 列表，实现 `policy(at, observation)`，返回以弧度为单位的关节目标矩阵。每条窗口只允许以下六个字段。

| 字段 | 含义 |
| --- | --- |
| `request` | 在此控制周期发出请求，按时间递增 |
| `at`、`end` | 严格晚于请求的起点和不含的终点。不同窗口不能重叠 |
| `frames` | 递增的已测周期编号，最后一项不晚于 `request` |
| `groups` | 已注册且互不重叠的关节组。所列次序决定返回矩阵的列顺序 |
| `sensor` | 独立自由物体的关节名或 `body` |

物体观测为每帧 7 个数，按位置和 wxyz 四元数排序。选用 `body` 时，每帧为根部位置与 wxyz、选定关节角、根部线速度与角速度、选定关节角速度，共 `13 + 2n` 列。根部是只读的。控制器每次只接收该窗口的测量矩阵与起始编号。输出形状为 `(end - at, n)`，必须有限且在模型的控制范围内。未覆盖的轴与时间段保留原计划。与只用物体位姿的接口分开，避免给旧任务增加传感输入。

合成阶段按物理时钟和策略交换数据。之后将已发出的指令绑定到任务，独立运行、核验状态，再从重放记录还原每次观测和策略输出。标准运行中的 `offline_position_targets` 表示这一步按已生成的序列执行。查阅 `policy-receipt.json` 核对合成过程。脚本同时保留主机耗时和仿真时间，两种时钟不可混用。

```bash
export PYTHONPATH="$PWD/String_Agent"
d="$SW_OUT/O01/drive-control-7/trial"
"$H4D_PYTHON" -B -m h4d.humanoid.actions trace "$d" right_wrist_pitch_joint 3356
"$H4D_PYTHON" -B -m h4d.humanoid.actions trace "$d" right_ankle_pitch_joint 3443
"$H4D_PYTHON" -B -m h4d.humanoid.actions trace "$d" left_knee_joint 3966
```

例如，6.886 秒的右踝指令来自 6.846 秒的下身观测。参考值 −0.252111 rad，修正量 −0.010925 rad，下发值 −0.263035 rad。用 `body_feedback` 或 `object_feedback` 看来源，后续八个子步的实际角度与力矩另列。这里的观测来自仿真，未加入相机识别误差，也没有实机测试。

## 通过观测生成关节目标

完整的任务示例是 [O01.drive-response](../../Objects/humanoid/O01_basketball/README.md#o01drive-response-标定与对照)。运行 `bash Objects/humanoid/basketball.sh drive-feedback 7`，即可从同一静态机器人模型生成名义计划和观测修正后的计划。任务侧实现预测和求解，harness 限定输入的历史窗口、可写轴组和执行时刻。用 `drive-fixed 7` 重现相同偏移的定时对照。数值复核失败时该入口以非零状态退出。主机上的求解时间记录在每次运行的 `synth/capture.json`，仿真时间不代表墙上时钟耗时。

[feedback](../h4d/humanoid/feedback/__init__.py) 为有条件的动作提供一个可选生成器。先准备参考目标和允许修改的时间窗。下面的例子要求配置中存在 `right_arm` 分组和独立的 `ball` 自由关节。控制周期 2 毫秒，编号从 0 开始。

```python
from h4d.humanoid import bind_task, feedback

windows = [dict(request=97, at=100, end=140,
                frames=list(range(16, 96)), group="right_arm")]
targets, receipts = feedback.generate(
    work / "synth", rig=rig, scene=scene, plan=nominal_npz, sensor="ball",
    windows=windows, policy=make_policy(),
)
bind_task(work / "task.json", task_id="practice02", rig=rig,
          scene=scene, targets=targets, controller="object pose feedback",
          sources=[nominal_npz, policy_source, settings, *receipts])
```

`policy(at, measurements)` 接收窗口起点和只读的 N×7 数组，每行是物体中心的世界坐标与 wxyz 单位四元数。它返回形状为 `(end - at, 分组轴数)` 的关节角目标，按 rig 分组内的名字顺序排列。窗口互不重叠，最后一帧不得晚于请求时刻，请求必须早于生效时刻。每个窗口仅可写入一个声明过的驱动组。其余时间与通道保留参考计划。配置和回调来源也要绑定进任务清单。

示例中第 95 帧是允许使用的最新观测，第 97 帧发出请求，第 100 帧生效。物理会话会等待回答，预留的 6 毫秒只是仿真时间。每次真实主机往返耗时单列在 `synth/capture.json` 中。信号来自模拟器状态，无相机重建或真机实时性保证。

按下节步骤完成标准 `run` 和 `verify` 后，用新构造的同一回调调用 `feedback.validate(work / "synth", work / "trial-01", make_policy())`。验证包括所有状态字节、观测时刻、允许的指令通道和重新计算的指令。回调自行持有代码和参数，这项检查验证可复现性，不构成对任意不可信 Python 回调的隔离。生成时的传感反馈与随后重放的执行层是两个阶段。因此 `result.json` 在标准执行阶段仍标记 `offline_position_targets`。任务目录的 `policy-receipt.json` 记录反馈复算结果。

[篮球示例](../../Objects/humanoid/README.md) 提供移动运球、双手收球、两种换手和投篮，并保留初态匹配的固定指令对照。

## 使用方法

在仓库根目录运行。为人形任务单独使用带 `numpy`、`scipy` 和 `mujoco==3.7.0` 的 Python 环境。Node.js 需在 PATH 中，`MJ_WASM` 指向同版本的 `@mujoco/mujoco` 包目录。原有手部验证环境可继续沿用。设定 `SW_SOLVER`，或沿用同级 `String_World` 下的 `Robotics/session.mjs`。

```bash
export SW_SOLVER="$PWD/String_World"
export H4D_PYTHON="$(command -v python)"
export PYTHONPATH="$PWD/String_Agent${PYTHONPATH:+:$PYTHONPATH}"
bash String_Agent/harness.sh humanoid --help
```

任务代码用 `write_targets(path, joints, targets_rad, dt_s)` 写出命名关节目标。用 Python 的 `bind_task` 或下面的命令把当前输入绑定为外部任务。以下命令假定 `D` 指向已准备好模型、动作和控制源码的目录。

```bash
bash String_Agent/harness.sh humanoid bind "$D/task.json" \
  --task-id practice01 --controller "scripted joint position controller" \
  --rig String_Agent/setups/unitree_g1_w02.json \
  --scene "$D/scene.xml" --targets "$D/actions.npz" --source "$D/policy.py"
bash String_Agent/harness.sh humanoid inspect "$D/task.json"
bash String_Agent/harness.sh humanoid run "$D/task.json" "$D/trial-01"
bash String_Agent/harness.sh humanoid verify "$D/trial-01"
```

每次执行使用新目录。输入文件使用相对路径、字节数和 SHA-256 绑定。复核需要原始文件、同一执行栈和运行环境。通用的 `inspect-run` 也能核对已记录的输出。查看已有回放时无需重新生成命令。

## 自己生成一段短动作

[actions](../h4d/humanoid/actions/__init__.py) 提供两个通用命令。简单动作可以写少数关节的关键帧。下面是一个四轴测试模型的示例输入。关节名来自自己的 rig。时间单位为秒，角度单位为弧度。

```json
{
  "task_id": "four_axis_test",
  "joints": ["right_arm", "left_leg"],
  "time_s": [0.0, 0.08, 0.16, 0.20],
  "angles_rad": [[0.0, 0.0], [0.2, -0.1], [0.0, 0.0], [0.0, 0.0]],
  "dt_s": 0.002
}
```

在 String 仓库或独立包的根目录操作。令 D 为模型、rig 和 motion.json 所在的外部目录。保留该次运行使用的 H4D_PYTHON、MJ_WASM 和 SW_SOLVER 配置。

```bash
bash String_Agent/harness.sh humanoid compile \
  "$D/rig.json" "$D/scene.xml" "$D/motion.json" "$D/task"
bash String_Agent/harness.sh humanoid inspect "$D/task/task.json"
bash String_Agent/harness.sh humanoid run "$D/task/task.json" "$D/trial"
bash String_Agent/harness.sh humanoid verify "$D/trial"
bash String_Agent/harness.sh humanoid trace "$D/trial" right_arm 21
```

编译器在相邻姿态之间做五次插值，端点速度和加速度为零。每一段包括左端点，最后一条指令位于结束前一个周期。示例产生 100 条指令。最后 40 毫秒为保持段。未列出的关节保持模型 home 的目标角。只检查时间网格、轴名与指令范围，全身平衡和接触效果需要执行和评分。篮球用任务自己的规划器生成指令，跳过通用关键帧示例。

## 解释一条 action

使用产生该次结果的原目录、解释器和代码版本。下例读取已经完成的走跑反馈试验。若使用独立包，先在包内运行 `bash run.sh advance-feedback`。命令编号从 0 开始，2787 对应仿真时间 5.574 秒。

```bash
PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m h4d.humanoid.actions trace \
  "$SW_OUT/O01/advance-feedback/trial" right_shoulder_pitch_joint 2787
```

`trace` 先验证本次作业和关联的源文件，再用模型名和关节地址定位驱动器。底层控制律为 `clip(kp × (target − q) − kd × dq, low, high)`。

| 字段 | 含义 |
|---|---|
| `wasm_before_update` | 更新前，WebAssembly 记录的关节状态和力矩。第 0 条指令之前用模型 home 的控制值，其余时刻用上一条指令。 |
| `wasm_recomputed_after_update` | 保持上述状态不变，用新指令和相同增益重新计算的第一步力矩。 |
| `native_steps` | 独立原生仿真中各物理步的实际位置、速度、比例项、阻尼项、限幅前后力矩和记录值。每个控制周期内仍在更新。 |
| `object_feedback` | 有反馈生成记录时给出原计划、修正量、观测窗口与主机往返耗时。原计划与上一条已发送命令的含义不同。 |
| `wasm_next_angle_rad` | 下一控制边界的实测仿真关节角。 |

可以先从同一时刻的旧指令与新指令理解 PD 响应，再用独立积分检查力矩。判断上层控制是否只读取了允许的观测，仍需按反馈段落运行 `feedback.validate`。已发布的试验凭据绑定了实际执行文件，复制运行目录后不能直接冒充原执行环境。


## 证据与限制

* `model.json` 给出轴名、分组、增益、限幅、步长与采样数。`targets.bin` 为按模型顺序排列的小端 float64 指令。
* `trajectory.npz` 保存 String World Robotics 在控制边界输出的状态和力矩。N 个指令对应 N+1 个状态，首个状态是初态。每个物理子步内不覆写物体或根部状态。
* `support.npz` 保存独立原生 MuJoCo 复算得到的子步起点关节位置、速度、已限幅力矩、质心和逐点足底法向力。足底载荷针对与固定环境的接触。其余正法向载荷记录在 `contacts.json`。接触力与距离来自数值模型。
* `result.json` 核对积分时钟、所有状态边界和关节 PD 力矩。数值复核容差分别为时间 1e-8 秒、位置数组绝对误差 0.002、速度数组 0.1、边界力矩 1 N·m、PD 闭合误差 1e-6 N·m。位置和速度数组各包含平移与旋转量。
* `humanoid_short` 仅接收自包含的刚体 MJCF、命名关节目标及其来源，执行器必须为有界、单位传动的直接铰链位置驱动。该通道不允许自定义命令行、外接插件、mocap 或等式约束。任务评分在数值校验之后独立完成。此类仿真不能替代已有物体拟合、研究任务采用、实机测试或安全认证。
