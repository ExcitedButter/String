# O01.shot · 全身投篮与动作来源

任务由 String World 的 O01 篮球工作区维护。它和[走动、慢跑运球](../humanoid/O01_basketball/README.md)共用 [Humanoid 入口](../../String_Agent/docs/HUMANOID.md)、G1 与双 W02 关节定义、运动学和执行器检查。目标是从一个持球初态生成出手与收势动作，并区分设计姿态、下发角度、关节响应和篮球运动。

## 控制信号从哪里来

1. [build.py](build.py) 接收 O01-B 静态模型和 [shot.json](shot.json) 里的已拟合参数。[set_shot.py](set_shot.py) 根据站姿、手掌方向、持球间隙、下蹲和伸展节奏，用双腿和手臂的逆运动学生成 169 个设计姿态，采样间隔 20 ms。
2. [共享规划函数](../../String_Agent/h4d/humanoid/planning.py) 求逆动力学、修正压力中心，在脚底分配支撑后，插值出 2 ms 间隔的关节位置目标。预览使用平地和固定朝向的参考骨盆。实际积分时骨盆自由运动。
3. [corrections.py](corrections.py) 与任务控制器应用事先拟合的出手方案。方案有 44 个覆盖 29 个本体轴的插值节点、双手弯曲与预载参数，随后还有 44 组修正，包括 36 组样条、7 组限速平滑和 1 组逐点修正。第 37 组直接写入 470 个采样时刻、29 个关节上的 2,044 个目标值。写入前后都会校验整张目标表。拟合已经使用这一工况的仿真反馈，复现不需要重新搜索。控制器没有调用 SONIC、Metaphor 或其他学习模型。
4. 每次下发 71 个以弧度为单位的角度，共 1,680 次。direct 使用双精度。scheduled 将本体与两只手的指令分成三路、转成 float32 并提前两拍排队。本例的模拟延迟为 0 至 2 拍，无丢包，每条指令都能按时执行。这两个模式只描述发送方式。
5. [String World Robotics](../../String_World/Robotics/session.mjs) 用 ArmSession 和 MuJoCo WebAssembly 3.7.0 以 4 kHz 积分。高层按时间表发送目标，没有在线视觉纠偏。底层在每次积分时用关节角度和速度反馈计算 `clip(Kp × (q_ref − q) − Kd × qdot, τmin, τmax)`。除初始化外，不写入骨盆位姿、球的轨迹或外力。被动篮网由 [basket.py](basket.py) 加入。
6. 坐标采用右手系，X 指向篮筐、Y 朝机器人左侧、Z 向上。长度为 m，时间为 s，质量为 kg，关节角为 rad，力矩为 N·m。模型先列本体和手指关节，篮网和篮球的状态不属于 action。

## 复现

从 String World 仓库根目录运行。用外部的 `SW_OUT` 保存生成文件。需要 Python 3.11、NumPy 2.4.6、SciPy 1.17.1、MuJoCo 3.7.0、PyYAML、Node.js 22 及相同版本的 `@mujoco/mujoco`。`MJ_WASM` 指向含 `mujoco.js` 与 `mujoco.wasm` 的目录。`O01_MODEL` 指向 O01-B.xml，SHA-256 为 `c53dc65e16f6013a1f25ec2039a496724e8e1da1fc542185c7cf7a1d2cbeaf5f`。源文件与项目自带模型的对应关系见 [model_inputs.json](model_inputs.json)。

```bash
export H4D_PYTHON="$(command -v python)"
export SW_SOLVER="$PWD/String_World"
module=Objects/humanoid_shot
h=String_Agent/harness.sh
d="$SW_OUT/O01-shot/scheduled"
"$H4D_PYTHON" -B "$module/build.py" "$O01_MODEL" "$d" --delivery scheduled
bash "$h" humanoid inspect "$d/task.json"
bash "$h" humanoid run "$d/task.json" "$d/run"
bash "$h" humanoid verify "$d/run"
```

也可以使用[篮球任务统一入口](../humanoid/README.md)。先运行 `bash Objects/humanoid/basketball.sh shot`，即可在无需历史结果的情况下生成动作、仿真并用新状态评分。

复现 direct 时用新的输出目录并指定 `--delivery direct`。如需生成其它短任务，使用 [Humanoid API](../../String_Agent/h4d/humanoid/program.py) 绑定新的 rig、控制器、场景和具名位置目标。上述拟合参数只适用原模型，不能移用到其它身高、惯量或球位。

`actions.npz` 只有三个字段。`joints` 是模型关节名，`targets_rad` 是形状为 1680 × 71 的实际发送目标，`dt_s` 为 0.002。`design.npz` 另存设计姿态和离线修正前后的角度。`generation.json` 列出 47 个处理阶段的变化量和内容摘要。`task.json` 绑定源码、静态输入、控制表和场景。`run/` 保存验证回执、状态、命令以及逐积分步的关节反馈。

## 验收与限制

`humanoid verify` 校验执行时绑定的输入、输出完整性和数值复算。另设可选的历史一致性检查。只有这一步会读取以前的场景、状态和指令。`O01_REFERENCE` 对应 scheduled 的 `O01_command_timing/results/queued/shot/0` 或 direct 的 `O01_basketball/runs/rLpd0`。scheduled 可用 `O01_VIDEO` 指向同一次 168 帧、50 fps 的原有说明视频，需 ffprobe。direct 省略 `--video`。

```bash
"$H4D_PYTHON" -B "$module/check.py" "$d/run" --reference "$O01_REFERENCE" \
  --out "$d/evidence" --video "$O01_VIDEO"
```

[check.py](check.py) 要求场景、位置命令、状态二进制与同一工况的历史记录逐字节一致。用 13,440 步的实际角度与速度独立重算 954,240 个力矩，最大绝对误差须低于 10⁻⁷ N·m。可查 `evidence/check.json`、`servo.csv` 以及可选的 `O01_actions.html`。浏览器验收用 `node Objects/humanoid_shot/browser.cjs "$d/evidence/O01_actions.html" "$d/browser"`，需 Playwright 和 Chromium。可通过 `CHROME` 和 `PLAYWRIGHT_MODULE` 指定安装位置。

这是在单一初态下的仿真复现。投篮结果由接触积分产生。复现旧结果无法说明在其它初态也会命中，也没有实机测试。`generate.py` 保留了面向旧 O01_command_timing/src 的输入适配器，便于独立核对。日常生成从 `build.py` 进入即可。

## 来源

任务特有计算与 [shot.json](shot.json) 取自 O01_command_timing 和 O01_basketball 的 rLpd0 试验。重用双臂手掌、脚部运动学以及 harness 的标准规划与验证模块。关节速度上限来自项目的 G1 URDF 和 W02 元数据。踝传动几何依照项目既有实现，保留了 [NOTICE](references/ankle/NOTICE)、[Apache 2.0 许可](references/ankle/LICENSE) 和 [Unitree 许可](references/ankle/LICENSE-UNITREE)。
