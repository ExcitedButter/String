# 通用软体 4D 与物理交互 harness

在仓库根目录运行 `bash String_Agent/harness.sh --help` 查看命令。
在此目录运行 `python -B -m h4d --help` 或安装后运行 `h4d --help` 使用同一套参数。
使用 `--out` 保存 JSON 时，将参数写在子命令前。

面向同一 RGB／左右 IR 多相机采集与机器人平台、可替换物体的研究框架：单一 Main、可扩展 skills、可启用的效率与物理审计角色、任务/证据账本、阶段门槛、有限实验 runner，以及 MuJoCo 与力学查询接口。保留通用经验、多相机联合优化、适度物理拟合与双手 MANO → 双臂 YAM box＋Sharpa 的共享设定；通用流程与用户指定的物体资产分开：`../tasks/` 保存已授权整理的七项重放/经验记录，不自动作为新任务证据。

Claude Code 用户见 [claude_version](claude_version/README.md)。

## 让 Agent 迭代编写求解器

在仓库根目录用已安装 NumPy 的 Python 3.10 或更新版本运行下列命令。默认模式只需要 CPU。

```sh
export SW_OUT="$HOME/string-runs"
bash String_Agent/harness.sh evolve-solver "$SW_OUT/a4"
bash String_Agent/harness.sh evolve-solver "$SW_OUT/a4" --verify
```

打开 `$SW_OUT/a4/report.html`，逐轮查看弦的运动、代码改动和实测误差。
通过阈值后，目录里会出现可单独导入的 `solver.py`。
本地模式按误差和振幅选择下一次改动，能复现影片的五轮对比。
加 `--require-control` 可要求第二个拨弦位置也达标。
用 `--step` 让编程 Agent 根据 `NEXT.md` 接手，或用 `--writer` 接入自己的生成器。
要复现[新版影片中的四组弦链](https://excitedbutter.github.io/STRING_web/?chapter=self-evolution)，单独开一个目录。

```sh
bash String_Agent/harness.sh evolve-solver "$SW_OUT/chains" --film
bash String_Agent/harness.sh evolve-solver "$SW_OUT/chains" --verify
```

在 `$SW_OUT/chains/report.html` 中切换三轮代码，观察自由端漂移、固定端后的步长超限和细分后的稳定解。
通过后可以在页面上听四个阻尼模态的声音，也可以单独打开 `response.wav`。
这些小算例用于检查数值更新。详细接口和适用范围见[求解器迭代指南](docs/SOLVER_EVOLUTION.md)。

## 人形机器人短任务

新建独立的 G1 + W02 草稿，在仓库外设置 `SW_OUT` 后运行下面的命令。需要另一种人形机器人时用 `--rig` 指定关节表。更完整的模型和执行要求见[创建草稿](docs/HUMANOID.md#新建人形短任务)。

```bash
bash harness.sh new "$SW_OUT/g1-example" --object-id g1-example --profile humanoid_short
bash harness.sh humanoid --help
```

用 `bash harness.sh humanoid --help` 进入浮动基座控制和证据复核。支持按名绑定关节、分组、脚底载荷和原生物理复算。可选的物体位姿和全身反馈接口能逐窗生成关节目标，并从过去的观测复算每次决策。用 [O01.drive-control](../tasks/basketball/drills/README.md#o01drive-control-全身反馈) 查看行进运球、跳投和腰腿恢复。首个配置为 Unitree G1 EDU 和双 Sharpa W02，原有双臂默认配置保持不变。见[人形模块](docs/HUMANOID.md)。 [动作编译和逐步力矩核对](docs/HUMANOID.md#自己生成一段短动作) 可从关节关键帧生成新任务，也可解释指定时刻的指令。

## 新建双臂任务

使用已有 Python/Conda 环境；核心需要 Python ≥3.10 和 NumPy，原生适配器以 MuJoCo 3.3.7 验证。无需安装到全局。选择解释器后：

```bash
export H4D_PYTHON=/path/to/existing/environment/bin/python
bash harness.sh new /path/outside/harness/my_object_task --object-id my_object
cd /path/outside/harness/my_object_task
```

在新目录启动 agent，告诉它：

> 从 TASK.md 开始，根据我提供的原始素材和目标补齐任务配置。使用默认双手 MANO、YAM box＋Sharpa setup，先转录任务意图，完成多视角联合几何4D和物理初值，直接优化机器人的动作与物理候选，选定版本后完整验证；不强制独立fit视频或MANO物理阶段。不要读取其他物体或旧运行的结果；通用技能、公开资产和独立有效标定可复用。

启动后按 [PIPELINE](docs/PIPELINE.md) 确定当前阶段并按需读取；它集中列出阶段依赖、方法与验收文档，不必一次加载所有 skills。

Headless Codex 可用 `bash /path/to/String_Agent/scripts/start_codex.sh "$PWD" --prompt '当前目标' -- --skip-git-repo-check --json --ephemeral` 启动单一主线程：直接传递用户目标和 CLI 参数，不读取或注入历史 State、摘要与计划。Main 自主安排研究、实验和恢复；`context`、Cases 与历史报告保留为 [可选查询](docs/STATE_CONTRACT.md#按需证据)。科学验收、模型冻结和正式采用仍使用原接口；日常研究不要求逐条登记管理账本。已有任务的自定义 watcher/恢复脚本需单独迁移，本入口不接管它们。

填写 task.json 的目标、数据集与时间窗，inputs.json 的允许输入，runtime.json 的环境/资产记录。准备好后 `bash harness.sh init research task.json`。缺信息的模板不会伪装成已开始或已验收。runtime.json 不自动安装包、挂载资产或申请 GPU；新任务目录仍需实际资源和数据。

默认 profile 是 `human_object_transfer`。显式 `--profile` 可选 `reconstruction`、`physical_identification`、`robot_manipulation`。它们用于确实不同的任务范围；换物体本身不需要更换默认流程。

## 能力边界

- [流程与技能](docs/PIPELINE.md)：意图转录、校准、手物几何4D、参数初值、机器人动作与参数探索、固定版本完整验证；独立fit和MANO物理验证按需保留。
- [RGB／IR 采集约定](docs/CAPTURE.md)：同一平台，核验当前外参，必要时重标，复用验证有效的内参与设备内变换。
- [MANO 执行与验收](docs/MANO_OPTIMIZATION.md)：可选的人手物理验证，有限驱动与真实接触；新任务默认直接机器人。
- [唯一物理模型](docs/FIT_GATE.md)、[阶段证据接口](docs/TRANSFER_GATE.md)：参数、参考网格、连接关系、碰撞表示和数值设置一并冻结。
- [模拟器接口](docs/SIMULATOR.md)：接触分布和力的空间矩、截面、材料应变、参考本构、能量与隔离动态响应。`bash harness.sh capabilities` 列出真实实现和限制。
- [离线软体后端](docs/OFFLINE_BACKEND.md)：按给定手部运动调用独立 AL 求解器，返回软体轨迹并在 MuJoCo 中视觉回放；不含机器人力反馈。
- [泛化案例](registry/cases.json)：诊断 context 按显式症状检索，保留适用条件和反例，并将 queries 解析到已有接口；未实现需求标 unavailable，关键词命中不证明原因。原 `cases <terms...>` 手动入口仍可用。
- [机器人 setup](docs/YAM_BOX_SETUP.md)：共享硬件设定与来源；世界坐标注册和具体碰撞/转接仍按当前任务核查。

框架可用于绳、布、带状物和其他软体；它不自动提供所有物体的求解器、本构模型或视觉网络适配器。未知机制需按 agent-tool-interface-adaptation 接入并验证。严格盲测需额外的容器/挂载隔离，单独任务目录和输入清单不限制宿主文件访问。

## 验证

```bash
PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}" "$H4D_PYTHON" -B scripts/validate.py --out /path/outside/harness/validation
```

测试生成的结果全部保存在指定外部目录。原生测试是合成算例；不会运行真实对象重建，也不产生成功率或 token 节省结论。

## 物体资产与经验生成

[七项物体资产](../tasks/README.md)将每个物体的重放入口、Event 和 Schema 放在一起；大体积重放数据按资产包分发。使用集成的 `event-input` / `event-log` 和 `schema-input` / `schema-save` 工作流生成新记录，见 [Event 与 Schema](docs/EVENTS.md)。主 Agent 在尝试结束后选择有用事件，物体探索结束后归纳候选经验；不自动采用或声称跨物体验证。
