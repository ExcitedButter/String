# 机械臂交互仿真与数字孪生

任务 ID 为 `robot_arm_lab`。面向自研串联机械臂，另提供 Franka Emika Panda 七轴及 UFACTORY Lite 6 六轴作为对照。浏览器用官方 MuJoCo 3.7.0 WebAssembly 单线程版逐步求解刚体动力学，原生 Python 版用于批量校核。构建生成一个可离线打开的 HTML，内嵌引擎、三维显示代码、模型网格和许可。首轮获取参考源文件需要联网。

## 交互入口

用桌面 Chromium 打开输出的 `robot_arm_lab.html`。选择模型、播放、单步，或拖动关节滑块设定位置目标。右侧显示实际角度，视图中显示工具中心点 TCP 的世界坐标。时间线默认包含一段由该机器人实际步进得到的运动。

- 回到任意历史帧并修改指令，系统保存原轨迹并建立分支。播放到已有轨迹末尾后继续求解。每条轨迹最多 9000 帧，2 ms 物理步长的模型每 17 步存一帧，记录间隔 34 ms。
- 自研臂可调整上臂长度、前臂长度、末端负载并生成新模型，也可导出对应的 MJCF。连杆质量与惯量随几何和设定密度重新计算。真实臂若为薄壁件、带电机或减速器，可将 CAD 质量属性和辨识参数写入自己的模型。
- 「导出轨迹」保存当前分支的积分状态、模型指纹、参数和引擎版本，可重新导入接管。「导出视频」按当前分支每一帧的仿真时间戳编码 WebM，可逐帧与轨迹对照。「对照实拍视频」在本机打开原始视频，经时间偏移与仿真同步；当前没有从视频自动恢复各个关节、惯量和摩擦的模块。

## 在四个目录中的位置

| 层 | 已有或新增的职责 |
| --- | --- |
| `String_World/Robotics/` | 新增通用机器人接口，负责加载模型、驱动映射、固定步长、完整状态恢复、URDF 导入及外部 TCP 核验。 |
| `Objects/robot_arm_lab/` | 模型清单、参数化六轴样机、交互任务、上游参考资产清单与回归试验。台面的 P10、三爪和试管仍由既有移液任务定义。 |
| `Rendering/robot_viewer/` | 由同一求解状态读取 `geom_xpos/xmat` 绘制连杆，显示 TCP，不重新积分。原有 Blender 和离线回放可继续消费经适配的轨迹。 |
| `String_Agent/` | 后续批量运行控制器、负载、摩擦、抓取工况，归档参数与失败样本。当前平台可独立运行。 |

MuJoCo 原生模型是 MJCF。URDF 描述连杆关节树；导入后补上执行器、工具坐标系、接触面及传感器。模型编译为 `mjModel`，每次实验在自己的 `mjData` 上施加 `ctrl` 并执行 `mj_step`。状态和渲染分开，暂停、回放与分支可共享时间轴。从视频上点击回到某一时刻时，这个平台恢复的是该时刻对应的积分状态，再用新控制输入往后求解。[MuJoCo 建模](https://mujoco.readthedocs.io/en/stable/modeling.html) · [步进与状态](https://mujoco.readthedocs.io/en/stable/programming/simulation.html)

## 构建与运行

从仓库根目录运行，输出使用仓库外已有的 `SW_OUT` 或示例相对路径。打包只需 Python 标准库。参考资产锁定 Menagerie 提交与各文件 Git blob，浏览器依赖按 npm SHA-512 核验。模型中配置独立的地面，关闭编译器的多线程网格预处理以供浏览器运行。Franka 使用无手爪版本；Lite 6 使用原参考模型的上游惯量估计。[Panda 模型卡](https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/526cc497b73413ecd990200b926be9357c6e6b26/franka_emika_panda/README.md) · [Lite 6 模型卡](https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/526cc497b73413ecd990200b926be9357c6e6b26/ufactory_lite6/README.md)

```bash
OUT="${SW_OUT:-../sw_out}/robot_arm_lab"
python -B Objects/robot_arm_lab/build.py --assets "$OUT/assets" --output "$OUT/robot_arm_lab.html"
```

## 自研机械臂的数字孪生

1. **建立机械模型。** 每个刚性连杆一个 CAD 刚体，导出外观网格、简化碰撞几何、质量、质心、惯量张量和张量参考系。写出关节父子关系、轴、单位、零位、正方向、限位和法兰/TCP。刚体坐标与 CAD 装配坐标要能追溯。
2. **建立驱动模型。** 补电机和减速比、输出端力矩上限、速度限制、阻尼、转子折算惯量与控制周期。首版使用位置伺服与力矩饱和；实物的控制器滤波、通信延时、摩擦、回差和弹性应按辨识结果建模，并记录哪些来自测量、厂家或暂定值。
3. **校准几何与时间。** 同时记录关节编码器、指令、带时间戳的电流/关节力矩、独立测得的 TCP 位姿以及已标定的相机。先用若干已知姿态对齐世界/基座/工具坐标和关节零位。相机时钟与编码器对时。单目视频可用于对照轮廓，质量、摩擦及绝对尺度还需要其他观测。[Franka 实机状态字段](https://frankarobotics.github.io/libfranka/latest/structfranka_1_1RobotState.html)
4. **校准动力学、保留盲测。** 空载和已知负载做静态重力矩对比，再用多速度、双方向运动辨识摩擦和伺服滞后。留出另一组姿态、轨迹与负载，比较 TCP 位置/姿态、关节跟踪、峰值力矩、相位滞后；接触任务另对照测力计及滑移。可接受误差应由真实工艺公差确定。
5. **接入工作站。** 在已验证的法兰加入夹爪、P10、工具负载和工装，先做离线碰撞、限位和扫掠，再在可控台架上做缓慢动作并记录同一组量。将已验证的参数、CAD 修订、序列号、原始日志和留出集指标关联后，才能作为该台实物的定量孪生版本使用。

现有 UTRA 6-550 的厂家 URDF 含 `1e-05` kg、零惯量张量与零关节力矩上限的字段。沿用其轴系和几何有助于布局；载荷和驱动力矩验证需要补齐这些参数。自研样机中的材料密度、位置增益、负载和力矩上限也是设计假设。

### 从 URDF 导入

准备展开好的固定基座 URDF、OBJ/STL/MSH 网格及每个转动关节的驱动配置。每个关节都需有有限角行程、home 和 PD 增益。下面示例只展示一个关节，其余轴按相同格式添加。工具四元数顺序 w、x、y、z，位移以米计。导入器保留源 URDF 的速度限值作为元数据，建立带力矩饱和的位置伺服。

```json
{
  "label": "实验室机械臂 A",
  "flange": "tool_flange",
  "tcp_xyz_m": [0, 0, 0.082],
  "tcp_wxyz": [1, 0, 0, 0],
  "drives": {
    "joint1": {"home_rad": 0, "kp_Nm_per_rad": 120, "kd_Nms_per_rad": 9, "effort_Nm": 35}
  }
}
```

用单独的 Python 环境安装 `mujoco==3.7.0` 及 NumPy。导入到一个新的输出目录后，同一浏览器工程即可加载该模型。也可给 `--robot` 提供自己的 MJCF 资源目录，`robot.json` 包含 label、kind、tcp、空 parameters、相对 XML 路径及完整 assets 文件清单。模型需要为直接驱动、单位传动比的单轴位置伺服提供对应的工具 site。

```bash
python -B String_World/Robotics/import_urdf.py arm.urdf drives.json "$OUT/my_arm" --package my_arm_description=/path/to/package
python -B Objects/robot_arm_lab/build.py --assets "$OUT/assets" --robot "$OUT/my_arm" --output "$OUT/my_arm_lab.html"
python -B String_World/Robotics/check_tcp.py "$OUT/my_arm/scene.xml" held_out.csv --site lab_tool_point
```

CSV 含 `time_s`、每个关节的 `<joint_name>_rad` 和 `tcp_x_m,tcp_y_m,tcp_z_m`。TCP 坐标须通过独立测量获得且已变换到模型的世界坐标。该工具报告位置误差的 RMS、P95、最大值和各轴偏差；姿态、力矩与时延指标仍须用对应测量单独核验。

## 验证及平台后续

```bash
python -B Objects/robot_arm_lab/verify.py --assets "$OUT/assets" --output "$OUT/verification.json"
# 可选浏览器回归，Node 环境中安装 playwright 及其 Chromium。
node Objects/robot_arm_lab/verify_browser.cjs "$OUT/robot_arm_lab.html" "$OUT/browser_traces"
python -B Objects/robot_arm_lab/verify.py --assets "$OUT/assets" --browser-traces "$OUT/browser_traces" --output "$OUT/verification.json"
```

数值回归检查三台模型的状态续算、变更控制后轨迹分离，以及浏览器与原生逐帧关节结果；用解析重力矩核对自研臂负载变化，并用已知 1 mm 偏差核对 TCP 测量工具。另有真实 URDF 编译与物理无效惯量拒绝检查。首版没有连接或下发任何真机指令。

| 下一阶段 | 所需输入 | 可验收的结果 |
| --- | --- | --- |
| 自研臂实物版本 | 机械修订、连杆质量属性、电机/减速器、实测 TCP | 所有驱动与尺寸可追溯，留出姿态误差满足工艺要求 |
| 标定与闭环 | 同时钟编码器、驱动状态、独立测量与多负载试验 | 时延、静态与动态误差有报告，新负载可复测 |
| 工装接触 | 夹爪工具模型、指端材料、试管尺寸及实测力曲线 | 对抓取、插管和开盖的成功与失效边界给出实测误差 |
| 批量平台 | 固定任务、输入版本、扰动集、验收准则 | Harness 可重放失败工况；Rendering 的状态、视频和传感器按同一时钟对齐 |

更需要变形细节的打印弹片可以独立用现有 FEM 做力–位移辨识，再回填等效弹簧/接触参数。全系统双向耦合、实机在线数据接入与硬件在环需要单独实现并验证。
