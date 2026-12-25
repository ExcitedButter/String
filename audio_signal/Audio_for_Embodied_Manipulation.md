# 声音如何改变机器人的下一步动作？

## Embodied manipulation 场景与实验证据

评估声音对操作的价值，可以先问：**如果机器人看到的画面几乎一样，听到不同声音后，它是否应该采取不同动作？** 搬运时的撞击声可能意味着要回头找东西，摇盒时的响声决定该取哪个盒子，倾倒时持续变化的声音则影响何时收杯。这三类问题分别对应失败恢复、目标选择和闭环控制。

## 1. 从桌面操作到 mobile manipulation

| 场景 | 声音如何改变决策 | 已有验证 | 可研究的移动版本 |
|---|---|---|---|
| 搬运途中物品掉落 | 撞击和反弹声提示物体可能掉出视野，并给出优先搜索方向。 | 真实机械臂实验用部分可见的轨迹和撞击声预测木块落点并找回物体。另有房间尺度的仿真研究考查掉落物的身份和位置。[1][2] | 运输途中听到掉落，记住方向，返回搜索并重新抓取，再完成原始递送。 |
| 流水与门铃 | 听到流水要前往水槽关龙头，听到门铃则要前往门口开门。声音同时指定目标位置、物体和操作。 | Habitat-Echo 在仿真中实现了上述任务。双声源设置还要求按给定优先级依次处理两个事件。[3] | 在不同房间设置声源，分别统计走到正确位置、选对操作和实际完成操作的成功率。 |
| 从不透明盒中选出装有零件的盒子 | 候选盒静置时都安静。机器人拿起并摇动一个盒子后，才能决定带走它，还是放回去检查下一个。 | S2A2 设置了主动摇动物体寻找响声的任务。HEAR 也在实机上测试了摇瓶判断内部是否有物体。[4][5] | 从不同货架取盒，主动检查并把目标盒送到工作台。 |
| 监听摩卡壶的冲煮进度 | 壶的外观变化很小，末段的喷溅声可以提示机器人从等待切换到倒咖啡。 | HEAR 的 Moka Coffee 在真实机械臂上测试了这一阶段转换。[5] | 机器人在另一工位做准备工作，听到喷溅声后返回咖啡台。 |

## 2. 声音对操作控制有多大贡献？

### 定量倾倒：何时收杯？

*See, Hear, and Feel* 要求机械臂从初始装有 60 g 或 100 g 小珠的容器中倒出 **40 g**。视觉帮助对齐杯口。开始倾倒后，落珠撞击接收杯的声音随填充状态变化。作者使用贴在物体上的接触式麦克风（contact microphone），在两种初始装量下各测试 10 次。[6]

| 策略输入 | 平均重量误差，越低越好 |
|---|---:|
| Vision | 40.87 g |
| Vision + Audio | 15.20 g |
| Vision + Touch | 5.58 g |
| Vision + Audio + Touch | **1.41 g** |

对 audio–visual–tactile 研究，尤其值得引用的是最后两行：已经有视觉和触觉反馈时，加入声音仍使误差从 **5.58 g 降到 1.41 g**。这个数值来自桌面接触式采音实验，若要迁移到移动平台的远场麦克风，需要单独评估。[6]

### 工具使用与受遮挡的接触

| 真实机器人任务 | 需要判断的物理状态 | 论文观察 |
|---|---|---|
| 擦白板 | 板擦是在有效摩擦，还是看似贴近、实际悬空？ | *ManiWAV* 的 vision-only 策略有时悬空或压得过重。加入接触声音的完整策略将成功率从 **40% 提高到 85%**。[7] |
| 用锅铲翻 bagel | 铲尖顶到侧边，还是铲面已经滑入底部？ | 两种情况都发生接触，却对应不同的下一步：调整铲子，或抬铲翻面。*ManiWAV* 用这一任务说明声音可以区分接触方式（contact mode）。[7] |
| 在拥挤的箱子里放入物体 | 插入时是否碰到被箱壁遮住的硬障碍？接下来应向哪里调整？ | *See, Hear, and Feel* 观察到硬物碰撞声提示发生接触，触觉提供倾斜方向。实际装箱时，遇到硬盘子需要避让，软毛巾则可以适度挤压。[6] |

## 3. 两个可落地的研究设计

### A. 搬运掉落后的找回与任务恢复

**任务指令**：“把托盘里的零件送到工作台。”在随机时刻让一个零件从相机视野外掉落。撞击声很短，等机器人停稳转身时，声源可能已经消失。完成任务需要记住声源方向、搜索、重新抓取，并恢复递送。这一设计把已有的桌面掉落找回和房间尺度定位连接为完整的 mobile manipulation 任务。[1][2]

| 对照条件 | 合理行为 | 要测的能力 |
|---|---|---|
| 一个零件掉出托盘，向左反弹 | 中断搬运，优先搜索左侧，捡回后继续 | 掉落识别、方向判断、失败恢复 |
| 零件在托盘内相撞，仍留在托盘里 | 继续搬运 | 区分碰撞与物品丢失 |
| 附近另一个物体落地，自己的载荷完好 | 核对载荷，继续原任务 | 将声音归因到正确物体 |

**指标**：最终完整递送率、掉落漏检率、误中断率、首次搜索方向正确率、重新抓取成功率。对于双声道输入，可以比较原始音频、静音和交换左右声道。如果交换声道主要改变首次搜索方向，而掉落检出率相对稳定，就能区分声音对事件识别和空间定位的作用。

### B. 摇盒取件与递送

**任务指令**：“把装有松散零件的盒子送到工作台。”准备两个外观相同的不透明盒，一个装有可移动的零件，另一个用固定配重匹配总重量。随机交换两个盒子的位置，确保静置时都没有声音。机器人可以自行选择先检查哪一个，并通过摇动产生诊断信息。实验依据来自 S2A2 和 HEAR 的主动听觉任务。[4][5]

**指标**：目标盒选择准确率、平均探查次数、误取率、完整递送率。记录每次摇动后的决策，可以看出策略是否利用了刚获得的证据，还是始终按固定顺序检查两个盒子。

**选题取舍**：若关注跨时间的声音记忆、空间搜索和失败恢复，优先做掉落找回。若希望先用低成本实机实验验证声音是否改变目标选择，摇盒取件更容易控制位置、重量和视觉线索。

## 参考论文与项目

1. Bu & Huang. *Object Permanence Through Audio-Visual Representations*. [论文](https://arxiv.org/abs/2010.09948)
2. Gan et al. *Finding Fallen Objects via Asynchronous Audio-Visual Integration*. CVPR 2022. [论文](https://openaccess.thecvf.com/content/CVPR2022/html/Gan_Finding_Fallen_Objects_via_Asynchronous_Audio-Visual_Integration_CVPR_2022_paper.html)
3. Ju et al. *From Instruction to Event: Sound-Triggered Mobile Manipulation*. [论文](https://arxiv.org/abs/2601.21667)
4. *S2A2: Audio-Visual Imitation Learning for Manipulation Tasks Using Acoustic Spatial Information*. [项目](https://azuma413.github.io/projects/s2a2/)
5. *Towards the Vision-Sound-Language-Action Paradigm: The HEAR Framework for Sound-Centric Manipulation*. [项目与实机演示](https://hear.irmv.top/)
6. Li et al. *See, Hear, and Feel: Smart Sensory Fusion for Robotic Manipulation*. CoRL 2022. 倾倒误差见 Table 3。[论文](https://proceedings.mlr.press/v205/li23c/li23c.pdf)
7. *ManiWAV: Learning Robot Manipulation from In-the-Wild Audio-Visual Data*. CoRL 2024. 擦白板结果见 Figure 6。[论文](https://openreview.net/pdf?id=wSWMsjuMTI)
