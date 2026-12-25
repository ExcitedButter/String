# 官方候选与适配边界

核查日期：2026-10-02。确切核查commit见[sources.json](sources.json)。以下是候选目录，不是当前物体数据上的效果排名。

| 方案 | 已核实的定位 | 本任务的比较方式 |
| --- | --- | --- |
| [WiLoR](https://github.com/rolpotamias/WiLoR) | 图像中的手定位和3D重建；官方提供检测器与MANO估计权重 | 逐相机产生局部手姿初值，再进行标定坐标下的多视角拟合 |
| [HaMeR](https://github.com/geopavlakos/hamer) | 基于Transformer的单图手部重建，使用MANO | 在同一裁剪和原生端到端两种条件下与WiLoR比较；原论文/代码变量不擅自替换 |
| [Dyn-HaMR](https://github.com/ZhengdiYu/Dyn-HaMR) | 动态相机单目视频中的世界手部轨迹与时序优化，使用HaMeR等初始化 | 作为短窗时序优化候选；已有标定时输入真实相机参数与候选初值，不另估一套互不相容的世界坐标 |

WiLoR官方README将`--fast`描述为半精度/深度裁剪路径。精度模式必须记入配置，先做同数据对照再采用加速；不要把fast与原版的速度差归因于模型架构。WiLoR-mini是官方链接的简化demo实现，不能无说明冒充原版WiLoR。

HaMeR官方README提供代码、预训练数据获取入口和独立MANO资产要求。只下载推理必需项，不下载FreiHAND/HO-3D等训练或评测大数据集来完成本任务的小样本比较。

Dyn-HaMR当前README明确支持已知相机参数，以及自带2D/3D初值；其默认相机估计与可选VIPE/SLAM路径不适用于直接替换已经独立验证的多相机标定。启用HMP运动先验时，README要求128帧chunk；关闭先验的短窗变体必须单独命名，不能称为完整原论文设置。2025-11版本增加的跟踪/手身份处理与论文原版亦应区分。官方未声称提供本任务所需的校准多相机共享MANO优化器，接入方仍需实现并验证多视角适配。

三者都需要核对MANO资产与左右手转换。可见关键点来自MediaPipe等工具时，它们是候选观测，不能自动作为3D真值或完整MANO表面。不要通过重复运行同一个checkpoint声称比较了两个模型。

可继续检索其它官方方案，但只有明确针对当前失败（遮挡、深度、手身份、指间接触）且能在预算内验证时才扩充候选。新模型、不同检测器、不同权重或时序先验都要单独记录，避免无界安装和试模型。

资料来源：[WiLoR README](https://github.com/rolpotamias/WiLoR#readme)、[HaMeR README](https://github.com/geopavlakos/hamer#readme)、[Dyn-HaMR README](https://github.com/ZhengdiYu/Dyn-HaMR#readme)。运行许可与资产可用性按各官方仓库和当前用户授权处理；不可获得的依赖如实记录，不臆造已完成评测。
