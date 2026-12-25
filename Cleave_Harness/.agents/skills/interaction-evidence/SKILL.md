---
name: interaction-evidence
description: 按手指、材料区域与时间窗口查询接触分布、局部截面、内部力学状态及扰动响应，用于解释软体夹持、交接、穿越、滑移和释放失败。
---

# 交互证据与模拟器查询

从问题选择区域和事件，不先倾倒所有张量。绑定 candidate/model、真实时间、坐标系、材料身份和作用力方向。优先追踪同一材料区域；最近空间点在不同帧可能是不同材料。

直接选择已有查询；需要查目录时用 `bash harness.sh capabilities`，已读的相关摘要可复用，不要求先运行 Context 检索。接口存在不证明当前模型和输入支持该量。按问题只读 [SIMULATOR](../../../docs/SIMULATOR.md) 对应字段、单位和限制。`bash harness.sh query <name> request.json` 返回小型数值结果及来源；大数组留在文件。原生 capture 和隔离 response 是 Python API。

- 截面/指腹位置：`mesh_section`、`pad_coordinates`，读“当前能力与所需模型”。不按窄带点集造连接，也不称为 CCD。
- 载荷分布/空间矩/压力：`contact_distribution`，读“力的空间矩和压力”。高对向力不证明材料保留，空间矩不能唯一恢复压力场；压力须有模型支持的不重叠当前面元面积，缺面积返回 unavailable。
- 材料形变/参考本构：`deformation_state`、`tetrahedron_states`、`neo_hookean`，读“本构与内部量”。应变不自动决定应力，原生内部量需 solver hook，指定参考本构不替代当前求解器。
- 隔离扰动：`isolated_body_response`（Python API），读“接触耦合响应”。需完整初态、控制和接触，报告步长尺度检查及接触签名改变；不是静态柔顺性。
- 能量：`energy_balance`，读“当前能力与所需模型”。先确定系统边界，跨界摩擦做功不重复算内部耗散；缺项残差不都归为数值误差。

AL运行先读取runner返回的diagnostic_summary及 [离线后端](../../../docs/OFFLINE_BACKEND.md#按需接触载荷与诊断) 的采样packet引用，按问题调用现有contact_distribution；原生lambda、mu与迭代统计不能直接解释为接触力、摩擦系数或任务成功。缺量时保留Solver Hook扩展工作流。

把模型预测与实物观测分开。查询支持的是当前候选下的机制证据；真实物理拟合仍靠独立观测。优先返回“哪个区域/时刻发生什么变化、有哪些替代解释、下一项什么实验能区分”。
