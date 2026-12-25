---
name: hand-model-selection
description: 为多视角手物4D选择可用的MANO估计或优化方法；已有方案不足或确需选型时，按需比较候选。
---

# 手部方案筛选与联合优化

MANO 是表示，WiLoR/HaMeR 提供估计初值，Dyn-HaMR 还含时序优化。选择满足当前用途的方法；需要选型时比较实际的“检测器＋初值模型＋优化配置”，候选数量由问题与资源决定。

坐标适配与联合变量按需查 [protocol](references/protocol.md) 对应部分；比较章节仅用于实际选型比较。候选能力及官方入口见 [models](references/models.md) 和 [source 锁定记录](references/sources.json)；实际运行锁定代码、权重、MANO 资产和适配器身份。

复用允许的环境与依赖，按需下载；不修改共享环境、批量安装无关 SLAM/训练数据或读取旧任务轨迹/标定。Dyn-HaMR 的相机估计不覆盖已有有效标定；若用 HMP，核对原生时序长度。

按 [JOINT_4D](../../../docs/JOINT_4D.md) 与物体共同优化完整窗口，保存实际方法、资产身份、轨迹和质量证据，按原接口纳入 target_4d。hand_model_selection_review 审核所用方法及适用范围，单一方案也需如实审核；未做过的比较不宣称完成。

局部模型诊断资格与完整交互参考用途按协议分别判断，不因非关键指尖残差无限循环筛选。此 skill 不自带已安装权重或统一适配器，也不授权修改已冻结物体。
