# 阶段证据与绑定

配置位于 research/state.json 的 task.pipeline，初始化自 task.json，后续通过带用户原话的 steer 更新。joint_robot 探索入口和参数候选定义见 [FIT_GATE](FIT_GATE.md#机器人联合探索)。观测验收不要求未来的物理参数；新参数搜索、拟合候选采用（含 working）、冻结都要求已通过的联合 4D。

## 回执

所有回执位于 research/prerequisites，公共字段为 kind、status=PASS、task_revision、pipeline_digest、assessment、checks、evidence。pipeline_digest 使用 h4d.io.digest(task.pipeline)；文件记录使用 h4d.io.file_record。checks 的集合由 h4d.transfer_gate.CHECKS 定义，非人手 profile 不要求 HUMAN_4D_CHECKS。布尔值必须有实际证据支持。

| kind | 附加绑定与内容 |
| --- | --- |
| calibration | datasets 覆盖目标及拟合采集；内外参、尺度、时间、RGB/IR 对齐与适用性 |
| target_4d | calibration_sha256；目标 dataset/window_s（profile 有目标时）；人手任务有 hand_model=MANO 和 hand_count；同一份证据包含手、物体、接触关系以及经过审核的 fit_observations |
| mano_replay | 名称保留兼容，语义是 MANO 物理交互优化的整段验收；绑定 target_4d_sha256、physics_version、discretization_digest、mano_plan、mano_result 和物理执行声明 |
| robot_setup | setup_kind 与任务一致，robot_setup_digest 绑定实际装配及注册 |

不再使用独立 hand_object_relations 或 fit_observations 回执。旧文件可作为历史保留，但不会放行任何阶段。target_4d 内每个 fit_observations 项包含 dataset、window_s、status=PASS、assessment、calibration_sha256、checks（见 FIT_OBSERVATION_CHECKS）和 evidence；覆盖配置中的全部拟合数据集。图像、几何和接触关系共用一套版本。

target_4d 的 evidence 必须覆盖 [OBJECT_GEOMETRY 的交付清单](OBJECT_GEOMETRY.md#联合-4d-与必须交付的回放)，并按该文档交接给物理候选。验收者需实际检查内容和资产身份；现有 CLI 验证布尔回执和文件哈希，并不自动解析网格或证明视频覆盖，不能把 CLI 放行解释成这些内容已经被自动验证。

target_4d 的交互参考与 fit_observations 的辨识输入按 [JOINT_4D 质量要求](JOINT_4D.md#质量要求) 分别评估；用途质量的区别不取消任何阶段依赖或证据检查。

## 三个 fit 入口

有目标区间的 `target_4d` 还必须含结构化 `temporal_review` 文件记录，接口与审查方法见 [TEMPORAL_QUALITY](TEMPORAL_QUALITY.md)。启动、采用和冻结都会检查其范围、结论、采样信息与最终轨迹/视频/指标/视觉审查证据的身份。缺失报告或存在待修复抖动不能用原来的 `temporal_continuity=true` 绕过。此检查不自动判读视频。

- run 的 physics_fit/physics_validation：必须有校准＋联合 4D 回执。spec 的 source_datasets 是允许拟合数据的非空子集；validation_scope 必须为 object_fit。拟合前还需注册可用阈值。
- adopt 的 physics_fit：任何采用级别都验证当前 revision 和同一组回执；working 不绕过阶段要求。
- freeze-physics：再次验证回执及其原始证据，要求候选与拟合验收文件的 prerequisites 均绑定相同哈希；冻结记录保存 observation_prerequisites，并把相关观测文件列入受保护的 files。

run/candidate 的 prerequisites 为 `{calibration: 回执文件SHA256, target_4d: 回执文件SHA256}`；机器人阶段增加robot_setup，仅 require_mano_physics=true 的人手profile再增加mano_replay；关闭MANO物理前置仍检查完整人手4D。完整集合由 required_receipts(pipeline, phase) 给出。拟合验收文件也增加同名 prerequisites；物理阈值和网格的其他字段见 [FIT_GATE](FIT_GATE.md)。

换观测版本不能继续称为同一次已冻结拟合。需显式重新审核/重开，用新观测验证同一组数值是否仍适用，再发布绑定正确证据的版本；这不要求无理由重新搜索全部参数。已有不含观测绑定的冻结记录不会自动通过。

## MANO 及机器人入口

MANO 启动要求唯一冻结模型、联合 4D、带哈希的 mano_plan 以及 [MANO_OPTIMIZATION](MANO_OPTIMIZATION.md) 中的有限驱动物理声明。允许局部试验，MANO正式采用及配置要求MANO前置的机器人入口仍要求mano_result完整PASS。默认直接机器人路径不要求该回执，也不宣称省略阶段已经通过。只有回执中的布尔 PASS 不够：会检查计划、基线/修正日志、实际控制与轨迹、前后执行声明、原始目标覆盖和误差。

所有依赖在启动、运行期间及最终采用时核对。worker 的控制/模型声明依赖诚实适配器回读；这些检查不从任意代码自动证明物理真实性，禁止假标签或直接执行绕过。
