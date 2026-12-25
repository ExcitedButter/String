# 离线软体后端

当前 `al_contact` 适配器复用独立的 C++/CUDA 求解器：给定 MANO 或机器人碰撞表面的运动，运行软体动力学，将轨迹导入 MuJoCo 视觉 skin 回放。`robot_feedback=false`；机器人运动不因软体反作用力改变，回放没有动力学或碰撞响应。它不修改 MuJoCo 核心，也不是 MuJoCo 原生物理执行。

## 接入与阶段

标定和联合几何 4D 保持原流程。物理 fit 前选定软体后端、材料律和求解离散，随后冻结同一参考几何及实际数值定义。MuJoCo 拟合的数值不能直接当作另一个材料律的参数。冻结后换后端需要显式重新验证和冻结。joint_robot探索也可按 [FIT_GATE](FIT_GATE.md#机器人联合探索) 绑定未冻结物理候选运行离线窗口；它仍不构成有限驱动机器人验收。

`physics_fit` / `physics_validation` 沿用已有联合 4D 和拟合集门槛。`offline_evaluation` 要求当前冻结物理或显式joint_robot物理候选、同一离散、已接受标定和联合4D，声明 `execution_mode=offline_prescribed_motion`、`claim_scope=prescribed_motion_softbody` 与 `actor_kind=mano|robot`；robot 另需有效 robot_setup。该 phase 没有对应的 accepted/final candidate mode，结果不能代替 MANO 有限驱动或机器人整段验收。`infrastructure` 只用于合成接口/数值测试，不包装真实任务来绕过阶段。

第一版支持一个 cloth 或 tet 软体、多个三角形碰撞表面及静态解析障碍物。接触操控要求物体无 Dirichlet 约束。`boundary_mode=ideal_gripper_fit` 仅可用于拟合/物体验证及合成基础设施测试；后续操控不得继承直接驱动物体顶点的边界。

## 构建

求解器单独获取，验证基线为 `ZiXuanVickyLu/sharpa_hand_demo` 的 `442f7ef`。使用清洁 checkout；不读取旧物体任务资产。需要 NVIDIA CUDA、支持浮点 charconv 的 GCC ≥11、CMake ≥3.24。现有环境先检查，CPU 只可准备场景、FK 和读取回放；原生软体动力学仍需要 GPU。

```bash
# 按当前机器加载可用的编译工具；例如 Great Lakes：
module load gcc/11.2.0 cuda/12.8.2 cmake/3.26.3
bash scripts/build_al_contact.sh /external/clean_solver /external/al_build
```

源码、依赖、二进制和构建 manifest 均保存在外部。脚本在 build/source 中创建独立 checkout，应用两处GCC模板兼容修正及显式、可关闭的原生telemetry补丁，不改材料、精度或求解算法；build_manifest绑定补丁和观察器源码。通过 CMake project include 增加 `h4d_al_describe`，它调用原生 parser/build_scene，导出真实编号、参考顶点、面和完整解析参数，不创建动力学 Stepper。二进制位于 build/cmake。

上述 GCC 11.2 / CUDA 12.8 组合已完成编译。CUDA 13.1 与基线依赖 cuda-api-wrappers 存在 event 命名冲突，当前构建说明不采用该组合。

构建架构须匹配执行 GPU。跨机器部署需保证 CUDA runtime、C++ runtime 兼容，并保留 build_manifest；脚本不申请 GPU或选择某台服务器。

## 输入

Worker 请求：

```json
{
  "execution_mode": "offline_prescribed_motion",
  "object_model_manifest": "/task/object.json",
  "motion_manifest": "/task/motion.json",
  "solver_binary": "/external/al_build/cmake/cs_run",
  "describe_binary": "/external/al_build/cmake/h4d_al_describe",
  "evaluation_window_s": [12.0, 18.0],
  "output_stride": 5,
  "wall_timeout_s": 600,
  "stall_timeout_s": 120,
  "max_array_bytes": 536870912
}
```

object.json 提供 `backend=al_contact`、`length_unit=m`、非空 `world_frame`、`solver_scene_path`、`reference_mesh_path`，以及每个原生 body/collider 名称的 `roles={name:{entity, rgba?}}`。参考 surface 与 solver tet/shell 的几何对应由建模/重建验收负责；接口记录两份资产，不声称仅凭文件存在即可证明对应。

motion.json 提供相同 SI 世界标架、`time_origin_s`、`sample_dt_s`、`actors` 和运动来源。每个 actor 用原生 collider 名称绑定，支持：

- `representation=rigid_transforms`：NPY `[T,4,4]`，将原生场景中已放置的参考顶点映射到世界坐标。仅允许右手刚体变换。
- `representation=world_vertices`：NPY `[T,V,3]`，按同一顶点编号给出的世界位置，适用于 MANO 表面。

uniform 采样间隔必须是 solver dt 的整数倍；首帧是 motion 的 time_origin，关键帧必须覆盖模拟前缀及末端。原生插值是世界顶点线性插值，刚体旋转存在弦近似；按速度/间隙验证或提高采样率。接口不凭空补齐缺失动作。

`h4d.offline_motion.export_mujoco_motion` 在私有 MjData 上做 FK，导出 body 相对参考姿态的变换；不步进、不改在线 data。调用者需先证明碰撞表面与 reference_qpos 下的身体标架注册正确。IK、限位、机器人自碰撞和动作语义属于动作生成/验收，不由轨迹转换自动证明。

## 运行与输出

实验 spec 的 argv 为 `[python, -B, -m, h4d.backends.al_contact, /task/request.json]`，声明上述 phase、物理版本、离散 digest、实际输入/代码/二进制 files，以及必要 outputs。仍通过：

```bash
bash harness.sh run /task/experiment.json /task/new_run
```

至少要求 result.json 的 `status=PASS`、`claim_scope=prescribed_motion_softbody`、`robot_feedback=false`，以及 replay_manifest.json 和 trajectory/vertices.npy；配置 progress_file=progress.json、min_progress_step 为实际积分步数。worker 读取增量完整 CSV 行生成数值进展，捕获非零退出、缺失/非有限数据、迭代封顶及 prescribed-only 碰撞。外层 runner 停止时 solver 与 worker 属于同一进程组，不留下后台求解器。

原生 description 和 resolved_config 决定 effective_parameters/effective_discretization；正式冻结实验初/末调用现有 physics_usage。输入资产在运行前后检查哈希。数值轨迹完整仅得到 `numerical_trajectory_valid=true`；`task_success=not_assessed`，任务事件、接触、释放、抖动和几何质量仍需独立评估。

输出在外部任务目录：prepared/scene.json、prepared/native_scene.json、input_manifest.json、effective_parameters.json、effective_discretization.json、solver 原生日志/统计、trajectory/{vertices,faces,times,face_body}.npy、replay_manifest.json、result.json。按声明的存储预算估算前缀数组；不每步生成视频或全量高级诊断。完成并验证 bundle 后默认删除重复的 native x_N.npy，失败时保留故障证据。

## 初态与回放边界

第一版从同一原生场景初态重跑完整前缀，到评价窗口末端。evaluation_window 可只覆盖后段，但 simulated_window 和耗时记录真实包含前缀。原生 x/v restart 未恢复完整接触历史，接口拒绝把它当作精确续跑。完整 warm checkpoint 通过恢复对照后再开放。

```bash
MUJOCO_GL=egl python -B -m h4d.offline_replay /task/new_run/replay_manifest.json /task/replay.mp4
```

默认 front/side/top 为展示视角，不声称匹配标定相机；`--cameras` 可提供 lookat/distance/azimuth/elevation。回放模型 nq=nv=nflex=0，通过视觉 skin 更新表面，绝不调用 mj_step 或把轨迹当作物体真实执行状态。视频按需生成。

## 按需接触载荷与诊断

构建脚本在独立checkout应用已登记的telemetry.patch，原求解步骤不变；不得使用活动任务的源码草稿替代。request可设置 `contact_stride`（求解步数）、`max_contacts_per_frame`（默认4096）、`max_contact_bytes`（默认64MiB），只在evaluation窗口采样。缺省不导出接触，仍增量消费已有CSV统计。超预算、缺少hook或求解状态不一致明确返回unavailable，不能解释为零载荷。部分时刻不可用时保留其他完整packet，窗口摘要标partial并给出缺失索引，不把局部载荷冒充完整时间覆盖。

原生hook在每个采样步的乘子更新前，用独立GPU缓冲保存最后子问题的实际梯度标量、线性化法向、原始lambda和对应mu；在k_finish覆盖上一步位置前统一读取。仅在子问题位置与最终accepted状态数值等价时提供载荷，存在真实差异则unavailable。Python按 `-gradient(E_incremental)/dt^2` 转成牛顿，不将lambda或AL的mu改名为力/摩擦系数。摩擦使用该步实际lagged snapshot；法向/切向基不是事后重算的最终几何法线。源数据明确evaluation_stage；历史accepted-state模型梯度仍保留原含义。没有充分收敛时不宣称严格动量平衡，更不冒充测得的人手力。

每侧按实际节点位置展开力对，packet的position_on_a/b_world_m保存有限间隙两侧的位置；现有contact_distribution保留两侧各自的完整空间矩。normal与friction记录是载荷贡献，行数不等于唯一接触数量。材料区域使用稳定全局vertex ID；primitive种类、顶点编号、身份、时间、单位与world_frame保留。解析球的载荷位置尚未验证，返回unavailable；没有面积与应力hook时仍不输出压力/应力。

输出为contacts/contact_<step>.json、packet_<step>.json和index.json。diagnostics.json保存统计极值及时间/原CSV路径、有限接触摘要和packet引用；result.json的diagnostic_summary由runner直接返回（最多8192字节），context在resume/diagnose按需提供同一摘要，不创建第二套状态。失败也保留已有数值诊断。Main据此定位窗口，再读取packet并调用现有query，不每步计算所有高级量。

alpha是外层接受步比例，beta是原生剩余比例，mu是缩放AL penalty；PCG迭代数不是残差，当前CSV没有的PCG残差明确unavailable。小算例检查单位转换、离散力矩、摩擦方向和开启/关闭导出的轨迹一致性；不能据此声称真实衣服/牌或机器人任务已完成。双向反馈、完整warm checkpoint与跨引擎续跑仍未开放。

## 验证

tests/test_offline_backend.py 使用合成 CLI fixture 验证协议、故障、冻结参数检查、私有 FK 和视觉 skin；它不证明原生物理正确性。真实 CUDA 短例由 [offline_contact_probe.py](../examples/offline_contact_probe.py) 生成“自由薄片落到支撑、支撑移开、薄片释放落桌”的独立输入，然后经 runner 执行。记录设备、revision、时长和结果；无物体任务成功或加速收益推断。

2026-10-06 原生短例验证：基线 revision `442f7efb9c946c6c4d825b9fd9963e5efe6d71a8`、上述两行兼容修正、GCC 11.2、CUDA 12.8、double、H200（compute_90）。3 个自由 cloth 顶点和 3 个运动支撑顶点，dt=0.005 s，100 步覆盖 0.5 s，保留 101 帧。迭代封顶和 prescribed-only 碰撞均为 0；支撑向 x 方向移开 0.25 m 后，薄片末帧仍在 x≈0.014 m、z≈0.0023 m，已经与支撑分离。worker 总耗时约 0.98 s，原生统计平均约 1.72 ms/步；这是极小 fixture 的测量，不能外推真实手物任务性能。MuJoCo 3.3.7 三展示视角视频成功编码 26 帧，模型 nq=nv=nflex=0。尚无 tet 实物、双手操作或完整机器人任务验收。
