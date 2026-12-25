# 面向 agent 的力学接口

独立软体求解器的离线动作评估和 MuJoCo 视觉回放见 [OFFLINE_BACKEND](OFFLINE_BACKEND.md)。当前不提供双向力耦合或将外部末态注入 MuJoCo 的动力学续跑。


AL采样接触packet、缩放梯度转换和Main返回链见 [离线后端](OFFLINE_BACKEND.md#按需接触载荷与诊断)。packet可含position_on_a_world_m/position_on_b_world_m，查询按实际受力侧取位置；缺省保留原共点语义。

## 当前能力与所需模型

| 查询/接口 | 当前实现 | 所需数据与结论边界 |
| --- | --- | --- |
| `contact_distribution` | 合力、完整一阶/二阶空间矩、独立偶矩、法向载荷中心/协方差/主方向 | 逐接触位置、力、双方实体/材料、共同求值时间；离散载荷摘要 |
| 其中的 `pressure` | 面元平均压力/牵引、面积加权分位数 | 实际模型提供不重叠的当前表面 quadrature 面积；不猜接触面积 |
| `mesh_section` | 三角形/平面交线，保留面与材料 ID；共面/退化单列 | 实际有限宽度网格；不是窄带点集排序，不是 CCD |
| `pad_coordinates` | 指腹局部坐标、明确矩形 chart 的边缘余量 | 实际指腹坐标；矩形 chart 余量不冒充弯曲表面测地距离 |
| `deformation_state` | F、Green–Lagrange 应变、J、主伸长；给定 P 可转 Cauchy 应力 | 已知材料映射和参考构形；几何不能独立决定应力 |
| `tetrahedron_states` | 相同材料四面体连接的逐单元 F/应变/参考体积 | 真实参考/当前顶点；倒置与退化报错 |
| `neo_hookean` | 指定 log-J 参考本构的 P、Cauchy 应力、四阶切线、参考体积能量密度 | 明确 E、ν 和该材料律；不是旧求解器的原生内部量 |
| `thickness_compression` | `1-h/h0`，压缩为正 | 显式厚度自由度或材料面的真实间距；固定碰撞半径不支持 |
| `rod_geometry` | 材料边伸长、工程轴应变、离散曲率双法向 | 有序材料中心线及参考边长；不由端距猜张力，不由中心线猜材料扭转 |
| 原生本构 telemetry（待接入） | 保留固体/壳/杆的单位与来源契约，尚无运行接口 | 随实际求解器 hook 一起实现，避免仅有字段校验器的空入口 |
| `energy_balance` | 分项储能变化、外功、内部耗散、未解释余额 | 同步真实时间及明确系统边界；不完整余额不是纯数值误差 |
| `isolated_body_response` | MuJoCo 五组固定时域扰动、步长尺度检查、接触签名比较 | 无自定义 callback/plugin 的完整开环模型副本；不是静态柔顺性 |
| `compare_prefix` | 同钟指定字段/容差/模型身份的前缀对比 | 控制、材料状态等需要主动列出；未记录字段无保证 |

## 查询 envelope

```json
{
  "provenance": {
    "candidate_id": "candidate_003",
    "model": "model/hash",
    "source": "native snapshot path/hash",
    "time_s": 12.05,
    "frame": "world SI",
    "material_mapping": "mesh/material-region mapping identity"
  },
  "arguments": {"此处是所选函数的命名参数": "见源码或 examples"}
}
```

CLI 对 envelope 要求非空 provenance 与 arguments，并记录 request SHA256；具体来源是否完整、正确由调用者负责。`contact_distribution` 额外核对完整接触覆盖、实体映射和 force/contact-geometry 时刻一致。packet 的 `entities` 与 `material_regions={entity:[region_ids]}` 声明可查询集合；未知对象/材料名称不返回零。非空接触行可证明对象存在，但空集合只有配合实体目录才支持零载荷结论。输出保留所选参考点/标架，未支持量明确 unavailable；零载荷中心未定义。

调用：

```bash
bash harness.sh --out /external/task/load_example.json query contact_distribution examples/contact_request.json
```

返回的力学量是候选模型预测或其摘要，不能写成实物传感器测量。跨时间/候选比较先统一标架、参考点和材料集合，不直接比较不同标架的张量元素。

## 力的空间矩和压力

对被查询实体/材料系统，接触行存 `force_on_b_world_N`；查询 a 时取负。双方都在该系统内的接触对在外部净载荷查询中排除。查询材料子区时，跨材料区的自接触可以成为其外载荷。

在参考点 o、世界到查询标架的坐标下，r=x-o：

```
F_k       = sum_a f[a,k]                     N
M1_ij     = sum_a r[a,i] f[a,j]              N*m
M2_ijk    = sum_a r[a,i] r[a,j] f[a,k]       N*m^2
tau       = sum_a cross(r[a], f[a]) + c[a]   N*m
```

`c[a]` 是原生 contact 的独立滚动/扭转偶矩，单列且进入总转矩，不能从 M1/M2 的点力分布中恢复。空间矩不是时间均值/方差或力的导数。矩只压缩载荷分布信息，不能唯一恢复整个压力场。

法向载荷是非负标量权重；加权位置中心与协方差单位分别为 m、m²。其标量总和不等于变化法向的合力大小。协方差特征值平方根给特征宽度，重根时主方向本来不唯一。示例中单点 10 N 与对称两点各 5 N 可以合力/转矩相同而二阶矩不同。

只有显式提供 `area_m2`、`area_source`、`area_semantics=nonoverlapping_current_surface_quadrature` 才计算 `normal_load_N/area_m2`。这是面元平均量，最大值不叫连续场峰值。接触点数量、碰撞半径、距离、软接触压入量都不能自动给出实际接触面积；MuJoCo 原生点接触 adapter 因此返回 pressure unavailable。

## 原生 MuJoCo 接入

```python
from h4d.backends.mujoco import capture_after_step

start = float(data.time)
velocity = data.qvel.copy()
mujoco.mj_step(model, data)  # 原任务原有的一步
snapshot = capture_after_step(
    model, data,
    step_started_at_s=start,
    velocity_before_step=velocity,
    model_identity={"compiled_model_and_assets": "actual manifest digest"},
    roles={"geom:0": {"entity": "table"},
           "geom:1": {"entity": "rope", "material_region": "material_segment_0"}},
)
```

观察器只读，不调用 step/forward，不改积分器/接触/参数。支持 MuJoCo 3.3.7 的 Euler、implicit、implicitfast；拒绝 RK4 的多阶段缓存。依据该版本 [engine_forward.c](https://github.com/google-deepmind/mujoco/blob/3.3.7/src/engine/engine_forward.c)：这三种积分器在 forward 后推进状态，`state_time_s` 是积分后时刻，力缓存与接触几何属于 `step_started_at_s`。读取必须紧接原生 step；函数无法仅凭 mjData 检测调用者中间偷偷 forward 过。不能从保存 qpos 重算力缓存再标成历史原生力。原有 `capture_after_euler_step` 入口保留 Euler-only 检查。

implicit/implicitfast 的原生盒体测试检查逐步 integration-state 完全一致、重力接触平衡，以及对称载荷的一阶/二阶矩。它不证明绳子插件内部应力或插件能量已接入。按问题采样接触 packet 并调用 `contact_distribution`；不要求每个积分步完整导出全部字段。

当前 snapshot schema 为 **2**：移除了本项目中无消费者的 `qpos_after_step`/`qvel_after_step` 副本，轨迹与 checkpoint 由原任务保存；保留 integration-state 哈希与不变性检查。每个接触上的 area=null 和固定说明合并为顶层 `contact_semantics`，缺面积仍由压力查询返回 unavailable。schema 1 的历史载荷记录仍能用于 `contact_distribution`。

额外读取被动力分项、控制力、约束力、flex 边长/参考边长/应变/速率。分项功率用调用者保存的**同一步前** qvel。qfrc_passive 已包含其子项，不能再一起加到能量账本；约束功率不等于摩擦耗散，广义外力也不覆盖所有 Cartesian 外力。原模型未启用 energy 时，不替它改选项，返回 unavailable。

`flex:<id>` 的 entity 可映射整个 flex；局部材料查询还需要实际 contact element/vertex 到固定材料区的映射。adapter 保留原生 element/vertex ID，但没有凭空建立高分辨率材料对应。编译后的 flex stiffness 不能反解为唯一 E，故原生 Young's modulus/stress 没有可靠 hook 时仍 unavailable。

可运行示例：`examples/native_probe.py`。实现依据实际安装版本 [MuJoCo 3.3.7 simulation loop](https://mujoco.readthedocs.io/en/3.3.7/programming/simulation.html#simulation-loop) 与 [API functions](https://mujoco.readthedocs.io/en/3.3.7/APIreference/APIfunctions.html)。

## 接触耦合响应

```python
from h4d.backends.mujoco import isolated_body_response
answer = isolated_body_response(
    model, data, body_id=1, point_local_m=[0, 0, 0],
    generalized_force_direction=direction_nv,  # 仅平移 DOF，单位范数
    epsilon=0.01, steps=10, model_identity=model_manifest,
    control_sequence=planned_ctrl,  # 可省略：保持 checkpoint ctrl
)
```

从相同模型和完整原生 MjData 副本运行 0、±epsilon、±epsilon/2 五次，保留原生材料/接触/驱动。输出某 body point 的位置，对力的差分单位 m/N；记录实际 horizon、dt、controls 和 integration-state 身份。末态几何只在副本上 forward，原在线模拟不被修改。

这里是**有限时间动力学响应**，包括惯性、阻尼、约束与接触，不是静态 K 的逆。epsilon 比较一致且接触 pair/element 签名未改变时，返回可用局部估计；签名相同仍不能证明粘滑分支未变。不能将一个有限差分或一次 contact 对照提升为全局可辨识性/因果证明。

当前 adapter 拒绝自定义 callback 与 plugin，因为这些可能有 Python/controller/RNG 或外部状态。扩展时按 `directional_response(replay=...)` 的契约，证明每次恢复同一完整 checkpoint，包含这些状态；函数无法替第三方 replay 证明隔离。混合转矩与平移扰动需要分别定义单位，目前原生快捷入口只接受平移广义力。

## 本构与内部量

固体 F 的行是当前空间分量，列是参考材料分量：`E_GL=(F.T@F-I)/2`，`J=det(F)>0`；给定实际一阶 Piola 应力 P 后，`sigma=P@F.T/J`。参考构形不自动是零应力形状。

参考 Neo-Hookean 采用 `Psi=mu/2*(tr(F.T F)-3)-mu*log J+lambda/2*(log J)^2`，输出 `A[i,J,k,L]=dP[i,J]/dF[k,L]`，单位 Pa。E 与 ν 是调用者指定模型输入，不是观测值。这一指定模型计算器可用于测试 hook 或明确采用该律的新模型，不能替代 cable/壳本构。公式参考 [DOLFINx hyperelasticity example](https://docs.fenicsproject.org/dolfinx/v0.9.0/cpp/demos/demo_hyperelasticity.html)。

真实内部量应从求解器求值路径记录，携带 model/code/material/time/frame/configuration/source_callsite 和 fields。原 `internal_record` 只有字段校验，没有真实后端接入；已删去该运行入口，以下保留为接入契约：

| 表示 | 字段 | 单位 |
| --- | --- | --- |
| solid | cauchy_stress、first_piola、tangent_dP_dF | Pa |
| solid | F、energy_density_reference | 1、J/m3 |
| shell | membrane_resultant、bending_resultant | N/m、N |
| shell | energy_per_reference_area | J/m2 |
| rod | section_force、section_moment、curvature | N、N*m、1/m |
| rod | energy_per_reference_length | J/m |

新增粘弹性历史、塑性、各向异性内部变量时扩展明确的语义/单位 contract，并验证原生 hook。不要把所有表示的内力改名成 Pa 应力。

## 后续按真实任务需要接入

2. 自定义手控制器和 cable plugin 加入完整 checkpoint，再开放局部加载—远处材料/接触分布的响应。测试恢复一致性和接触模式敏感性；不只检查几何 FK。
3. 若需要压力场、厚度压薄、鞋带截面压扁，选能表示这些状态的接触/材料模型，单独验证面积积分、载荷守恒、网格/步长敏感性与实物证据。这是物理模型工作，不是日志加字段。
