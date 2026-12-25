# rope: Events and physical experience

27 selected Events; 6 candidate Schemas. Counts follow distinct evidence and practical use, not a quota.

Open [the interactive view](index.html) locally for all channel plots. JSON is the unchanged machine-readable record. Historical observations and unverified transfer limits remain explicit.

## Candidate experience

### Servo damping changes require a loaded retention test

`rope_servo_gain_retention` · candidate experience

[This Schema JSON](schemas/rope_servo_gain_retention.json)

The same-checkpoint fixed-target hold loses recorded right support at the higher damping setting, while the lower-damping comparison retains upward support and much smaller material speed.

**Use:** Treat a servo-gain change as a new loaded interaction test. Compare actual rope motion and signed support before continuing a manipulation; a larger damping number alone is not evidence of a steadier grasp.

**Limits:** This single pair does not identify an optimal damping value or show that increasing damping generally destabilizes real hardware.

**Observed scope:** Two original finite-drive0.5s holds,23.4–23.9s, kp800 and hand gain4, declared same source checkpoint/model; kd25 versus8. No repeated trials or hardware study.

Evidence:

- support: The kd25 branch ends with zero right vertical support and a larger peak centerline finite-difference speed; the first undefined finite-difference sample is excluded explicitly.
  - [right_robot__force_z_N](events/event_76afd02048bcb741f020bfe8e2cdce970098cd3043c8bd7972d134fcdda050b3.json): samples 0–19, last = 0.
  - [max_centerline_speed_m_s](events/event_76afd02048bcb741f020bfe8e2cdce970098cd3043c8bd7972d134fcdda050b3.json): samples 1–19, max = 1.3172706133827816.
- counterexample: The kd8 branch retains upward right support across the same half-second from the declared same checkpoint; speed citations begin at the first defined interval.
  - [right_robot__force_z_N](events/event_31afb33aeb57318b1e12d3a205612c568a3733f16cd1070861b001a4c25fef16.json): samples 0–19, last = 1.5155382867380807.
  - [max_centerline_speed_m_s](events/event_31afb33aeb57318b1e12d3a205612c568a3733f16cd1070861b001a4c25fef16.json): samples 1–19, max = 0.06918757354435526.

### 总接触恢复不等于原材料区域恢复夹持

`schema_contact_identity` · candidate experience

[This Schema JSON](schemas/schema_contact_identity.json)

手的总接触数或总载荷持续存在、甚至在中断后恢复时，原先接触的材料区域仍可能已经失去接触；恢复的是其他绳段接触，不能据此宣告原抓持恢复。

**Use:** 当任务要求保持或重新取得指定材料区域时，先核对该区域与承载手部位，再判断抓持是否保留；总接触恢复仅触发进一步核验。若任务允许材料穿过手或有意换抓，区域更替不自动算失败。

**Limits:** 材料区域接触不能单独证明防滑夹持、穿环成功或结拓扑；这些判断还需要相对几何与任务指标。

**Observed scope:** 同一Rope的第二次斜向推进0—55和少旋转送绳0—127样本；只验证聚合接触与材料区域接触可以给出不同结论。

Evidence:

- support: 第二次斜向推进中，右手总接触在样本24归零、34恢复为8；末样本总接触为3，但原区域001接触为0，新区域044接触为1。该运行存在关节限位超出，限制其动作效果解释。
  - [right_robot__count](events/event_766859f991c019ce989a8605881bd38e43cb424adb3655ff929bbf1c8a30f5d1.json): samples 24–24, first = 0.
  - [right_robot__count](events/event_766859f991c019ce989a8605881bd38e43cb424adb3655ff929bbf1c8a30f5d1.json): samples 34–34, first = 8.
  - [right_robot__count](events/event_766859f991c019ce989a8605881bd38e43cb424adb3655ff929bbf1c8a30f5d1.json): samples 0–55, last = 3.
  - [right_robot__on__rope_geom_001__count](events/event_766859f991c019ce989a8605881bd38e43cb424adb3655ff929bbf1c8a30f5d1.json): samples 0–55, last = 0.
  - [right_robot__on__rope_geom_044__count](events/event_766859f991c019ce989a8605881bd38e43cb424adb3655ff929bbf1c8a30f5d1.json): samples 0–55, last = 1.
- support: 少旋转送绳分支中，左手总接触全窗至少10，末端总法向载荷仍较大，但区域012末端接触归零，区域011末端有2个接触。此处不把材料区域更替解释为已测得的表面滑移。
  - [left_robot__count](events/event_c02824277e946b0d4f9e04f46c3cadf48b9bd91c536e7894974855fb05dc15d7.json): samples 0–127, min = 10.
  - [left_robot__normal_N](events/event_c02824277e946b0d4f9e04f46c3cadf48b9bd91c536e7894974855fb05dc15d7.json): samples 0–127, last = 31.305223867970334.
  - [left_robot__on__rope_geom_012__count](events/event_c02824277e946b0d4f9e04f46c3cadf48b9bd91c536e7894974855fb05dc15d7.json): samples 0–127, last = 0.
  - [left_robot__on__rope_geom_011__count](events/event_c02824277e946b0d4f9e04f46c3cadf48b9bd91c536e7894974855fb05dc15d7.json): samples 0–127, last = 2.

### 先完成支撑转移，再撤去操作手

`schema_environment_support_handoff` · candidate experience

[This Schema JSON](schemas/schema_environment_support_handoff.json)

桌面已有接触仍可能在配合下降中丢失手部抓持；本例改用更充分的放置并消除非抓握手指干涉，随后实现逐步撤手、最终双手零接触的支撑交接。证据支持这个可行组合过程，不隔离下降距离的单独效果，也不证明该顺序是必要条件。

**Use:** 放置/释放受阻时，先考虑调整物体落到支撑面的方式，核对载荷确实转移及空闲手指有退出空间，再分步释放并检查释放后的状态。

**Limits:** 桌面接触数、某一帧的向上力或手部失触都不足以证明任务完成；仍需核对形状、位置及释放后的持续性。

**Observed scope:** 同一Rope、同一起点的三种3s下降方案，及碰撞修正支之后的已保存解钩、右手退出、左手释放和最终退出链。没有把失败分支末态接到成功分支。

Evidence:

- support: 较浅左手下降/跟随俯仰方案在样本81左手失触；此时并非完全没有桌面接触。
  - [left_robot__count](events/event_a16bd5f2691a946612b5cc81eb86aa461864a665f4b9b80f23a0f376f99d08e5.json): samples 81–81, first = 0.
  - [table__count](events/event_a16bd5f2691a946612b5cc81eb86aa461864a665f4b9b80f23a0f376f99d08e5.json): samples 0–119, min = 3.
- boundary: 更深的配合下降保持双手接触、桌面末值向上力约10.85N，但小指擦桌73个积分步，不能称全约束成功。
  - [left_robot__count](events/event_d589ce939e062bcf52ea19156cb05a0f7a1e70b7c148322fa9c90765cc0467ca.json): samples 0–119, min = 2.
  - [table__force_z_N](events/event_d589ce939e062bcf52ea19156cb05a0f7a1e70b7c148322fa9c90765cc0467ca.json): samples 0–119, last = 10.853637449821978.
- support: 仅针对非抓握小指作控制修正后，双手接触持续且禁止碰撞计数为0；桌面向上力增大、右手垂直承托减小。
  - [left_robot__count](events/event_09ef767b75792227a0a97849d9b2e5dc3ed91dfbbf362cd35928e56d2101244f.json): samples 0–119, min = 2.
  - [table__force_z_N](events/event_09ef767b75792227a0a97849d9b2e5dc3ed91dfbbf362cd35928e56d2101244f.json): samples 0–119, first = 5.296810991372054.
  - [table__force_z_N](events/event_09ef767b75792227a0a97849d9b2e5dc3ed91dfbbf362cd35928e56d2101244f.json): samples 0–119, last = 10.851496679527813.
  - [right_robot__force_z_N](events/event_09ef767b75792227a0a97849d9b2e5dc3ed91dfbbf362cd35928e56d2101244f.json): samples 0–119, first = 4.234146940283234.
  - [right_robot__force_z_N](events/event_09ef767b75792227a0a97849d9b2e5dc3ed91dfbbf362cd35928e56d2101244f.json): samples 0–119, last = 1.1313938984071616.
- support: 经后续解钩段再退出，右手在样本40首次零接触，之后于样本56–57及65短暂重接触；样本66–105均为零接触。左手仍接触但垂直作用向下，桌面向上力持续。
  - [right_robot__count](events/event_78c829f4d75e3d533ff45f5eff2960140cc0bfea60b08fcdf2c8df51f6e36c8c.json): samples 40–40, first = 0.
  - [right_robot__count](events/event_78c829f4d75e3d533ff45f5eff2960140cc0bfea60b08fcdf2c8df51f6e36c8c.json): samples 40–105, max = 2.
  - [right_robot__count](events/event_78c829f4d75e3d533ff45f5eff2960140cc0bfea60b08fcdf2c8df51f6e36c8c.json): samples 66–105, max = 0.
  - [left_robot__count](events/event_78c829f4d75e3d533ff45f5eff2960140cc0bfea60b08fcdf2c8df51f6e36c8c.json): samples 0–105, min = 2.
  - [left_robot__force_z_N](events/event_78c829f4d75e3d533ff45f5eff2960140cc0bfea60b08fcdf2c8df51f6e36c8c.json): samples 0–105, max = -1.58210838937705.
  - [table__force_z_N](events/event_78c829f4d75e3d533ff45f5eff2960140cc0bfea60b08fcdf2c8df51f6e36c8c.json): samples 0–105, min = 9.07782016297287.
- boundary: 后续左手释放之后，4.7s退出窗的全部保存点中双手都无接触，桌面仍有向上力；不证明拉紧绳结的承载能力。
  - [left_robot__count](events/event_69d33d5640ce116345052c5710b3237fbd75ac8de3f29f17f01cd0649623be3b.json): samples 0–187, max = 0.
  - [right_robot__count](events/event_69d33d5640ce116345052c5710b3237fbd75ac8de3f29f17f01cd0649623be3b.json): samples 0–187, max = 0.
  - [table__force_z_N](events/event_69d33d5640ce116345052c5710b3237fbd75ac8de3f29f17f01cd0649623be3b.json): samples 0–187, min = 10.353091299387055.

### 搬运方向和行程须在当前接触状态下验证

`schema_feed_strategy_boundary` · candidate experience

[This Schema JSON](schemas/schema_feed_strategy_boundary.json)

同一初态的不同搬运或送绳方案可得到接触中断与保持两种结果；小幅方案保留接触，也不能推出沿同方向走得更远仍会保留。应比较完整动作方案，不把一次通过的方向、角度或行程当成通用处方。

**Use:** 遇到搬运失持，优先从同一状态对比方向、姿态变化方式或准备接触的方案；找到可行小段后，再检查增加行程及后续保持，不直接放大原动作。

**Limits:** 现有对照有时长、姿态、手指限位控制等混杂；计划称“轴向”不等于实测全程沿局部切线，不能给出通用方向或最大行程。

**Observed scope:** 同一Rope的两组检查点内分支比较：under75原推进与少旋转方案、斜向原推进与预加载方案。引用各自完整保存窗口，未计算未提供的共同子窗口统计；不同计划、时长及环境响应仍构成混杂。 新增同起点尾端重分配的静止、5cm轴向目标、5cm横移、转腕横移及15cm轴向目标。这里只支持各自保存窗的方案对比。

Evidence:

- support: under75原推进分支中，右手样本62仍有5个接触，样本63归零，绳体速度在样本66出现峰值；仅记录样本顺序，不推断失去接触造成速度峰值。
  - [right_robot__count](events/event_b138fc1663a5ee341a58cdadb03991d3b33312c124258b95bdf657b87267cbc0.json): samples 62–62, first = 5.
  - [right_robot__count](events/event_b138fc1663a5ee341a58cdadb03991d3b33312c124258b95bdf657b87267cbc0.json): samples 63–63, first = 0.
  - [max_centerline_speed_m_s](events/event_b138fc1663a5ee341a58cdadb03991d3b33312c124258b95bdf657b87267cbc0.json): samples 66–66, first = 1.0633911110864083.
- support: 同检查点的少旋转方案在更长窗口内右手接触数至少6，绳体有效速度样本峰值较低；时长和计划均改变，不能隔离旋转因素。
  - [right_robot__count](events/event_c02824277e946b0d4f9e04f46c3cadf48b9bd91c536e7894974855fb05dc15d7.json): samples 0–127, min = 6.
  - [max_centerline_speed_m_s](events/event_c02824277e946b0d4f9e04f46c3cadf48b9bd91c536e7894974855fb05dc15d7.json): samples 57–57, first = 0.11689462054882632.
- support: 斜向原推进分支右手出现接触中断和再接触，末样本接触为零；匹配保持分支未出现同样中断，见 schema_hold_requires_state_validation 的 hold_oblique。
  - [right_robot__count](events/event_85725d60ed0e62282e6e30f6502699c68a3f81dba123c72b5259cc72c4a450be.json): samples 15–15, first = 0.
  - [right_robot__count](events/event_85725d60ed0e62282e6e30f6502699c68a3f81dba123c72b5259cc72c4a450be.json): samples 16–16, first = 1.
  - [right_robot__count](events/event_85725d60ed0e62282e6e30f6502699c68a3f81dba123c72b5259cc72c4a450be.json): samples 0–55, last = 0.
- support: 同检查点的预加载送绳方案右手接触数全窗至少2，末端法向载荷增大；其计划和窗口长度不同，尚不能认定预加载是差异的唯一原因。
  - [right_robot__count](events/event_7bd3c7a29ed835115690cb9240622518a1e04d4e8524b9563e0014babc327d11.json): samples 0–75, min = 2.
  - [right_robot__normal_N](events/event_7bd3c7a29ed835115690cb9240622518a1e04d4e8524b9563e0014babc327d11.json): samples 0–75, delta = 8.157956575987146.
- support: 同起点静止1.6s，左手接触全窗保持。
  - [left_robot__count](events/event_f70c654ee52313f9f40bae5b4b3e406dbab465fc0eb9a4b76c1d52000c7b4445.json): samples 0–63, min = 8.
- support: 名义5cm轴向目标与横移使用相同起点和时长；本支左右手接触全窗保持。
  - [left_robot__count](events/event_789c3e0670b2d29122422f4cdc4bf7ee8dc998729e2a10e94847b42dcd9c9dfe.json): samples 0–63, min = 6.
- support: 名义5cm世界-X横移在样本33左手失触；右手存在0.001864rad关节超限，限制单因素解释。
  - [left_robot__count](events/event_7237903a6128608f2754605b1346064fec525ae740f56212dd7982b627359dfd.json): samples 33–33, first = 0.
- support: 增加转腕、右手限位裕度并改变时长后，横移仍在样本53失去左手接触；本支无记录的关节超限。
  - [left_robot__count](events/event_ee2465a8e3d6296bf5000074f2adb57b1472d0986b883699b66cdf3bb3d5f40b.json): samples 53–53, first = 0.
- boundary: 名义15cm轴向目标在样本116失去左手接触；比小幅方案更长，时序和右手限位控制也不同，不能据此拟合安全距离。
  - [left_robot__count](events/event_40312027b2e27acd096f229262c805320fac3acd94d994f3476406768ae41c56.json): samples 116–116, first = 0.

### 保持指令不能替代承托稳定性验证

`schema_hold_requires_state_validation` · candidate experience

[This Schema JSON](schemas/schema_hold_requires_state_validation.json)

保持控制目标期间，已有承托接触仍可能衰减或消失，并伴随绳体明显运动；另一些初始接触状态在保持窗口内维持接触且运动较小。因此，保持指令本身不能作为承托稳定的判据。

**Use:** 在开始交接或继续送绳前，增加保持观察段，以材料区域接触是否持续及绳体运动是否收敛决定是否继续，而不是仅检查控制目标保持不变。

**Limits:** 短窗口只能排查已出现的失稳；不能证明长期稳定，也不能由这些分支差异确定某个手指调整的独立效果。

**Observed scope:** 同一Rope的四个保持分支，分别覆盖各Event的完整所给窗口；初始状态和接触布局不同，控制器也并非全部相同，没有独立物体重复。

Evidence:

- support: 参考抬升后的保持分支中，左手对材料区域051的接触在样本74归零，窗口末左手仍有其他接触；绳体有限差分速度出现较大峰值。
  - [left_robot__on__rope_geom_051__count](events/event_3bb918c851a8440003a09d80388952f0c92e4e8247378fbb046737a2594cded9.json): samples 74–74, first = 0.
  - [left_robot__count](events/event_3bb918c851a8440003a09d80388952f0c92e4e8247378fbb046737a2594cded9.json): samples 0–91, last = 5.
  - [max_centerline_speed_m_s](events/event_3bb918c851a8440003a09d80388952f0c92e4e8247378fbb046737a2594cded9.json): samples 81–81, first = 1.9934667891562856.
- boundary: 重新居中并抬升后的保持分支，左手接触数全窗至少10，垂直力首末差较小，绳体速度峰值较低；此分支与失稳分支的起始检查点不同，不能隔离重新居中的效果。
  - [left_robot__count](events/event_e81403d85d04e167b04a78e2cdce541ed514a0c461c9f7b0bfaafae7a9191853.json): samples 0–91, min = 10.
  - [left_robot__force_z_N](events/event_e81403d85d04e167b04a78e2cdce541ed514a0c461c9f7b0bfaafae7a9191853.json): samples 0–91, delta = -0.03712102325576083.
  - [max_centerline_speed_m_s](events/event_e81403d85d04e167b04a78e2cdce541ed514a0c461c9f7b0bfaafae7a9191853.json): samples 1–1, first = 0.02694956577774793.
- support: 另一个保持分支中，右手初始法向载荷较大，但样本10接触归零，随后存在短暂再接触，窗口末再次为零。
  - [right_robot__normal_N](events/event_a2e2c82f401fbff1d5e0304734293f5834da9e2d781781692d985d285acd5048.json): samples 0–67, first = 15.46592790470558.
  - [right_robot__count](events/event_a2e2c82f401fbff1d5e0304734293f5834da9e2d781781692d985d285acd5048.json): samples 10–10, first = 0.
  - [right_robot__count](events/event_a2e2c82f401fbff1d5e0304734293f5834da9e2d781781692d985d285acd5048.json): samples 36–36, first = 2.
  - [right_robot__count](events/event_a2e2c82f401fbff1d5e0304734293f5834da9e2d781781692d985d285acd5048.json): samples 0–67, last = 0.
- boundary: 斜向状态的保持分支中，右手接触数全窗保持2，说明保持期间失去接触并非所有已观察状态的必然结果。
  - [right_robot__count](events/event_6f249f3bac702b79ea47e14a3d3471b20ef6fd506902ce3764cba7e9de080d9a.json): samples 0–55, min = 2.
  - [right_robot__count](events/event_6f249f3bac702b79ea47e14a3d3471b20ef6fd506902ce3764cba7e9de080d9a.json): samples 0–55, max = 2.

### 承托要看方向与接触布局，不只看挤压力

`schema_vertical_support` · candidate experience

[This Schema JSON](schemas/schema_vertical_support.json)

挤压力大不等于有效向上承托；在已有承托随运动丢失的一个对照中，先调整下方接触布局的组合方案保留了原运动中的目标绳段接触。布局、载荷与准备时间的贡献尚未分离。

**Use:** 需要判断某只手能否承担垂直支撑时，使用施加在绳体上的有符号垂直力，并结合其他手、桌面及绳体运动，避免因挤压载荷较大而提前撤去其他支撑。

**Limits:** 单个垂直分量不足以判断完整力平衡、防滑能力或可承受的后续扰动。

**Use:** 若目标材料区域在小幅搬运中失持，可考虑先重布置承托接触再重复原运动，同时检查各区域的有符号支撑分力与接触持续性。

**Limits:** 不能只凭“更朝上”选姿态；本例同时改变预紧与准备时长，未确定通用接触角或力阈值。

**Observed scope:** 同一Rope的预加载下降及最终左手释放窗口；两者接触布局和初始状态不同，不用于比较释放动作的独立效果。 新增同一检查点的原平移1.8s与重布置后平移/保持4.4s对照；控制器身份相同，均无记录的禁止碰撞或关节超限。

Evidence:

- support: 下降分支末样本，左手仍有8个接触及20.291094058575567 N法向载荷，但向上垂直力仅0.06853836445942951 N；全窗垂直力最小值为负。
  - [left_robot__count](events/event_540722c6ff37c5c1f53fa265b0a269bef78669189e20b2a253fc7d09dfcbfcc8.json): samples 0–79, last = 8.
  - [left_robot__normal_N](events/event_540722c6ff37c5c1f53fa265b0a269bef78669189e20b2a253fc7d09dfcbfcc8.json): samples 0–79, last = 20.291094058575567.
  - [left_robot__force_z_N](events/event_540722c6ff37c5c1f53fa265b0a269bef78669189e20b2a253fc7d09dfcbfcc8.json): samples 0–79, last = 0.06853836445942951.
  - [left_robot__force_z_N](events/event_540722c6ff37c5c1f53fa265b0a269bef78669189e20b2a253fc7d09dfcbfcc8.json): samples 0–79, min = -0.2840382254872271.
- support: 最终左手释放窗口开始时，左手法向载荷为正，却对绳体施加向下垂直力，桌面施加向上垂直力。
  - [left_robot__normal_N](events/event_b34f13ca1834998cac8e2c4105563a6119438871f9ff6223f18de3c4f7b24898.json): samples 0–55, first = 8.241411233504873.
  - [left_robot__force_z_N](events/event_b34f13ca1834998cac8e2c4105563a6119438871f9ff6223f18de3c4f7b24898.json): samples 0–55, first = -2.3910789707840348.
  - [table__force_z_N](events/event_b34f13ca1834998cac8e2c4105563a6119438871f9ff6223f18de3c4f7b24898.json): samples 0–55, first = 12.788952268946492.
- support: 同起点原4cm平移中，材料51/52在样本29同时失触，左手整体仍有接触。
  - [left_robot__on__rope_geom_051__count](events/event_987c8ea1face74c47bad84c2e206d8ea9ab39dacef202bcb19a0bdc91d0080a0.json): samples 29–29, first = 0.
  - [left_robot__on__rope_geom_052__count](events/event_987c8ea1face74c47bad84c2e206d8ea9ab39dacef202bcb19a0bdc91d0080a0.json): samples 29–29, first = 0.
  - [left_robot__count](events/event_987c8ea1face74c47bad84c2e206d8ea9ab39dacef202bcb19a0bdc91d0080a0.json): samples 0–71, min = 2.
- support: 先重布置下方手指，再执行原平移并保持；材料51/52全窗接触持续，52所受垂直分力全窗向上。准备时间及法向载荷也改变，不能隔离方向的单独作用。
  - [left_robot__on__rope_geom_051__count](events/event_62110d7507d12d54d09f46802f93a97fd40af5531577ba85c08d50382aceab03.json): samples 0–175, min = 4.
  - [left_robot__on__rope_geom_052__count](events/event_62110d7507d12d54d09f46802f93a97fd40af5531577ba85c08d50382aceab03.json): samples 0–175, min = 3.
  - [left_robot__on__rope_geom_052__force_z_N](events/event_62110d7507d12d54d09f46802f93a97fd40af5531577ba85c08d50382aceab03.json): samples 0–175, min = 0.12504094223152817.
  - [left_robot__on__rope_geom_052__normal_N](events/event_62110d7507d12d54d09f46802f93a97fd40af5531577ba85c08d50382aceab03.json): samples 0–175, last = 6.187115570132002.

## Recorded Events

### restart_robot_balanced_pinky_descent_oct8_r6

[event_09ef767b75792227a0a97849d9b2e5dc3ed91dfbbf362cd35928e56d2101244f](events/event_09ef767b75792227a0a97849d9b2e5dc3ed91dfbbf362cd35928e56d2101244f.json)

Run: `restart_robot_balanced_pinky_descent_oct8_r6`; source samples: `[0, 119]`.

force_time_s: 105.37774999924142–108.35274999917107 s.

state_time_s: 105.37799999924141–108.35299999917106 s.

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_elastomer__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__end_proxy_a__count`, `left_robot__on__end_proxy_a__force_z_N`, `left_robot__on__end_proxy_a__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__rope_geom_047__count`, `right_robot__on__rope_geom_047__force_z_N`, `right_robot__on__rope_geom_047__normal_N`, `right_robot__on__rope_geom_048__count`, `right_robot__on__rope_geom_048__force_z_N`, `right_robot__on__rope_geom_048__normal_N`, `right_robot__on__rope_geom_049__count`, `right_robot__on__rope_geom_049__force_z_N`, `right_robot__on__rope_geom_049__normal_N`, `right_robot__on__rope_geom_050__count`, `right_robot__on__rope_geom_050__force_z_N`, `right_robot__on__rope_geom_050__normal_N`, `right_robot__on__rope_geom_051__count`, `right_robot__on__rope_geom_051__force_z_N`, `right_robot__on__rope_geom_051__normal_N`, `right_robot__on__rope_geom_052__count`, `right_robot__on__rope_geom_052__force_z_N`, `right_robot__on__rope_geom_052__normal_N`, `right_robot__on__rope_geom_053__count`, `right_robot__on__rope_geom_053__force_z_N`, `right_robot__on__rope_geom_053__normal_N`, `right_robot__on__rope_geom_054__count`, `right_robot__on__rope_geom_054__force_z_N`, `right_robot__on__rope_geom_054__normal_N`, `right_robot__right_hand_right_middle_MP__normal_N`, `right_robot__right_hand_right_middle_PP__normal_N`, `right_robot__right_hand_right_pinky_MC__normal_N`, `right_robot__right_hand_right_ring_MP__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### Recorded rope response during a fixed-target servo hold

[event_31afb33aeb57318b1e12d3a205612c568a3733f16cd1070861b001a4c25fef16](events/event_31afb33aeb57318b1e12d3a205612c568a3733f16cd1070861b001a4c25fef16.json)

Run: `restart_robot_kp800_kd8_hold_r6`; source samples: `[0, 19]`.

force_time_s: 23.40000000002601–23.87500000002828 s.

state_time_s: 23.400250000026013–23.87525000002828 s.

**Observed:** The complete half-second hold records changing native rope contact loads and material endpoint motion under the declared servo gains.

**Why retain:** Compare the actual material and support response from the same checkpoint instead of assuming a larger damping value improves retention.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_elastomer__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_002__count`, `left_robot__on__rope_geom_002__normal_N`, `left_robot__on__rope_geom_003__count`, `left_robot__on__rope_geom_003__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__rope_geom_061__count`, `right_robot__on__rope_geom_061__normal_N`, `right_robot__on__rope_geom_062__count`, `right_robot__on__rope_geom_062__normal_N`, `right_robot__on__rope_geom_063__count`, `right_robot__on__rope_geom_063__normal_N`, `right_robot__right_hand_right_middle_DP__normal_N`, `right_robot__right_hand_right_middle_elastomer__normal_N`, `right_robot__right_hand_right_thumb_DP__normal_N`, `right_robot__right_hand_right_thumb_MC__normal_N`, `right_robot__right_hand_right_thumb_elastomer__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- Derived geometry speed is interval finite difference, not instantaneous speed.
- Engineering servo model; no hardware validation. A single matched pair is not a repeatability study.

### 静止命令下一个材料分支卸载

[event_3bb918c851a8440003a09d80388952f0c92e4e8247378fbb046737a2594cded9](events/event_3bb918c851a8440003a09d80388952f0c92e4e8247378fbb046737a2594cded9.json)

Run: `restart_robot_upstream10_no_motion_control_r6`; source samples: `[0, 91]`.

force_time_s: 56.463500000183885–58.73850000019475 s.

state_time_s: 56.463750000183886–58.73875000019475 s.

**Observed:** 左手整体仍有接触，但材料51和52的接触与载荷归零；右手始终未接触绳索。

**Why retain:** 区分整体有接触与所需材料支路被支撑，并检验右手接触是否是失效的必要条件。

**Window selection:** 保留这次短测试从起始基线、内部变化到末段响应的完整有效保存窗；不把同一次失触过程的载荷、接触与运动变化再拆成多条。

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_elastomer__normal_N`, `left_robot__left_hand_left_middle_DP__normal_N`, `left_robot__left_hand_left_middle_elastomer__normal_N`, `left_robot__left_hand_left_thumb_DP__normal_N`, `left_robot__left_hand_left_thumb_MC__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_010__count`, `left_robot__on__rope_geom_010__normal_N`, `left_robot__on__rope_geom_011__count`, `left_robot__on__rope_geom_011__normal_N`, `left_robot__on__rope_geom_012__count`, `left_robot__on__rope_geom_012__normal_N`, `left_robot__on__rope_geom_014__count`, `left_robot__on__rope_geom_014__normal_N`, `left_robot__on__rope_geom_015__count`, `left_robot__on__rope_geom_015__normal_N`, `left_robot__on__rope_geom_051__count`, `left_robot__on__rope_geom_051__normal_N`, `left_robot__on__rope_geom_052__count`, `left_robot__on__rope_geom_052__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### restart_robot_upstream15_pull_r6

[event_40312027b2e27acd096f229262c805320fac3acd94d994f3476406768ae41c56](events/event_40312027b2e27acd096f229262c805320fac3acd94d994f3476406768ae41c56.json)

Run: `restart_robot_upstream15_pull_r6`; source samples: `[0, 147]`.

force_time_s: 36.800000000089995–40.47500000010754 s.

state_time_s: 36.800250000089996–40.47525000010754 s.

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_DP__normal_N`, `left_robot__left_hand_left_middle_DP__normal_N`, `left_robot__left_hand_left_middle_elastomer__normal_N`, `left_robot__left_hand_left_thumb_DP__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_000__count`, `left_robot__on__rope_geom_000__force_z_N`, `left_robot__on__rope_geom_000__normal_N`, `left_robot__on__rope_geom_001__count`, `left_robot__on__rope_geom_001__force_z_N`, `left_robot__on__rope_geom_001__normal_N`, `left_robot__on__rope_geom_002__count`, `left_robot__on__rope_geom_002__force_z_N`, `left_robot__on__rope_geom_002__normal_N`, `left_robot__on__rope_geom_003__count`, `left_robot__on__rope_geom_003__force_z_N`, `left_robot__on__rope_geom_003__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__rope_geom_058__count`, `right_robot__on__rope_geom_058__force_z_N`, `right_robot__on__rope_geom_058__normal_N`, `right_robot__on__rope_geom_059__count`, `right_robot__on__rope_geom_059__force_z_N`, `right_robot__on__rope_geom_059__normal_N`, `right_robot__on__rope_geom_060__count`, `right_robot__on__rope_geom_060__force_z_N`, `right_robot__on__rope_geom_060__normal_N`, `right_robot__on__rope_geom_061__count`, `right_robot__on__rope_geom_061__force_z_N`, `right_robot__on__rope_geom_061__normal_N`, `right_robot__on__rope_geom_062__count`, `right_robot__on__rope_geom_062__force_z_N`, `right_robot__on__rope_geom_062__normal_N`, `right_robot__on__rope_geom_063__count`, `right_robot__on__rope_geom_063__force_z_N`, `right_robot__on__rope_geom_063__normal_N`, `right_robot__right_hand_right_index_DP__normal_N`, `right_robot__right_hand_right_index_elastomer__normal_N`, `right_robot__right_hand_right_middle_DP__normal_N`, `right_robot__right_hand_right_middle_elastomer__normal_N`, `right_robot__right_hand_right_thumb_DP__normal_N`, `right_robot__right_hand_right_thumb_MC__normal_N`, `right_robot__right_hand_right_thumb_PP__normal_N`, `right_robot__right_hand_right_thumb_elastomer__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### 预紧后沿轴下降期间保持双手接触

[event_540722c6ff37c5c1f53fa265b0a269bef78669189e20b2a253fc7d09dfcbfcc8](events/event_540722c6ff37c5c1f53fa265b0a269bef78669189e20b2a253fc7d09dfcbfcc8.json)

Run: `restart_robot_preloaded_axis_lower_r6`; source samples: `[0, 79]`.

force_time_s: 34.800000000080445–36.775000000089875 s.

state_time_s: 34.800250000080446–36.775250000089876 s.

**Observed:** 下降窗内左右手接触持续存在，左端高度下降。

**Why retain:** 记录不同前序准备及路径下的局部保持；不是单变量成功证明。

**Window selection:** 保留这次短测试从起始基线、内部变化到末段响应的完整有效保存窗；不把同一次失触过程的载荷、接触与运动变化再拆成多条。

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_DP__normal_N`, `left_robot__left_hand_left_index_elastomer__normal_N`, `left_robot__left_hand_left_middle_DP__normal_N`, `left_robot__left_hand_left_middle_elastomer__normal_N`, `left_robot__left_hand_left_thumb_DP__normal_N`, `left_robot__left_hand_left_thumb_PP__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_000__count`, `left_robot__on__rope_geom_000__normal_N`, `left_robot__on__rope_geom_001__count`, `left_robot__on__rope_geom_001__normal_N`, `left_robot__on__rope_geom_002__count`, `left_robot__on__rope_geom_002__normal_N`, `left_robot__on__rope_geom_003__count`, `left_robot__on__rope_geom_003__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__rope_geom_059__count`, `right_robot__on__rope_geom_059__normal_N`, `right_robot__on__rope_geom_060__count`, `right_robot__on__rope_geom_060__normal_N`, `right_robot__on__rope_geom_061__count`, `right_robot__on__rope_geom_061__normal_N`, `right_robot__on__rope_geom_062__count`, `right_robot__on__rope_geom_062__normal_N`, `right_robot__on__rope_geom_063__count`, `right_robot__on__rope_geom_063__normal_N`, `right_robot__right_hand_right_index_DP__normal_N`, `right_robot__right_hand_right_index_elastomer__normal_N`, `right_robot__right_hand_right_middle_DP__normal_N`, `right_robot__right_hand_right_middle_elastomer__normal_N`, `right_robot__right_hand_right_thumb_DP__normal_N`, `right_robot__right_hand_right_thumb_PP__normal_N`, `right_robot__right_hand_right_thumb_elastomer__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### restart_robot_half_support_challenge_oct7_r6

[event_62110d7507d12d54d09f46802f93a97fd40af5531577ba85c08d50382aceab03](events/event_62110d7507d12d54d09f46802f93a97fd40af5531577ba85c08d50382aceab03.json)

Run: `restart_robot_half_support_challenge_oct7_r6`; source samples: `[0, 175]`.

force_time_s: 66.96075000014986–71.3357500000464 s.

state_time_s: 66.96100000014985–71.3360000000464 s.

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_elastomer__normal_N`, `left_robot__left_hand_left_middle_DP__normal_N`, `left_robot__left_hand_left_middle_elastomer__normal_N`, `left_robot__left_hand_left_thumb_DP__normal_N`, `left_robot__left_hand_left_thumb_MC__normal_N`, `left_robot__left_hand_left_thumb_PP__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_010__count`, `left_robot__on__rope_geom_010__force_z_N`, `left_robot__on__rope_geom_010__normal_N`, `left_robot__on__rope_geom_011__count`, `left_robot__on__rope_geom_011__force_z_N`, `left_robot__on__rope_geom_011__normal_N`, `left_robot__on__rope_geom_012__count`, `left_robot__on__rope_geom_012__force_z_N`, `left_robot__on__rope_geom_012__normal_N`, `left_robot__on__rope_geom_014__count`, `left_robot__on__rope_geom_014__force_z_N`, `left_robot__on__rope_geom_014__normal_N`, `left_robot__on__rope_geom_015__count`, `left_robot__on__rope_geom_015__force_z_N`, `left_robot__on__rope_geom_015__normal_N`, `left_robot__on__rope_geom_051__count`, `left_robot__on__rope_geom_051__force_z_N`, `left_robot__on__rope_geom_051__normal_N`, `left_robot__on__rope_geom_052__count`, `left_robot__on__rope_geom_052__force_z_N`, `left_robot__on__rope_geom_052__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__rope_geom_000__count`, `right_robot__on__rope_geom_000__force_z_N`, `right_robot__on__rope_geom_000__normal_N`, `right_robot__on__rope_geom_001__count`, `right_robot__on__rope_geom_001__force_z_N`, `right_robot__on__rope_geom_001__normal_N`, `right_robot__on__rope_geom_002__count`, `right_robot__on__rope_geom_002__force_z_N`, `right_robot__on__rope_geom_002__normal_N`, `right_robot__on__rope_geom_003__count`, `right_robot__on__rope_geom_003__force_z_N`, `right_robot__on__rope_geom_003__normal_N`, `right_robot__on__rope_geom_004__count`, `right_robot__on__rope_geom_004__force_z_N`, `right_robot__on__rope_geom_004__normal_N`, `right_robot__right_hand_right_index_elastomer__normal_N`, `right_robot__right_hand_right_pinky_PP__normal_N`, `right_robot__right_hand_right_thumb_DP__normal_N`, `right_robot__right_hand_right_thumb_elastomer__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### 双手退出期间桌面支撑持续

[event_69d33d5640ce116345052c5710b3237fbd75ac8de3f29f17f01cd0649623be3b](events/event_69d33d5640ce116345052c5710b3237fbd75ac8de3f29f17f01cd0649623be3b.json)

Run: `restart_robot_intermediate_final_retreat_oct8_r6`; source samples: `[0, 187]`.

force_time_s: 113.97774999903805–118.6527499989275 s.

state_time_s: 113.97799999903805–118.6529999989275 s.

**Observed:** 整个退出窗双手无绳接触，桌面对绳的向上力持续，中心线运动逐渐减小。

**Why retain:** 检验松手不是只在一个末帧成立；不据此声称绳结承载能力已验证。

**Window selection:** 保留这次短测试从起始基线、内部变化到末段响应的完整有效保存窗；不把同一次失触过程的载荷、接触与运动变化再拆成多条。

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### 同起点静止时接触持续

[event_6f249f3bac702b79ea47e14a3d3471b20ef6fd506902ce3764cba7e9de080d9a](events/event_6f249f3bac702b79ea47e14a3d3471b20ef6fd506902ce3764cba7e9de080d9a.json)

Run: `restart_robot_oblique_matched_hold_r6`; source samples: `[0, 55]`.

force_time_s: 61.99750000021031–63.372500000216874 s.

state_time_s: 61.99775000021031–63.372750000216875 s.

**Observed:** 同起点静止窗内右手保持两处接触，载荷约1.6N。

**Why retain:** 作为移动失触的必要控制；静止对照有区分作用，不是普通重复平稳段。

**Window selection:** 保留这次短测试从起始基线、内部变化到末段响应的完整有效保存窗；不把同一次失触过程的载荷、接触与运动变化再拆成多条。

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_elastomer__normal_N`, `left_robot__left_hand_left_middle_DP__normal_N`, `left_robot__left_hand_left_middle_elastomer__normal_N`, `left_robot__left_hand_left_thumb_DP__normal_N`, `left_robot__left_hand_left_thumb_MC__normal_N`, `left_robot__left_hand_left_thumb_PP__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_010__count`, `left_robot__on__rope_geom_010__normal_N`, `left_robot__on__rope_geom_011__count`, `left_robot__on__rope_geom_011__normal_N`, `left_robot__on__rope_geom_012__count`, `left_robot__on__rope_geom_012__normal_N`, `left_robot__on__rope_geom_014__count`, `left_robot__on__rope_geom_014__normal_N`, `left_robot__on__rope_geom_015__count`, `left_robot__on__rope_geom_015__normal_N`, `left_robot__on__rope_geom_051__count`, `left_robot__on__rope_geom_051__normal_N`, `left_robot__on__rope_geom_052__count`, `left_robot__on__rope_geom_052__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__rope_geom_001__count`, `right_robot__on__rope_geom_001__normal_N`, `right_robot__right_hand_right_middle_DP__normal_N`, `right_robot__right_hand_right_thumb_elastomer__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### restart_robot_upstream_lateral5_r6

[event_7237903a6128608f2754605b1346064fec525ae740f56212dd7982b627359dfd](events/event_7237903a6128608f2754605b1346064fec525ae740f56212dd7982b627359dfd.json)

Run: `restart_robot_upstream_lateral5_r6`; source samples: `[0, 63]`.

force_time_s: 36.800000000089995–38.375000000097515 s.

state_time_s: 36.800250000089996–38.375250000097516 s.

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_DP__normal_N`, `left_robot__left_hand_left_middle_DP__normal_N`, `left_robot__left_hand_left_middle_elastomer__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_001__count`, `left_robot__on__rope_geom_001__force_z_N`, `left_robot__on__rope_geom_001__normal_N`, `left_robot__on__rope_geom_002__count`, `left_robot__on__rope_geom_002__force_z_N`, `left_robot__on__rope_geom_002__normal_N`, `left_robot__on__rope_geom_003__count`, `left_robot__on__rope_geom_003__force_z_N`, `left_robot__on__rope_geom_003__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__end_proxy_b__count`, `right_robot__on__end_proxy_b__force_z_N`, `right_robot__on__end_proxy_b__normal_N`, `right_robot__on__rope_geom_059__count`, `right_robot__on__rope_geom_059__force_z_N`, `right_robot__on__rope_geom_059__normal_N`, `right_robot__on__rope_geom_060__count`, `right_robot__on__rope_geom_060__force_z_N`, `right_robot__on__rope_geom_060__normal_N`, `right_robot__on__rope_geom_061__count`, `right_robot__on__rope_geom_061__force_z_N`, `right_robot__on__rope_geom_061__normal_N`, `right_robot__on__rope_geom_062__count`, `right_robot__on__rope_geom_062__force_z_N`, `right_robot__on__rope_geom_062__normal_N`, `right_robot__on__rope_geom_063__count`, `right_robot__on__rope_geom_063__force_z_N`, `right_robot__on__rope_geom_063__normal_N`, `right_robot__right_hand_right_index_DP__normal_N`, `right_robot__right_hand_right_index_elastomer__normal_N`, `right_robot__right_hand_right_middle_DP__normal_N`, `right_robot__right_hand_right_middle_elastomer__normal_N`, `right_robot__right_hand_right_thumb_DP__normal_N`, `right_robot__right_hand_right_thumb_MC__normal_N`, `right_robot__right_hand_right_thumb_PP__normal_N`, `right_robot__right_hand_right_thumb_elastomer__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### 继续移动时再次失触并改变接触对象

[event_766859f991c019ce989a8605881bd38e43cb424adb3655ff929bbf1c8a30f5d1](events/event_766859f991c019ce989a8605881bd38e43cb424adb3655ff929bbf1c8a30f5d1.json)

Run: `restart_robot_oblique_second_prefix6_r6`; source samples: `[0, 55]`.

force_time_s: 63.89750000021938–65.27250000018978 s.

state_time_s: 63.89775000021938–65.27275000018977 s.

**Observed:** 后续窗右手接触数归零后恢复，左手也发生短暂整体失触；原材料接触并不一定恢复。

**Why retain:** 限制前一段局部保持的外推；保留关节超限作为可行性边界。

**Window selection:** 保留这次短测试从起始基线、内部变化到末段响应的完整有效保存窗；不把同一次失触过程的载荷、接触与运动变化再拆成多条。

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_hand_C_MC__normal_N`, `left_robot__left_hand_left_index_elastomer__normal_N`, `left_robot__left_hand_left_middle_DP__normal_N`, `left_robot__left_hand_left_middle_elastomer__normal_N`, `left_robot__left_hand_left_thumb_DP__normal_N`, `left_robot__left_hand_left_thumb_MC__normal_N`, `left_robot__left_hand_left_thumb_PP__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_007__count`, `left_robot__on__rope_geom_007__normal_N`, `left_robot__on__rope_geom_008__count`, `left_robot__on__rope_geom_008__normal_N`, `left_robot__on__rope_geom_009__count`, `left_robot__on__rope_geom_009__normal_N`, `left_robot__on__rope_geom_010__count`, `left_robot__on__rope_geom_010__normal_N`, `left_robot__on__rope_geom_051__count`, `left_robot__on__rope_geom_051__normal_N`, `left_robot__on__rope_geom_052__count`, `left_robot__on__rope_geom_052__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__rope_geom_000__count`, `right_robot__on__rope_geom_000__normal_N`, `right_robot__on__rope_geom_001__count`, `right_robot__on__rope_geom_001__normal_N`, `right_robot__on__rope_geom_002__count`, `right_robot__on__rope_geom_002__normal_N`, `right_robot__on__rope_geom_044__count`, `right_robot__on__rope_geom_044__normal_N`, `right_robot__on__rope_geom_045__count`, `right_robot__on__rope_geom_045__normal_N`, `right_robot__on__rope_geom_046__count`, `right_robot__on__rope_geom_046__normal_N`, `right_robot__on__rope_geom_051__count`, `right_robot__on__rope_geom_051__normal_N`, `right_robot__on__rope_geom_052__count`, `right_robot__on__rope_geom_052__normal_N`, `right_robot__on__rope_geom_053__count`, `right_robot__on__rope_geom_053__normal_N`, `right_robot__right_hand_right_hand_C_MC__normal_N`, `right_robot__right_hand_right_middle_DP__normal_N`, `right_robot__right_hand_right_pinky_DP__normal_N`, `right_robot__right_hand_right_pinky_MC__normal_N`, `right_robot__right_hand_right_pinky_MP__normal_N`, `right_robot__right_hand_right_pinky_elastomer__normal_N`, `right_robot__right_hand_right_thumb_elastomer__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### Recorded rope response during a fixed-target servo hold

[event_76afd02048bcb741f020bfe8e2cdce970098cd3043c8bd7972d134fcdda050b3](events/event_76afd02048bcb741f020bfe8e2cdce970098cd3043c8bd7972d134fcdda050b3.json)

Run: `restart_robot_strong_servo_hold_r6`; source samples: `[0, 19]`.

force_time_s: 23.40000000002601–23.87500000002828 s.

state_time_s: 23.400250000026013–23.87525000002828 s.

**Observed:** The complete half-second hold records changing native rope contact loads and material endpoint motion under the declared servo gains.

**Why retain:** Compare the actual material and support response from the same checkpoint instead of assuming a larger damping value improves retention.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_elastomer__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_002__count`, `left_robot__on__rope_geom_002__normal_N`, `left_robot__on__rope_geom_003__count`, `left_robot__on__rope_geom_003__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__rope_geom_061__count`, `right_robot__on__rope_geom_061__normal_N`, `right_robot__on__rope_geom_062__count`, `right_robot__on__rope_geom_062__normal_N`, `right_robot__on__rope_geom_063__count`, `right_robot__on__rope_geom_063__normal_N`, `right_robot__right_hand_right_middle_DP__normal_N`, `right_robot__right_hand_right_middle_elastomer__normal_N`, `right_robot__right_hand_right_thumb_DP__normal_N`, `right_robot__right_hand_right_thumb_elastomer__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- Derived geometry speed is interval finite difference, not instantaneous speed.
- Engineering servo model; no hardware validation. A single matched pair is not a repeatability study.

### restart_robot_upstream_axial5_r6

[event_789c3e0670b2d29122422f4cdc4bf7ee8dc998729e2a10e94847b42dcd9c9dfe](events/event_789c3e0670b2d29122422f4cdc4bf7ee8dc998729e2a10e94847b42dcd9c9dfe.json)

Run: `restart_robot_upstream_axial5_r6`; source samples: `[0, 63]`.

force_time_s: 36.800000000089995–38.375000000097515 s.

state_time_s: 36.800250000089996–38.375250000097516 s.

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_DP__normal_N`, `left_robot__left_hand_left_middle_DP__normal_N`, `left_robot__left_hand_left_middle_elastomer__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_000__count`, `left_robot__on__rope_geom_000__force_z_N`, `left_robot__on__rope_geom_000__normal_N`, `left_robot__on__rope_geom_001__count`, `left_robot__on__rope_geom_001__force_z_N`, `left_robot__on__rope_geom_001__normal_N`, `left_robot__on__rope_geom_002__count`, `left_robot__on__rope_geom_002__force_z_N`, `left_robot__on__rope_geom_002__normal_N`, `left_robot__on__rope_geom_003__count`, `left_robot__on__rope_geom_003__force_z_N`, `left_robot__on__rope_geom_003__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__rope_geom_059__count`, `right_robot__on__rope_geom_059__force_z_N`, `right_robot__on__rope_geom_059__normal_N`, `right_robot__on__rope_geom_060__count`, `right_robot__on__rope_geom_060__force_z_N`, `right_robot__on__rope_geom_060__normal_N`, `right_robot__on__rope_geom_061__count`, `right_robot__on__rope_geom_061__force_z_N`, `right_robot__on__rope_geom_061__normal_N`, `right_robot__on__rope_geom_062__count`, `right_robot__on__rope_geom_062__force_z_N`, `right_robot__on__rope_geom_062__normal_N`, `right_robot__on__rope_geom_063__count`, `right_robot__on__rope_geom_063__force_z_N`, `right_robot__on__rope_geom_063__normal_N`, `right_robot__right_hand_right_index_DP__normal_N`, `right_robot__right_hand_right_index_elastomer__normal_N`, `right_robot__right_hand_right_middle_DP__normal_N`, `right_robot__right_hand_right_middle_elastomer__normal_N`, `right_robot__right_hand_right_thumb_DP__normal_N`, `right_robot__right_hand_right_thumb_PP__normal_N`, `right_robot__right_hand_right_thumb_elastomer__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### restart_robot_lowered_right_withdraw_oct8_r6

[event_78c829f4d75e3d533ff45f5eff2960140cc0bfea60b08fcdf2c8df51f6e36c8c](events/event_78c829f4d75e3d533ff45f5eff2960140cc0bfea60b08fcdf2c8df51f6e36c8c.json)

Run: `restart_robot_lowered_right_withdraw_oct8_r6`; source samples: `[0, 105]`.

force_time_s: 109.92774999913382–112.55274999907175 s.

state_time_s: 109.92799999913382–112.55299999907174 s.

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_elastomer__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__end_proxy_a__count`, `left_robot__on__end_proxy_a__force_z_N`, `left_robot__on__end_proxy_a__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__rope_geom_051__count`, `right_robot__on__rope_geom_051__force_z_N`, `right_robot__on__rope_geom_051__normal_N`, `right_robot__on__rope_geom_054__count`, `right_robot__on__rope_geom_054__force_z_N`, `right_robot__on__rope_geom_054__normal_N`, `right_robot__on__rope_geom_056__count`, `right_robot__on__rope_geom_056__force_z_N`, `right_robot__on__rope_geom_056__normal_N`, `right_robot__right_hand_right_middle_PP__normal_N`, `right_robot__right_hand_right_pinky_MC__normal_N`, `right_robot__right_hand_right_pinky_elastomer__normal_N`, `right_robot__right_hand_right_ring_DP__normal_N`, `right_robot__right_hand_right_ring_MP__normal_N`, `right_robot__right_hand_right_ring_elastomer__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### 附加闭合后移动窗保持右手接触

[event_7bd3c7a29ed835115690cb9240622518a1e04d4e8524b9563e0014babc327d11](events/event_7bd3c7a29ed835115690cb9240622518a1e04d4e8524b9563e0014babc327d11.json)

Run: `restart_robot_oblique_preload2_feed_r6`; source samples: `[0, 75]`.

force_time_s: 61.99750000021031–63.87250000021926 s.

state_time_s: 61.99775000021031–63.87275000021926 s.

**Observed:** 右手接触数始终非零，法向载荷增大并保持；材料接触分布随过程改变。

**Why retain:** 对比原移动分支；附加闭合也增加准备时间，保留这个混杂。

**Window selection:** 保留这次短测试从起始基线、内部变化到末段响应的完整有效保存窗；不把同一次失触过程的载荷、接触与运动变化再拆成多条。

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_elastomer__normal_N`, `left_robot__left_hand_left_middle_DP__normal_N`, `left_robot__left_hand_left_middle_elastomer__normal_N`, `left_robot__left_hand_left_thumb_DP__normal_N`, `left_robot__left_hand_left_thumb_MC__normal_N`, `left_robot__left_hand_left_thumb_PP__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_009__count`, `left_robot__on__rope_geom_009__normal_N`, `left_robot__on__rope_geom_010__count`, `left_robot__on__rope_geom_010__normal_N`, `left_robot__on__rope_geom_011__count`, `left_robot__on__rope_geom_011__normal_N`, `left_robot__on__rope_geom_012__count`, `left_robot__on__rope_geom_012__normal_N`, `left_robot__on__rope_geom_014__count`, `left_robot__on__rope_geom_014__normal_N`, `left_robot__on__rope_geom_015__count`, `left_robot__on__rope_geom_015__normal_N`, `left_robot__on__rope_geom_051__count`, `left_robot__on__rope_geom_051__normal_N`, `left_robot__on__rope_geom_052__count`, `left_robot__on__rope_geom_052__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__rope_geom_000__count`, `right_robot__on__rope_geom_000__normal_N`, `right_robot__on__rope_geom_001__count`, `right_robot__on__rope_geom_001__normal_N`, `right_robot__on__rope_geom_002__count`, `right_robot__on__rope_geom_002__normal_N`, `right_robot__right_hand_right_middle_DP__normal_N`, `right_robot__right_hand_right_middle_elastomer__normal_N`, `right_robot__right_hand_right_thumb_DP__normal_N`, `right_robot__right_hand_right_thumb_elastomer__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### 移动期间右手间歇失触并最终持续失触

[event_85725d60ed0e62282e6e30f6502699c68a3f81dba123c72b5259cc72c4a450be](events/event_85725d60ed0e62282e6e30f6502699c68a3f81dba123c72b5259cc72c4a450be.json)

Run: `restart_robot_oblique_actual_prefix6_r6`; source samples: `[0, 55]`.

force_time_s: 61.99750000021031–63.372500000216874 s.

state_time_s: 61.99775000021031–63.372750000216875 s.

**Observed:** 右手接触数多次归零与恢复，窗末持续为零；左手仍接触绳索。

**Why retain:** 与同状态静止和预紧分支比较动态保持能力。

**Window selection:** 保留这次短测试从起始基线、内部变化到末段响应的完整有效保存窗；不把同一次失触过程的载荷、接触与运动变化再拆成多条。

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_elastomer__normal_N`, `left_robot__left_hand_left_middle_DP__normal_N`, `left_robot__left_hand_left_middle_elastomer__normal_N`, `left_robot__left_hand_left_thumb_DP__normal_N`, `left_robot__left_hand_left_thumb_MC__normal_N`, `left_robot__left_hand_left_thumb_PP__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_010__count`, `left_robot__on__rope_geom_010__normal_N`, `left_robot__on__rope_geom_011__count`, `left_robot__on__rope_geom_011__normal_N`, `left_robot__on__rope_geom_012__count`, `left_robot__on__rope_geom_012__normal_N`, `left_robot__on__rope_geom_014__count`, `left_robot__on__rope_geom_014__normal_N`, `left_robot__on__rope_geom_015__count`, `left_robot__on__rope_geom_015__normal_N`, `left_robot__on__rope_geom_051__count`, `left_robot__on__rope_geom_051__normal_N`, `left_robot__on__rope_geom_052__count`, `left_robot__on__rope_geom_052__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__rope_geom_001__count`, `right_robot__on__rope_geom_001__normal_N`, `right_robot__on__rope_geom_002__count`, `right_robot__on__rope_geom_002__normal_N`, `right_robot__on__rope_geom_003__count`, `right_robot__on__rope_geom_003__normal_N`, `right_robot__right_hand_right_middle_DP__normal_N`, `right_robot__right_hand_right_thumb_DP__normal_N`, `right_robot__right_hand_right_thumb_elastomer__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### restart_robot_half_loop_slack4_oct7_r6

[event_987c8ea1face74c47bad84c2e206d8ea9ab39dacef202bcb19a0bdc91d0080a0](events/event_987c8ea1face74c47bad84c2e206d8ea9ab39dacef202bcb19a0bdc91d0080a0.json)

Run: `restart_robot_half_loop_slack4_oct7_r6`; source samples: `[0, 71]`.

force_time_s: 66.96075000014986–68.73575000010788 s.

state_time_s: 66.96100000014985–68.73600000010788 s.

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_DP__normal_N`, `left_robot__left_hand_left_index_elastomer__normal_N`, `left_robot__left_hand_left_middle_DP__normal_N`, `left_robot__left_hand_left_middle_elastomer__normal_N`, `left_robot__left_hand_left_thumb_DP__normal_N`, `left_robot__left_hand_left_thumb_MC__normal_N`, `left_robot__left_hand_left_thumb_PP__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_010__count`, `left_robot__on__rope_geom_010__force_z_N`, `left_robot__on__rope_geom_010__normal_N`, `left_robot__on__rope_geom_011__count`, `left_robot__on__rope_geom_011__force_z_N`, `left_robot__on__rope_geom_011__normal_N`, `left_robot__on__rope_geom_012__count`, `left_robot__on__rope_geom_012__force_z_N`, `left_robot__on__rope_geom_012__normal_N`, `left_robot__on__rope_geom_014__count`, `left_robot__on__rope_geom_014__force_z_N`, `left_robot__on__rope_geom_014__normal_N`, `left_robot__on__rope_geom_015__count`, `left_robot__on__rope_geom_015__force_z_N`, `left_robot__on__rope_geom_015__normal_N`, `left_robot__on__rope_geom_051__count`, `left_robot__on__rope_geom_051__force_z_N`, `left_robot__on__rope_geom_051__normal_N`, `left_robot__on__rope_geom_052__count`, `left_robot__on__rope_geom_052__force_z_N`, `left_robot__on__rope_geom_052__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__rope_geom_000__count`, `right_robot__on__rope_geom_000__force_z_N`, `right_robot__on__rope_geom_000__normal_N`, `right_robot__on__rope_geom_001__count`, `right_robot__on__rope_geom_001__force_z_N`, `right_robot__on__rope_geom_001__normal_N`, `right_robot__on__rope_geom_002__count`, `right_robot__on__rope_geom_002__force_z_N`, `right_robot__on__rope_geom_002__normal_N`, `right_robot__on__rope_geom_003__count`, `right_robot__on__rope_geom_003__force_z_N`, `right_robot__on__rope_geom_003__normal_N`, `right_robot__on__rope_geom_004__count`, `right_robot__on__rope_geom_004__force_z_N`, `right_robot__on__rope_geom_004__normal_N`, `right_robot__on__rope_geom_005__count`, `right_robot__on__rope_geom_005__force_z_N`, `right_robot__on__rope_geom_005__normal_N`, `right_robot__right_hand_right_index_elastomer__normal_N`, `right_robot__right_hand_right_pinky_PP__normal_N`, `right_robot__right_hand_right_thumb_DP__normal_N`, `right_robot__right_hand_right_thumb_elastomer__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### restart_robot_intermediate_pitch_descent_oct8_r6

[event_a16bd5f2691a946612b5cc81eb86aa461864a665f4b9b80f23a0f376f99d08e5](events/event_a16bd5f2691a946612b5cc81eb86aa461864a665f4b9b80f23a0f376f99d08e5.json)

Run: `restart_robot_intermediate_pitch_descent_oct8_r6`; source samples: `[0, 119]`.

force_time_s: 105.37774999924142–108.35274999917107 s.

state_time_s: 105.37799999924141–108.35299999917106 s.

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_elastomer__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__end_proxy_a__count`, `left_robot__on__end_proxy_a__force_z_N`, `left_robot__on__end_proxy_a__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__rope_geom_009__count`, `right_robot__on__rope_geom_009__force_z_N`, `right_robot__on__rope_geom_009__normal_N`, `right_robot__on__rope_geom_047__count`, `right_robot__on__rope_geom_047__force_z_N`, `right_robot__on__rope_geom_047__normal_N`, `right_robot__on__rope_geom_048__count`, `right_robot__on__rope_geom_048__force_z_N`, `right_robot__on__rope_geom_048__normal_N`, `right_robot__on__rope_geom_049__count`, `right_robot__on__rope_geom_049__force_z_N`, `right_robot__on__rope_geom_049__normal_N`, `right_robot__on__rope_geom_050__count`, `right_robot__on__rope_geom_050__force_z_N`, `right_robot__on__rope_geom_050__normal_N`, `right_robot__on__rope_geom_051__count`, `right_robot__on__rope_geom_051__force_z_N`, `right_robot__on__rope_geom_051__normal_N`, `right_robot__on__rope_geom_052__count`, `right_robot__on__rope_geom_052__force_z_N`, `right_robot__on__rope_geom_052__normal_N`, `right_robot__on__rope_geom_053__count`, `right_robot__on__rope_geom_053__force_z_N`, `right_robot__on__rope_geom_053__normal_N`, `right_robot__on__rope_geom_054__count`, `right_robot__on__rope_geom_054__force_z_N`, `right_robot__on__rope_geom_054__normal_N`, `right_robot__right_hand_right_middle_MP__normal_N`, `right_robot__right_hand_right_middle_PP__normal_N`, `right_robot__right_hand_right_pinky_MC__normal_N`, `right_robot__right_hand_right_ring_MP__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### 已有接触的末状态在静止窗迅速失触

[event_a2e2c82f401fbff1d5e0304734293f5834da9e2d781781692d985d285acd5048](events/event_a2e2c82f401fbff1d5e0304734293f5834da9e2d781781692d985d285acd5048.json)

Run: `restart_robot_under75_after16_hold_oct7_r6`; source samples: `[0, 67]`.

force_time_s: 73.01650000000666–74.69149999996705 s.

state_time_s: 73.01675000000665–74.69174999996704 s.

**Observed:** 右手从8处接触、约15.5N开始，0.25秒首次接触归零，之后短暂恢复又丢失。

**Why retain:** 说明末帧接触或较大法向载荷不能代替后续保持检查；这是另一个预紧分支的续跑，不是minrotation的后续。

**Window selection:** 保留这次短测试从起始基线、内部变化到末段响应的完整有效保存窗；不把同一次失触过程的载荷、接触与运动变化再拆成多条。

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_DP__normal_N`, `left_robot__left_hand_left_index_elastomer__normal_N`, `left_robot__left_hand_left_middle_DP__normal_N`, `left_robot__left_hand_left_middle_elastomer__normal_N`, `left_robot__left_hand_left_thumb_DP__normal_N`, `left_robot__left_hand_left_thumb_MC__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_012__count`, `left_robot__on__rope_geom_012__normal_N`, `left_robot__on__rope_geom_013__count`, `left_robot__on__rope_geom_013__normal_N`, `left_robot__on__rope_geom_014__count`, `left_robot__on__rope_geom_014__normal_N`, `left_robot__on__rope_geom_051__count`, `left_robot__on__rope_geom_051__normal_N`, `left_robot__on__rope_geom_052__count`, `left_robot__on__rope_geom_052__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__rope_geom_000__count`, `right_robot__on__rope_geom_000__normal_N`, `right_robot__on__rope_geom_001__count`, `right_robot__on__rope_geom_001__normal_N`, `right_robot__on__rope_geom_002__count`, `right_robot__on__rope_geom_002__normal_N`, `right_robot__on__rope_geom_003__count`, `right_robot__on__rope_geom_003__normal_N`, `right_robot__on__rope_geom_004__count`, `right_robot__on__rope_geom_004__normal_N`, `right_robot__on__rope_geom_006__count`, `right_robot__on__rope_geom_006__normal_N`, `right_robot__on__rope_geom_007__count`, `right_robot__on__rope_geom_007__normal_N`, `right_robot__right_hand_right_index_elastomer__normal_N`, `right_robot__right_hand_right_pinky_MC__normal_N`, `right_robot__right_hand_right_ring_PP__normal_N`, `right_robot__right_hand_right_thumb_DP__normal_N`, `right_robot__right_hand_right_thumb_elastomer__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### 进一步进给末端右手失触

[event_b138fc1663a5ee341a58cdadb03991d3b33312c124258b95bdf657b87267cbc0](events/event_b138fc1663a5ee341a58cdadb03991d3b33312c124258b95bdf657b87267cbc0.json)

Run: `restart_robot_under75_actual_feed16_oct7_r6`; source samples: `[0, 67]`.

force_time_s: 70.41650000006814–72.09150000002853 s.

state_time_s: 70.41675000006813–72.09175000002853 s.

**Observed:** 右手在窗末从有接触变为无接触，左手仍承担接触。

**Why retain:** 与同检查点修改运动路径和时序的分支比较；不能只解释为一个姿态角因素。

**Window selection:** 保留这次短测试从起始基线、内部变化到末段响应的完整有效保存窗；不把同一次失触过程的载荷、接触与运动变化再拆成多条。

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_DP__normal_N`, `left_robot__left_hand_left_index_elastomer__normal_N`, `left_robot__left_hand_left_middle_DP__normal_N`, `left_robot__left_hand_left_middle_elastomer__normal_N`, `left_robot__left_hand_left_thumb_DP__normal_N`, `left_robot__left_hand_left_thumb_MC__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_012__count`, `left_robot__on__rope_geom_012__normal_N`, `left_robot__on__rope_geom_013__count`, `left_robot__on__rope_geom_013__normal_N`, `left_robot__on__rope_geom_051__count`, `left_robot__on__rope_geom_051__normal_N`, `left_robot__on__rope_geom_052__count`, `left_robot__on__rope_geom_052__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__rope_geom_000__count`, `right_robot__on__rope_geom_000__normal_N`, `right_robot__on__rope_geom_001__count`, `right_robot__on__rope_geom_001__normal_N`, `right_robot__on__rope_geom_002__count`, `right_robot__on__rope_geom_002__normal_N`, `right_robot__on__rope_geom_004__count`, `right_robot__on__rope_geom_004__normal_N`, `right_robot__right_hand_right_index_elastomer__normal_N`, `right_robot__right_hand_right_ring_PP__normal_N`, `right_robot__right_hand_right_thumb_DP__normal_N`, `right_robot__right_hand_right_thumb_elastomer__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### 右手接近期间左手同一材料支路卸载

[event_b2f9d48719f1965e97204eaf157acb716eda3e4bc5fb368cbb0e6196ff275ad0](events/event_b2f9d48719f1965e97204eaf157acb716eda3e4bc5fb368cbb0e6196ff275ad0.json)

Run: `restart_robot_upstream10_right_acquire_feed_r6`; source samples: `[0, 183]`.

force_time_s: 56.463500000183885–61.03850000020573 s.

state_time_s: 56.463750000183886–61.03875000020573 s.

**Observed:** 材料51和52的左手支撑消失，左手仍接触另一材料区域；右手随后取得绳接触。

**Why retain:** 与同检查点静止控制的共同时间前缀比较，避免把同时发生当成原因。

**Window selection:** 保留这次短测试从起始基线、内部变化到末段响应的完整有效保存窗；不把同一次失触过程的载荷、接触与运动变化再拆成多条。

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_DP__normal_N`, `left_robot__left_hand_left_index_elastomer__normal_N`, `left_robot__left_hand_left_middle_DP__normal_N`, `left_robot__left_hand_left_middle_elastomer__normal_N`, `left_robot__left_hand_left_thumb_DP__normal_N`, `left_robot__left_hand_left_thumb_MC__normal_N`, `left_robot__left_hand_left_thumb_PP__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_010__count`, `left_robot__on__rope_geom_010__normal_N`, `left_robot__on__rope_geom_011__count`, `left_robot__on__rope_geom_011__normal_N`, `left_robot__on__rope_geom_012__count`, `left_robot__on__rope_geom_012__normal_N`, `left_robot__on__rope_geom_014__count`, `left_robot__on__rope_geom_014__normal_N`, `left_robot__on__rope_geom_015__count`, `left_robot__on__rope_geom_015__normal_N`, `left_robot__on__rope_geom_051__count`, `left_robot__on__rope_geom_051__normal_N`, `left_robot__on__rope_geom_052__count`, `left_robot__on__rope_geom_052__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__rope_geom_005__count`, `right_robot__on__rope_geom_005__normal_N`, `right_robot__on__rope_geom_006__count`, `right_robot__on__rope_geom_006__normal_N`, `right_robot__on__rope_geom_007__count`, `right_robot__on__rope_geom_007__normal_N`, `right_robot__right_hand_right_middle_DP__normal_N`, `right_robot__right_hand_right_middle_elastomer__normal_N`, `right_robot__right_hand_right_thumb_DP__normal_N`, `right_robot__right_hand_right_thumb_elastomer__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### 最后一只手松开并由桌面继续承载

[event_b34f13ca1834998cac8e2c4105563a6119438871f9ff6223f18de3c4f7b24898](events/event_b34f13ca1834998cac8e2c4105563a6119438871f9ff6223f18de3c4f7b24898.json)

Run: `restart_robot_final_left_release_oct8_r6`; source samples: `[0, 55]`.

force_time_s: 112.57774999907116–113.95274999903864 s.

state_time_s: 112.57799999907115–113.95299999903864 s.

**Observed:** 左手接触消失后双手都无绳接触，桌面对绳的向上合力仍存在。

**Why retain:** 与非计划失持区分；从动作意图与后续支撑判断，不能把所有失触都叫失败。

**Window selection:** 保留这次短测试从起始基线、内部变化到末段响应的完整有效保存窗；不把同一次失触过程的载荷、接触与运动变化再拆成多条。

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_elastomer__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__end_proxy_a__count`, `left_robot__on__end_proxy_a__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### 修改运动计划后的进给及保持

[event_c02824277e946b0d4f9e04f46c3cadf48b9bd91c536e7894974855fb05dc15d7](events/event_c02824277e946b0d4f9e04f46c3cadf48b9bd91c536e7894974855fb05dc15d7.json)

Run: `restart_robot_under75_minrotation_feed_oct7_r6`; source samples: `[0, 127]`.

force_time_s: 70.41650000006814–73.59149999999306 s.

state_time_s: 70.41675000006813–73.59174999999306 s.

**Observed:** 右手接触在整个移动与随后保持窗持续存在，法向载荷保持非零。

**Why retain:** 记录修改计划后的局部保持；路径、时序与姿态共同改变。

**Window selection:** 保留这次短测试从起始基线、内部变化到末段响应的完整有效保存窗；不把同一次失触过程的载荷、接触与运动变化再拆成多条。

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_hand_C_MC__normal_N`, `left_robot__left_hand_left_index_elastomer__normal_N`, `left_robot__left_hand_left_middle_DP__normal_N`, `left_robot__left_hand_left_middle_elastomer__normal_N`, `left_robot__left_hand_left_thumb_DP__normal_N`, `left_robot__left_hand_left_thumb_MC__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_010__count`, `left_robot__on__rope_geom_010__normal_N`, `left_robot__on__rope_geom_011__count`, `left_robot__on__rope_geom_011__normal_N`, `left_robot__on__rope_geom_012__count`, `left_robot__on__rope_geom_012__normal_N`, `left_robot__on__rope_geom_013__count`, `left_robot__on__rope_geom_013__normal_N`, `left_robot__on__rope_geom_051__count`, `left_robot__on__rope_geom_051__normal_N`, `left_robot__on__rope_geom_052__count`, `left_robot__on__rope_geom_052__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__rope_geom_000__count`, `right_robot__on__rope_geom_000__normal_N`, `right_robot__on__rope_geom_001__count`, `right_robot__on__rope_geom_001__normal_N`, `right_robot__on__rope_geom_002__count`, `right_robot__on__rope_geom_002__normal_N`, `right_robot__on__rope_geom_003__count`, `right_robot__on__rope_geom_003__normal_N`, `right_robot__on__rope_geom_004__count`, `right_robot__on__rope_geom_004__normal_N`, `right_robot__right_hand_right_index_elastomer__normal_N`, `right_robot__right_hand_right_pinky_MP__normal_N`, `right_robot__right_hand_right_pinky_PP__normal_N`, `right_robot__right_hand_right_ring_PP__normal_N`, `right_robot__right_hand_right_thumb_DP__normal_N`, `right_robot__right_hand_right_thumb_elastomer__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### restart_robot_intermediate_table_descent_oct8_r6

[event_d589ce939e062bcf52ea19156cb05a0f7a1e70b7c148322fa9c90765cc0467ca](events/event_d589ce939e062bcf52ea19156cb05a0f7a1e70b7c148322fa9c90765cc0467ca.json)

Run: `restart_robot_intermediate_table_descent_oct8_r6`; source samples: `[0, 119]`.

force_time_s: 105.37774999924142–108.35274999917107 s.

state_time_s: 105.37799999924141–108.35299999917106 s.

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_elastomer__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__end_proxy_a__count`, `left_robot__on__end_proxy_a__force_z_N`, `left_robot__on__end_proxy_a__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__rope_geom_047__count`, `right_robot__on__rope_geom_047__force_z_N`, `right_robot__on__rope_geom_047__normal_N`, `right_robot__on__rope_geom_048__count`, `right_robot__on__rope_geom_048__force_z_N`, `right_robot__on__rope_geom_048__normal_N`, `right_robot__on__rope_geom_049__count`, `right_robot__on__rope_geom_049__force_z_N`, `right_robot__on__rope_geom_049__normal_N`, `right_robot__on__rope_geom_050__count`, `right_robot__on__rope_geom_050__force_z_N`, `right_robot__on__rope_geom_050__normal_N`, `right_robot__on__rope_geom_051__count`, `right_robot__on__rope_geom_051__force_z_N`, `right_robot__on__rope_geom_051__normal_N`, `right_robot__on__rope_geom_052__count`, `right_robot__on__rope_geom_052__force_z_N`, `right_robot__on__rope_geom_052__normal_N`, `right_robot__on__rope_geom_053__count`, `right_robot__on__rope_geom_053__force_z_N`, `right_robot__on__rope_geom_053__normal_N`, `right_robot__on__rope_geom_054__count`, `right_robot__on__rope_geom_054__force_z_N`, `right_robot__on__rope_geom_054__normal_N`, `right_robot__right_hand_right_middle_MP__normal_N`, `right_robot__right_hand_right_middle_PP__normal_N`, `right_robot__right_hand_right_pinky_MC__normal_N`, `right_robot__right_hand_right_ring_MP__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### 重定位并重新抬升后的静止保持

[event_e81403d85d04e167b04a78e2cdce541ed514a0c461c9f7b0bfaafae7a9191853](events/event_e81403d85d04e167b04a78e2cdce541ed514a0c461c9f7b0bfaafae7a9191853.json)

Run: `restart_robot_upstream10_centered_hold_r6`; source samples: `[0, 91]`.

force_time_s: 57.06350000018675–59.33850000019761 s.

state_time_s: 57.06375000018675–59.338750000197614 s.

**Observed:** 左手在整个保持窗继续接触两组材料区域，材料51和52法向载荷持续非零。

**Why retain:** 与早先静止失效比较；起点经过重定位与重走抬升，不能称相同起点单因素控制。

**Window selection:** 保留这次短测试从起始基线、内部变化到末段响应的完整有效保存窗；不把同一次失触过程的载荷、接触与运动变化再拆成多条。

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_elastomer__normal_N`, `left_robot__left_hand_left_middle_DP__normal_N`, `left_robot__left_hand_left_middle_elastomer__normal_N`, `left_robot__left_hand_left_thumb_DP__normal_N`, `left_robot__left_hand_left_thumb_MC__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_010__count`, `left_robot__on__rope_geom_010__normal_N`, `left_robot__on__rope_geom_011__count`, `left_robot__on__rope_geom_011__normal_N`, `left_robot__on__rope_geom_012__count`, `left_robot__on__rope_geom_012__normal_N`, `left_robot__on__rope_geom_014__count`, `left_robot__on__rope_geom_014__normal_N`, `left_robot__on__rope_geom_015__count`, `left_robot__on__rope_geom_015__normal_N`, `left_robot__on__rope_geom_051__count`, `left_robot__on__rope_geom_051__normal_N`, `left_robot__on__rope_geom_052__count`, `left_robot__on__rope_geom_052__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### restart_robot_upstream_lateral_turn5_r6

[event_ee2465a8e3d6296bf5000074f2adb57b1472d0986b883699b66cdf3bb3d5f40b](events/event_ee2465a8e3d6296bf5000074f2adb57b1472d0986b883699b66cdf3bb3d5f40b.json)

Run: `restart_robot_upstream_lateral_turn5_r6`; source samples: `[0, 87]`.

force_time_s: 36.800000000089995–38.97500000010038 s.

state_time_s: 36.800250000089996–38.97525000010038 s.

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_DP__normal_N`, `left_robot__left_hand_left_middle_DP__normal_N`, `left_robot__left_hand_left_middle_elastomer__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_001__count`, `left_robot__on__rope_geom_001__force_z_N`, `left_robot__on__rope_geom_001__normal_N`, `left_robot__on__rope_geom_002__count`, `left_robot__on__rope_geom_002__force_z_N`, `left_robot__on__rope_geom_002__normal_N`, `left_robot__on__rope_geom_003__count`, `left_robot__on__rope_geom_003__force_z_N`, `left_robot__on__rope_geom_003__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__end_proxy_b__count`, `right_robot__on__end_proxy_b__force_z_N`, `right_robot__on__end_proxy_b__normal_N`, `right_robot__on__rope_geom_059__count`, `right_robot__on__rope_geom_059__force_z_N`, `right_robot__on__rope_geom_059__normal_N`, `right_robot__on__rope_geom_060__count`, `right_robot__on__rope_geom_060__force_z_N`, `right_robot__on__rope_geom_060__normal_N`, `right_robot__on__rope_geom_061__count`, `right_robot__on__rope_geom_061__force_z_N`, `right_robot__on__rope_geom_061__normal_N`, `right_robot__on__rope_geom_062__count`, `right_robot__on__rope_geom_062__force_z_N`, `right_robot__on__rope_geom_062__normal_N`, `right_robot__on__rope_geom_063__count`, `right_robot__on__rope_geom_063__force_z_N`, `right_robot__on__rope_geom_063__normal_N`, `right_robot__right_hand_right_index_DP__normal_N`, `right_robot__right_hand_right_index_elastomer__normal_N`, `right_robot__right_hand_right_middle_DP__normal_N`, `right_robot__right_hand_right_middle_elastomer__normal_N`, `right_robot__right_hand_right_thumb_DP__normal_N`, `right_robot__right_hand_right_thumb_MC__normal_N`, `right_robot__right_hand_right_thumb_PP__normal_N`, `right_robot__right_hand_right_thumb_elastomer__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### 交叉下降期间左手接触终止

[event_f5c4b8cf17e7e680ce06934f67af6c5b66bf3f0a8a7f0a2f9ef7734ba66c570a](events/event_f5c4b8cf17e7e680ce06934f67af6c5b66bf3f0a8a7f0a2f9ef7734ba66c570a.json)

Run: `restart_robot_cradled_crossing_finish_r6`; source samples: `[0, 75]`.

force_time_s: 33.70000000007519–35.575000000084145 s.

state_time_s: 33.700250000075194–35.57525000008415 s.

**Observed:** 左手从8处绳接触变为0，另一手仍有接触；保留完整下降窗与失触后响应。

**Why retain:** 与经预紧及路径调整后的下降窗比较；存在小幅关节超限，不能单独归因。

**Window selection:** 保留这次短测试从起始基线、内部变化到末段响应的完整有效保存窗；不把同一次失触过程的载荷、接触与运动变化再拆成多条。

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_DP__normal_N`, `left_robot__left_hand_left_middle_DP__normal_N`, `left_robot__left_hand_left_middle_elastomer__normal_N`, `left_robot__left_hand_left_thumb_DP__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_000__count`, `left_robot__on__rope_geom_000__normal_N`, `left_robot__on__rope_geom_001__count`, `left_robot__on__rope_geom_001__normal_N`, `left_robot__on__rope_geom_002__count`, `left_robot__on__rope_geom_002__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__end_proxy_b__count`, `right_robot__on__end_proxy_b__normal_N`, `right_robot__on__rope_geom_059__count`, `right_robot__on__rope_geom_059__normal_N`, `right_robot__on__rope_geom_060__count`, `right_robot__on__rope_geom_060__normal_N`, `right_robot__on__rope_geom_061__count`, `right_robot__on__rope_geom_061__normal_N`, `right_robot__on__rope_geom_062__count`, `right_robot__on__rope_geom_062__normal_N`, `right_robot__on__rope_geom_063__count`, `right_robot__on__rope_geom_063__normal_N`, `right_robot__right_hand_right_index_DP__normal_N`, `right_robot__right_hand_right_index_elastomer__normal_N`, `right_robot__right_hand_right_middle_DP__normal_N`, `right_robot__right_hand_right_middle_MP__normal_N`, `right_robot__right_hand_right_middle_elastomer__normal_N`, `right_robot__right_hand_right_thumb_DP__normal_N`, `right_robot__right_hand_right_thumb_MC__normal_N`, `right_robot__right_hand_right_thumb_PP__normal_N`, `right_robot__right_hand_right_thumb_elastomer__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

### restart_robot_upstream_hold_control_r6

[event_f70c654ee52313f9f40bae5b4b3e406dbab465fc0eb9a4b76c1d52000c7b4445](events/event_f70c654ee52313f9f40bae5b4b3e406dbab465fc0eb9a4b76c1d52000c7b4445.json)

Run: `restart_robot_upstream_hold_control_r6`; source samples: `[0, 63]`.

force_time_s: 36.800000000089995–38.375000000097515 s.

state_time_s: 36.800250000089996–38.375250000097516 s.

Channels: `left_robot__center_x_m`, `left_robot__center_y_m`, `left_robot__center_z_m`, `left_robot__count`, `left_robot__force_z_N`, `left_robot__left_hand_left_index_DP__normal_N`, `left_robot__left_hand_left_middle_DP__normal_N`, `left_robot__left_hand_left_middle_elastomer__normal_N`, `left_robot__left_hand_left_thumb_elastomer__normal_N`, `left_robot__normal_N`, `left_robot__on__rope_geom_001__count`, `left_robot__on__rope_geom_001__force_z_N`, `left_robot__on__rope_geom_001__normal_N`, `left_robot__on__rope_geom_002__count`, `left_robot__on__rope_geom_002__force_z_N`, `left_robot__on__rope_geom_002__normal_N`, `left_robot__on__rope_geom_003__count`, `left_robot__on__rope_geom_003__force_z_N`, `left_robot__on__rope_geom_003__normal_N`, `max_centerline_speed_m_s`, `node0_x_m`, `node0_y_m`, `node0_z_m`, `nodeLast_x_m`, `nodeLast_y_m`, `nodeLast_z_m`, `right_robot__center_x_m`, `right_robot__center_y_m`, `right_robot__center_z_m`, `right_robot__count`, `right_robot__force_z_N`, `right_robot__normal_N`, `right_robot__on__rope_geom_059__count`, `right_robot__on__rope_geom_059__force_z_N`, `right_robot__on__rope_geom_059__normal_N`, `right_robot__on__rope_geom_060__count`, `right_robot__on__rope_geom_060__force_z_N`, `right_robot__on__rope_geom_060__normal_N`, `right_robot__on__rope_geom_061__count`, `right_robot__on__rope_geom_061__force_z_N`, `right_robot__on__rope_geom_061__normal_N`, `right_robot__on__rope_geom_062__count`, `right_robot__on__rope_geom_062__force_z_N`, `right_robot__on__rope_geom_062__normal_N`, `right_robot__on__rope_geom_063__count`, `right_robot__on__rope_geom_063__force_z_N`, `right_robot__on__rope_geom_063__normal_N`, `right_robot__right_hand_right_index_DP__normal_N`, `right_robot__right_hand_right_index_elastomer__normal_N`, `right_robot__right_hand_right_middle_DP__normal_N`, `right_robot__right_hand_right_middle_elastomer__normal_N`, `right_robot__right_hand_right_thumb_DP__normal_N`, `right_robot__right_hand_right_thumb_PP__normal_N`, `right_robot__right_hand_right_thumb_elastomer__normal_N`, `system_actuator_W`, `system_kinetic_J`, `system_potential_J`, `table__center_x_m`, `table__center_y_m`, `table__center_z_m`, `table__count`, `table__force_z_N`, `table__normal_N`

Limitations:

- This is saved engineering simulation, not robot hardware measurement.
- Only saved approximately 40 Hz contacts are observed; do not infer exact continuous transition times. State and force clocks differ; use the supplied clocks.
- Projection omits full generalized DOFs, joint torques, full centerline, per-contact vectors and exact relative FK. Original sources and hashes are in the projection file.
- Contact position is load-weighted world centroid and can jump when contact identity changes; it is not material slip or finger-relative motion.
- Normal load is not net support force. Use signed force_z_N for vertical force on rope. Contact count can remain positive with zero load.
- Native energies are whole-model; custom elastic plugin energy coverage is unverified. Actuator power is not electrical power.
- No direct stress, contact patch pressure, frictional slip speed or whole-knot topology measurement is supplied.
- These runs are researcher-selected after a complete registry and saved-trace audit; selection is not independent scientific blinding.
- Node endpoint world positions are material centerline points, not a finite end-cap surface or clearance from loop.

## Unassigned evidence and method

Primary-agent synthesis after full-history inventory and all saved result/diagnostic screening; selected physical episodes, failures and model boundaries reviewed, not a summary of the final video alone. Historical reports and full supplied sequences remain independently available. No new physics; rejected and unconverged steps are not observations of accepted states. These are candidate experiences, not automatically adopted scientific or hardware results. Empty physical_conditions does not imply universal validity.

- event_b2f9d48719f1965e97204eaf157acb716eda3e4bc5fb368cbb0e6196ff275ad0: Retained for historical comparison or model/release boundary; not independent evidence for an additional distinct transferable lesson.
- event_f5c4b8cf17e7e680ce06934f67af6c5b66bf3f0a8a7f0a2f9ef7734ba66c570a: Retained for historical comparison or model/release boundary; not independent evidence for an additional distinct transferable lesson.
