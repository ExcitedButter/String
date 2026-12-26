# Rope manipulation and physical interaction records

The [interactive view](index.html) presents 27 selected Events and six candidate Schemas. Open the page locally to inspect the channels. English descriptions summarize the observations and their limits. The linked JSON files preserve the original language, values and identifiers.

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

### Check which material region the hand holds after contact returns

`schema_contact_identity` · candidate experience

[This Schema JSON](schemas/schema_contact_identity.json)

A hand can sustain or regain aggregate contact or load while losing the original patch. Contact with another rope segment can account for the apparent recovery.

**Use:** When a task needs a specific region, check that region and the supporting part of the hand before treating the grasp as retained. A recovery in aggregate contact warrants inspection. Allow a change of region when the task calls for feeding the rope or deliberately changing grips.

**Limits:** Contact at a material region alone cannot establish a slip-free grip, successful threading or knot topology. Inspect relative geometry and task measures too.

**Observed scope:** The second oblique advance, samples 0–55, and the low-rotation feed, samples 0–127, on the same rope show that aggregate and regional contact can disagree.

Evidence:

- support: In the second oblique advance, right-hand contacts fall to zero at sample 24 and recover to eight at 34. At the end the total is three. Original region 001 has zero contacts and new region 044 has one. A joint-limit violation restricts interpretation of this movement.
  - [right_robot__count](events/event_766859f991c019ce989a8605881bd38e43cb424adb3655ff929bbf1c8a30f5d1.json): samples 24–24, first = 0.
  - [right_robot__count](events/event_766859f991c019ce989a8605881bd38e43cb424adb3655ff929bbf1c8a30f5d1.json): samples 34–34, first = 8.
  - [right_robot__count](events/event_766859f991c019ce989a8605881bd38e43cb424adb3655ff929bbf1c8a30f5d1.json): samples 0–55, last = 3.
  - [right_robot__on__rope_geom_001__count](events/event_766859f991c019ce989a8605881bd38e43cb424adb3655ff929bbf1c8a30f5d1.json): samples 0–55, last = 0.
  - [right_robot__on__rope_geom_044__count](events/event_766859f991c019ce989a8605881bd38e43cb424adb3655ff929bbf1c8a30f5d1.json): samples 0–55, last = 1.
- support: In the low-rotation feed, the left hand keeps at least ten contacts and ends with substantial total normal load. Region 012 ends with zero contacts while region 011 has two. This change of material identity does not measure surface slip.
  - [left_robot__count](events/event_c02824277e946b0d4f9e04f46c3cadf48b9bd91c536e7894974855fb05dc15d7.json): samples 0–127, min = 10.
  - [left_robot__normal_N](events/event_c02824277e946b0d4f9e04f46c3cadf48b9bd91c536e7894974855fb05dc15d7.json): samples 0–127, last = 31.305223867970334.
  - [left_robot__on__rope_geom_012__count](events/event_c02824277e946b0d4f9e04f46c3cadf48b9bd91c536e7894974855fb05dc15d7.json): samples 0–127, last = 0.
  - [left_robot__on__rope_geom_011__count](events/event_c02824277e946b0d4f9e04f46c3cadf48b9bd91c536e7894974855fb05dc15d7.json): samples 0–127, last = 2.

### Transfer support before withdrawing the manipulating hand

`schema_environment_support_handoff` · candidate experience

[This Schema JSON](schemas/schema_environment_support_handoff.json)

The hand can lose its grip during descent even after the rope touches the table. A fuller placement and removal of interference from a free finger allowed staged withdrawal ending with neither hand in contact. This combination worked here. The trials do not isolate descent distance or establish that this sequence is necessary.

**Use:** When placement or release stalls, adjust how the object meets its support. Check the load transfer and the exit path for free fingers, then release in steps and inspect the resulting state.

**Limits:** Table contact counts, a single upward force sample or loss of hand contact cannot establish completion. Check shape, position and persistence after release.

**Observed scope:** Three 3 s descents from the same rope state, followed on the collision-corrected branch by the saved unhook, right withdrawal, left release and final retreat. Failed endpoints remain on their own branches.

Evidence:

- support: With shallower left descent and pitch following, the left hand loses contact at sample 81 while some table contact remains.
  - [left_robot__count](events/event_a16bd5f2691a946612b5cc81eb86aa461864a665f4b9b80f23a0f376f99d08e5.json): samples 81–81, first = 0.
  - [table__count](events/event_a16bd5f2691a946612b5cc81eb86aa461864a665f4b9b80f23a0f376f99d08e5.json): samples 0–119, min = 3.
- boundary: The deeper coordinated descent preserves both hand contacts and ends at about 10.85 N upward table force. The little finger brushes the table for 73 integration steps, violating the collision criterion.
  - [left_robot__count](events/event_d589ce939e062bcf52ea19156cb05a0f7a1e70b7c148322fa9c90765cc0467ca.json): samples 0–119, min = 2.
  - [table__force_z_N](events/event_d589ce939e062bcf52ea19156cb05a0f7a1e70b7c148322fa9c90765cc0467ca.json): samples 0–119, last = 10.853637449821978.
- support: After correcting only the free little finger, both hands stay in contact and the prohibited collision count is zero. Upward table force increases as right-hand vertical support decreases.
  - [left_robot__count](events/event_09ef767b75792227a0a97849d9b2e5dc3ed91dfbbf362cd35928e56d2101244f.json): samples 0–119, min = 2.
  - [table__force_z_N](events/event_09ef767b75792227a0a97849d9b2e5dc3ed91dfbbf362cd35928e56d2101244f.json): samples 0–119, first = 5.296810991372054.
  - [table__force_z_N](events/event_09ef767b75792227a0a97849d9b2e5dc3ed91dfbbf362cd35928e56d2101244f.json): samples 0–119, last = 10.851496679527813.
  - [right_robot__force_z_N](events/event_09ef767b75792227a0a97849d9b2e5dc3ed91dfbbf362cd35928e56d2101244f.json): samples 0–119, first = 4.234146940283234.
  - [right_robot__force_z_N](events/event_09ef767b75792227a0a97849d9b2e5dc3ed91dfbbf362cd35928e56d2101244f.json): samples 0–119, last = 1.1313938984071616.
- support: During withdrawal after unhooking, the right hand first reaches zero contacts at sample 40, briefly reconnects at 56–57 and 65, then stays clear over 66–105. The left hand still touches but acts downward. The table continues to exert upward force.
  - [right_robot__count](events/event_78c829f4d75e3d533ff45f5eff2960140cc0bfea60b08fcdf2c8df51f6e36c8c.json): samples 40–40, first = 0.
  - [right_robot__count](events/event_78c829f4d75e3d533ff45f5eff2960140cc0bfea60b08fcdf2c8df51f6e36c8c.json): samples 40–105, max = 2.
  - [right_robot__count](events/event_78c829f4d75e3d533ff45f5eff2960140cc0bfea60b08fcdf2c8df51f6e36c8c.json): samples 66–105, max = 0.
  - [left_robot__count](events/event_78c829f4d75e3d533ff45f5eff2960140cc0bfea60b08fcdf2c8df51f6e36c8c.json): samples 0–105, min = 2.
  - [left_robot__force_z_N](events/event_78c829f4d75e3d533ff45f5eff2960140cc0bfea60b08fcdf2c8df51f6e36c8c.json): samples 0–105, max = -1.58210838937705.
  - [table__force_z_N](events/event_78c829f4d75e3d533ff45f5eff2960140cc0bfea60b08fcdf2c8df51f6e36c8c.json): samples 0–105, min = 9.07782016297287.
- boundary: After left release, neither hand touches the rope at any saved sample of the 4.7 s retreat. Upward table force persists. A tightened knot’s load capacity remains untested.
  - [left_robot__count](events/event_69d33d5640ce116345052c5710b3237fbd75ac8de3f29f17f01cd0649623be3b.json): samples 0–187, max = 0.
  - [right_robot__count](events/event_69d33d5640ce116345052c5710b3237fbd75ac8de3f29f17f01cd0649623be3b.json): samples 0–187, max = 0.
  - [table__force_z_N](events/event_69d33d5640ce116345052c5710b3237fbd75ac8de3f29f17f01cd0649623be3b.json): samples 0–187, min = 10.353091299387055.

### Check direction and travel against the current contact state

`schema_feed_strategy_boundary` · candidate experience

[This Schema JSON](schemas/schema_feed_strategy_boundary.json)

Different transport or feeding plans from one start can preserve contact or interrupt it. A short successful motion does not establish retention farther along the same route. A tested direction, angle or distance applies to its own conditions.

**Use:** After grip loss, compare directions, orientation changes or contact preparation from the same state. Once a small move works, test longer travel and a subsequent hold before scaling it up.

**Limits:** Duration, pose and finger-limit controls vary together. A nominal axial command need not follow the measured local tangent throughout. These runs provide no general direction or maximum distance.

**Observed scope:** Two within-checkpoint comparisons on the same rope cover the original under75 advance versus low rotation, and the original oblique advance versus preload. Each uses its full saved window. No common subwindow statistics were available. Plan, duration and environmental response vary. Additional tail redistribution trials from a shared start cover rest, a 5 cm axial target, 5 cm lateral travel, lateral travel with wrist rotation and a 15 cm axial target. The comparisons apply to their own saved windows.

Evidence:

- support: In the original under75 advance, the right hand has five contacts at sample 62 and none at 63. Rope speed peaks at sample 66. Temporal order alone cannot identify the cause of the peak.
  - [right_robot__count](events/event_b138fc1663a5ee341a58cdadb03991d3b33312c124258b95bdf657b87267cbc0.json): samples 62–62, first = 5.
  - [right_robot__count](events/event_b138fc1663a5ee341a58cdadb03991d3b33312c124258b95bdf657b87267cbc0.json): samples 63–63, first = 0.
  - [max_centerline_speed_m_s](events/event_b138fc1663a5ee341a58cdadb03991d3b33312c124258b95bdf657b87267cbc0.json): samples 66–66, first = 1.0633911110864083.
- support: The low-rotation variant from the same checkpoint keeps at least six right-hand contacts through a longer window and has a lower peak among valid rope speeds. Changes in duration and plan prevent isolation of rotation.
  - [right_robot__count](events/event_c02824277e946b0d4f9e04f46c3cadf48b9bd91c536e7894974855fb05dc15d7.json): samples 0–127, min = 6.
  - [max_centerline_speed_m_s](events/event_c02824277e946b0d4f9e04f46c3cadf48b9bd91c536e7894974855fb05dc15d7.json): samples 57–57, first = 0.11689462054882632.
- support: In the original oblique advance, the right hand loses contact, reconnects and ends with zero contacts. The matched hold lacks that interruption. See hold_oblique in schema_hold_requires_state_validation.
  - [right_robot__count](events/event_85725d60ed0e62282e6e30f6502699c68a3f81dba123c72b5259cc72c4a450be.json): samples 15–15, first = 0.
  - [right_robot__count](events/event_85725d60ed0e62282e6e30f6502699c68a3f81dba123c72b5259cc72c4a450be.json): samples 16–16, first = 1.
  - [right_robot__count](events/event_85725d60ed0e62282e6e30f6502699c68a3f81dba123c72b5259cc72c4a450be.json): samples 0–55, last = 0.
- support: The preloaded feed from the same checkpoint keeps at least two right-hand contacts throughout and ends with higher normal load. Changes to the plan and duration leave the effect of preload uncertain.
  - [right_robot__count](events/event_7bd3c7a29ed835115690cb9240622518a1e04d4e8524b9563e0014babc327d11.json): samples 0–75, min = 2.
  - [right_robot__normal_N](events/event_7bd3c7a29ed835115690cb9240622518a1e04d4e8524b9563e0014babc327d11.json): samples 0–75, delta = 8.157956575987146.
- support: At rest for 1.6 s from the same start, the left hand remains in contact.
  - [left_robot__count](events/event_f70c654ee52313f9f40bae5b4b3e406dbab465fc0eb9a4b76c1d52000c7b4445.json): samples 0–63, min = 8.
- support: The nominal 5 cm axial target shares the start and duration of the lateral move. Both hands remain in contact throughout this branch.
  - [left_robot__count](events/event_789c3e0670b2d29122422f4cdc4bf7ee8dc998729e2a10e94847b42dcd9c9dfe.json): samples 0–63, min = 6.
- support: Moving 5 cm along world X loses left-hand contact at sample 33. A 0.001864 rad right-hand joint-limit violation complicates the comparison.
  - [left_robot__count](events/event_7237903a6128608f2754605b1346064fec525ae740f56212dd7982b627359dfd.json): samples 33–33, first = 0.
- support: With wrist rotation, greater right-hand limit margin and a different duration, the lateral move still loses left-hand contact at sample 53. This run records no joint-limit violation.
  - [left_robot__count](events/event_ee2465a8e3d6296bf5000074f2adb57b1472d0986b883699b66cdf3bb3d5f40b.json): samples 53–53, first = 0.
- boundary: The nominal 15 cm axial target loses left-hand contact at sample 116. The longer travel, timing and right-hand limit control differ from the short move. These trials cannot establish a safe distance.
  - [left_robot__count](events/event_40312027b2e27acd096f229262c805320fac3acd94d994f3476406768ae41c56.json): samples 116–116, first = 0.

### Verify support during a commanded hold

`schema_hold_requires_state_validation` · candidate experience

[This Schema JSON](schemas/schema_hold_requires_state_validation.json)

With targets fixed, supporting contacts can weaken or disappear as the rope moves considerably. Other initial contacts persist with little motion during the hold. The command alone cannot establish stable support.

**Use:** Before a handoff or further feeding, add a hold interval. Check that the intended material region stays in contact and rope motion settles before continuing.

**Limits:** A short window can reveal instability that has already appeared. It cannot establish long-term stability or isolate the contribution of a single finger adjustment.

**Observed scope:** Four hold branches on the same rope use the full available window of each Event. Initial states, contact layouts and some controllers differ. There are no independent object replicates.

Evidence:

- support: In the hold after the reference lift, left-hand contact with material region 051 falls to zero at sample 74. Other left-hand contacts remain at the end. Rope speed estimated by finite differences has a large peak.
  - [left_robot__on__rope_geom_051__count](events/event_3bb918c851a8440003a09d80388952f0c92e4e8247378fbb046737a2594cded9.json): samples 74–74, first = 0.
  - [left_robot__count](events/event_3bb918c851a8440003a09d80388952f0c92e4e8247378fbb046737a2594cded9.json): samples 0–91, last = 5.
  - [max_centerline_speed_m_s](events/event_3bb918c851a8440003a09d80388952f0c92e4e8247378fbb046737a2594cded9.json): samples 81–81, first = 1.9934667891562856.
- boundary: After recentering and lifting, the left hand keeps at least ten contacts, the initial and final vertical forces differ little and peak rope speed is lower. This hold starts at a different checkpoint from the unstable one, leaving the effect of recentering uncertain.
  - [left_robot__count](events/event_e81403d85d04e167b04a78e2cdce541ed514a0c461c9f7b0bfaafae7a9191853.json): samples 0–91, min = 10.
  - [left_robot__force_z_N](events/event_e81403d85d04e167b04a78e2cdce541ed514a0c461c9f7b0bfaafae7a9191853.json): samples 0–91, delta = -0.03712102325576083.
  - [max_centerline_speed_m_s](events/event_e81403d85d04e167b04a78e2cdce541ed514a0c461c9f7b0bfaafae7a9191853.json): samples 1–1, first = 0.02694956577774793.
- support: In another hold the right hand starts with a large normal load, drops to zero contacts at sample 10, briefly reconnects and ends with none.
  - [right_robot__normal_N](events/event_a2e2c82f401fbff1d5e0304734293f5834da9e2d781781692d985d285acd5048.json): samples 0–67, first = 15.46592790470558.
  - [right_robot__count](events/event_a2e2c82f401fbff1d5e0304734293f5834da9e2d781781692d985d285acd5048.json): samples 10–10, first = 0.
  - [right_robot__count](events/event_a2e2c82f401fbff1d5e0304734293f5834da9e2d781781692d985d285acd5048.json): samples 36–36, first = 2.
  - [right_robot__count](events/event_a2e2c82f401fbff1d5e0304734293f5834da9e2d781781692d985d285acd5048.json): samples 0–67, last = 0.
- boundary: In the oblique hold, the right hand keeps two contacts throughout. The observed hold states therefore include examples with sustained contact.
  - [right_robot__count](events/event_6f249f3bac702b79ea47e14a3d3471b20ef6fd506902ce3764cba7e9de080d9a.json): samples 0–55, min = 2.
  - [right_robot__count](events/event_6f249f3bac702b79ea47e14a3d3471b20ef6fd506902ce3764cba7e9de080d9a.json): samples 0–55, max = 2.

### Check support direction and contact layout alongside compression

`schema_vertical_support` · candidate experience

[This Schema JSON](schemas/schema_vertical_support.json)

A large compressive load can provide little upward support. In one comparison where support was lost during motion, rearranging the lower contacts before the same motion preserved contact with the target rope segment. Layout, load and preparation time changed together.

**Use:** To assess vertical support from a hand, check signed vertical force on the rope alongside the other hand, table and rope motion. Verify the transfer before removing other support.

**Limits:** A single vertical component cannot establish full force balance, resistance to slip or the size of a disturbance the grasp can withstand.

**Use:** If the target region loses contact during a small move, consider rearranging supporting contacts before repeating the motion. Check signed support and contact duration in each region.

**Limits:** Orientation alone is insufficient to select a pose. Preload and preparation time also changed here, leaving the general contact angle and force thresholds undetermined.

**Observed scope:** The preloaded descent and final left release use the same rope with different initial states and contact layouts, which prevents isolation of release effects. An additional comparison from one checkpoint covers a 1.8 s translation and a 4.4 s rearrangement, translation and hold. Both use the same controller and record no forbidden collisions or joint-limit violations.

Evidence:

- support: The last descent sample has eight left-hand contacts and 20.291094058575567 N normal load but only 0.06853836445942951 N upward force. The minimum vertical force in this window is negative.
  - [left_robot__count](events/event_540722c6ff37c5c1f53fa265b0a269bef78669189e20b2a253fc7d09dfcbfcc8.json): samples 0–79, last = 8.
  - [left_robot__normal_N](events/event_540722c6ff37c5c1f53fa265b0a269bef78669189e20b2a253fc7d09dfcbfcc8.json): samples 0–79, last = 20.291094058575567.
  - [left_robot__force_z_N](events/event_540722c6ff37c5c1f53fa265b0a269bef78669189e20b2a253fc7d09dfcbfcc8.json): samples 0–79, last = 0.06853836445942951.
  - [left_robot__force_z_N](events/event_540722c6ff37c5c1f53fa265b0a269bef78669189e20b2a253fc7d09dfcbfcc8.json): samples 0–79, min = -0.2840382254872271.
- support: At the start of final left release the left hand has positive normal load while pushing the rope downward. The table pushes upward.
  - [left_robot__normal_N](events/event_b34f13ca1834998cac8e2c4105563a6119438871f9ff6223f18de3c4f7b24898.json): samples 0–55, first = 8.241411233504873.
  - [left_robot__force_z_N](events/event_b34f13ca1834998cac8e2c4105563a6119438871f9ff6223f18de3c4f7b24898.json): samples 0–55, first = -2.3910789707840348.
  - [table__force_z_N](events/event_b34f13ca1834998cac8e2c4105563a6119438871f9ff6223f18de3c4f7b24898.json): samples 0–55, first = 12.788952268946492.
- support: During the original 4 cm translation, regions 51 and 52 both lose contact at sample 29 while the left hand retains other contacts.
  - [left_robot__on__rope_geom_051__count](events/event_987c8ea1face74c47bad84c2e206d8ea9ab39dacef202bcb19a0bdc91d0080a0.json): samples 29–29, first = 0.
  - [left_robot__on__rope_geom_052__count](events/event_987c8ea1face74c47bad84c2e206d8ea9ab39dacef202bcb19a0bdc91d0080a0.json): samples 29–29, first = 0.
  - [left_robot__count](events/event_987c8ea1face74c47bad84c2e206d8ea9ab39dacef202bcb19a0bdc91d0080a0.json): samples 0–71, min = 2.
- support: After a change to the lower fingers, the original translation and subsequent hold retain regions 51 and 52 throughout. The vertical force on 52 stays upward. Preparation time and normal load also change, preventing attribution to direction alone.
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

### One material branch unloads during a commanded hold

[event_3bb918c851a8440003a09d80388952f0c92e4e8247378fbb046737a2594cded9](events/event_3bb918c851a8440003a09d80388952f0c92e4e8247378fbb046737a2594cded9.json)

Run: `restart_robot_upstream10_no_motion_control_r6`; source samples: `[0, 91]`.

force_time_s: 56.463500000183885–58.73850000019475 s.

state_time_s: 56.463750000183886–58.73875000019475 s.

**Observed:** The left hand retains overall contact, but contacts and loads at regions 51 and 52 fall to zero. The right hand never touches the rope.

**Why retain:** Distinguish overall contact from support of the required material branch and test whether the failure requires right-hand contact.

**Window selection:** Keep the entire valid window of this short test from baseline through the change and final response. Group load, contact and motion changes from the same loss of contact in one Event.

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

### Both hands retain contact during axial descent after preload

[event_540722c6ff37c5c1f53fa265b0a269bef78669189e20b2a253fc7d09dfcbfcc8](events/event_540722c6ff37c5c1f53fa265b0a269bef78669189e20b2a253fc7d09dfcbfcc8.json)

Run: `restart_robot_preloaded_axis_lower_r6`; source samples: `[0, 79]`.

force_time_s: 34.800000000080445–36.775000000089875 s.

state_time_s: 34.800250000080446–36.775250000089876 s.

**Observed:** Both hands stay in contact as the left end descends.

**Why retain:** Record local retention under a different preparation and path. Several variables changed.

**Window selection:** Keep the entire valid window of this short test from baseline through the change and final response. Group load, contact and motion changes from the same loss of contact in one Event.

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

### Table support persists as both hands withdraw

[event_69d33d5640ce116345052c5710b3237fbd75ac8de3f29f17f01cd0649623be3b](events/event_69d33d5640ce116345052c5710b3237fbd75ac8de3f29f17f01cd0649623be3b.json)

Run: `restart_robot_intermediate_final_retreat_oct8_r6`; source samples: `[0, 187]`.

force_time_s: 113.97774999903805–118.6527499989275 s.

state_time_s: 113.97799999903805–118.6529999989275 s.

**Observed:** Neither hand touches the rope during the retreat. Upward table force persists and centerline motion gradually subsides.

**Why retain:** Verify that release lasts beyond the final frame check. The knot’s load capacity remains unverified.

**Window selection:** Keep the entire valid window of this short test from baseline through the change and final response. Group load, contact and motion changes from the same loss of contact in one Event.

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

### Contact persists at rest from the same start

[event_6f249f3bac702b79ea47e14a3d3471b20ef6fd506902ce3764cba7e9de080d9a](events/event_6f249f3bac702b79ea47e14a3d3471b20ef6fd506902ce3764cba7e9de080d9a.json)

Run: `restart_robot_oblique_matched_hold_r6`; source samples: `[0, 55]`.

force_time_s: 61.99750000021031–63.372500000216874 s.

state_time_s: 61.99775000021031–63.372750000216875 s.

**Observed:** During the stationary window from the same start, the right hand keeps two contacts and a load of about 1.6 N.

**Why retain:** The stationary control helps distinguish the loss of contact during motion from failure during a hold.

**Window selection:** Keep the entire valid window of this short test from baseline through the change and final response. Group load, contact and motion changes from the same loss of contact in one Event.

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

### Further motion interrupts contact again and changes the region held

[event_766859f991c019ce989a8605881bd38e43cb424adb3655ff929bbf1c8a30f5d1](events/event_766859f991c019ce989a8605881bd38e43cb424adb3655ff929bbf1c8a30f5d1.json)

Run: `restart_robot_oblique_second_prefix6_r6`; source samples: `[0, 55]`.

force_time_s: 63.89750000021938–65.27250000018978 s.

state_time_s: 63.89775000021938–65.27275000018977 s.

**Observed:** In the next window, right-hand contacts drop to zero and recover. The left hand also briefly loses all contact. The original material contacts may remain absent.

**Why retain:** Limit extrapolation from the preceding interval of retention. Keep the joint-limit violation visible as a feasibility constraint.

**Window selection:** Keep the entire valid window of this short test from baseline through the change and final response. Group load, contact and motion changes from the same loss of contact in one Event.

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

### Right-hand contact persists during motion after additional closure

[event_7bd3c7a29ed835115690cb9240622518a1e04d4e8524b9563e0014babc327d11](events/event_7bd3c7a29ed835115690cb9240622518a1e04d4e8524b9563e0014babc327d11.json)

Run: `restart_robot_oblique_preload2_feed_r6`; source samples: `[0, 75]`.

force_time_s: 61.99750000021031–63.87250000021926 s.

state_time_s: 61.99775000021031–63.87275000021926 s.

**Observed:** The right hand retains contact as normal load increases and stays elevated. The distribution across material regions changes.

**Why retain:** Compare against the original movement branch. Additional closure also takes extra preparation time.

**Window selection:** Keep the entire valid window of this short test from baseline through the change and final response. Group load, contact and motion changes from the same loss of contact in one Event.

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

### Intermittent right-hand contact loss becomes sustained during motion

[event_85725d60ed0e62282e6e30f6502699c68a3f81dba123c72b5259cc72c4a450be](events/event_85725d60ed0e62282e6e30f6502699c68a3f81dba123c72b5259cc72c4a450be.json)

Run: `restart_robot_oblique_actual_prefix6_r6`; source samples: `[0, 55]`.

force_time_s: 61.99750000021031–63.372500000216874 s.

state_time_s: 61.99775000021031–63.372750000216875 s.

**Observed:** The right-hand contact count drops to zero and recovers several times before remaining at zero. The left hand still touches the rope.

**Why retain:** Compare retention during motion against stationary and preloaded branches from the same state.

**Window selection:** Keep the entire valid window of this short test from baseline through the change and final response. Group load, contact and motion changes from the same loss of contact in one Event.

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

### An initially contacting endpoint quickly loses contact during a hold

[event_a2e2c82f401fbff1d5e0304734293f5834da9e2d781781692d985d285acd5048](events/event_a2e2c82f401fbff1d5e0304734293f5834da9e2d781781692d985d285acd5048.json)

Run: `restart_robot_under75_after16_hold_oct7_r6`; source samples: `[0, 67]`.

force_time_s: 73.01650000000666–74.69149999996705 s.

state_time_s: 73.01675000000665–74.69174999996704 s.

**Observed:** The right hand starts with eight contacts and about 15.5 N. Contact first drops to zero at 0.25 s, briefly returns and disappears again.

**Why retain:** A final contact or large normal load still needs a subsequent hold check. This run continues a different preload branch from minrotation.

**Window selection:** Keep the entire valid window of this short test from baseline through the change and final response. Group load, contact and motion changes from the same loss of contact in one Event.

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

### Right-hand contact ends after further feeding

[event_b138fc1663a5ee341a58cdadb03991d3b33312c124258b95bdf657b87267cbc0](events/event_b138fc1663a5ee341a58cdadb03991d3b33312c124258b95bdf657b87267cbc0.json)

Run: `restart_robot_under75_actual_feed16_oct7_r6`; source samples: `[0, 67]`.

force_time_s: 70.41650000006814–72.09150000002853 s.

state_time_s: 70.41675000006813–72.09175000002853 s.

**Observed:** The right hand loses contact near the end of the window while the left stays in contact.

**Why retain:** Compare with a branch from the same checkpoint that changes path and timing. Several factors could explain the difference.

**Window selection:** Keep the entire valid window of this short test from baseline through the change and final response. Group load, contact and motion changes from the same loss of contact in one Event.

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

### The same left-hand material branch unloads during right-hand approach

[event_b2f9d48719f1965e97204eaf157acb716eda3e4bc5fb368cbb0e6196ff275ad0](events/event_b2f9d48719f1965e97204eaf157acb716eda3e4bc5fb368cbb0e6196ff275ad0.json)

Run: `restart_robot_upstream10_right_acquire_feed_r6`; source samples: `[0, 183]`.

force_time_s: 56.463500000183885–61.03850000020573 s.

state_time_s: 56.463750000183886–61.03875000020573 s.

**Observed:** Left-hand support of regions 51 and 52 disappears. The left hand still touches another region. The right hand subsequently contacts the rope.

**Why retain:** Compare the shared initial interval against a stationary control from the same checkpoint before attributing cause to coincident events.

**Window selection:** Keep the entire valid window of this short test from baseline through the change and final response. Group load, contact and motion changes from the same loss of contact in one Event.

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

### The last hand releases and the table continues to carry the load

[event_b34f13ca1834998cac8e2c4105563a6119438871f9ff6223f18de3c4f7b24898](events/event_b34f13ca1834998cac8e2c4105563a6119438871f9ff6223f18de3c4f7b24898.json)

Run: `restart_robot_final_left_release_oct8_r6`; source samples: `[0, 55]`.

force_time_s: 112.57774999907116–113.95274999903864 s.

state_time_s: 112.57799999907115–113.95299999903864 s.

**Observed:** After left-hand contact ends, neither hand touches the rope and the table still exerts a net upward force.

**Why retain:** Distinguish planned release from unintended loss of support using action intent and subsequent support.

**Window selection:** Keep the entire valid window of this short test from baseline through the change and final response. Group load, contact and motion changes from the same loss of contact in one Event.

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

### Feed and hold with a revised motion plan

[event_c02824277e946b0d4f9e04f46c3cadf48b9bd91c536e7894974855fb05dc15d7](events/event_c02824277e946b0d4f9e04f46c3cadf48b9bd91c536e7894974855fb05dc15d7.json)

Run: `restart_robot_under75_minrotation_feed_oct7_r6`; source samples: `[0, 127]`.

force_time_s: 70.41650000006814–73.59149999999306 s.

state_time_s: 70.41675000006813–73.59174999999306 s.

**Observed:** Right-hand contact persists throughout movement and the subsequent hold with nonzero normal load.

**Why retain:** Record local retention after changing path, timing and posture together.

**Window selection:** Keep the entire valid window of this short test from baseline through the change and final response. Group load, contact and motion changes from the same loss of contact in one Event.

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

### Stationary hold after repositioning and lifting again

[event_e81403d85d04e167b04a78e2cdce541ed514a0c461c9f7b0bfaafae7a9191853](events/event_e81403d85d04e167b04a78e2cdce541ed514a0c461c9f7b0bfaafae7a9191853.json)

Run: `restart_robot_upstream10_centered_hold_r6`; source samples: `[0, 91]`.

force_time_s: 57.06350000018675–59.33850000019761 s.

state_time_s: 57.06375000018675–59.338750000197614 s.

**Observed:** The left hand retains contact with two groups of material regions. Normal load on regions 51 and 52 remains nonzero throughout the hold.

**Why retain:** Compare with the earlier stationary failure. Repositioning and repeating the lift changed the starting state as well.

**Window selection:** Keep the entire valid window of this short test from baseline through the change and final response. Group load, contact and motion changes from the same loss of contact in one Event.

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

### Left-hand contact ends during the crossed descent

[event_f5c4b8cf17e7e680ce06934f67af6c5b66bf3f0a8a7f0a2f9ef7734ba66c570a](events/event_f5c4b8cf17e7e680ce06934f67af6c5b66bf3f0a8a7f0a2f9ef7734ba66c570a.json)

Run: `restart_robot_cradled_crossing_finish_r6`; source samples: `[0, 75]`.

force_time_s: 33.70000000007519–35.575000000084145 s.

state_time_s: 33.700250000075194–35.57525000008415 s.

**Observed:** Left-hand rope contacts fall from eight to zero while the other hand stays in contact. The full descent and response after contact loss are retained.

**Why retain:** Compare with the descent after preload and path adjustments. A small joint-limit violation complicates attribution.

**Window selection:** Keep the entire valid window of this short test from baseline through the change and final response. Group load, contact and motion changes from the same loss of contact in one Event.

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
