# box: Events and physical experience

16 selected Events; 9 candidate Schemas. Counts follow distinct evidence and practical use, not a quota.

Open [the interactive view](index.html) locally for all channel plots. JSON is the unchanged machine-readable record. Historical observations and unverified transfer limits remain explicit.

## Candidate experience

### Whole-box motion and folding progress are different

`box_body_motion_vs_crease_motion` · candidate experience

[This Schema JSON](schemas/box_body_motion_vs_crease_motion.json)

Carton rotation can dominate visible motion without appreciable lid rotation; a later supported configuration exhibits the converse, with substantial lid rotation and little base tilt.

**Use:** Measure the target crease angle relative to its parent panel before crediting folding progress. Track base pose separately so rigid-body reorientation does not satisfy the fold criterion.

**Limits:** A changing lid angle does not by itself prove seating, tab insertion or closure retention.

**Observed scope:** Two distinct original Harness ancestry segments,30.39–32.785s and85.22–87.47s. They differ in control and configuration and are not a controlled test of table support.

Evidence:

- support: During the first segment, free-base tilt changes while the lid joint coordinate changes very little.
  - [base_tilt_deg](events/event_6f9b682ba8d2c8b38f576ddd5c688ccb715e4a376eec5d62e755ecfcbace9d98.json): samples 0–479, delta = 7.474767139993105.
  - [hinge_lid_rad](events/event_6f9b682ba8d2c8b38f576ddd5c688ccb715e4a376eec5d62e755ecfcbace9d98.json): samples 0–479, delta = 0.0008856280510430303.
- support: In the later branch, the lid coordinate changes substantially while base tilt stays close to level.
  - [hinge_lid_rad](events/event_3dfd26a0c864daa0b8cf5b4171212c9ab86fd1e23098e93251819d02219e18ae.json): samples 0–450, delta = 0.7763679733519069.
  - [base_tilt_deg](events/event_3dfd26a0c864daa0b8cf5b4171212c9ab86fd1e23098e93251819d02219e18ae.json): samples 0–450, max = 0.3610743593487052.
  - [base_tilt_deg](events/event_3dfd26a0c864daa0b8cf5b4171212c9ab86fd1e23098e93251819d02219e18ae.json): samples 0–450, min = 0.0032471280264936473.

### Closed geometry must survive an actual release test

`box_closed_shape_not_release_retention` · candidate experience

[This Schema JSON](schemas/box_closed_shape_not_release_retention.json)

The saved release alternative reopens after hand unloading despite starting in a near-closed shape. The small-gap delivered suffix uses declared internal adhesion and therefore does not establish friction-only locking.

**Use:** Require a specified hands-off observation interval and retained crease/ear geometry before accepting a self-retaining closure; keep glue-assisted and unassisted outcomes under separate model conditions.

**Limits:** These are different branches and controls, not a matched experiment measuring the causal effect of glue. Earlier ideal side locks and opening revisions also limit autonomy claims.

**Observed scope:** Unassisted-release alternative146.17–151.17s and delivered adhesive suffix149.17–153.67s, both original Harness. The unassisted alternative is not inserted into the delivered video.

Evidence:

- support: The alternate release starts near86degrees and the tuck reopens to about64degrees.
  - [tuck_deg](events/event_d99d6cde589058853b9e7a3751a15163b27667077e38b278f03e07b0c0f33846.json): samples 0–1000, first = 85.86882885462303.
  - [tuck_deg](events/event_d99d6cde589058853b9e7a3751a15163b27667077e38b278f03e07b0c0f33846.json): samples 0–1000, last = 63.88850037068656.
- support: All saved broad hand-contact rows are zero over the final4.855s of the branch, while the tuck continues to reopen.
  - [logged_hand_contacts](events/event_d99d6cde589058853b9e7a3751a15163b27667077e38b278f03e07b0c0f33846.json): samples 30–1000, max = 0.0.
  - [tuck_deg](events/event_d99d6cde589058853b9e7a3751a15163b27667077e38b278f03e07b0c0f33846.json): samples 30–1000, delta = -5.7242545157676545.
- boundary: The delivered internal-glue branch maintains a small maximum lid gap; its review explicitly excludes friction-only success.
  - [maximum_lid_gap_mm](events/event_26de640a44c778a921be9907c6be4c054d6d7a90fd1a0e19dbb6da02b257a309.json): samples 0–900, max = 0.10339333137604542.

### Closing commands need achieved relative approach

`box_contact_approach_tracking` · candidate experience

[This Schema JSON](schemas/box_contact_approach_tracking.json)

During this failed continuation, commanded closing can coexist with achieved separation; improving the thumb orientation also fails to preserve its load.

**Use:** Before increasing a grip target or changing alignment, compare actual finger-minus-material normal velocity with the executed command. If they disagree, investigate servo tracking and material motion; alignment progress alone is not a reason to accept the grasp.

**Limits:** The signs apply to the recorded contact-normal convention. This trace does not isolate a single cause of force loss or establish a universal speed/force limit.

**Observed scope:** 31 saved5ms diagnostic boundaries,1.335–1.485s, from original failure_trace1844_native as reported by failure_motion1845; a failed execution, not a successful controller demonstration.

Evidence:

- support: At the first saved boundary, closing commands coexist with separating achieved relative motion at the left thumb and right index.
  - [left_thumb_command_relative_approach_mm_s](events/event_3f9b2a1040868b9af519ebe09dd59268578f13179fb53a0b5151ad5a51976d22.json): samples 0–30, first = 0.6137650605236646.
  - [left_thumb_actual_relative_approach_mm_s](events/event_3f9b2a1040868b9af519ebe09dd59268578f13179fb53a0b5151ad5a51976d22.json): samples 0–30, first = -1.8266214890403503.
  - [right_index_command_relative_approach_mm_s](events/event_3f9b2a1040868b9af519ebe09dd59268578f13179fb53a0b5151ad5a51976d22.json): samples 0–30, first = 2.7876712037517675.
  - [right_index_actual_relative_approach_mm_s](events/event_3f9b2a1040868b9af519ebe09dd59268578f13179fb53a0b5151ad5a51976d22.json): samples 0–30, first = -6.113342596440512.
- counterexample: Across the complete150ms record, the left thumb orientation error decreases while its normal load decreases and the force-correction demand reaches15mm/s.
  - [left_thumb_support_orientation_error_deg](events/event_3f9b2a1040868b9af519ebe09dd59268578f13179fb53a0b5151ad5a51976d22.json): samples 0–30, first = 12.334222307746348.
  - [left_thumb_support_orientation_error_deg](events/event_3f9b2a1040868b9af519ebe09dd59268578f13179fb53a0b5151ad5a51976d22.json): samples 0–30, last = 7.013512683261826.
  - [left_thumb_normal_N](events/event_3f9b2a1040868b9af519ebe09dd59268578f13179fb53a0b5151ad5a51976d22.json): samples 0–30, first = 0.5522163484413907.
  - [left_thumb_normal_N](events/event_3f9b2a1040868b9af519ebe09dd59268578f13179fb53a0b5151ad5a51976d22.json): samples 0–30, last = 0.18164522487621917.
  - [left_thumb_force_correction_mm_s](events/event_3f9b2a1040868b9af519ebe09dd59268578f13179fb53a0b5151ad5a51976d22.json): samples 0–30, last = 15.0.

### Contact magnitude does not identify vertical support

`box_force_direction_separation` · candidate experience

[This Schema JSON](schemas/box_force_direction_separation.json)

Positive contact-normal magnitudes do not identify the direction of the net force: the saved signed vertical components differ from the scalar normal sums in both selected configurations.

**Use:** Resolve contact force vectors in a documented frame and sign convention before using a force readback to judge upward support or load transfer.

**Limits:** These saved vector signs have not been reinterpreted as force-on-carton versus force-on-hand; no claim of upward/downward support, grasp success or friction margin follows from this record.

**Observed scope:** Two sparse historical branch segments; not independent replications or a continuous rollout. Branch state and assistance differ.

Evidence:

- support: At the selected receiving-contact sample the scalar normal sum and signed vertical component differ.
  - [hand0_normal_sum_N](events/event_8a2df4b21c57239d382ccb4f1916cfbe884c9a256385504686e50d17f774c440.json): samples 20–20, first = 0.6516670044004225.
  - [hand0_world_Fz_N](events/event_8a2df4b21c57239d382ccb4f1916cfbe884c9a256385504686e50d17f774c440.json): samples 20–20, first = -0.5467799895115418.
- support: The same distinction is observed in a separate table-return branch.
  - [hand0_normal_sum_N](events/event_c7656be0a5290a235d269c97a01a88d29555a1b4e70f1e73c4bf3e8edf30a485.json): samples 23–23, first = 0.42508815151732715.
  - [hand0_world_Fz_N](events/event_c7656be0a5290a235d269c97a01a88d29555a1b4e70f1e73c4bf3e8edf30a485.json): samples 23–23, first = -0.12022566301491669.

### Grasp contact moments can compete with folding

`box_grasp_fold_moment_competition` · candidate experience

[This Schema JSON](schemas/box_grasp_fold_moment_competition.json)

The recorded grasp contacts contribute opposing moments about a sidewall hinge, and a rollover contact can have opposing normal and tangential moment components; loading a grasp is not equivalent to producing the intended fold moment.

**Use:** When a panel fold stalls or reverses under a loaded grasp, inspect each contact contribution about the intended crease and consider its location and direction before simply increasing normal force.

**Limits:** These are contact-wrench contributions, not total dynamics. They cannot by themselves predict acceleration or determine which force adjustment will succeed.

**Observed scope:** Original30g carton lift audit:190 native samples over0.7–0.89s and a separate5-sample branch over0.7–0.705s. Durations and controls differ; neither branch is a matched causal test.

Evidence:

- support: Left thumb and index mean contributions have opposite signs about the left-wall hinge; the right pair has the same antagonistic pattern.
  - [left_thumb_left_wall_contact_moment_Nmm](events/event_6e158679873e9dd1f03ed6f64ce64c5863cb92fbd2c69081b5cc260c59def082.json): samples 0–0, last = 12.831802720057864.
  - [left_index_left_wall_contact_moment_Nmm](events/event_6e158679873e9dd1f03ed6f64ce64c5863cb92fbd2c69081b5cc260c59def082.json): samples 0–0, last = -9.708911216612124.
  - [right_thumb_right_wall_contact_moment_Nmm](events/event_6e158679873e9dd1f03ed6f64ce64c5863cb92fbd2c69081b5cc260c59def082.json): samples 0–0, last = 10.310068560518515.
  - [right_index_right_wall_contact_moment_Nmm](events/event_6e158679873e9dd1f03ed6f64ce64c5863cb92fbd2c69081b5cc260c59def082.json): samples 0–0, last = -6.185293681225507.
- support: The rollover coordinates decrease in this interval while the sidewalls increase.
  - [left_rollover_initial_deg](events/event_6e158679873e9dd1f03ed6f64ce64c5863cb92fbd2c69081b5cc260c59def082.json): samples 0–0, last = 62.62013061599856.
  - [left_rollover_final_deg](events/event_6e158679873e9dd1f03ed6f64ce64c5863cb92fbd2c69081b5cc260c59def082.json): samples 0–0, last = 30.48976525365054.
  - [right_rollover_initial_deg](events/event_6e158679873e9dd1f03ed6f64ce64c5863cb92fbd2c69081b5cc260c59def082.json): samples 0–0, last = 40.65871750949778.
  - [right_rollover_final_deg](events/event_6e158679873e9dd1f03ed6f64ce64c5863cb92fbd2c69081b5cc260c59def082.json): samples 0–0, last = 2.6108726217121667.
  - [left_wall_initial_deg](events/event_6e158679873e9dd1f03ed6f64ce64c5863cb92fbd2c69081b5cc260c59def082.json): samples 0–0, last = 27.476100190423285.
  - [left_wall_final_deg](events/event_6e158679873e9dd1f03ed6f64ce64c5863cb92fbd2c69081b5cc260c59def082.json): samples 0–0, last = 35.6497379865081.
- boundary: The short alternative branch also has opposing wall moments; the left-index normal and tangential contributions to rollover oppose one another.
  - [left_thumb_left_wall_contact_moment_Nmm](events/event_a73739c88825095f1db3fbffa68477286440c77b8aa07294b26200e265239b84.json): samples 0–0, last = 14.690159153416921.
  - [left_index_left_wall_contact_moment_Nmm](events/event_a73739c88825095f1db3fbffa68477286440c77b8aa07294b26200e265239b84.json): samples 0–0, last = -11.973971890713772.
  - [left_index_left_rollover_normal_moment_Nmm](events/event_a73739c88825095f1db3fbffa68477286440c77b8aa07294b26200e265239b84.json): samples 0–0, last = 2.244578281547139.
  - [left_index_left_rollover_tangent_moment_Nmm](events/event_a73739c88825095f1db3fbffa68477286440c77b8aa07294b26200e265239b84.json): samples 0–0, last = -2.5257257136288214.

### Loaded contact is not a kinematic lock

`box_loaded_contact_not_lock` · candidate experience

[This Schema JSON](schemas/box_loaded_contact_not_lock.json)

Positive normal load can coexist with relative tangential movement; aggregate force alone does not establish a stationary grasp or locked tab.

**Use:** Pair load readback with relative motion and insertion geometry before labeling contact a retained lock.

**Limits:** Tangential movement may be intentional sliding; this window cannot establish unintended slip or distinguish contact mechanisms.

**Observed scope:** Only the historical terminal1s observation from an incomplete carton run; does not describe current final152s renderer as failed or successful.

Evidence:

- support: A sample with maximum tangential speed retains positive recorded normal load and contact rows.
  - [hand0_max_tangent_speed_m_s](events/event_f1696c3b690ced6c89472c46c899a9359e8d12c5eaf46118df7552c905a4f655.json): samples 124–124, first = 0.0617984730387215.
  - [hand0_normal_N](events/event_f1696c3b690ced6c89472c46c899a9359e8d12c5eaf46118df7552c905a4f655.json): samples 124–124, first = 0.5677133877496281.
  - [hand0_count](events/event_f1696c3b690ced6c89472c46c899a9359e8d12c5eaf46118df7552c905a4f655.json): samples 124–124, first = 2.0.

### Projected overlap and closed lid do not establish tab seating

`box_overlap_not_seating` · candidate experience

[This Schema JSON](schemas/box_overlap_not_seating.json)

A closed-looking lid and positive longitudinal overlap can coexist with tuck material outside the receiving region; clearance and containment distinguish these states.

**Use:** Check the finite receiving-region margins and the full connected ear/root before accepting insertion. Use overlap and lid angle as partial progress indicators, not a seating certificate.

**Limits:** Free-strip containment still omits the rest of the ear and cannot establish release retention. The branches have changed geometry and controls; no isolated correction effect is inferred.

**Observed scope:** Three original-Harness branches spanning88.475–89.975s,131.475–133.475s and147.17–149.17s, with branch-specific models; not independent matched trials.

Evidence:

- support: The earlier branch has positive longitudinal overlap while the signed front-wall margin is negative and the free-strip containment predicate is false.
  - [left_overlap_mm](events/event_805e57b8dab8062f871d808e1add2cc4fc516217f6ac9b314b5cbe2b8c8efdc9.json): samples 0–16, first = 9.745349606995427.
  - [left_margin_inside_F_mm](events/event_805e57b8dab8062f871d808e1add2cc4fc516217f6ac9b314b5cbe2b8c8efdc9.json): samples 0–16, first = -13.712931794364073.
  - [left_free_strip_inside](events/event_805e57b8dab8062f871d808e1add2cc4fc516217f6ac9b314b5cbe2b8c8efdc9.json): samples 0–16, max = 0.0.
- support: A later branch holds the lid near94degrees while overlap remains zero and the strip remains outside.
  - [lid_deg](events/event_9675e4c3764ab240f81476d299a390ec976ca7d2bf103c9aa88906ac5eaf3f20.json): samples 0–21, min = 93.53618730497482.
  - [left_overlap_mm](events/event_9675e4c3764ab240f81476d299a390ec976ca7d2bf103c9aa88906ac5eaf3f20.json): samples 0–21, max = 0.0.
  - [left_free_strip_inside](events/event_9675e4c3764ab240f81476d299a390ec976ca7d2bf103c9aa88906ac5eaf3f20.json): samples 0–21, max = 0.0.
- boundary: The later followthrough record has positive front-wall clearance and contained free strips, without establishing release retention.
  - [left_margin_inside_F_mm](events/event_62fd7a75e702e221b72d77ad55ced114e1c003b3108d0a70e74807dc6d900910.json): samples 0–21, min = 5.118991003832452.
  - [right_margin_inside_F_mm](events/event_62fd7a75e702e221b72d77ad55ced114e1c003b3108d0a70e74807dc6d900910.json): samples 0–21, min = 6.108440862508918.
  - [left_free_strip_inside](events/event_62fd7a75e702e221b72d77ad55ced114e1c003b3108d0a70e74807dc6d900910.json): samples 0–21, min = 1.0.
  - [right_free_strip_inside](events/event_62fd7a75e702e221b72d77ad55ced114e1c003b3108d0a70e74807dc6d900910.json): samples 0–21, min = 1.0.

### Hand unloading after setdown is not necessarily dropping

`box_setdown_unload_context` · candidate experience

[This Schema JSON](schemas/box_setdown_unload_context.json)

After descending into a low, near-level setdown pose, this carton remains near that pose during left-hand unloading; a zero hand-load snapshot need not mean the object was dropped.

**Use:** Judge release using the object trajectory and receiving-support context. Distinguish an intentional setdown from unsupported fall before treating pad-force loss as task failure.

**Limits:** The archive omits a complete external-support wrench and includes earlier ideal side latches; this is not proof of friction-only closure or arbitrary unsupported release.

**Observed scope:** Consecutive selected ancestry segments72.2–77.2s and77.205–79.205s. Each remains a separate Event; no artificial interpolation or uninterrupted contact trace is claimed.

Evidence:

- support: The saved setdown segment descends and levels the carton base.
  - [base_z_m](events/event_0442c0296c5539e1146b93720b0f10818ec43fd97fe2dd6e14a49a1f7ad14cda.json): samples 0–1000, first = 0.03764117208535499.
  - [base_z_m](events/event_0442c0296c5539e1146b93720b0f10818ec43fd97fe2dd6e14a49a1f7ad14cda.json): samples 0–1000, last = 0.0006115192555926182.
  - [base_tilt_deg](events/event_0442c0296c5539e1146b93720b0f10818ec43fd97fe2dd6e14a49a1f7ad14cda.json): samples 0–1000, first = 28.045994788038012.
  - [base_tilt_deg](events/event_0442c0296c5539e1146b93720b0f10818ec43fd97fe2dd6e14a49a1f7ad14cda.json): samples 0–1000, last = 0.19172476485452172.
- support: During the subsequent unloading segment the native base-height range is small and the lid coordinate is nearly unchanged.
  - [base_z_m](events/event_ae002afb02a0aa45cd32f0ca6dff5ab2ebd7caa4082a68e2f390dbb7998fb41a.json): samples 0–400, max = 0.0006232476224778442.
  - [base_z_m](events/event_ae002afb02a0aa45cd32f0ca6dff5ab2ebd7caa4082a68e2f390dbb7998fb41a.json): samples 0–400, min = 0.0005636127512979741.
  - [base_tilt_deg](events/event_ae002afb02a0aa45cd32f0ca6dff5ab2ebd7caa4082a68e2f390dbb7998fb41a.json): samples 0–400, max = 0.2043758259627949.
  - [hinge_lid_rad](events/event_ae002afb02a0aa45cd32f0ca6dff5ab2ebd7caa4082a68e2f390dbb7998fb41a.json): samples 0–400, delta = -2.6082508569919005e-05.
- support: A saved boundary has zero logged load for the left hand while the low, near-level base pose remains.
  - [hand0_normal_sum_N](events/event_ae002afb02a0aa45cd32f0ca6dff5ab2ebd7caa4082a68e2f390dbb7998fb41a.json): samples 7–7, first = 0.0.
  - [base_z_m](events/event_ae002afb02a0aa45cd32f0ca6dff5ab2ebd7caa4082a68e2f390dbb7998fb41a.json): samples 7–7, first = 0.0006198648867697809.
  - [base_tilt_deg](events/event_ae002afb02a0aa45cd32f0ca6dff5ab2ebd7caa4082a68e2f390dbb7998fb41a.json): samples 7–7, first = 0.20243293201008017.

### Hand load must be bound to the supporting panel

`box_support_panel_identity` · candidate experience

[This Schema JSON](schemas/box_support_panel_identity.json)

A positive total hand load does not identify base support: the same hand loads a wall at one boundary and the base later in this segment.

**Use:** Before a support handoff, check the contacted panel and contact location, rather than using total thumb/hand pressure as proof that the underside is supported.

**Limits:** Base contact alone is still insufficient for bearing capacity: its direction, location, opposing contacts and subsequent object motion also matter.

**Observed scope:** The18.29–19.585s accepted ancestry segment from native_loaded_U_execution13631_run; sparse delayed contact memory is matched only to its explicit force clock.

Evidence:

- support: The first logged left-hand load is entirely on the left wall, with zero saved base load.
  - [hand0_normal_sum_N](events/event_52ad458f8913b51b136c6889c4b1c636be02b13a4984131bfd6c560bc4649c26.json): samples 0–0, first = 0.19648962990711255.
  - [hand0_left_wall_normal_N](events/event_52ad458f8913b51b136c6889c4b1c636be02b13a4984131bfd6c560bc4649c26.json): samples 0–0, first = 0.19648962990711255.
  - [hand0_base_normal_N](events/event_52ad458f8913b51b136c6889c4b1c636be02b13a4984131bfd6c560bc4649c26.json): samples 0–0, first = 0.0.
- support: At the last saved contact boundary the left hand instead loads the base and has zero left-wall load.
  - [hand0_normal_sum_N](events/event_52ad458f8913b51b136c6889c4b1c636be02b13a4984131bfd6c560bc4649c26.json): samples 259–259, first = 0.21213735925966817.
  - [hand0_base_normal_N](events/event_52ad458f8913b51b136c6889c4b1c636be02b13a4984131bfd6c560bc4649c26.json): samples 259–259, first = 0.21213735925966817.
  - [hand0_left_wall_normal_N](events/event_52ad458f8913b51b136c6889c4b1c636be02b13a4984131bfd6c560bc4649c26.json): samples 259–259, first = 0.0.

## Recorded Events

### Carton descends and levels during setdown

[event_0442c0296c5539e1146b93720b0f10818ec43fd97fe2dd6e14a49a1f7ad14cda](events/event_0442c0296c5539e1146b93720b0f10818ec43fd97fe2dd6e14a49a1f7ad14cda.json)

Run: `native_table_received_actual18415_run`; source samples: `[0, 1000]`.

force_time_s: 72.19900000035318–None s.

state_time_s: 72.20000000035319–77.20000000037706 s.

**Observed:** Base height and tilt decrease as sparse hand contact loads change and include unloaded snapshots.

**Why retain:** Keep the approach-to-support context before interpreting later hand unloading; decreasing hand load need not be treated in isolation.

**Window selection:** The full supplied branch episode or explicitly labelled interval aggregate is retained, including starting state and end response; no state-reset boundary is bridged.

Channels: `base_tilt_deg`, `base_vx_m_s`, `base_vy_m_s`, `base_vz_m_s`, `base_x_m`, `base_y_m`, `base_z_m`, `hand0_backwall_normal_N`, `hand0_base_normal_N`, `hand0_left_rollover_normal_N`, `hand0_left_wall_normal_N`, `hand0_lid_normal_N`, `hand0_logged_contact_count`, `hand0_max_tangent_speed_m_s`, `hand0_normal_sum_N`, `hand0_palm_demand_N`, `hand0_right_rollover_normal_N`, `hand0_right_wall_normal_N`, `hand1_backwall_normal_N`, `hand1_base_normal_N`, `hand1_left_rollover_normal_N`, `hand1_left_wall_normal_N`, `hand1_lid_normal_N`, `hand1_logged_contact_count`, `hand1_max_tangent_speed_m_s`, `hand1_normal_sum_N`, `hand1_palm_demand_N`, `hand1_right_rollover_normal_N`, `hand1_right_wall_normal_N`, `hinge_backwall_rad`, `hinge_backwall_rate_rad_s`, `hinge_frontwall_rad`, `hinge_frontwall_rate_rad_s`, `hinge_left_back_ear_rad`, `hinge_left_back_ear_rate_rad_s`, `hinge_left_front_ear_rad`, `hinge_left_front_ear_rate_rad_s`, `hinge_left_rollover_rad`, `hinge_left_rollover_rate_rad_s`, `hinge_left_tuck_ear_rad`, `hinge_left_tuck_ear_rate_rad_s`, `hinge_left_wall_rad`, `hinge_left_wall_rate_rad_s`, `hinge_lid_rad`, `hinge_lid_rate_rad_s`, `hinge_right_back_ear_rad`, `hinge_right_back_ear_rate_rad_s`, `hinge_right_front_ear_rad`, `hinge_right_front_ear_rate_rad_s`, `hinge_right_rollover_rad`, `hinge_right_rollover_rate_rad_s`, `hinge_right_tuck_ear_rad`, `hinge_right_tuck_ear_rate_rad_s`, `hinge_right_wall_rad`, `hinge_right_wall_rate_rad_s`, `hinge_tuck_rad`, `hinge_tuck_rate_rad_s`

Limitations:

- Only exported accepted ancestry window; does not include every rejected continuation.
- Native state and broad-contact memory have different explicit clocks; missing force samples remain null.
- Broad-contact snapshots are sparse and do not include all environment forces.
- Historical assistance, manual ear placement and ideal latches are retained; no autonomous task-success inference.
- Geometry and controls change between branches; comparisons are not isolated causal interventions.

### Rim geometry during adhesive-assisted release

[event_26de640a44c778a921be9907c6be4c054d6d7a90fd1a0e19dbb6da02b257a309](events/event_26de640a44c778a921be9907c6be4c054d6d7a90fd1a0e19dbb6da02b257a309.json)

Run: `adhesive_release_geometry`; source samples: `[0, 900]`.

state_time_s: 149.1700000007207–153.6700000007422 s.

**Observed:** The stored rim gap and internal-glue residuals remain small across the recorded final release geometry window.

**Why retain:** Preserve the exact assisted boundary when comparing with the unassisted opening response.

**Window selection:** Full saved physical episode; geometric samples and force clocks retain their native coverage.

Channels: `covered_rim_vertices`, `glue_position_error_mm`, `glue_rotation_error_deg`, `maximum_lid_gap_mm`, `minimum_lid_gap_mm`

Limitations:

- Geometry query only; hand-free duration and adhesive authorization belong to separate facts, not inferred from this trace.
- This branch cannot demonstrate friction-only retention.

### Lid rotation with a nearly level carton base

[event_3dfd26a0c864daa0b8cf5b4171212c9ab86fd1e23098e93251819d02219e18ae](events/event_3dfd26a0c864daa0b8cf5b4171212c9ab86fd1e23098e93251819d02219e18ae.json)

Run: `native_continuing_lid_actual18631_run`; source samples: `[0, 450]`.

force_time_s: 85.21900000041535–None s.

state_time_s: 85.22000000041535–87.4700000004261 s.

**Observed:** The saved lid joint increases substantially while the base remains near level and near its table-height position.

**Why retain:** Provide a distinct supported configuration for the whole-object versus crease-motion diagnostic; not a controlled intervention against the earlier branch.

**Window selection:** The full supplied branch episode or explicitly labelled interval aggregate is retained, including starting state and end response; no state-reset boundary is bridged.

Channels: `base_tilt_deg`, `base_vx_m_s`, `base_vy_m_s`, `base_vz_m_s`, `base_x_m`, `base_y_m`, `base_z_m`, `hand0_backwall_normal_N`, `hand0_base_normal_N`, `hand0_left_rollover_normal_N`, `hand0_left_wall_normal_N`, `hand0_lid_normal_N`, `hand0_logged_contact_count`, `hand0_max_tangent_speed_m_s`, `hand0_normal_sum_N`, `hand0_palm_demand_N`, `hand0_right_rollover_normal_N`, `hand0_right_wall_normal_N`, `hand1_backwall_normal_N`, `hand1_base_normal_N`, `hand1_left_rollover_normal_N`, `hand1_left_wall_normal_N`, `hand1_lid_normal_N`, `hand1_logged_contact_count`, `hand1_max_tangent_speed_m_s`, `hand1_normal_sum_N`, `hand1_palm_demand_N`, `hand1_right_rollover_normal_N`, `hand1_right_wall_normal_N`, `hinge_backwall_rad`, `hinge_backwall_rate_rad_s`, `hinge_frontwall_rad`, `hinge_frontwall_rate_rad_s`, `hinge_left_back_ear_rad`, `hinge_left_back_ear_rate_rad_s`, `hinge_left_front_ear_rad`, `hinge_left_front_ear_rate_rad_s`, `hinge_left_rollover_rad`, `hinge_left_rollover_rate_rad_s`, `hinge_left_tuck_ear_rad`, `hinge_left_tuck_ear_rate_rad_s`, `hinge_left_wall_rad`, `hinge_left_wall_rate_rad_s`, `hinge_lid_rad`, `hinge_lid_rate_rad_s`, `hinge_right_back_ear_rad`, `hinge_right_back_ear_rate_rad_s`, `hinge_right_front_ear_rad`, `hinge_right_front_ear_rate_rad_s`, `hinge_right_rollover_rad`, `hinge_right_rollover_rate_rad_s`, `hinge_right_tuck_ear_rad`, `hinge_right_tuck_ear_rate_rad_s`, `hinge_right_wall_rad`, `hinge_right_wall_rate_rad_s`, `hinge_tuck_rad`, `hinge_tuck_rate_rad_s`

Limitations:

- Only exported accepted ancestry window; does not include every rejected continuation.
- Native state and broad-contact memory have different explicit clocks; missing force samples remain null.
- Broad-contact snapshots are sparse and do not include all environment forces.
- Historical assistance, manual ear placement and ideal latches are retained; no autonomous task-success inference.
- Geometry and controls change between branches; comparisons are not isolated causal interventions.

### Normal approach demand and achieved motion during a failed continuation

[event_3f9b2a1040868b9af519ebe09dd59268578f13179fb53a0b5151ad5a51976d22](events/event_3f9b2a1040868b9af519ebe09dd59268578f13179fb53a0b5151ad5a51976d22.json)

Run: `failure_motion1845`; source samples: `[0, 30]`.

state_time_s: 1.335000000000686–1.4850000000014023 s.

**Observed:** Commanded relative approach and achieved relative approach differ, including opposite signs; the loaded left thumb loses normal force while its orientation error decreases.

**Why retain:** Distinguish actuator tracking and changing material motion from an apparently insufficient force target; preserves the accompanying improvement in orientation as contrary evidence.

**Window selection:** The full supplied branch episode or explicitly labelled interval aggregate is retained, including starting state and end response; no state-reset boundary is bridged.

Channels: `left_index_actual_paper_normal_mm_s`, `left_index_actual_relative_approach_mm_s`, `left_index_actual_robot_normal_mm_s`, `left_index_command_relative_approach_mm_s`, `left_index_executed_command_normal_mm_s`, `left_index_force_correction_mm_s`, `left_index_goal_N`, `left_index_normal_N`, `left_index_requested_normal_mm_s`, `left_index_requested_transport_minus_actual_paper_mm_s`, `left_index_servo_normal_error_mm_s`, `left_index_support_orientation_error_deg`, `left_thumb_actual_paper_normal_mm_s`, `left_thumb_actual_relative_approach_mm_s`, `left_thumb_actual_robot_normal_mm_s`, `left_thumb_command_relative_approach_mm_s`, `left_thumb_executed_command_normal_mm_s`, `left_thumb_force_correction_mm_s`, `left_thumb_goal_N`, `left_thumb_normal_N`, `left_thumb_requested_normal_mm_s`, `left_thumb_requested_transport_minus_actual_paper_mm_s`, `left_thumb_servo_normal_error_mm_s`, `left_thumb_support_orientation_error_deg`, `right_index_actual_paper_normal_mm_s`, `right_index_actual_relative_approach_mm_s`, `right_index_actual_robot_normal_mm_s`, `right_index_command_relative_approach_mm_s`, `right_index_executed_command_normal_mm_s`, `right_index_force_correction_mm_s`, `right_index_goal_N`, `right_index_normal_N`, `right_index_requested_normal_mm_s`, `right_index_requested_transport_minus_actual_paper_mm_s`, `right_index_servo_normal_error_mm_s`, `right_index_support_orientation_error_deg`, `right_thumb_actual_paper_normal_mm_s`, `right_thumb_actual_relative_approach_mm_s`, `right_thumb_actual_robot_normal_mm_s`, `right_thumb_command_relative_approach_mm_s`, `right_thumb_executed_command_normal_mm_s`, `right_thumb_force_correction_mm_s`, `right_thumb_goal_N`, `right_thumb_normal_N`, `right_thumb_requested_normal_mm_s`, `right_thumb_requested_transport_minus_actual_paper_mm_s`, `right_thumb_servo_normal_error_mm_s`, `right_thumb_support_orientation_error_deg`

Limitations:

- Only31 diagnostic boundary samples over150ms. No complete native microstep waveform.
- Original sources and their SHA are referenced in review.json; not all raw sources available in this mirror.
- No inference of a universal speed or force threshold.

### Loaded hand contact migrates between carton panels

[event_52ad458f8913b51b136c6889c4b1c636be02b13a4984131bfd6c560bc4649c26](events/event_52ad458f8913b51b136c6889c4b1c636be02b13a4984131bfd6c560bc4649c26.json)

Run: `native_native_loaded_U_execution13631_run`; source samples: `[0, 259]`.

force_time_s: 18.28900000037185–19.584000000373432 s.

state_time_s: 18.29000000037185–19.585000000373434 s.

**Observed:** The left hand begins with logged sidewall load and zero logged base load; later logged load is on the base, with intervening unloaded snapshots.

**Why retain:** Distinguish contact on the required supporting panel from aggregate hand force before releasing another support.

**Window selection:** The full supplied branch episode or explicitly labelled interval aggregate is retained, including starting state and end response; no state-reset boundary is bridged.

Channels: `base_tilt_deg`, `base_vx_m_s`, `base_vy_m_s`, `base_vz_m_s`, `base_x_m`, `base_y_m`, `base_z_m`, `hand0_backwall_normal_N`, `hand0_base_normal_N`, `hand0_left_rollover_normal_N`, `hand0_left_wall_normal_N`, `hand0_lid_normal_N`, `hand0_logged_contact_count`, `hand0_max_tangent_speed_m_s`, `hand0_normal_sum_N`, `hand0_palm_demand_N`, `hand0_right_rollover_normal_N`, `hand0_right_wall_normal_N`, `hand1_backwall_normal_N`, `hand1_base_normal_N`, `hand1_left_rollover_normal_N`, `hand1_left_wall_normal_N`, `hand1_lid_normal_N`, `hand1_logged_contact_count`, `hand1_max_tangent_speed_m_s`, `hand1_normal_sum_N`, `hand1_palm_demand_N`, `hand1_right_rollover_normal_N`, `hand1_right_wall_normal_N`, `hinge_backwall_rad`, `hinge_backwall_rate_rad_s`, `hinge_frontwall_rad`, `hinge_frontwall_rate_rad_s`, `hinge_left_back_ear_rad`, `hinge_left_back_ear_rate_rad_s`, `hinge_left_front_ear_rad`, `hinge_left_front_ear_rate_rad_s`, `hinge_left_rollover_rad`, `hinge_left_rollover_rate_rad_s`, `hinge_left_tuck_ear_rad`, `hinge_left_tuck_ear_rate_rad_s`, `hinge_left_wall_rad`, `hinge_left_wall_rate_rad_s`, `hinge_lid_rad`, `hinge_lid_rate_rad_s`, `hinge_right_back_ear_rad`, `hinge_right_back_ear_rate_rad_s`, `hinge_right_front_ear_rad`, `hinge_right_front_ear_rate_rad_s`, `hinge_right_rollover_rad`, `hinge_right_rollover_rate_rad_s`, `hinge_right_tuck_ear_rad`, `hinge_right_tuck_ear_rate_rad_s`, `hinge_right_wall_rad`, `hinge_right_wall_rate_rad_s`, `hinge_tuck_rad`, `hinge_tuck_rate_rad_s`

Limitations:

- Only exported accepted ancestry window; does not include every rejected continuation.
- Native state and broad-contact memory have different explicit clocks; missing force samples remain null.
- Broad-contact snapshots are sparse and do not include all environment forces.
- Historical assistance, manual ear placement and ideal latches are retained; no autonomous task-success inference.
- Geometry and controls change between branches; comparisons are not isolated causal interventions.

### Lid, tuck and tab geometry during pad_followthrough_actual25581_run

[event_62fd7a75e702e221b72d77ad55ced114e1c003b3108d0a70e74807dc6d900910](events/event_62fd7a75e702e221b72d77ad55ced114e1c003b3108d0a70e74807dc6d900910.json)

Run: `entry_pad_followthrough_actual25581_run`; source samples: `[0, 21]`.

state_time_s: 147.17000000071116–149.1700000007207 s.

**Observed:** The stored lid/tuck coordinates, longitudinal overlap and signed free-strip margins evolve differently within this complete recorded window.

**Why retain:** Separate lid closure and projected overlap from actual receiving-region containment; preserve the later near-closed yet unseated configuration.

**Window selection:** Full saved physical episode; geometric samples and force clocks retain their native coverage.

Channels: `backwall_deg`, `left_free_strip_inside`, `left_margin_above_A_mm`, `left_margin_below_L_mm`, `left_margin_inside_F_mm`, `left_margin_inside_U_mm`, `left_margin_near_F_inner_face_mm`, `left_margin_within_F_back_end_mm`, `left_overlap_mm`, `lid_deg`, `right_free_strip_inside`, `right_margin_above_A_mm`, `right_margin_below_L_mm`, `right_margin_inside_F_mm`, `right_margin_inside_U_mm`, `right_margin_near_F_inner_face_mm`, `right_margin_within_F_back_end_mm`, `right_overlap_mm`, `tuck_deg`

Limitations:

- Free-strip geometry omits other ear material; containment does not imply retention.
- Sparse samples and branch-specific controls; not independent replications.
- No invented contact, force or release measurements.

### Opposed contact moments and crease responses during a loaded lift

[event_6e158679873e9dd1f03ed6f64ce64c5863cb92fbd2c69081b5cc260c59def082](events/event_6e158679873e9dd1f03ed6f64ce64c5863cb92fbd2c69081b5cc260c59def082.json)

Run: `moment_mass30_early_lift2126_native`; source samples: `[0, 0]`.

state_time_s: 0.89–0.89 s.

**Observed:** Recorded thumb and index mean contact moments oppose each other about each sidewall; the rollover crease angles decrease while sidewall angles increase.

**Why retain:** Diagnose grasp forces that simultaneously oppose one desired crease motion and assist a different one; retain full interval aggregates without inventing a force waveform.

**Window selection:** The full supplied branch episode or explicitly labelled interval aggregate is retained, including starting state and end response; no state-reset boundary is bridged.

Channels: `left_index_left_rollover_contact_moment_Nmm`, `left_index_left_rollover_normal_moment_Nmm`, `left_index_left_rollover_tangent_moment_Nmm`, `left_index_left_wall_contact_moment_Nmm`, `left_index_left_wall_normal_moment_Nmm`, `left_index_left_wall_tangent_moment_Nmm`, `left_index_right_rollover_contact_moment_Nmm`, `left_index_right_rollover_normal_moment_Nmm`, `left_index_right_rollover_tangent_moment_Nmm`, `left_index_right_wall_contact_moment_Nmm`, `left_index_right_wall_normal_moment_Nmm`, `left_index_right_wall_tangent_moment_Nmm`, `left_rollover_final_deg`, `left_rollover_initial_deg`, `left_rollover_mean_rate_rad_s`, `left_thumb_left_rollover_contact_moment_Nmm`, `left_thumb_left_rollover_normal_moment_Nmm`, `left_thumb_left_rollover_tangent_moment_Nmm`, `left_thumb_left_wall_contact_moment_Nmm`, `left_thumb_left_wall_normal_moment_Nmm`, `left_thumb_left_wall_tangent_moment_Nmm`, `left_thumb_right_rollover_contact_moment_Nmm`, `left_thumb_right_rollover_normal_moment_Nmm`, `left_thumb_right_rollover_tangent_moment_Nmm`, `left_thumb_right_wall_contact_moment_Nmm`, `left_thumb_right_wall_normal_moment_Nmm`, `left_thumb_right_wall_tangent_moment_Nmm`, `left_wall_final_deg`, `left_wall_initial_deg`, `left_wall_mean_rate_rad_s`, `right_index_left_rollover_contact_moment_Nmm`, `right_index_left_rollover_normal_moment_Nmm`, `right_index_left_rollover_tangent_moment_Nmm`, `right_index_left_wall_contact_moment_Nmm`, `right_index_left_wall_normal_moment_Nmm`, `right_index_left_wall_tangent_moment_Nmm`, `right_index_right_rollover_contact_moment_Nmm`, `right_index_right_rollover_normal_moment_Nmm`, `right_index_right_rollover_tangent_moment_Nmm`, `right_index_right_wall_contact_moment_Nmm`, `right_index_right_wall_normal_moment_Nmm`, `right_index_right_wall_tangent_moment_Nmm`, `right_rollover_final_deg`, `right_rollover_initial_deg`, `right_rollover_mean_rate_rad_s`, `right_thumb_left_rollover_contact_moment_Nmm`, `right_thumb_left_rollover_normal_moment_Nmm`, `right_thumb_left_rollover_tangent_moment_Nmm`, `right_thumb_left_wall_contact_moment_Nmm`, `right_thumb_left_wall_normal_moment_Nmm`, `right_thumb_left_wall_tangent_moment_Nmm`, `right_thumb_right_rollover_contact_moment_Nmm`, `right_thumb_right_rollover_normal_moment_Nmm`, `right_thumb_right_rollover_tangent_moment_Nmm`, `right_thumb_right_wall_contact_moment_Nmm`, `right_thumb_right_wall_normal_moment_Nmm`, `right_thumb_right_wall_tangent_moment_Nmm`, `right_wall_final_deg`, `right_wall_initial_deg`, `right_wall_mean_rate_rad_s`

Limitations:

- One interval aggregate; time waveform unavailable in this diagnostic.
- Mean contact contribution excludes inertia, crease and other forces.
- Two intervals differ in duration and control; not a matched causal test.

### Whole carton turns while the lid joint changes little

[event_6f9b682ba8d2c8b38f576ddd5c688ccb715e4a376eec5d62e755ecfcbace9d98](events/event_6f9b682ba8d2c8b38f576ddd5c688ccb715e4a376eec5d62e755ecfcbace9d98.json)

Run: `native_ingress_execution15111_run`; source samples: `[0, 479]`.

force_time_s: 30.389000000386638–None s.

state_time_s: 30.39000000038664–32.78500000038677 s.

**Observed:** The native free-base tilt increases while the native lid coordinate remains nearly unchanged during the complete saved ingress segment.

**Why retain:** Separate apparent image-space folding caused by whole-object motion from relative rotation about the intended crease.

**Window selection:** The full supplied branch episode or explicitly labelled interval aggregate is retained, including starting state and end response; no state-reset boundary is bridged.

Channels: `base_tilt_deg`, `base_vx_m_s`, `base_vy_m_s`, `base_vz_m_s`, `base_x_m`, `base_y_m`, `base_z_m`, `hand0_backwall_normal_N`, `hand0_base_normal_N`, `hand0_left_rollover_normal_N`, `hand0_left_wall_normal_N`, `hand0_lid_normal_N`, `hand0_logged_contact_count`, `hand0_max_tangent_speed_m_s`, `hand0_normal_sum_N`, `hand0_palm_demand_N`, `hand0_right_rollover_normal_N`, `hand0_right_wall_normal_N`, `hand1_backwall_normal_N`, `hand1_base_normal_N`, `hand1_left_rollover_normal_N`, `hand1_left_wall_normal_N`, `hand1_lid_normal_N`, `hand1_logged_contact_count`, `hand1_max_tangent_speed_m_s`, `hand1_normal_sum_N`, `hand1_palm_demand_N`, `hand1_right_rollover_normal_N`, `hand1_right_wall_normal_N`, `hinge_backwall_rad`, `hinge_backwall_rate_rad_s`, `hinge_frontwall_rad`, `hinge_frontwall_rate_rad_s`, `hinge_left_back_ear_rad`, `hinge_left_back_ear_rate_rad_s`, `hinge_left_front_ear_rad`, `hinge_left_front_ear_rate_rad_s`, `hinge_left_rollover_rad`, `hinge_left_rollover_rate_rad_s`, `hinge_left_tuck_ear_rad`, `hinge_left_tuck_ear_rate_rad_s`, `hinge_left_wall_rad`, `hinge_left_wall_rate_rad_s`, `hinge_lid_rad`, `hinge_lid_rate_rad_s`, `hinge_right_back_ear_rad`, `hinge_right_back_ear_rate_rad_s`, `hinge_right_front_ear_rad`, `hinge_right_front_ear_rate_rad_s`, `hinge_right_rollover_rad`, `hinge_right_rollover_rate_rad_s`, `hinge_right_tuck_ear_rad`, `hinge_right_tuck_ear_rate_rad_s`, `hinge_right_wall_rad`, `hinge_right_wall_rate_rad_s`, `hinge_tuck_rad`, `hinge_tuck_rate_rad_s`

Limitations:

- Only exported accepted ancestry window; does not include every rejected continuation.
- Native state and broad-contact memory have different explicit clocks; missing force samples remain null.
- Broad-contact snapshots are sparse and do not include all environment forces.
- Historical assistance, manual ear placement and ideal latches are retained; no autonomous task-success inference.
- Geometry and controls change between branches; comparisons are not isolated causal interventions.

### Lid, tuck and tab geometry during monotone_metric_actual22139_run

[event_805e57b8dab8062f871d808e1add2cc4fc516217f6ac9b314b5cbe2b8c8efdc9](events/event_805e57b8dab8062f871d808e1add2cc4fc516217f6ac9b314b5cbe2b8c8efdc9.json)

Run: `entry_monotone_metric_actual22139_run`; source samples: `[0, 16]`.

state_time_s: 88.4750000004309–89.97500000043806 s.

**Observed:** The stored lid/tuck coordinates, longitudinal overlap and signed free-strip margins evolve differently within this complete recorded window.

**Why retain:** Separate lid closure and projected overlap from actual receiving-region containment; preserve the later near-closed yet unseated configuration.

**Window selection:** Full saved physical episode; geometric samples and force clocks retain their native coverage.

Channels: `backwall_deg`, `left_free_strip_inside`, `left_margin_above_A_mm`, `left_margin_below_L_mm`, `left_margin_inside_F_mm`, `left_margin_inside_U_mm`, `left_margin_near_F_inner_face_mm`, `left_margin_within_F_back_end_mm`, `left_overlap_mm`, `lid_deg`, `right_free_strip_inside`, `right_margin_above_A_mm`, `right_margin_below_L_mm`, `right_margin_inside_F_mm`, `right_margin_inside_U_mm`, `right_margin_near_F_inner_face_mm`, `right_margin_within_F_back_end_mm`, `right_overlap_mm`, `tuck_deg`

Limitations:

- Free-strip geometry omits other ear material; containment does not imply retention.
- Sparse samples and branch-specific controls; not independent replications.
- No invented contact, force or release measurements.

### Loaded contact and signed direction during receiving motion

[event_8a2df4b21c57239d382ccb4f1916cfbe884c9a256385504686e50d17f774c440](events/event_8a2df4b21c57239d382ccb4f1916cfbe884c9a256385504686e50d17f774c440.json)

Run: `historical_contact_segment_25`; source samples: `[0, 68]`.

force_time_s: 23.19000000037784–25.570000000380748 s.

state_time_s: 23.19000000037784–25.570000000380748 s.

**Observed:** The sum of contact-normal magnitudes remains positive while the signed vertical resultant differs and contacts redistribute between the hands.

**Why retain:** Avoid using normal-load magnitude alone as an upward support measurement.

**Window selection:** Retains the before/after response of this interaction in one window; no branch boundary is crossed.

Channels: `hand0_contacts`, `hand0_max_tangent_speed_m_s`, `hand0_normal_sum_N`, `hand0_world_Fz_N`, `hand1_contacts`, `hand1_max_tangent_speed_m_s`, `hand1_normal_sum_N`, `hand1_world_Fz_N`

Limitations:

- Sparse contact snapshots and subset only; missing contacts elsewhere are not excluded. Segment boundaries may reset state and parameters. No independent trial claim. Prior assistance, manual placements and ideal latches remain in source lineage.

### Lid, tuck and tab geometry during grasped_connected_feed_actual24327_run

[event_9675e4c3764ab240f81476d299a390ec976ca7d2bf103c9aa88906ac5eaf3f20](events/event_9675e4c3764ab240f81476d299a390ec976ca7d2bf103c9aa88906ac5eaf3f20.json)

Run: `entry_grasped_connected_feed_actual24327_run`; source samples: `[0, 21]`.

state_time_s: 131.47500000063621–133.47500000064576 s.

**Observed:** The stored lid/tuck coordinates, longitudinal overlap and signed free-strip margins evolve differently within this complete recorded window.

**Why retain:** Separate lid closure and projected overlap from actual receiving-region containment; preserve the later near-closed yet unseated configuration.

**Window selection:** Full saved physical episode; geometric samples and force clocks retain their native coverage.

Channels: `backwall_deg`, `left_free_strip_inside`, `left_margin_above_A_mm`, `left_margin_below_L_mm`, `left_margin_inside_F_mm`, `left_margin_inside_U_mm`, `left_margin_near_F_inner_face_mm`, `left_margin_within_F_back_end_mm`, `left_overlap_mm`, `lid_deg`, `right_free_strip_inside`, `right_margin_above_A_mm`, `right_margin_below_L_mm`, `right_margin_inside_F_mm`, `right_margin_inside_U_mm`, `right_margin_near_F_inner_face_mm`, `right_margin_within_F_back_end_mm`, `right_overlap_mm`, `tuck_deg`

Limitations:

- Free-strip geometry omits other ear material; containment does not imply retention.
- Sparse samples and branch-specific controls; not independent replications.
- No invented contact, force or release measurements.

### Opposed moments in a short alternative lift continuation

[event_a73739c88825095f1db3fbffa68477286440c77b8aa07294b26200e265239b84](events/event_a73739c88825095f1db3fbffa68477286440c77b8aa07294b26200e265239b84.json)

Run: `moment_mass30_semantic_balanced2183_native`; source samples: `[0, 0]`.

state_time_s: 0.705–0.705 s.

**Observed:** The second saved interval again contains opposing thumb/index sidewall moments and negative rollover contact moments; its observation interval is much shorter.

**Why retain:** Retain the alternative controller branch as a boundary on causal comparison, with duration and unchanged start angles explicit.

**Window selection:** The full supplied branch episode or explicitly labelled interval aggregate is retained, including starting state and end response; no state-reset boundary is bridged.

Channels: `left_index_left_rollover_contact_moment_Nmm`, `left_index_left_rollover_normal_moment_Nmm`, `left_index_left_rollover_tangent_moment_Nmm`, `left_index_left_wall_contact_moment_Nmm`, `left_index_left_wall_normal_moment_Nmm`, `left_index_left_wall_tangent_moment_Nmm`, `left_index_right_rollover_contact_moment_Nmm`, `left_index_right_rollover_normal_moment_Nmm`, `left_index_right_rollover_tangent_moment_Nmm`, `left_index_right_wall_contact_moment_Nmm`, `left_index_right_wall_normal_moment_Nmm`, `left_index_right_wall_tangent_moment_Nmm`, `left_rollover_final_deg`, `left_rollover_initial_deg`, `left_rollover_mean_rate_rad_s`, `left_thumb_left_rollover_contact_moment_Nmm`, `left_thumb_left_rollover_normal_moment_Nmm`, `left_thumb_left_rollover_tangent_moment_Nmm`, `left_thumb_left_wall_contact_moment_Nmm`, `left_thumb_left_wall_normal_moment_Nmm`, `left_thumb_left_wall_tangent_moment_Nmm`, `left_thumb_right_rollover_contact_moment_Nmm`, `left_thumb_right_rollover_normal_moment_Nmm`, `left_thumb_right_rollover_tangent_moment_Nmm`, `left_thumb_right_wall_contact_moment_Nmm`, `left_thumb_right_wall_normal_moment_Nmm`, `left_thumb_right_wall_tangent_moment_Nmm`, `left_wall_final_deg`, `left_wall_initial_deg`, `left_wall_mean_rate_rad_s`, `right_index_left_rollover_contact_moment_Nmm`, `right_index_left_rollover_normal_moment_Nmm`, `right_index_left_rollover_tangent_moment_Nmm`, `right_index_left_wall_contact_moment_Nmm`, `right_index_left_wall_normal_moment_Nmm`, `right_index_left_wall_tangent_moment_Nmm`, `right_index_right_rollover_contact_moment_Nmm`, `right_index_right_rollover_normal_moment_Nmm`, `right_index_right_rollover_tangent_moment_Nmm`, `right_index_right_wall_contact_moment_Nmm`, `right_index_right_wall_normal_moment_Nmm`, `right_index_right_wall_tangent_moment_Nmm`, `right_rollover_final_deg`, `right_rollover_initial_deg`, `right_rollover_mean_rate_rad_s`, `right_thumb_left_rollover_contact_moment_Nmm`, `right_thumb_left_rollover_normal_moment_Nmm`, `right_thumb_left_rollover_tangent_moment_Nmm`, `right_thumb_left_wall_contact_moment_Nmm`, `right_thumb_left_wall_normal_moment_Nmm`, `right_thumb_left_wall_tangent_moment_Nmm`, `right_thumb_right_rollover_contact_moment_Nmm`, `right_thumb_right_rollover_normal_moment_Nmm`, `right_thumb_right_rollover_tangent_moment_Nmm`, `right_thumb_right_wall_contact_moment_Nmm`, `right_thumb_right_wall_normal_moment_Nmm`, `right_thumb_right_wall_tangent_moment_Nmm`, `right_wall_final_deg`, `right_wall_initial_deg`, `right_wall_mean_rate_rad_s`

Limitations:

- One interval aggregate; time waveform unavailable in this diagnostic.
- Mean contact contribution excludes inertia, crease and other forces.
- Two intervals differ in duration and control; not a matched causal test.

### Carton pose remains near the setdown position during hand unloading

[event_ae002afb02a0aa45cd32f0ca6dff5ab2ebd7caa4082a68e2f390dbb7998fb41a](events/event_ae002afb02a0aa45cd32f0ca6dff5ab2ebd7caa4082a68e2f390dbb7998fb41a.json)

Run: `native_left_unload_actual18484_run`; source samples: `[0, 400]`.

force_time_s: 77.20400000037708–None s.

state_time_s: 77.20500000037708–79.20500000038663 s.

**Observed:** The base position, tilt and lid coordinate remain nearly unchanged through the saved unloading segment while logged hand contacts intermittently disappear.

**Why retain:** Avoid labelling every pad unload a dropped carton; require material-pose response and support context. Does not establish closure retention.

**Window selection:** The full supplied branch episode or explicitly labelled interval aggregate is retained, including starting state and end response; no state-reset boundary is bridged.

Channels: `base_tilt_deg`, `base_vx_m_s`, `base_vy_m_s`, `base_vz_m_s`, `base_x_m`, `base_y_m`, `base_z_m`, `hand0_backwall_normal_N`, `hand0_base_normal_N`, `hand0_left_rollover_normal_N`, `hand0_left_wall_normal_N`, `hand0_lid_normal_N`, `hand0_logged_contact_count`, `hand0_max_tangent_speed_m_s`, `hand0_normal_sum_N`, `hand0_palm_demand_N`, `hand0_right_rollover_normal_N`, `hand0_right_wall_normal_N`, `hand1_backwall_normal_N`, `hand1_base_normal_N`, `hand1_left_rollover_normal_N`, `hand1_left_wall_normal_N`, `hand1_lid_normal_N`, `hand1_logged_contact_count`, `hand1_max_tangent_speed_m_s`, `hand1_normal_sum_N`, `hand1_palm_demand_N`, `hand1_right_rollover_normal_N`, `hand1_right_wall_normal_N`, `hinge_backwall_rad`, `hinge_backwall_rate_rad_s`, `hinge_frontwall_rad`, `hinge_frontwall_rate_rad_s`, `hinge_left_back_ear_rad`, `hinge_left_back_ear_rate_rad_s`, `hinge_left_front_ear_rad`, `hinge_left_front_ear_rate_rad_s`, `hinge_left_rollover_rad`, `hinge_left_rollover_rate_rad_s`, `hinge_left_tuck_ear_rad`, `hinge_left_tuck_ear_rate_rad_s`, `hinge_left_wall_rad`, `hinge_left_wall_rate_rad_s`, `hinge_lid_rad`, `hinge_lid_rate_rad_s`, `hinge_right_back_ear_rad`, `hinge_right_back_ear_rate_rad_s`, `hinge_right_front_ear_rad`, `hinge_right_front_ear_rate_rad_s`, `hinge_right_rollover_rad`, `hinge_right_rollover_rate_rad_s`, `hinge_right_tuck_ear_rad`, `hinge_right_tuck_ear_rate_rad_s`, `hinge_right_wall_rad`, `hinge_right_wall_rate_rad_s`, `hinge_tuck_rad`, `hinge_tuck_rate_rad_s`

Limitations:

- Only exported accepted ancestry window; does not include every rejected continuation.
- Native state and broad-contact memory have different explicit clocks; missing force samples remain null.
- Broad-contact snapshots are sparse and do not include all environment forces.
- Historical assistance, manual ear placement and ideal latches are retained; no autonomous task-success inference.
- Geometry and controls change between branches; comparisons are not isolated causal interventions.

### Loaded contact after table return

[event_c7656be0a5290a235d269c97a01a88d29555a1b4e70f1e73c4bf3e8edf30a485](events/event_c7656be0a5290a235d269c97a01a88d29555a1b4e70f1e73c4bf3e8edf30a485.json)

Run: `historical_contact_segment_35`; source samples: `[0, 85]`.

force_time_s: 53.18500000033923–56.160000000332296 s.

state_time_s: 53.18500000033923–56.160000000332296 s.

**Observed:** Nonzero normal magnitudes coexist with a differently directed vertical resultant during the archived table-return continuation.

**Why retain:** Retain a different support configuration for the same force-direction diagnostic, without calling separate branches a controlled test.

**Window selection:** Retains the before/after response of this interaction in one window; no branch boundary is crossed.

Channels: `hand0_contacts`, `hand0_max_tangent_speed_m_s`, `hand0_normal_sum_N`, `hand0_world_Fz_N`, `hand1_contacts`, `hand1_max_tangent_speed_m_s`, `hand1_normal_sum_N`, `hand1_world_Fz_N`

Limitations:

- Sparse contact snapshots and subset only; missing contacts elsewhere are not excluded. Segment boundaries may reset state and parameters. No independent trial claim. Prior assistance, manual placements and ideal latches remain in source lineage.

### Tuck reopening in the saved release alternative

[event_d99d6cde589058853b9e7a3751a15163b27667077e38b278f03e07b0c0f33846](events/event_d99d6cde589058853b9e7a3751a15163b27667077e38b278f03e07b0c0f33846.json)

Run: `release_same_model_release_actual25485_run`; source samples: `[0, 1000]`.

force_time_s: None–151.16900000073025 s.

state_time_s: 146.17000000070638–151.17000000073025 s.

**Observed:** As logged hand contacts vanish, the tuck angle decreases through the saved unassisted-release branch.

**Why retain:** Keep the actual release response as a counterexample to judging a closed-looking configuration as retained.

**Window selection:** Full saved physical episode; geometric samples and force clocks retain their native coverage.

Channels: `hand0_normal_N`, `hand1_normal_N`, `lid_deg`, `logged_hand_contacts`, `tuck_deg`

Limitations:

- Force rows are saved feedback at each5ms endpoint; contact geometry can precede endpoint by1ms.
- Zero logged hand contacts does not rule out every environmental contact.
- An alternative branch with different controls, not a controlled glue/no-glue experiment.

### Loaded carton contact with tangential motion

[event_f1696c3b690ced6c89472c46c899a9359e8d12c5eaf46118df7552c905a4f655](events/event_f1696c3b690ced6c89472c46c899a9359e8d12c5eaf46118df7552c905a4f655.json)

Run: `historical_terminal_contact_window`; source samples: `[0, 199]`.

force_time_s: 87.48000000042614–88.4750000004309 s.

state_time_s: 87.48000000042614–88.4750000004309 s.

**Observed:** Saved hand-contact normal load coexists with relative tangential motion, and the subset contact count changes through the terminal window.

**Why retain:** Do not interpret aggregate contact force as a static carton grasp or tab-lock certificate.

**Window selection:** Keep baseline, response and subsequent state together: Saved hand-contact normal load coexists with relative tangential motion, and the subset contact count changes through the terminal window.

Channels: `hand0_count`, `hand0_max_tangent_speed_m_s`, `hand0_normal_N`, `hand1_count`, `hand1_max_tangent_speed_m_s`, `hand1_normal_N`

Limitations:

- Only actual_contacts subset200 samples; absent row contacts are absent from this logger subset, not proof no native contact elsewhere.
- Current final renderer uses later trajectory; this historical window retained as evidence of incomplete earlier stage only.

## Unassigned evidence and method

Primary-agent synthesis from original box_general_20261015 Harness evidence only, with no Bare Agent data and no new physics. The9251review paths were indexed, not individually interpreted. The selected movie ancestry, saved early diagnostics, insertion geometry and release alternatives were reviewed. Thirteen new Events retain native quantities and explicit sparse/delayed clocks; prior Events stay immutable. Historical model changes, manual initialization, ideal side locks and final authorized internal glue remain limitations. These are candidate experiences, not automatically adopted scientific results. Empty physical_conditions means no additional necessary or sufficient physical restriction was established, not universal applicability.
