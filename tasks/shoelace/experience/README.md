# shoelace: Events and physical experience

16 selected Events; 5 candidate Schemas. Counts follow distinct evidence and practical use, not a quota.

Open [the interactive view](index.html) locally for all channel plots. JSON is the unchanged machine-readable record. Historical observations and unverified transfer limits remain explicit.

## Candidate experience

### A moving wrist must be compared with fixed lace material

`shoelace_actual_material_transport` · candidate experience

[This Schema JSON](schemas/shoelace_actual_material_transport.json)

Tracked lace sections move far relative to their wrists in one adjustment, while another held adjustment has much smaller relative material displacement.

**Use:** Validate a held draw using fixed material sections in the moving-hand frame. Separate desired wrist motion from actual lace transport before attributing knot progress to the hands.

**Limits:** Endpoint aggregates can hide transient loss and recapture; branch controls/material differ and the tracked section does not represent every part of the lace.

**Observed scope:** Whole-interval tracked-section displacement reports for two original adjustments; summary observations are not synthetic time series.

Evidence:

- support: The refresh branch accumulates centimetre-scale material-to-wrist displacement.
  - [0_point_relative_wrist_change_mm_z](events/event_d8007def46ed76449689173da17f7d8cac195d04b8968e2008e9e9dafca760f7.json): samples 0–0, last = -25.89913852154821.
  - [1_point_relative_wrist_change_mm_z](events/event_d8007def46ed76449689173da17f7d8cac195d04b8968e2008e9e9dafca760f7.json): samples 0–0, last = -45.08590107153715.
- counterexample: The other original held-adjustment branch has millimetre-scale relative displacement.
  - [0_point_relative_wrist_change_mm_z](events/event_e42a0a007d6cc9b11a4c99e6fe5c0d79927547fef761bd24997b91bf994fb4e5.json): samples 0–0, last = 0.37989328515865284.
  - [1_point_relative_wrist_change_mm_z](events/event_e42a0a007d6cc9b11a4c99e6fe5c0d79927547fef761bd24997b91bf994fb4e5.json): samples 0–0, last = -1.2967830452206703.

### A stationary material point does not establish whole-strand stability

`shoelace_anchor_free_strand_separation` · candidate experience

[This Schema JSON](schemas/shoelace_anchor_free_strand_separation.json)

A recorded material point can remain stationary while the free strand continues falling and settling; that local stability cannot certify stability of the entire tied configuration.

**Use:** Observe free portions of the strand and its configuration after release, not only anchor or shoe motion, before deciding the final state is stable.

**Limits:** Geometric settling does not prove knot tightness, holding capacity or no slip under a later load.

**Observed scope:** Final saved E10 block only, separated from native/E50 migrations. Derived geometry channels; no new physics.

Evidence:

- support: Selected material-point heights remain fixed while another sampled vertex and centroid heights descend.
  - [lace1_end0_z_m](events/event_79dec5338095b93c34eed31cc67872361443a6be06c5bd410320904f3c8f5c9e.json): samples 0–395, delta = 0.0.
  - [lace1_end1_z_m](events/event_79dec5338095b93c34eed31cc67872361443a6be06c5bd410320904f3c8f5c9e.json): samples 0–395, delta = -0.044369321200065315.
  - [lace1_centroid_z_m](events/event_79dec5338095b93c34eed31cc67872361443a6be06c5bd410320904f3c8f5c9e.json): samples 0–395, delta = -0.02630123345773097.
  - [lace1_mean_vertex_delta_m](events/event_79dec5338095b93c34eed31cc67872361443a6be06c5bd410320904f3c8f5c9e.json): samples 0–395, max = 0.0026874889475033367.
  - [lace1_mean_vertex_delta_m](events/event_79dec5338095b93c34eed31cc67872361443a6be06c5bd410320904f3c8f5c9e.json): samples 0–395, last = 5.442652998188428e-06.

### A contact patch on one hand is not a bilateral held fold

`shoelace_bilateral_patch_tracking` · candidate experience

[This Schema JSON](schemas/shoelace_bilateral_patch_tracking.json)

The balanced-refresh branch begins with opposed contact on one hand but no opposed index contact on the other and later loses both; another branch retains bilateral opposed patches through its saved adjustment.

**Use:** Before a two-hand draw, check each hand and the material intervals shared by opposing patches. Recheck through motion; a deeper individual pad margin is not enough.

**Limits:** The opposed predicate and patch count do not prove adequate force or no slip. E10 and E50 branches have different material/init histories, so this is not a controlled stiffness comparison.

**Observed scope:** Full original adjustment diagnostics12.04–13.76s,E50 13.02–14.5s,and delivered E10 10.92–18.8s; branches and intended actions differ.

Evidence:

- support: The failed adjustment has no right index patch at its start and no opposed patches on either hand at its end.
  - [1_index_patch_count](events/event_4834be05fd351929e4c15f03c093da82b3cf45000d690dab194edcb503723d76.json): samples 0–86, first = 0.0.
  - [0_opposed](events/event_4834be05fd351929e4c15f03c093da82b3cf45000d690dab194edcb503723d76.json): samples 0–86, last = 0.0.
  - [1_opposed](events/event_4834be05fd351929e4c15f03c093da82b3cf45000d690dab194edcb503723d76.json): samples 0–86, last = 0.0.
- counterexample: The E50 adjustment retains both opposed predicates through the supplied interval.
  - [0_opposed](events/event_503bc81153ab9f2665025eb0f3b9dbc0e66e75cfc3e1cfb6252743810a7a5c92.json): samples 0–74, min = 0.0.
  - [1_opposed](events/event_503bc81153ab9f2665025eb0f3b9dbc0e66e75cfc3e1cfb6252743810a7a5c92.json): samples 0–74, min = 0.0.
- boundary: The delivered E10 suffix ends with both patch counts empty; opening/release context must be distinguished from an acquisition failure.
  - [0_thumb_patch_count](events/event_b63edf5db204e1c13ec719e60c087cc2c422fa60eff679252f6c90e9f3a2035e.json): samples 0–394, last = 0.0.
  - [1_thumb_patch_count](events/event_b63edf5db204e1c13ec719e60c087cc2c422fa60eff679252f6c90e9f3a2035e.json): samples 0–394, last = 0.0.

### Friction force can coexist with tangential material motion

`shoelace_contact_force_with_sliding` · candidate experience

[This Schema JSON](schemas/shoelace_contact_force_with_sliding.json)

The archived patches have nonzero normal and friction-force aggregates together with nonzero relative tangential speed.

**Use:** When checking retention, read relative material velocity with the patch forces; nonzero friction is not a sticking certificate and body-summed force cannot identify local dissipation.

**Limits:** Sparse samples do not separate all microslip mechanisms. Body force dotted with mean velocity is explicitly not per-contact work.

**Observed scope:** Two original sparse read-only patch diagnostics. Not matched material experiments or real-world friction calibration.

Evidence:

- support: The thumb patch has force and relative tangential speed during the supplied E10 diagnostic.
  - [hand0_thumb_normal_vertex_magnitude_sum_N](events/event_34480fd945de2baf5a949db30020069904846060f2499f80002ddf5460b7e9cf.json): samples 0–3, max = 2.100608578028223.
  - [hand0_thumb_friction_vertex_magnitude_sum_N](events/event_34480fd945de2baf5a949db30020069904846060f2499f80002ddf5460b7e9cf.json): samples 0–3, max = 2.0085236709483154.
  - [hand0_thumb_weighted_relative_tangent_speed_mm_s](events/event_34480fd945de2baf5a949db30020069904846060f2499f80002ddf5460b7e9cf.json): samples 0–3, max = 13.625893044292441.
- boundary: The E5 diagnostic retains the same distinction under another configuration.
  - [hand0_thumb_normal_vertex_magnitude_sum_N](events/event_4a74785805dd145a3da668519bc748dae8cf13a2a84ad793e5bb21000207c21f.json): samples 0–3, max = 0.17102517547865986.
  - [hand0_thumb_weighted_relative_tangent_speed_mm_s](events/event_4a74785805dd145a3da668519bc748dae8cf13a2a84ad793e5bb21000207c21f.json): samples 0–3, max = 3.8433065925250856.

### Hands-off clearance and strand settling answer different questions

`shoelace_release_clearance_and_settling` · candidate experience

[This Schema JSON](schemas/shoelace_release_clearance_and_settling.json)

A release interval has positive saved-frame hand separation while the two strands retain different motion levels and elastic-energy responses.

**Use:** Verify actual hand clearance before evaluating free settling, then inspect both strands over a declared interval. Do not use empty contact pairs, a quiet strand or empirical decay as a knot or calibrated-damping certificate.

**Limits:** AABB separation certifies saved meshes only; windowed native velocities do not certify continuous-time clearance or central knot topology.

**Observed scope:** Original E5 NH axial-EA1.5 settled-free-hold branch34.0–38.0s. This later experiment is not silently substituted into the older delivered E10 animation.

Evidence:

- support: The declared4s saved interval has positive separation lower bounds from both hands.
  - [hand0_minimum_clearance_mm](events/event_010c24fd11af04e364f13c50dbeebf361a000ead2c0afa4ef02ed1e4ea288ff6.json): samples 0–0, last = 54.01974554232269.
  - [hand1_minimum_clearance_mm](events/event_010c24fd11af04e364f13c50dbeebf361a000ead2c0afa4ef02ed1e4ea288ff6.json): samples 0–0, last = 66.25256176371506.
- support: The second strand remains more active across these half-second windows despite both hands being clear.
  - [A_rms_speed_median_mm_s](events/event_e8288497c900f41693fbd4198015ab77b501b14529cd062875a12445c214d591.json): samples 0–7, max = 0.23678593667698555.
  - [B_rms_speed_median_mm_s](events/event_e8288497c900f41693fbd4198015ab77b501b14529cd062875a12445c214d591.json): samples 0–7, max = 4.269391908569265.
  - [B_rms_speed_median_mm_s](events/event_e8288497c900f41693fbd4198015ab77b501b14529cd062875a12445c214d591.json): samples 0–7, last = 1.0707490599650074.
  - [B_elastic_end_mJ](events/event_e8288497c900f41693fbd4198015ab77b501b14529cd062875a12445c214d591.json): samples 0–7, last = 0.1417697834781448.

## Recorded Events

### Verified saved-frame hand separation after release

[event_010c24fd11af04e364f13c50dbeebf361a000ead2c0afa4ef02ed1e4ea288ff6](events/event_010c24fd11af04e364f13c50dbeebf361a000ead2c0afa4ef02ed1e4ea288ff6.json)

Run: `release_E5_NH_axial_EA15_settled_free_hold_20261102`; source samples: `[0, 0]`.

state_time_s: 38.00000000000214–38.00000000000214 s.

**Observed:** All declared saved frames have the reported positive mesh-separation lower bounds.

**Why retain:** Separate a hands-off test from a pose still supported by a hand, while retaining the lack of continuous-time and knot proof.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `hand0_final_clearance_mm`, `hand0_minimum_clearance_mm`, `hand1_final_clearance_mm`, `hand1_minimum_clearance_mm`

Limitations:

- AABB positive separation establishes saved-frame noncontact only. Zero bounds are inconclusive. No continuous sweep or knot certificate.

### Verified saved-frame hand separation after release

[event_27d4cd4517f19bb78387aafc1fd116107dd0e763c118c4e4386b45afdb6975ae](events/event_27d4cd4517f19bb78387aafc1fd116107dd0e763c118c4e4386b45afdb6975ae.json)

Run: `release_NH10_fixed_release_shear4_20261103`; source samples: `[0, 0]`.

state_time_s: 13.399999999998013–13.399999999998013 s.

**Observed:** All declared saved frames have the reported positive mesh-separation lower bounds.

**Why retain:** Separate a hands-off test from a pose still supported by a hand, while retaining the lack of continuous-time and knot proof.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `hand0_final_clearance_mm`, `hand0_minimum_clearance_mm`, `hand1_final_clearance_mm`, `hand1_minimum_clearance_mm`

Limitations:

- AABB positive separation establishes saved-frame noncontact only. Zero bounds are inconclusive. No continuous sweep or knot certificate.

### Loaded finger patches with recorded relative tangential motion

[event_34480fd945de2baf5a949db30020069904846060f2499f80002ddf5460b7e9cf](events/event_34480fd945de2baf5a949db30020069904846060f2499f80002ddf5460b7e9cf.json)

Run: `friction_E10_pad_pose_tracking_local_20261101`; source samples: `[0, 3]`.

state_time_s: 15.019999999997115–16.519999999997207 s.

**Observed:** Recorded contact-force aggregates and relative tangential speeds coexist over the supplied diagnostic window.

**Why retain:** Distinguish contact/friction force from actual retention when testing a held fold.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `hand0_index_body_friction_dot_mean_relative_velocity_W`, `hand0_index_friction_vertex_magnitude_sum_N`, `hand0_index_normal_vertex_magnitude_sum_N`, `hand0_index_weighted_relative_tangent_speed_mm_s`, `hand0_thumb_body_friction_dot_mean_relative_velocity_W`, `hand0_thumb_friction_vertex_magnitude_sum_N`, `hand0_thumb_normal_vertex_magnitude_sum_N`, `hand0_thumb_weighted_relative_tangent_speed_mm_s`, `hand1_index_body_friction_dot_mean_relative_velocity_W`, `hand1_index_friction_vertex_magnitude_sum_N`, `hand1_index_normal_vertex_magnitude_sum_N`, `hand1_index_weighted_relative_tangent_speed_mm_s`, `hand1_thumb_body_friction_dot_mean_relative_velocity_W`, `hand1_thumb_friction_vertex_magnitude_sum_N`, `hand1_thumb_normal_vertex_magnitude_sum_N`, `hand1_thumb_weighted_relative_tangent_speed_mm_s`

Limitations:

- Sparse diagnostic snapshots, no interpolation. Nonzero friction/normal load does not prove zero local slip. Body-summed dot product mixes patches.

### Loaded finger patches with recorded relative tangential motion

[event_3ef1286ddae27ffa9e5c9aecfc92dc535b71d16ce7cdf2af31a831920399f83e](events/event_3ef1286ddae27ffa9e5c9aecfc92dc535b71d16ce7cdf2af31a831920399f83e.json)

Run: `friction_main_E10_preclose_tracking_draw_13p62_15p3_20261031`; source samples: `[0, 4]`.

state_time_s: 13.81999999999778–14.619999999997336 s.

**Observed:** Recorded contact-force aggregates and relative tangential speeds coexist over the supplied diagnostic window.

**Why retain:** Distinguish contact/friction force from actual retention when testing a held fold.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `hand0_index_body_friction_dot_mean_relative_velocity_W`, `hand0_index_friction_vertex_magnitude_sum_N`, `hand0_index_normal_vertex_magnitude_sum_N`, `hand0_index_weighted_relative_tangent_speed_mm_s`, `hand0_thumb_body_friction_dot_mean_relative_velocity_W`, `hand0_thumb_friction_vertex_magnitude_sum_N`, `hand0_thumb_normal_vertex_magnitude_sum_N`, `hand0_thumb_weighted_relative_tangent_speed_mm_s`, `hand1_index_body_friction_dot_mean_relative_velocity_W`, `hand1_index_friction_vertex_magnitude_sum_N`, `hand1_index_normal_vertex_magnitude_sum_N`, `hand1_index_weighted_relative_tangent_speed_mm_s`, `hand1_thumb_body_friction_dot_mean_relative_velocity_W`, `hand1_thumb_friction_vertex_magnitude_sum_N`, `hand1_thumb_normal_vertex_magnitude_sum_N`, `hand1_thumb_weighted_relative_tangent_speed_mm_s`

Limitations:

- Sparse diagnostic snapshots, no interpolation. Nonzero friction/normal load does not prove zero local slip. Body-summed dot product mixes patches.

### Bilateral contact evolution during the full saved adjustment

[event_4834be05fd351929e4c15f03c093da82b3cf45000d690dab194edcb503723d76](events/event_4834be05fd351929e4c15f03c093da82b3cf45000d690dab194edcb503723d76.json)

Run: `history_main_E10_refresh_balanced_12p02_14p5_20261031`; source samples: `[0, 86]`.

state_time_s: 12.039999999998766–13.759999999997813 s.

**Observed:** The complete recorded adjustment tracks each hand and each thumb/index patch, including patch loss where present.

**Why retain:** Do not accept one deep contact or one successful hand as evidence of a bilateral held draw.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `0_index_minimum_distal_margin_mm`, `0_index_patch_count`, `0_opposed`, `0_thumb_minimum_distal_margin_mm`, `0_thumb_patch_count`, `1_index_minimum_distal_margin_mm`, `1_index_patch_count`, `1_opposed`, `1_thumb_minimum_distal_margin_mm`, `1_thumb_patch_count`

Limitations:

- Loaded contact predicates do not certify retained material, knot topology or future stability.

### Loaded finger patches with recorded relative tangential motion

[event_4a74785805dd145a3da668519bc748dae8cf13a2a84ad793e5bb21000207c21f](events/event_4a74785805dd145a3da668519bc748dae8cf13a2a84ad793e5bb21000207c21f.json)

Run: `friction_E5_early_preload_hold_20261102`; source samples: `[0, 3]`.

state_time_s: 3.9999999999996705–4.599999999999871 s.

**Observed:** Recorded contact-force aggregates and relative tangential speeds coexist over the supplied diagnostic window.

**Why retain:** Distinguish contact/friction force from actual retention when testing a held fold.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `hand0_index_body_friction_dot_mean_relative_velocity_W`, `hand0_index_friction_vertex_magnitude_sum_N`, `hand0_index_normal_vertex_magnitude_sum_N`, `hand0_index_weighted_relative_tangent_speed_mm_s`, `hand0_thumb_body_friction_dot_mean_relative_velocity_W`, `hand0_thumb_friction_vertex_magnitude_sum_N`, `hand0_thumb_normal_vertex_magnitude_sum_N`, `hand0_thumb_weighted_relative_tangent_speed_mm_s`, `hand1_index_body_friction_dot_mean_relative_velocity_W`, `hand1_index_friction_vertex_magnitude_sum_N`, `hand1_index_normal_vertex_magnitude_sum_N`, `hand1_index_weighted_relative_tangent_speed_mm_s`, `hand1_thumb_body_friction_dot_mean_relative_velocity_W`, `hand1_thumb_friction_vertex_magnitude_sum_N`, `hand1_thumb_normal_vertex_magnitude_sum_N`, `hand1_thumb_weighted_relative_tangent_speed_mm_s`

Limitations:

- Sparse diagnostic snapshots, no interpolation. Nonzero friction/normal load does not prove zero local slip. Body-summed dot product mixes patches.

### Saved native response during an initial pickup attempt

[event_5001ebafcb60b895d7a88e92a85586e60c10c9d8f0d6ff1d4ffcf31914d3ef4e](events/event_5001ebafcb60b895d7a88e92a85586e60c10c9d8f0d6ff1d4ffcf31914d3ef4e.json)

Run: `historical_initial_pickup_native`; source samples: `[0, 121]`.

state_time_s: 140.8–142.0 s.

**Observed:** Both strands retain their complete supplied length and deformation diagnostics throughout the initial1.2s attempt.

**Why retain:** Keep the beginning-of-task native response and its limitation separately from the later held-draw and release branches.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `A_centerline_length_m`, `A_minimum_detF`, `B_centerline_length_m`, `B_minimum_detF`

Limitations:

- Actual timestep sensitivity not accepted
- Hand/shoe conflict would stop; no full rigid-shoe coupling claim
- Material candidate not identified
- No full tying or grasp success claim

### Bilateral contact evolution during the full saved adjustment

[event_503bc81153ab9f2665025eb0f3b9dbc0e66e75cfc3e1cfb6252743810a7a5c92](events/event_503bc81153ab9f2665025eb0f3b9dbc0e66e75cfc3e1cfb6252743810a7a5c92.json)

Run: `history_held_green_deepen3_E50_gpu2_13p0_14p5_20261031`; source samples: `[0, 74]`.

state_time_s: 13.019999999998223–14.499999999997403 s.

**Observed:** The complete recorded adjustment tracks each hand and each thumb/index patch, including patch loss where present.

**Why retain:** Do not accept one deep contact or one successful hand as evidence of a bilateral held draw.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `0_index_minimum_distal_margin_mm`, `0_index_patch_count`, `0_opposed`, `0_thumb_minimum_distal_margin_mm`, `0_thumb_patch_count`, `1_index_minimum_distal_margin_mm`, `1_index_patch_count`, `1_opposed`, `1_thumb_minimum_distal_margin_mm`, `1_thumb_patch_count`

Limitations:

- Loaded contact predicates do not certify retained material, knot topology or future stability.

### Verified saved-frame hand separation after release

[event_5edc29cf1200bb97b9e84591a52536dfec544b04db4e54eea05d01fd5f4fb465](events/event_5edc29cf1200bb97b9e84591a52536dfec544b04db4e54eea05d01fd5f4fb465.json)

Run: `release_NH10_extra_outward30mm_release_20261102`; source samples: `[0, 0]`.

state_time_s: 13.399999999998013–13.399999999998013 s.

**Observed:** All declared saved frames have the reported positive mesh-separation lower bounds.

**Why retain:** Separate a hands-off test from a pose still supported by a hand, while retaining the lack of continuous-time and knot proof.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `hand0_final_clearance_mm`, `hand0_minimum_clearance_mm`, `hand1_final_clearance_mm`, `hand1_minimum_clearance_mm`

Limitations:

- AABB positive separation establishes saved-frame noncontact only. Zero bounds are inconclusive. No continuous sweep or knot certificate.

### Strand settling with stationary sampled material points

[event_79dec5338095b93c34eed31cc67872361443a6be06c5bd410320904f3c8f5c9e](events/event_79dec5338095b93c34eed31cc67872361443a6be06c5bd410320904f3c8f5c9e.json)

Run: `String_World_E10`; source samples: `[0, 395]`.

state_time_s: 58.5–66.4 s.

**Observed:** One sampled strand vertex stays fixed while another sampled vertex and the strand centroid descend during the final saved E10 block.

**Why retain:** Keep whole-strand settling evidence when assessing a knot or release; a stationary material point cannot describe the rest of the strand.

**Window selection:** Keep baseline, response and subsequent state together: One sampled strand vertex stays fixed while another sampled vertex and the strand centroid descend during the final saved E10 block.

Channels: `lace0_centroid_x_m`, `lace0_centroid_y_m`, `lace0_centroid_z_m`, `lace0_end0_z_m`, `lace0_end1_z_m`, `lace0_maximum_z_m`, `lace0_mean_vertex_delta_m`, `lace0_minimum_z_m`, `lace1_centroid_x_m`, `lace1_centroid_y_m`, `lace1_centroid_z_m`, `lace1_end0_z_m`, `lace1_end1_z_m`, `lace1_maximum_z_m`, `lace1_mean_vertex_delta_m`, `lace1_minimum_z_m`

Limitations:

- Per-contact forces and tension are not available in this geometry packet. Knot topology or static holding capacity not inferred from appearance.
- Selected vertex indices are material-point samples, not a topologically verified endpoint classification; their fixed positions do not prove other points are fixed. No velocity inference across unequal sampling/migration.

### Material and wrist displacement over an actual adjustment

[event_9e76f8fb4511513f8ebe314f82e3029073bd3f12fd559461b8aa127c693ba658](events/event_9e76f8fb4511513f8ebe314f82e3029073bd3f12fd559461b8aa127c693ba658.json)

Run: `transport_rebound_warm_E10_20261030`; source samples: `[0, 0]`.

state_time_s: 18.799999999999994–18.799999999999994 s.

**Observed:** The report compares fixed material sections with wrist displacement over the same interval.

**Why retain:** Check that a held fold follows the hands instead of treating wrist motion as cloth or lace transport.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `0_material_point_displacement_mm_x`, `0_material_point_displacement_mm_y`, `0_material_point_displacement_mm_z`, `0_point_relative_wrist_change_mm_x`, `0_point_relative_wrist_change_mm_y`, `0_point_relative_wrist_change_mm_z`, `0_wrist_displacement_mm_x`, `0_wrist_displacement_mm_y`, `0_wrist_displacement_mm_z`, `1_material_point_displacement_mm_x`, `1_material_point_displacement_mm_y`, `1_material_point_displacement_mm_z`, `1_point_relative_wrist_change_mm_x`, `1_point_relative_wrist_change_mm_y`, `1_point_relative_wrist_change_mm_z`, `1_wrist_displacement_mm_x`, `1_wrist_displacement_mm_y`, `1_wrist_displacement_mm_z`

Limitations:

- Whole-window displacement summary only; not time-resolved movement or a causal material comparison.

### Bilateral contact evolution during the full saved adjustment

[event_b63edf5db204e1c13ec719e60c087cc2c422fa60eff679252f6c90e9f3a2035e](events/event_b63edf5db204e1c13ec719e60c087cc2c422fa60eff679252f6c90e9f3a2035e.json)

Run: `history_rebound_warm_E10_20261030`; source samples: `[0, 394]`.

state_time_s: 10.919999999999387–18.799999999999994 s.

**Observed:** The complete recorded adjustment tracks each hand and each thumb/index patch, including patch loss where present.

**Why retain:** Do not accept one deep contact or one successful hand as evidence of a bilateral held draw.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `0_index_minimum_distal_margin_mm`, `0_index_patch_count`, `0_opposed`, `0_thumb_minimum_distal_margin_mm`, `0_thumb_patch_count`, `1_index_minimum_distal_margin_mm`, `1_index_patch_count`, `1_opposed`, `1_thumb_minimum_distal_margin_mm`, `1_thumb_patch_count`

Limitations:

- Loaded contact predicates do not certify retained material, knot topology or future stability.

### Material and wrist displacement over an actual adjustment

[event_d8007def46ed76449689173da17f7d8cac195d04b8968e2008e9e9dafca760f7](events/event_d8007def46ed76449689173da17f7d8cac195d04b8968e2008e9e9dafca760f7.json)

Run: `transport_main_E10_refresh_balanced_12p02_14p5_20261031`; source samples: `[0, 0]`.

state_time_s: 13.759999999997813–13.759999999997813 s.

**Observed:** The report compares fixed material sections with wrist displacement over the same interval.

**Why retain:** Check that a held fold follows the hands instead of treating wrist motion as cloth or lace transport.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `0_material_point_displacement_mm_x`, `0_material_point_displacement_mm_y`, `0_material_point_displacement_mm_z`, `0_point_relative_wrist_change_mm_x`, `0_point_relative_wrist_change_mm_y`, `0_point_relative_wrist_change_mm_z`, `0_wrist_displacement_mm_x`, `0_wrist_displacement_mm_y`, `0_wrist_displacement_mm_z`, `1_material_point_displacement_mm_x`, `1_material_point_displacement_mm_y`, `1_material_point_displacement_mm_z`, `1_point_relative_wrist_change_mm_x`, `1_point_relative_wrist_change_mm_y`, `1_point_relative_wrist_change_mm_z`, `1_wrist_displacement_mm_x`, `1_wrist_displacement_mm_y`, `1_wrist_displacement_mm_z`

Limitations:

- Whole-window displacement summary only; not time-resolved movement or a causal material comparison.

### Verified saved-frame hand separation after release

[event_dfc20347b2f0323f271578fa8704304b0d241cff77ce9bbf452abfc3bce9c6c2](events/event_dfc20347b2f0323f271578fa8704304b0d241cff77ce9bbf452abfc3bce9c6c2.json)

Run: `release_NH10_newmaterial_finish_surface_seat_20261103_maui`; source samples: `[0, 0]`.

state_time_s: 22.000000000003904–22.000000000003904 s.

**Observed:** All declared saved frames have the reported positive mesh-separation lower bounds.

**Why retain:** Separate a hands-off test from a pose still supported by a hand, while retaining the lack of continuous-time and knot proof.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `hand0_final_clearance_mm`, `hand0_minimum_clearance_mm`, `hand1_final_clearance_mm`, `hand1_minimum_clearance_mm`

Limitations:

- AABB positive separation establishes saved-frame noncontact only. Zero bounds are inconclusive. No continuous sweep or knot certificate.

### Material and wrist displacement over an actual adjustment

[event_e42a0a007d6cc9b11a4c99e6fe5c0d79927547fef761bd24997b91bf994fb4e5](events/event_e42a0a007d6cc9b11a4c99e6fe5c0d79927547fef761bd24997b91bf994fb4e5.json)

Run: `transport_held_green_deepen3_E50_gpu2_13p0_14p5_20261031`; source samples: `[0, 0]`.

state_time_s: 14.499999999997403–14.499999999997403 s.

**Observed:** The report compares fixed material sections with wrist displacement over the same interval.

**Why retain:** Check that a held fold follows the hands instead of treating wrist motion as cloth or lace transport.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `0_material_point_displacement_mm_x`, `0_material_point_displacement_mm_y`, `0_material_point_displacement_mm_z`, `0_point_relative_wrist_change_mm_x`, `0_point_relative_wrist_change_mm_y`, `0_point_relative_wrist_change_mm_z`, `0_wrist_displacement_mm_x`, `0_wrist_displacement_mm_y`, `0_wrist_displacement_mm_z`, `1_material_point_displacement_mm_x`, `1_material_point_displacement_mm_y`, `1_material_point_displacement_mm_z`, `1_point_relative_wrist_change_mm_x`, `1_point_relative_wrist_change_mm_y`, `1_point_relative_wrist_change_mm_z`, `1_wrist_displacement_mm_x`, `1_wrist_displacement_mm_y`, `1_wrist_displacement_mm_z`

Limitations:

- Whole-window displacement summary only; not time-resolved movement or a causal material comparison.

### Two strands settle differently during the same hands-off hold

[event_e8288497c900f41693fbd4198015ab77b501b14529cd062875a12445c214d591](events/event_e8288497c900f41693fbd4198015ab77b501b14529cd062875a12445c214d591.json)

Run: `settling_E5_NH_axial_EA15_settled_free_hold_20261102`; source samples: `[0, 7]`.

state_time_s: 34.52000000001025–38.00000000000214 s.

**Observed:** The saved half-second windows show unequal strand velocities and changing elastic energy after hand unloading.

**Why retain:** Avoid judging all-strand settling from a single quiet strand or interpreting empirical decay as an identified damping coefficient.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `A_elastic_end_mJ`, `A_p95_material_excursion_mm`, `A_rms_speed_max_mm_s`, `A_rms_speed_median_mm_s`, `B_elastic_end_mJ`, `B_p95_material_excursion_mm`, `B_rms_speed_max_mm_s`, `B_rms_speed_median_mm_s`

Limitations:

- Empty active pairs alone are not a geometric clearance certificate.
- Saved50Hz response; no high-frequency spectrum or continuous trajectory certificate.
- Empirical response decay includes friction, contact changes and integration, not identified textile viscosity.
- Small motion and two visible folds do not certify the central bow-knot topology.

## Unassigned evidence and method

Primary-agent synthesis after full-history inventory and all saved result/diagnostic screening; selected physical episodes, failures and model boundaries reviewed, not a summary of the final video alone. Historical reports and full supplied sequences remain independently available. No new physics; rejected and unconverged steps are not observations of accepted states. These are candidate experiences, not automatically adopted scientific or hardware results. Empty physical_conditions does not imply universal validity.

- event_5001ebafcb60b895d7a88e92a85586e60c10c9d8f0d6ff1d4ffcf31914d3ef4e: Retained for historical comparison or model/release boundary; not independent evidence for an additional distinct transferable lesson.
- event_dfc20347b2f0323f271578fa8704304b0d241cff77ce9bbf452abfc3bce9c6c2: Retained for historical comparison or model/release boundary; not independent evidence for an additional distinct transferable lesson.
- event_27d4cd4517f19bb78387aafc1fd116107dd0e763c118c4e4386b45afdb6975ae: Retained for historical comparison or model/release boundary; not independent evidence for an additional distinct transferable lesson.
- event_5edc29cf1200bb97b9e84591a52536dfec544b04db4e54eea05d01fd5f4fb465: Retained for historical comparison or model/release boundary; not independent evidence for an additional distinct transferable lesson.
- event_3ef1286ddae27ffa9e5c9aecfc92dc535b71d16ce7cdf2af31a831920399f83e: Retained for historical comparison or model/release boundary; not independent evidence for an additional distinct transferable lesson.
- event_9e76f8fb4511513f8ebe314f82e3029073bd3f12fd559461b8aa127c693ba658: Retained for historical comparison or model/release boundary; not independent evidence for an additional distinct transferable lesson.
