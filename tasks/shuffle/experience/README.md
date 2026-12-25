# shuffle: Events and physical experience

7 selected Events; 3 candidate Schemas. Counts follow distinct evidence and practical use, not a quota.

Open [the interactive view](index.html) locally for all channel plots. JSON is the unchanged machine-readable record. Historical observations and unverified transfer limits remain explicit.

## Candidate experience

### Packet-wide proximity and load can hide departing layers

`shuffle_layerwise_support` · candidate experience

[This Schema JSON](schemas/shuffle_layerwise_support.json)

Different layers separate by different amounts under the same prescribed hand movement, and inter-card forces alter how hand support reaches the outer-card subset.

**Use:** Before bending or releasing a packet, inspect the least-supported layers and their actual relative motion. Use subset force transmission rather than total hand load as evidence that the whole stack is held.

**Limits:** Fixed-witness gaps are not instantaneous contact distances; the20ms force cache and40ms geometry trace are different observations and do not form a continuous force history.

**Observed scope:** 54-card original exploratory native prefix,0–40ms geometry and20ms local-solve force cache; not the earlier7.26s visual demo or a completed physical shuffle. Later original v231 reanalysis of the last v230 saved20/22ms geometries retains the same per-layer coverage issue; no all-free success follows.

Evidence:

- support: The outer material witness has large relative tangential motion by40ms while inner-layer separation differs.
  - [card53_relative_tangential_motion_mm](events/event_74d6872798c65d50cb53b860038405d24d5838af7c419f39f0777ded4fc8a233.json): samples 0–20, last = 18.816566735770916.
  - [card27_relative_tangential_motion_mm](events/event_74d6872798c65d50cb53b860038405d24d5838af7c419f39f0777ded4fc8a233.json): samples 0–20, last = 0.7308362905404868.
  - [card53_signed_initial_normal_gap_mm](events/event_74d6872798c65d50cb53b860038405d24d5838af7c419f39f0777ded4fc8a233.json): samples 0–20, last = 3.955579400625007.
- support: The outer-six subset receives hand vertical force and a separate opposing inter-card contribution at20ms.
  - [right_outer_six_hand_z_N](events/event_467cafefd7ea00c38ab908b91d82e9c4ccf1521712fbb75e22f6d9faf71b9dd9.json): samples 0–0, last = 0.22279838280025066.
  - [right_outer_six_card_card_z_N](events/event_467cafefd7ea00c38ab908b91d82e9c4ccf1521712fbb75e22f6d9faf71b9dd9.json): samples 0–0, last = -0.06577658532128229.
  - [right_outer_six_weight_N](events/event_467cafefd7ea00c38ab908b91d82e9c4ccf1521712fbb75e22f6d9faf71b9dd9.json): samples 0–0, last = 0.07660224541271961.
- boundary: At the last saved20/22ms handoff geometries, only4of27right cards lie within both main/thumb envelopes while all27left cards do.
  - [hand0_both_envelope_cards](events/event_23c89b2eae86563eb920a104bc8d2ec7fa59424e45f1642966b4071a6fe863cd.json): samples 0–1, min = 27.0.
  - [hand1_both_envelope_cards](events/event_23c89b2eae86563eb920a104bc8d2ec7fa59424e45f1642966b4071a6fe863cd.json): samples 0–1, max = 4.0.

### The nearest hand surface may not oppose the packet

`shuffle_opposing_surface_coverage` · candidate experience

[This Schema JSON](schemas/shuffle_opposing_surface_coverage.json)

The same card can be close to some hand surface yet substantially farther from the subset of surfaces oriented to oppose it. A later gap-reducing static adjustment is still geometrically inadmissible.

**Use:** When planning a packet pinch, check actual opposing surface coverage across the layers before using a small nearest-surface distance as readiness evidence. Retain full clearance and orientation checks after any gap-reducing pose adjustment.

**Limits:** Surface orientation and distance do not alone establish contact force, friction margin or dynamic retention.

**Observed scope:** One saved geometry query from the original54-card Harness; an actual mesh query, not a grasp experiment.

Evidence:

- support: Card0 has different nearest distances to whole main-hand surfaces and the opposing-x subset.
  - [hand0_whole_main_card0_distance_mm](events/event_762164bebafdcbb0f1c246c5c76af3d83cd97f080c83761f7c2828f5d5040df5.json): samples 0–0, last = 0.2822406290949099.
  - [hand0_opposing_x_main_card0_distance_mm](events/event_762164bebafdcbb0f1c246c5c76af3d83cd97f080c83761f7c2828f5d5040df5.json): samples 0–0, last = 3.259318368944934.
- boundary: A later static candidate lowers its gap objective but violates13native-clearance features and the orientation guard. It was not physically executed.
  - [gap_objective_before](events/event_64b4fa52ba91ae1a60cc4b8aca9563dea654c837a08d9d4c9d220ce502aafa83.json): samples 0–0, last = 4.543997893618607.
  - [gap_objective_after](events/event_64b4fa52ba91ae1a60cc4b8aca9563dea654c837a08d9d4c9d220ce502aafa83.json): samples 0–0, last = 0.8311042379808153.
  - [violating_features](events/event_64b4fa52ba91ae1a60cc4b8aca9563dea654c837a08d9d4c9d220ce502aafa83.json): samples 0–0, last = 13.0.
  - [orientation_margin](events/event_64b4fa52ba91ae1a60cc4b8aca9563dea654c837a08d9d4c9d220ce502aafa83.json): samples 0–0, last = -0.0034511212570659255.

### Flatness and placement stability are separate

`shuffle_shape_pose_separation` · candidate experience

[This Schema JSON](schemas/shuffle_shape_pose_separation.json)

Return toward flat card shapes does not imply that the packet has stopped changing position; shape and placement should be checked separately.

**Use:** Use shape deviation to identify relaxation, then examine centroid/pose history before ending placement observation.

**Limits:** Plane deviation is not strain, force or energy; centroid stability alone cannot certify no card ejection or correct interleaving.

**Observed scope:** One prescribed-IK FEM shuffle with initialized grasp constraints; two event windows share a boundary and are not independent trials.

Evidence:

- support: Median best-fit-plane deviation increases during manipulation then decreases.
  - [median_card_plane_rms_m](events/event_3e72447be9ec24622433a5285ef42c62e4d20af4cb8f7877eefcd4f3c21cdf34.json): samples 0–230, first = 7.426513626285214e-09.
  - [median_card_plane_rms_m](events/event_3e72447be9ec24622433a5285ef42c62e4d20af4cb8f7877eefcd4f3c21cdf34.json): samples 0–230, max = 0.003063569776713848.
  - [median_card_plane_rms_m](events/event_3e72447be9ec24622433a5285ef42c62e4d20af4cb8f7877eefcd4f3c21cdf34.json): samples 0–230, last = 0.0001096696505555883.
- support: Later packet motion continues even when plane deviation is small.
  - [median_card_plane_rms_m](events/event_87f4f896967b9f4c03a9ff76751dd2708d5ab36a0c34c591090ce9e3130defbc.json): samples 230–363, last = 3.073777406825684e-05.
  - [packet_centroid_x_m](events/event_87f4f896967b9f4c03a9ff76751dd2708d5ab36a0c34c591090ce9e3130defbc.json): samples 230–363, delta = 0.00701819674577564.
  - [packet_centroid_y_m](events/event_87f4f896967b9f4c03a9ff76751dd2708d5ab36a0c34c591090ce9e3130defbc.json): samples 230–363, delta = -0.001368194818496704.

## Recorded Events

### Asymmetric layer coverage at the last saved handoff states

[event_23c89b2eae86563eb920a104bc8d2ec7fa59424e45f1642966b4071a6fe863cd](events/event_23c89b2eae86563eb920a104bc8d2ec7fa59424e45f1642966b4071a6fe863cd.json)

Run: `late_handoff_geometry231`; source samples: `[0, 1]`.

state_time_s: 0.02–0.022 s.

**Observed:** The left packet is within both envelopes for all27 cards while only4 right cards share both envelopes.

**Why retain:** Retain the late-history boundary when considering packet support; early proximity results did not resolve this later coverage deficit.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `hand0_both_envelope_cards`, `hand0_main_card0_distance_mm`, `hand0_main_card10_distance_mm`, `hand0_main_card11_distance_mm`, `hand0_main_card12_distance_mm`, `hand0_main_card13_distance_mm`, `hand0_main_card14_distance_mm`, `hand0_main_card15_distance_mm`, `hand0_main_card16_distance_mm`, `hand0_main_card17_distance_mm`, `hand0_main_card18_distance_mm`, `hand0_main_card19_distance_mm`, `hand0_main_card1_distance_mm`, `hand0_main_card20_distance_mm`, `hand0_main_card21_distance_mm`, `hand0_main_card22_distance_mm`, `hand0_main_card23_distance_mm`, `hand0_main_card24_distance_mm`, `hand0_main_card25_distance_mm`, `hand0_main_card26_distance_mm`, `hand0_main_card2_distance_mm`, `hand0_main_card3_distance_mm`, `hand0_main_card4_distance_mm`, `hand0_main_card5_distance_mm`, `hand0_main_card6_distance_mm`, `hand0_main_card7_distance_mm`, `hand0_main_card8_distance_mm`, `hand0_main_card9_distance_mm`, `hand0_thumb_card0_distance_mm`, `hand0_thumb_card10_distance_mm`, `hand0_thumb_card11_distance_mm`, `hand0_thumb_card12_distance_mm`, `hand0_thumb_card13_distance_mm`, `hand0_thumb_card14_distance_mm`, `hand0_thumb_card15_distance_mm`, `hand0_thumb_card16_distance_mm`, `hand0_thumb_card17_distance_mm`, `hand0_thumb_card18_distance_mm`, `hand0_thumb_card19_distance_mm`, `hand0_thumb_card1_distance_mm`, `hand0_thumb_card20_distance_mm`, `hand0_thumb_card21_distance_mm`, `hand0_thumb_card22_distance_mm`, `hand0_thumb_card23_distance_mm`, `hand0_thumb_card24_distance_mm`, `hand0_thumb_card25_distance_mm`, `hand0_thumb_card26_distance_mm`, `hand0_thumb_card2_distance_mm`, `hand0_thumb_card3_distance_mm`, `hand0_thumb_card4_distance_mm`, `hand0_thumb_card5_distance_mm`, `hand0_thumb_card6_distance_mm`, `hand0_thumb_card7_distance_mm`, `hand0_thumb_card8_distance_mm`, `hand0_thumb_card9_distance_mm`, `hand1_both_envelope_cards`, `hand1_main_card27_distance_mm`, `hand1_main_card28_distance_mm`, `hand1_main_card29_distance_mm`, `hand1_main_card30_distance_mm`, `hand1_main_card31_distance_mm`, `hand1_main_card32_distance_mm`, `hand1_main_card33_distance_mm`, `hand1_main_card34_distance_mm`, `hand1_main_card35_distance_mm`, `hand1_main_card36_distance_mm`, `hand1_main_card37_distance_mm`, `hand1_main_card38_distance_mm`, `hand1_main_card39_distance_mm`, `hand1_main_card40_distance_mm`, `hand1_main_card41_distance_mm`, `hand1_main_card42_distance_mm`, `hand1_main_card43_distance_mm`, `hand1_main_card44_distance_mm`, `hand1_main_card45_distance_mm`, `hand1_main_card46_distance_mm`, `hand1_main_card47_distance_mm`, `hand1_main_card48_distance_mm`, `hand1_main_card49_distance_mm`, `hand1_main_card50_distance_mm`, `hand1_main_card51_distance_mm`, `hand1_main_card52_distance_mm`, `hand1_main_card53_distance_mm`, `hand1_thumb_card27_distance_mm`, `hand1_thumb_card28_distance_mm`, `hand1_thumb_card29_distance_mm`, `hand1_thumb_card30_distance_mm`, `hand1_thumb_card31_distance_mm`, `hand1_thumb_card32_distance_mm`, `hand1_thumb_card33_distance_mm`, `hand1_thumb_card34_distance_mm`, `hand1_thumb_card35_distance_mm`, `hand1_thumb_card36_distance_mm`, `hand1_thumb_card37_distance_mm`, `hand1_thumb_card38_distance_mm`, `hand1_thumb_card39_distance_mm`, `hand1_thumb_card40_distance_mm`, `hand1_thumb_card41_distance_mm`, `hand1_thumb_card42_distance_mm`, `hand1_thumb_card43_distance_mm`, `hand1_thumb_card44_distance_mm`, `hand1_thumb_card45_distance_mm`, `hand1_thumb_card46_distance_mm`, `hand1_thumb_card47_distance_mm`, `hand1_thumb_card48_distance_mm`, `hand1_thumb_card49_distance_mm`, `hand1_thumb_card50_distance_mm`, `hand1_thumb_card51_distance_mm`, `hand1_thumb_card52_distance_mm`, `hand1_thumb_card53_distance_mm`

Limitations:

- Two saved geometries20/22ms from last physical failure prefix. Distance is not measured support force or successful free takeover.

### Card bending and relaxation

[event_3e72447be9ec24622433a5285ef42c62e4d20af4cb8f7877eefcd4f3c21cdf34](events/event_3e72447be9ec24622433a5285ef42c62e4d20af4cb8f7877eefcd4f3c21cdf34.json)

Run: `hand_shuffle_phys`; source samples: `[0, 230]`.

state_time_s: 0.0–4.6000000000000005 s.

**Observed:** The card plane-deviation statistic rises and later falls during prescribed manipulation.

**Why retain:** Retain deformation history for choosing when a placement or release assessment should be made.

**Window selection:** Keep baseline, response and subsequent state together: The card plane-deviation statistic rises and later falls during prescribed manipulation.

Channels: `median_card_plane_rms_m`, `packet_centroid_x_m`, `packet_centroid_y_m`, `packet_centroid_z_m`

Limitations:

- No per-contact force, motor torque or independently validated grasp outcome. Every saved 50 Hz card surface supplied, no new physics.

### Card-subset force transmission at a saved native solve boundary

[event_467cafefd7ea00c38ab908b91d82e9c4ccf1521712fbb75e22f6d9faf71b9dd9](events/event_467cafefd7ea00c38ab908b91d82e9c4ccf1521712fbb75e22f6d9faf71b9dd9.json)

Run: `historical_packet_support118`; source samples: `[0, 0]`.

state_time_s: 0.02–0.02 s.

**Observed:** Hand, inter-card and table forces have different signed contributions for the whole packet and the outer-six-card subset.

**Why retain:** Prevent total hand force on a stack from being mistaken for support transmitted to every layer.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `left_all_card_card_x_N`, `left_all_card_card_y_N`, `left_all_card_card_z_N`, `left_all_hand_x_N`, `left_all_hand_y_N`, `left_all_hand_z_N`, `left_all_table_x_N`, `left_all_table_y_N`, `left_all_table_z_N`, `left_all_weight_N`, `right_outer_six_card_card_x_N`, `right_outer_six_card_card_y_N`, `right_outer_six_card_card_z_N`, `right_outer_six_hand_x_N`, `right_outer_six_hand_y_N`, `right_outer_six_hand_z_N`, `right_outer_six_table_x_N`, `right_outer_six_table_y_N`, `right_outer_six_table_z_N`, `right_outer_six_weight_N`, `right_remaining_card_card_x_N`, `right_remaining_card_card_y_N`, `right_remaining_card_card_z_N`, `right_remaining_hand_x_N`, `right_remaining_hand_y_N`, `right_remaining_hand_z_N`, `right_remaining_table_x_N`, `right_remaining_table_y_N`, `right_remaining_table_z_N`, `right_remaining_weight_N`

Limitations:

- 20ms instantaneous recorded normal/friction cache, not40ms or continuous force history.
- Per-step impulses are derived from mass-weighted float32 saved positions under zero initial velocity; they include finite-difference rounding and are not instrumented forces.
- Exploratory group48–53 was selected from observed coarse trajectory. Refined late dynamics and successful grip are not established by this analysis.

### Reduced static gap objective with invalid clearance and orientation

[event_64b4fa52ba91ae1a60cc4b8aca9563dea654c837a08d9d4c9d220ce502aafa83](events/event_64b4fa52ba91ae1a60cc4b8aca9563dea654c837a08d9d4c9d220ce502aafa83.json)

Run: `late_static_candidate232`; source samples: `[0, 0]`.

state_time_s: 0.02–0.02 s.

**Observed:** The proposed geometry reduces the gap objective but retains13 native clearance violations and a negative orientation margin.

**Why retain:** Prevent a local optimizer improvement from being mislabeled a usable grasp or physical success.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `gap_objective_after`, `gap_objective_before`, `orientation_margin`, `violating_features`

Limitations:

- Static proposed geometry only; not physically executed or adopted. Solver optimization success does not establish admissibility.

### Layer-specific card separation during the complete recorded prefix

[event_74d6872798c65d50cb53b860038405d24d5838af7c419f39f0777ded4fc8a233](events/event_74d6872798c65d50cb53b860038405d24d5838af7c419f39f0777ded4fc8a233.json)

Run: `historical_material_witness145`; source samples: `[0, 20]`.

state_time_s: 0.0–0.04 s.

**Observed:** The54 original material witnesses exhibit different relative normal and tangential motion during the same prescribed hand movement.

**Why retain:** Retain the failure of packet-wide proximity to describe every layer, including the departing outer cards.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `card0_card_normal_motion_mm`, `card0_hand_normal_motion_mm`, `card0_relative_tangential_motion_mm`, `card0_signed_initial_normal_gap_mm`, `card10_card_normal_motion_mm`, `card10_hand_normal_motion_mm`, `card10_relative_tangential_motion_mm`, `card10_signed_initial_normal_gap_mm`, `card11_card_normal_motion_mm`, `card11_hand_normal_motion_mm`, `card11_relative_tangential_motion_mm`, `card11_signed_initial_normal_gap_mm`, `card12_card_normal_motion_mm`, `card12_hand_normal_motion_mm`, `card12_relative_tangential_motion_mm`, `card12_signed_initial_normal_gap_mm`, `card13_card_normal_motion_mm`, `card13_hand_normal_motion_mm`, `card13_relative_tangential_motion_mm`, `card13_signed_initial_normal_gap_mm`, `card14_card_normal_motion_mm`, `card14_hand_normal_motion_mm`, `card14_relative_tangential_motion_mm`, `card14_signed_initial_normal_gap_mm`, `card15_card_normal_motion_mm`, `card15_hand_normal_motion_mm`, `card15_relative_tangential_motion_mm`, `card15_signed_initial_normal_gap_mm`, `card16_card_normal_motion_mm`, `card16_hand_normal_motion_mm`, `card16_relative_tangential_motion_mm`, `card16_signed_initial_normal_gap_mm`, `card17_card_normal_motion_mm`, `card17_hand_normal_motion_mm`, `card17_relative_tangential_motion_mm`, `card17_signed_initial_normal_gap_mm`, `card18_card_normal_motion_mm`, `card18_hand_normal_motion_mm`, `card18_relative_tangential_motion_mm`, `card18_signed_initial_normal_gap_mm`, `card19_card_normal_motion_mm`, `card19_hand_normal_motion_mm`, `card19_relative_tangential_motion_mm`, `card19_signed_initial_normal_gap_mm`, `card1_card_normal_motion_mm`, `card1_hand_normal_motion_mm`, `card1_relative_tangential_motion_mm`, `card1_signed_initial_normal_gap_mm`, `card20_card_normal_motion_mm`, `card20_hand_normal_motion_mm`, `card20_relative_tangential_motion_mm`, `card20_signed_initial_normal_gap_mm`, `card21_card_normal_motion_mm`, `card21_hand_normal_motion_mm`, `card21_relative_tangential_motion_mm`, `card21_signed_initial_normal_gap_mm`, `card22_card_normal_motion_mm`, `card22_hand_normal_motion_mm`, `card22_relative_tangential_motion_mm`, `card22_signed_initial_normal_gap_mm`, `card23_card_normal_motion_mm`, `card23_hand_normal_motion_mm`, `card23_relative_tangential_motion_mm`, `card23_signed_initial_normal_gap_mm`, `card24_card_normal_motion_mm`, `card24_hand_normal_motion_mm`, `card24_relative_tangential_motion_mm`, `card24_signed_initial_normal_gap_mm`, `card25_card_normal_motion_mm`, `card25_hand_normal_motion_mm`, `card25_relative_tangential_motion_mm`, `card25_signed_initial_normal_gap_mm`, `card26_card_normal_motion_mm`, `card26_hand_normal_motion_mm`, `card26_relative_tangential_motion_mm`, `card26_signed_initial_normal_gap_mm`, `card27_card_normal_motion_mm`, `card27_hand_normal_motion_mm`, `card27_relative_tangential_motion_mm`, `card27_signed_initial_normal_gap_mm`, `card28_card_normal_motion_mm`, `card28_hand_normal_motion_mm`, `card28_relative_tangential_motion_mm`, `card28_signed_initial_normal_gap_mm`, `card29_card_normal_motion_mm`, `card29_hand_normal_motion_mm`, `card29_relative_tangential_motion_mm`, `card29_signed_initial_normal_gap_mm`, `card2_card_normal_motion_mm`, `card2_hand_normal_motion_mm`, `card2_relative_tangential_motion_mm`, `card2_signed_initial_normal_gap_mm`, `card30_card_normal_motion_mm`, `card30_hand_normal_motion_mm`, `card30_relative_tangential_motion_mm`, `card30_signed_initial_normal_gap_mm`, `card31_card_normal_motion_mm`, `card31_hand_normal_motion_mm`, `card31_relative_tangential_motion_mm`, `card31_signed_initial_normal_gap_mm`, `card32_card_normal_motion_mm`, `card32_hand_normal_motion_mm`, `card32_relative_tangential_motion_mm`, `card32_signed_initial_normal_gap_mm`, `card33_card_normal_motion_mm`, `card33_hand_normal_motion_mm`, `card33_relative_tangential_motion_mm`, `card33_signed_initial_normal_gap_mm`, `card34_card_normal_motion_mm`, `card34_hand_normal_motion_mm`, `card34_relative_tangential_motion_mm`, `card34_signed_initial_normal_gap_mm`, `card35_card_normal_motion_mm`, `card35_hand_normal_motion_mm`, `card35_relative_tangential_motion_mm`, `card35_signed_initial_normal_gap_mm`, `card36_card_normal_motion_mm`, `card36_hand_normal_motion_mm`, `card36_relative_tangential_motion_mm`, `card36_signed_initial_normal_gap_mm`, `card37_card_normal_motion_mm`, `card37_hand_normal_motion_mm`, `card37_relative_tangential_motion_mm`, `card37_signed_initial_normal_gap_mm`, `card38_card_normal_motion_mm`, `card38_hand_normal_motion_mm`, `card38_relative_tangential_motion_mm`, `card38_signed_initial_normal_gap_mm`, `card39_card_normal_motion_mm`, `card39_hand_normal_motion_mm`, `card39_relative_tangential_motion_mm`, `card39_signed_initial_normal_gap_mm`, `card3_card_normal_motion_mm`, `card3_hand_normal_motion_mm`, `card3_relative_tangential_motion_mm`, `card3_signed_initial_normal_gap_mm`, `card40_card_normal_motion_mm`, `card40_hand_normal_motion_mm`, `card40_relative_tangential_motion_mm`, `card40_signed_initial_normal_gap_mm`, `card41_card_normal_motion_mm`, `card41_hand_normal_motion_mm`, `card41_relative_tangential_motion_mm`, `card41_signed_initial_normal_gap_mm`, `card42_card_normal_motion_mm`, `card42_hand_normal_motion_mm`, `card42_relative_tangential_motion_mm`, `card42_signed_initial_normal_gap_mm`, `card43_card_normal_motion_mm`, `card43_hand_normal_motion_mm`, `card43_relative_tangential_motion_mm`, `card43_signed_initial_normal_gap_mm`, `card44_card_normal_motion_mm`, `card44_hand_normal_motion_mm`, `card44_relative_tangential_motion_mm`, `card44_signed_initial_normal_gap_mm`, `card45_card_normal_motion_mm`, `card45_hand_normal_motion_mm`, `card45_relative_tangential_motion_mm`, `card45_signed_initial_normal_gap_mm`, `card46_card_normal_motion_mm`, `card46_hand_normal_motion_mm`, `card46_relative_tangential_motion_mm`, `card46_signed_initial_normal_gap_mm`, `card47_card_normal_motion_mm`, `card47_hand_normal_motion_mm`, `card47_relative_tangential_motion_mm`, `card47_signed_initial_normal_gap_mm`, `card48_card_normal_motion_mm`, `card48_hand_normal_motion_mm`, `card48_relative_tangential_motion_mm`, `card48_signed_initial_normal_gap_mm`, `card49_card_normal_motion_mm`, `card49_hand_normal_motion_mm`, `card49_relative_tangential_motion_mm`, `card49_signed_initial_normal_gap_mm`, `card4_card_normal_motion_mm`, `card4_hand_normal_motion_mm`, `card4_relative_tangential_motion_mm`, `card4_signed_initial_normal_gap_mm`, `card50_card_normal_motion_mm`, `card50_hand_normal_motion_mm`, `card50_relative_tangential_motion_mm`, `card50_signed_initial_normal_gap_mm`, `card51_card_normal_motion_mm`, `card51_hand_normal_motion_mm`, `card51_relative_tangential_motion_mm`, `card51_signed_initial_normal_gap_mm`, `card52_card_normal_motion_mm`, `card52_hand_normal_motion_mm`, `card52_relative_tangential_motion_mm`, `card52_signed_initial_normal_gap_mm`, `card53_card_normal_motion_mm`, `card53_hand_normal_motion_mm`, `card53_relative_tangential_motion_mm`, `card53_signed_initial_normal_gap_mm`, `card5_card_normal_motion_mm`, `card5_hand_normal_motion_mm`, `card5_relative_tangential_motion_mm`, `card5_signed_initial_normal_gap_mm`, `card6_card_normal_motion_mm`, `card6_hand_normal_motion_mm`, `card6_relative_tangential_motion_mm`, `card6_signed_initial_normal_gap_mm`, `card7_card_normal_motion_mm`, `card7_hand_normal_motion_mm`, `card7_relative_tangential_motion_mm`, `card7_signed_initial_normal_gap_mm`, `card8_card_normal_motion_mm`, `card8_hand_normal_motion_mm`, `card8_relative_tangential_motion_mm`, `card8_signed_initial_normal_gap_mm`, `card9_card_normal_motion_mm`, `card9_hand_normal_motion_mm`, `card9_relative_tangential_motion_mm`, `card9_signed_initial_normal_gap_mm`

Limitations:

- Fixed witness projections are not actual contact force, current nearest distance or slip classification.
- Short executed0–40ms prefix, not completed shuffle.

### Nearest hand surface differs from an opposing support surface

[event_762164bebafdcbb0f1c246c5c76af3d83cd97f080c83761f7c2828f5d5040df5](events/event_762164bebafdcbb0f1c246c5c76af3d83cd97f080c83761f7c2828f5d5040df5.json)

Run: `historical_opposing_geometry147`; source samples: `[0, 0]`.

state_time_s: 0.0–0.0 s.

**Observed:** Per-card nearest distance changes when only appropriately oriented opposing main-hand faces are considered.

**Why retain:** Avoid accepting a nearby lateral hand surface as the opposing face of a grasp.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `hand0_opposing_x_main_card0_distance_mm`, `hand0_opposing_x_main_card10_distance_mm`, `hand0_opposing_x_main_card11_distance_mm`, `hand0_opposing_x_main_card12_distance_mm`, `hand0_opposing_x_main_card13_distance_mm`, `hand0_opposing_x_main_card14_distance_mm`, `hand0_opposing_x_main_card15_distance_mm`, `hand0_opposing_x_main_card16_distance_mm`, `hand0_opposing_x_main_card17_distance_mm`, `hand0_opposing_x_main_card18_distance_mm`, `hand0_opposing_x_main_card19_distance_mm`, `hand0_opposing_x_main_card1_distance_mm`, `hand0_opposing_x_main_card20_distance_mm`, `hand0_opposing_x_main_card21_distance_mm`, `hand0_opposing_x_main_card22_distance_mm`, `hand0_opposing_x_main_card23_distance_mm`, `hand0_opposing_x_main_card24_distance_mm`, `hand0_opposing_x_main_card25_distance_mm`, `hand0_opposing_x_main_card26_distance_mm`, `hand0_opposing_x_main_card2_distance_mm`, `hand0_opposing_x_main_card3_distance_mm`, `hand0_opposing_x_main_card4_distance_mm`, `hand0_opposing_x_main_card5_distance_mm`, `hand0_opposing_x_main_card6_distance_mm`, `hand0_opposing_x_main_card7_distance_mm`, `hand0_opposing_x_main_card8_distance_mm`, `hand0_opposing_x_main_card9_distance_mm`, `hand0_whole_main_card0_distance_mm`, `hand0_whole_main_card10_distance_mm`, `hand0_whole_main_card11_distance_mm`, `hand0_whole_main_card12_distance_mm`, `hand0_whole_main_card13_distance_mm`, `hand0_whole_main_card14_distance_mm`, `hand0_whole_main_card15_distance_mm`, `hand0_whole_main_card16_distance_mm`, `hand0_whole_main_card17_distance_mm`, `hand0_whole_main_card18_distance_mm`, `hand0_whole_main_card19_distance_mm`, `hand0_whole_main_card1_distance_mm`, `hand0_whole_main_card20_distance_mm`, `hand0_whole_main_card21_distance_mm`, `hand0_whole_main_card22_distance_mm`, `hand0_whole_main_card23_distance_mm`, `hand0_whole_main_card24_distance_mm`, `hand0_whole_main_card25_distance_mm`, `hand0_whole_main_card26_distance_mm`, `hand0_whole_main_card2_distance_mm`, `hand0_whole_main_card3_distance_mm`, `hand0_whole_main_card4_distance_mm`, `hand0_whole_main_card5_distance_mm`, `hand0_whole_main_card6_distance_mm`, `hand0_whole_main_card7_distance_mm`, `hand0_whole_main_card8_distance_mm`, `hand0_whole_main_card9_distance_mm`, `hand1_opposing_x_main_card0_distance_mm`, `hand1_opposing_x_main_card10_distance_mm`, `hand1_opposing_x_main_card11_distance_mm`, `hand1_opposing_x_main_card12_distance_mm`, `hand1_opposing_x_main_card13_distance_mm`, `hand1_opposing_x_main_card14_distance_mm`, `hand1_opposing_x_main_card15_distance_mm`, `hand1_opposing_x_main_card16_distance_mm`, `hand1_opposing_x_main_card17_distance_mm`, `hand1_opposing_x_main_card18_distance_mm`, `hand1_opposing_x_main_card19_distance_mm`, `hand1_opposing_x_main_card1_distance_mm`, `hand1_opposing_x_main_card20_distance_mm`, `hand1_opposing_x_main_card21_distance_mm`, `hand1_opposing_x_main_card22_distance_mm`, `hand1_opposing_x_main_card23_distance_mm`, `hand1_opposing_x_main_card24_distance_mm`, `hand1_opposing_x_main_card25_distance_mm`, `hand1_opposing_x_main_card26_distance_mm`, `hand1_opposing_x_main_card2_distance_mm`, `hand1_opposing_x_main_card3_distance_mm`, `hand1_opposing_x_main_card4_distance_mm`, `hand1_opposing_x_main_card5_distance_mm`, `hand1_opposing_x_main_card6_distance_mm`, `hand1_opposing_x_main_card7_distance_mm`, `hand1_opposing_x_main_card8_distance_mm`, `hand1_opposing_x_main_card9_distance_mm`, `hand1_whole_main_card0_distance_mm`, `hand1_whole_main_card10_distance_mm`, `hand1_whole_main_card11_distance_mm`, `hand1_whole_main_card12_distance_mm`, `hand1_whole_main_card13_distance_mm`, `hand1_whole_main_card14_distance_mm`, `hand1_whole_main_card15_distance_mm`, `hand1_whole_main_card16_distance_mm`, `hand1_whole_main_card17_distance_mm`, `hand1_whole_main_card18_distance_mm`, `hand1_whole_main_card19_distance_mm`, `hand1_whole_main_card1_distance_mm`, `hand1_whole_main_card20_distance_mm`, `hand1_whole_main_card21_distance_mm`, `hand1_whole_main_card22_distance_mm`, `hand1_whole_main_card23_distance_mm`, `hand1_whole_main_card24_distance_mm`, `hand1_whole_main_card25_distance_mm`, `hand1_whole_main_card26_distance_mm`, `hand1_whole_main_card2_distance_mm`, `hand1_whole_main_card3_distance_mm`, `hand1_whole_main_card4_distance_mm`, `hand1_whole_main_card5_distance_mm`, `hand1_whole_main_card6_distance_mm`, `hand1_whole_main_card7_distance_mm`, `hand1_whole_main_card8_distance_mm`, `hand1_whole_main_card9_distance_mm`

Limitations:

- Geometry-only observation; no grip or force inference from distance alone.

### Low packet pose during final manipulation

[event_87f4f896967b9f4c03a9ff76751dd2708d5ab36a0c34c591090ce9e3130defbc](events/event_87f4f896967b9f4c03a9ff76751dd2708d5ab36a0c34c591090ce9e3130defbc.json)

Run: `hand_shuffle_phys`; source samples: `[230, 363]`.

state_time_s: 4.6000000000000005–7.26 s.

**Observed:** The low packet continues changing centroid position during the later prescribed movement.

**Why retain:** Measure post-placement movement without equating apparent flatness with exact rest.

**Window selection:** Keep baseline, response and subsequent state together: The low packet continues changing centroid position during the later prescribed movement.

Channels: `median_card_plane_rms_m`, `packet_centroid_x_m`, `packet_centroid_y_m`, `packet_centroid_z_m`

Limitations:

- No per-contact force, motor torque or independently validated grasp outcome. Every saved 50 Hz card surface supplied, no new physics.

## Unassigned evidence and method

Primary-agent synthesis after full-history inventory and all saved result/diagnostic screening; selected physical episodes, failures and model boundaries reviewed, not a summary of the final video alone. Historical reports and full supplied sequences remain independently available. No new physics; rejected and unconverged steps are not observations of accepted states. These are candidate experiences, not automatically adopted scientific or hardware results. Empty physical_conditions does not imply universal validity.
