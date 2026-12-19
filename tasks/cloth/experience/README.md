# cloth: Events and physical experience

12 selected Events; 4 candidate Schemas. Counts follow distinct evidence and practical use, not a quota.

Open [the interactive view](index.html) locally for all channel plots. JSON is the unchanged machine-readable record. Historical observations and unverified transfer limits remain explicit.

## Candidate experience

### Requested grip is not acquired bilateral support

`cloth_demand_response_separation` · candidate experience

[This Schema JSON](schemas/cloth_demand_response_separation.json)

In these recorded acquisitions, an increased force target can coexist with little or no two-pad compression; bilateral readiness must be judged from the achieved response of each participating pad. Conversely, zero demand need not imply zero achieved contact loading during later handling.

**Use:** Before transferring sheet support, compare each pad response with demand and verify the intended contacted material, rather than increasing demand or trusting one already-loaded hand.

**Limits:** Compression alone cannot establish slip margin, correct material identity or load retention; no isolated causal effect of changing target force is established.

**Observed scope:** Two selected windows from the saved prefix and repaired suffix of one cloth task; reference definition changes at60.6s. These are not independent replications. Extended with the full saved70–89s later-handling window; sources remain separate across the60.6s reset.

Evidence:

- support: At32s right demand is2N with very small two-pad response; by40s both pads have substantial compression.
  - [right_hand_target_N](events/event_3f1b044116076275be8d34b5e613d9d51dec5db07bd2538378bbd6d6911e4a3b.json): samples 9599–9599, first = 2.0.
  - [right_hand_pad0_compression_N](events/event_3f1b044116076275be8d34b5e613d9d51dec5db07bd2538378bbd6d6911e4a3b.json): samples 9599–9599, first = 0.02415825098273131.
  - [right_hand_pad1_compression_N](events/event_3f1b044116076275be8d34b5e613d9d51dec5db07bd2538378bbd6d6911e4a3b.json): samples 9599–9599, first = 0.002208592539881791.
  - [right_hand_pad0_compression_N](events/event_3f1b044116076275be8d34b5e613d9d51dec5db07bd2538378bbd6d6911e4a3b.json): samples 11999–11999, first = 1.906944091905955.
  - [right_hand_pad1_compression_N](events/event_3f1b044116076275be8d34b5e613d9d51dec5db07bd2538378bbd6d6911e4a3b.json): samples 11999–11999, first = 1.7146235748655134.
- support: During the later native block, higher right demand again coexists with zero two-pad compression before a later acquisition.
  - [right_hand_target_N](events/event_cfde72f2873483ddf31ee6c9aa5371ed99d0b2f702553b08af01629632cdfd49.json): samples 15869–15869, first = 8.0.
  - [right_hand_pad0_compression_N](events/event_cfde72f2873483ddf31ee6c9aa5371ed99d0b2f702553b08af01629632cdfd49.json): samples 15869–15869, first = 0.0.
  - [right_hand_pad1_compression_N](events/event_cfde72f2873483ddf31ee6c9aa5371ed99d0b2f702553b08af01629632cdfd49.json): samples 15869–15869, first = 0.0.
  - [right_hand_pad0_compression_N](events/event_cfde72f2873483ddf31ee6c9aa5371ed99d0b2f702553b08af01629632cdfd49.json): samples 18119–18119, first = 2.304369108352865.
  - [right_hand_pad1_compression_N](events/event_cfde72f2873483ddf31ee6c9aa5371ed99d0b2f702553b08af01629632cdfd49.json): samples 18119–18119, first = 2.413097998067327.
- counterexample: At86.26s the target is zero while both actual pad loads are positive; the complete episode preserves surrounding motion.
  - [right_target_N](events/event_2d7da2d3aaef190bcbec49758bff5895ae1a01d649847e1c0f4bcf9b4a397135.json): samples 4878–4878, first = 0.0.
  - [right_pad0_N](events/event_2d7da2d3aaef190bcbec49758bff5895ae1a01d649847e1c0f4bcf9b4a397135.json): samples 4878–4878, first = 4.056779332935547.
  - [right_pad1_N](events/event_2d7da2d3aaef190bcbec49758bff5895ae1a01d649847e1c0f4bcf9b4a397135.json): samples 4878–4878, first = 3.8593449973549108.

### A finger collision stop is not material acquisition

`cloth_empty_closure_and_acquisition` · candidate experience

[This Schema JSON](schemas/cloth_empty_closure_and_acquisition.json)

A closing hand can reach a collision guard with both main pads unloaded after the target material moves; another early lift ends with the cloth separated and no pad load.

**Use:** Reobserve the actual cloth location and pad coverage when closure reaches a limit. Do not increase closure or certify acquisition from the finger-pair stop alone.

**Limits:** The aggregate entry movement does not isolate which part of the hand displaced the cloth; numerical convergence is a separate question.

**Observed scope:** Original bunched33 checkpoint diagnosis and bunched08 terminal failed-lift observation. Full interval reports retained; unavailable intermediate forces remain absent.

Evidence:

- support: The entry target moves about2cm while both right main pads read zero.
  - [target_motion_m](events/event_c32ab865f6535f258fdda7ab28394ee2e07d46c7067b437c31ad0086d27d46b2.json): samples 0–0, last = 0.019968945648387533.
  - [pad0_N](events/event_c32ab865f6535f258fdda7ab28394ee2e07d46c7067b437c31ad0086d27d46b2.json): samples 0–0, last = 0.0.
  - [pad1_N](events/event_c32ab865f6535f258fdda7ab28394ee2e07d46c7067b437c31ad0086d27d46b2.json): samples 0–0, last = 0.0.
- boundary: The early lift diagnosis records cloth far from the jaw with zero compression.
  - [cloth_to_jaw_m](events/event_be74ed2b713385450d9663a03f3068e4f6888356914c11f01ce6a7e4e57d5b60.json): samples 0–0, last = 0.061132550657017476.
  - [main_pad0_N](events/event_be74ed2b713385450d9663a03f3068e4f6888356914c11f01ce6a7e4e57d5b60.json): samples 0–0, last = 0.0.

### Material transport distinguishes a grasp from a closing hand

`cloth_material_transport_test` · candidate experience

[This Schema JSON](schemas/cloth_material_transport_test.json)

The failed lift shows centimetres of pad-frame material drift with negligible cloth rise, while later recorded acquisitions transport the tracked cloth region with millimetre-scale drift.

**Use:** After closure, apply and observe a bounded material-transport test before proceeding to a long spread or fold. Bind the check to the intended material patch, not only the wrist path or closed-pad gap.

**Limits:** These different initial contacts and controls are not a controlled experiment isolating a repair. Local transport is not proof of exact-corner capture or long-term retention.

**Observed scope:** Original r28 branches:35–38.5s trace,58.7–59.2s failed lift,58.7–60.3s later spread and60.3–61.9s subsequent spread. Interval summaries stay summaries, not interpolated time series.

Evidence:

- support: The full0.5s failed lift has large material-to-pad drift, little vertical material displacement and zero terminal pad force.
  - [right_handgeom_14_maximum_drift_m](events/event_201926126a67354f09b237966ebd653bc3e9d06761f7fb6a86e580b111a6cafe.json): samples 0–0, last = 0.037574704035655784.
  - [right_handgeom_14_translation_z_m](events/event_201926126a67354f09b237966ebd653bc3e9d06761f7fb6a86e580b111a6cafe.json): samples 0–0, last = 0.003576150849991279.
  - [right_pad0_N](events/event_201926126a67354f09b237966ebd653bc3e9d06761f7fb6a86e580b111a6cafe.json): samples 0–0, last = 0.0.
- counterexample: The later1.6s spread transports the original right material by about20cm with much smaller pad-frame drift.
  - [right_handgeom_14_translation_z_m](events/event_d264e0587ff0c4d2bf69fdb65b3f881ee9fa77b169bbf31cb1949d429cb35b0f.json): samples 0–0, last = 0.20056426577669506.
  - [right_handgeom_14_maximum_drift_m](events/event_d264e0587ff0c4d2bf69fdb65b3f881ee9fa77b169bbf31cb1949d429cb35b0f.json): samples 0–0, last = 0.0010565530913151005.
- support: The complete3.5s earlier lift records the right contact-region rise and pad-frame drift rather than just a wrist endpoint.
  - [right_handgeom_14_z_m](events/event_a410a1a9bdb90459eb27000a09a2b6d015e94cd04aad2aaac97ea4228254f51e.json): samples 0–105, delta = 0.07979302888208056.
  - [right_handgeom_14_drift_m](events/event_a410a1a9bdb90459eb27000a09a2b6d015e94cd04aad2aaac97ea4228254f51e.json): samples 0–105, max = 0.0015982361676835921.
- boundary: The following revised spread retains the reported material displacement with actual terminal loading.
  - [right_handgeom_14_maximum_drift_m](events/event_33376fac893ca7cad83987eee9ac17fe5fd1321dba53a1ae6656f3faebf4a31f.json): samples 0–0, last = 0.0026740462905282874.
  - [right_pad0_N](events/event_33376fac893ca7cad83987eee9ac17fe5fd1321dba53a1ae6656f3faebf4a31f.json): samples 0–0, last = 2.2717013357125455.
- boundary: A separate failed sleeve attempt ends with the cuff outside its root; its review reports an earlier promising short lift.
  - [cuff_x_m](events/event_d37bacc3d3cef6af7f0d01c4a25c9e2a867a4384191401c14f8ee4051b253734.json): samples 0–0, last = -0.19314008951187134.
  - [root_x_m](events/event_d37bacc3d3cef6af7f0d01c4a25c9e2a867a4384191401c14f8ee4051b253734.json): samples 0–0, last = -0.13204210996627808.

### Release requires unloading and subsequent material observation

`cloth_release_and_material_settling` · candidate experience

[This Schema JSON](schemas/cloth_release_and_material_settling.json)

The final opening episode includes pad unloading while the full garment continues to move during the saved terminal interval.

**Use:** Continue observing the garment after commanded opening and measured unloading. Check all-material motion before calling the final shape settled.

**Limits:** Zero pad load does not prove zero geometric contact; saved30Hz finite differences miss faster motion and do not alone establish a flat or correctly folded shirt.

**Observed scope:** Final123–128.8s r28 suffix;300Hz force/readback and30Hz saved geometry have different sampling and remain distinct Events.

Evidence:

- support: Both pad pairs end unloaded after the final opening.
  - [left_pad0_N](events/event_7740b7a35c5d32a300b83f404249129a2760a82b5521f6ddae6a4f3526ea596e.json): samples 0–1740, last = 0.0.
  - [right_pad0_N](events/event_7740b7a35c5d32a300b83f404249129a2760a82b5521f6ddae6a4f3526ea596e.json): samples 0–1740, last = 0.0.
- support: All-vertex speed statistics retain the garment response through the same terminal interval.
  - [vertex_speed_p95_m_s](events/event_601331c63e30e1bcf3dcb42f714cf92a61583ca8ec1587a428f0c486a0772d1c.json): samples 0–173, first = 0.20005647763609885.
  - [vertex_speed_p95_m_s](events/event_601331c63e30e1bcf3dcb42f714cf92a61583ca8ec1587a428f0c486a0772d1c.json): samples 0–173, last = 0.0010529805615078654.
  - [vertex_speed_p100_m_s](events/event_601331c63e30e1bcf3dcb42f714cf92a61583ca8ec1587a428f0c486a0772d1c.json): samples 0–173, max = 0.693652331829071.

## Recorded Events

### Tracked cloth transport and pad loading over a full diagnostic lift

[event_201926126a67354f09b237966ebd653bc3e9d06761f7fb6a86e580b111a6cafe](events/event_201926126a67354f09b237966ebd653bc3e9d06761f7fb6a86e580b111a6cafe.json)

Run: `historical_lift68`; source samples: `[0, 0]`.

state_time_s: 59.2–59.2 s.

**Observed:** Original material-point displacement and pad-frame drift are reported with terminal actual compression for the complete saved lift or spread interval.

**Why retain:** Retain failed and later acquired grasp cases so robot motion cannot stand in for material transport.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `right_handgeom_14_maximum_drift_m`, `right_handgeom_14_translation_x_m`, `right_handgeom_14_translation_y_m`, `right_handgeom_14_translation_z_m`, `right_handgeom_24_maximum_drift_m`, `right_handgeom_24_translation_x_m`, `right_handgeom_24_translation_y_m`, `right_handgeom_24_translation_z_m`, `right_opposition_deg`, `right_pad0_N`, `right_pad1_N`

Limitations:

- One aggregate report for the whole interval, not a reconstructed continuous trajectory. Intermediate force and drift samples absent.

### Zero target with transient loaded cloth contact

[event_2d7da2d3aaef190bcbec49758bff5895ae1a01d649847e1c0f4bcf9b4a397135](events/event_2d7da2d3aaef190bcbec49758bff5895ae1a01d649847e1c0f4bcf9b4a397135.json)

Run: `full_repaired_suffix_300hz_70`; source samples: `[0, 5700]`.

force_time_s: 70.0–89.0 s.

state_time_s: 70.0–89.0 s.

**Observed:** During the complete sleeve-handling interval, recorded right-pad compression persists for part of the zero-demand period and changes during subsequent motion.

**Why retain:** Avoid treating a zero commanded load as proof that the tool is separated from cloth.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `left_gap_m`, `left_pad0_N`, `left_pad0_point_valid`, `left_pad1_N`, `left_pad1_point_valid`, `left_target_N`, `right_gap_m`, `right_pad0_N`, `right_pad0_point_valid`, `right_pad1_N`, `right_pad1_point_valid`, `right_target_N`

Limitations:

- Only saved quantities; no tension or full strain field.
- Separate sources across60.6s reference-definition reset; not continuous fixed-reference physics.

### Tracked cloth transport and pad loading over a full diagnostic lift

[event_33376fac893ca7cad83987eee9ac17fe5fd1321dba53a1ae6656f3faebf4a31f](events/event_33376fac893ca7cad83987eee9ac17fe5fd1321dba53a1ae6656f3faebf4a31f.json)

Run: `historical_spread82`; source samples: `[0, 0]`.

state_time_s: 61.900000000000006–61.900000000000006 s.

**Observed:** Original material-point displacement and pad-frame drift are reported with terminal actual compression for the complete saved lift or spread interval.

**Why retain:** Retain failed and later acquired grasp cases so robot motion cannot stand in for material transport.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `left_handgeom_14_maximum_drift_m`, `left_handgeom_14_translation_x_m`, `left_handgeom_14_translation_y_m`, `left_handgeom_14_translation_z_m`, `left_handgeom_24_maximum_drift_m`, `left_handgeom_24_translation_x_m`, `left_handgeom_24_translation_y_m`, `left_handgeom_24_translation_z_m`, `left_opposition_deg`, `left_pad0_N`, `left_pad1_N`, `right_handgeom_14_maximum_drift_m`, `right_handgeom_14_translation_x_m`, `right_handgeom_14_translation_y_m`, `right_handgeom_14_translation_z_m`, `right_handgeom_24_maximum_drift_m`, `right_handgeom_24_translation_x_m`, `right_handgeom_24_translation_y_m`, `right_handgeom_24_translation_z_m`, `right_opposition_deg`, `right_pad0_N`, `right_pad1_N`

Limitations:

- One aggregate report for the whole interval, not a reconstructed continuous trajectory. Intermediate force and drift samples absent.

### Bilateral demand with unequal pad response

[event_3f1b044116076275be8d34b5e613d9d51dec5db07bd2538378bbd6d6911e4a3b](events/event_3f1b044116076275be8d34b5e613d9d51dec5db07bd2538378bbd6d6911e4a3b.json)

Run: `prefix_spread39_run`; source samples: `[8399, 18179]`.

force_time_s: 28.000000000000004–60.6 s.

state_time_s: 28.000000000000004–60.6 s.

**Observed:** The right force target rises while its two pad loads initially remain small, later develop, and disappear during intervening openings while the left pair remains loaded.

**Why retain:** Compare bilateral readiness using per-pad response, instead of a target or one loaded hand.

**Window selection:** Keep baseline, response and subsequent state together: The right force target rises while its two pad loads initially remain small, later develop, and disappear during intervening openings while the left pair remains loaded.

Channels: `left_hand_gap_m`, `left_hand_pad0_compression_N`, `left_hand_pad0_point_valid`, `left_hand_pad1_compression_N`, `left_hand_pad1_point_valid`, `left_hand_target_N`, `right_hand_gap_m`, `right_hand_pad0_compression_N`, `right_hand_pad0_point_valid`, `right_hand_pad1_compression_N`, `right_hand_pad1_point_valid`, `right_hand_target_N`

Limitations:

- Cloth strain/energy and source optimization histories are archived but not supplied in this packet. Contact-point validity is not continuous attachment.

### Full-garment motion during the final release and hold

[event_601331c63e30e1bcf3dcb42f714cf92a61583ca8ec1587a428f0c486a0772d1c](events/event_601331c63e30e1bcf3dcb42f714cf92a61583ca8ec1587a428f0c486a0772d1c.json)

Run: `terminal_geometry_settling`; source samples: `[0, 173]`.

state_time_s: 123.03333333333333–128.8 s.

**Observed:** Saved all-vertex displacement statistics continue through the final release and terminal observation window.

**Why retain:** Judge the final garment from actual material motion in addition to the pad-unloading record.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `vertex_speed_p100_m_s`, `vertex_speed_p50_m_s`, `vertex_speed_p95_m_s`

Limitations:

- Saved30Hz geometry only; finite difference speed, not native instantaneous velocity. No full native state continuity across earlier60.6s reference reset.

### Final bilateral opening and measured unloading

[event_7740b7a35c5d32a300b83f404249129a2760a82b5521f6ddae6a4f3526ea596e](events/event_7740b7a35c5d32a300b83f404249129a2760a82b5521f6ddae6a4f3526ea596e.json)

Run: `full_repaired_suffix_300hz_123`; source samples: `[0, 1740]`.

force_time_s: 123.0–128.8 s.

state_time_s: 123.0–128.8 s.

**Observed:** The final opening commands are followed by both pad-pair loads becoming zero through the terminal hold.

**Why retain:** Check achieved contact release through withdrawal and terminal settling, instead of stopping at the opening command.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `left_gap_m`, `left_pad0_N`, `left_pad0_point_valid`, `left_pad1_N`, `left_pad1_point_valid`, `left_target_N`, `right_gap_m`, `right_pad0_N`, `right_pad0_point_valid`, `right_pad1_N`, `right_pad1_point_valid`, `right_target_N`

Limitations:

- Only saved quantities; no tension or full strain field.
- Separate sources across60.6s reference-definition reset; not continuous fixed-reference physics.

### Material follows pads during the complete lift

[event_a410a1a9bdb90459eb27000a09a2b6d015e94cd04aad2aaac97ea4228254f51e](events/event_a410a1a9bdb90459eb27000a09a2b6d015e94cd04aad2aaac97ea4228254f51e.json)

Run: `material_transport35_38p5`; source samples: `[0, 105]`.

state_time_s: 35.0–38.5 s.

**Observed:** The original right-side material region rises and translates while remaining close in the moving pad frames; the other held side remains near its start.

**Why retain:** Distinguish actual grasped-material transport from robot-only motion or nominal corner targeting.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `left_handgeom_14_drift_m`, `left_handgeom_14_x_m`, `left_handgeom_14_y_m`, `left_handgeom_14_z_m`, `left_handgeom_24_drift_m`, `left_handgeom_24_x_m`, `left_handgeom_24_y_m`, `left_handgeom_24_z_m`, `right_handgeom_14_drift_m`, `right_handgeom_14_x_m`, `right_handgeom_14_y_m`, `right_handgeom_14_z_m`, `right_handgeom_24_drift_m`, `right_handgeom_24_x_m`, `right_handgeom_24_y_m`, `right_handgeom_24_z_m`

Limitations:

- Material region transport is not exact corner acquisition; sustained test is only3.5s.
- Material displacement and pad-frame drift are kinematic observables, not tension or friction margins.

### Garment separated from the jaw after the lift

[event_be74ed2b713385450d9663a03f3068e4f6888356914c11f01ce6a7e4e57d5b60](events/event_be74ed2b713385450d9663a03f3068e4f6888356914c11f01ce6a7e4e57d5b60.json)

Run: `historical_bunched08_loss`; source samples: `[0, 0]`.

state_time_s: 24.58–24.58 s.

**Observed:** The saved terminal observation reports nonzero cloth-to-jaw separation and zero main-pad compression.

**Why retain:** Preserve an early failed acquisition rather than summarizing only the final folding sequence.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `cloth_to_jaw_m`, `main_pad0_N`, `main_pad1_N`

Limitations:

- Terminal diagnosis only; earlier housing load transfer is qualitative in the original review and is not invented as a numeric trace.

### Empty loaded-target closure reaches a finger collision guard

[event_c32ab865f6535f258fdda7ab28394ee2e07d46c7067b437c31ad0086d27d46b2](events/event_c32ab865f6535f258fdda7ab28394ee2e07d46c7067b437c31ad0086d27d46b2.json)

Run: `historical_empty_closure33`; source samples: `[0, 0]`.

state_time_s: 23.366666666666667–23.366666666666667 s.

**Observed:** The saved right pads have zero actual load after the entry target moved; the recorded continuation stops at a finger-pair collision guard.

**Why retain:** Distinguish failed material acquisition from apparent closing around a stale target.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `pad0_N`, `pad1_N`, `target_motion_m`

Limitations:

- Single saved checkpoint plus whole-entry displacement statistic. Collision-guard rejection is not an accepted interpenetrating state or native convergence failure.

### Right pad demand and later response

[event_cfde72f2873483ddf31ee6c9aa5371ed99d0b2f702553b08af01629632cdfd49](events/event_cfde72f2873483ddf31ee6c9aa5371ed99d0b2f702553b08af01629632cdfd49.json)

Run: `repaired_suffix83_run`; source samples: `[14819, 19319]`.

force_time_s: 110.0–125.0 s.

state_time_s: 110.0–125.0 s.

**Observed:** The right target rises with no pad compression, is revised, and later develops contact-point and compression readbacks before the final unloading.

**Why retain:** Retain the later counterexample to assuming command magnitude certifies actual acquisition.

**Window selection:** Keep baseline, response and subsequent state together: The right target rises with no pad compression, is revised, and later develops contact-point and compression readbacks before the final unloading.

Channels: `left_hand_gap_m`, `left_hand_pad0_compression_N`, `left_hand_pad0_point_valid`, `left_hand_pad1_compression_N`, `left_hand_pad1_point_valid`, `left_hand_target_N`, `right_hand_gap_m`, `right_hand_pad0_compression_N`, `right_hand_pad0_point_valid`, `right_hand_pad1_compression_N`, `right_hand_pad1_point_valid`, `right_hand_target_N`

Limitations:

- Cloth strain/energy and source optimization histories are archived but not supplied in this packet. Contact-point validity is not continuous attachment.

### Tracked cloth transport and pad loading over a full diagnostic lift

[event_d264e0587ff0c4d2bf69fdb65b3f881ee9fa77b169bbf31cb1949d429cb35b0f](events/event_d264e0587ff0c4d2bf69fdb65b3f881ee9fa77b169bbf31cb1949d429cb35b0f.json)

Run: `historical_spread72`; source samples: `[0, 0]`.

state_time_s: 60.300000000000004–60.300000000000004 s.

**Observed:** Original material-point displacement and pad-frame drift are reported with terminal actual compression for the complete saved lift or spread interval.

**Why retain:** Retain failed and later acquired grasp cases so robot motion cannot stand in for material transport.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `left_handgeom_14_maximum_drift_m`, `left_handgeom_14_translation_x_m`, `left_handgeom_14_translation_y_m`, `left_handgeom_14_translation_z_m`, `left_handgeom_24_maximum_drift_m`, `left_handgeom_24_translation_x_m`, `left_handgeom_24_translation_y_m`, `left_handgeom_24_translation_z_m`, `left_opposition_deg`, `left_pad0_N`, `left_pad1_N`, `right_handgeom_14_maximum_drift_m`, `right_handgeom_14_translation_x_m`, `right_handgeom_14_translation_y_m`, `right_handgeom_14_translation_z_m`, `right_handgeom_24_maximum_drift_m`, `right_handgeom_24_translation_x_m`, `right_handgeom_24_translation_y_m`, `right_handgeom_24_translation_z_m`, `right_opposition_deg`, `right_pad0_N`, `right_pad1_N`

Limitations:

- One aggregate report for the whole interval, not a reconstructed continuous trajectory. Intermediate force and drift samples absent.

### Cuff lies outside its root after a fold transport attempt

[event_d37bacc3d3cef6af7f0d01c4a25c9e2a867a4384191401c14f8ee4051b253734](events/event_d37bacc3d3cef6af7f0d01c4a25c9e2a867a4384191401c14f8ee4051b253734.json)

Run: `historical_cuff_return427`; source samples: `[0, 0]`.

state_time_s: 36.06666666666667–36.06666666666667 s.

**Observed:** At the saved terminal diagnostic, the cuff median lies farther outward than the sleeve root.

**Why retain:** Retain an unsuccessful sleeve transport following an initially promising short lift.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `cuff_x_m`, `root_x_m`

Limitations:

- Terminal numeric position only. Earlier inward/upward motion and robot-target arrival are qualitative original review evidence; no fabricated trajectory.

## Unassigned evidence and method

Primary-agent synthesis after full-history inventory and all saved result/diagnostic screening; selected physical episodes, failures and model boundaries reviewed, not a summary of the final video alone. Historical reports and full supplied sequences remain independently available. No new physics; rejected and unconverged steps are not observations of accepted states. These are candidate experiences, not automatically adopted scientific or hardware results. Empty physical_conditions does not imply universal validity.
