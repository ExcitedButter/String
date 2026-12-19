# pipette: Events and physical experience

18 selected Events; 9 candidate Schemas. Counts follow distinct evidence and practical use, not a quota.

Open [the interactive view](index.html) locally for all channel plots. JSON is the unchanged machine-readable record. Historical observations and unverified transfer limits remain explicit.

## Candidate experience

### Volume bookkeeping does not establish numerical equivalence

`pipette_dose_and_numerical_equivalence` · candidate experience

[This Schema JSON](schemas/pipette_dose_and_numerical_equivalence.json)

The recorded inlet refinement changes the delivered dose, while a separate recovered pour can have similar vessel inventories despite larger particle-state differences.

**Use:** Before accepting a liquid model for dose prediction or exact physical restart, evaluate those quantities directly at their declared tolerances. Do not substitute conserved total volume or visually similar liquid for dose convergence or state recovery.

**Limits:** These historical comparisons use different devices and numerical paths. The records bound current evidence but do not identify one source of variability or prove failure for every later model.

**Observed scope:** Original revision18 inlet-refinement comparison and70–72s pour recovery experiment, including split71s; comparisons are aggregates from complete declared windows.

Evidence:

- support: The inlet refinement dose difference exceeds the unchanged20uL criterion.
  - [final_difference_uL](events/event_dfbc5f09aa257fdde7ee60802e7fcd570605fbb5dfc7e1623802e2b060721c45.json): samples 0–0, last = 29.107078094202166.
  - [peak_difference_uL](events/event_dfbc5f09aa257fdde7ee60802e7fcd570605fbb5dfc7e1623802e2b060721c45.json): samples 0–0, last = 29.034324748909285.
- boundary: The recovered pour keeps total classified reference volume equal while particle positions differ and beaker inventories remain close.
  - [total_spatial_difference_uL](events/event_dc1bcb3b34d5f6ae610d0c708980643836b07da7205dd6dc523fbf30289ab687.json): samples 0–0, last = 0.0.
  - [beaker_difference_uL](events/event_dc1bcb3b34d5f6ae610d0c708980643836b07da7205dd6dc523fbf30289ab687.json): samples 0–0, last = 0.9691800695327402.
  - [fluid_particle_x](events/event_dc1bcb3b34d5f6ae610d0c708980643836b07da7205dd6dc523fbf30289ab687.json): samples 0–0, last = 0.001271069049835205.
  - [native_qpos](events/event_dc1bcb3b34d5f6ae610d0c708980643836b07da7205dd6dc523fbf30289ab687.json): samples 0–0, last = 2.7269491198383704e-08.

### Eject motion and actual detachment are separate

`pipette_ejection_response` · candidate experience

[This Schema JSON](schemas/pipette_ejection_response.json)

Release actuation begins before the observed socket constraints disappear; actuator movement alone should not end the detachment check.

**Use:** Observe the attachment/contact response through retraction and confirm the released tip pose, rather than treating command onset as detachment.

**Limits:** Zero socket constraints in this simulation do not prove real hardware release reliability or absence of other contacts.

**Observed scope:** One tip ejection window in latest bomex250_guided_release_v6; constraints include zero-normal constraints per native definition.

Evidence:

- support: Socket contacts persist after eject travel starts, then become zero and remain zero after retraction.
  - [native__eject_m](events/event_6a036f31d983403a711e1e57321282d32ec3f020321276c90652bdaaca824281.json): samples 4100–4100, first = 0.002220520234195909.
  - [native__socket_contacts](events/event_6a036f31d983403a711e1e57321282d32ec3f020321276c90652bdaaca824281.json): samples 4100–4100, first = 32.0.
  - [native__eject_m](events/event_6a036f31d983403a711e1e57321282d32ec3f020321276c90652bdaaca824281.json): samples 4200–4200, first = 0.012465533057183757.
  - [native__socket_contacts](events/event_6a036f31d983403a711e1e57321282d32ec3f020321276c90652bdaaca824281.json): samples 4200–4200, first = 0.0.
  - [native__socket_contacts](events/event_6a036f31d983403a711e1e57321282d32ec3f020321276c90652bdaaca824281.json): samples 3850–4650, last = 0.0.

### One loaded digit does not establish a large-tube grasp

`pipette_large_tube_bilateral_grip` · candidate experience

[This Schema JSON](schemas/pipette_large_tube_bilateral_grip.json)

During the full saved source-tube acquisition, terminal thumb load remains positive while index load reaches zero and the tube barely rises.

**Use:** Before tilting a large source tube, verify the intended opposing contacts and actual tube transport relative to the hand. Do not proceed based on one digit force alone.

**Limits:** This coarse pregrasp branch is not the current spatial-fluid pour and does not isolate the cause of losing index contact.

**Observed scope:** Full0–3.07s original source_grip_v2 controller trace; failed coarse loaded-tube preparation, not current final rollout.

Evidence:

- support: Terminal thumb load is nonzero, index load is zero and the recorded tube rises less than1mm.
  - [thumb_normal_N](events/event_20358909e69c169c658906ad133270f10fa643fe130407cdd6b02991e119fcdc.json): samples 0–307, last = 2.5941882605481723.
  - [index_normal_N](events/event_20358909e69c169c658906ad133270f10fa643fe130407cdd6b02991e119fcdc.json): samples 0–307, last = 0.0.
  - [tube_origin_z](events/event_20358909e69c169c658906ad133270f10fa643fe130407cdd6b02991e119fcdc.json): samples 0–307, delta = 0.0006854565132591566.

### Mechanism stroke and delivered fluid require separate checks

`pipette_mechanical_fluid_response` · candidate experience

[This Schema JSON](schemas/pipette_mechanical_fluid_response.json)

Mechanical travel is not a delivered-volume certificate: the saved cycle has distinct cumulative aspiration and dispensation despite completing its plunger motions.

**Use:** Check destination volume and residual/cumulative fluid accounting alongside stroke completion before declaring a transfer complete.

**Limits:** Reduced lumen volumes are model states, not a calibrated liquid measurement; this is not an isolated causal comparison.

**Observed scope:** Latest bomex250_guided_release_v6 continuation with spatial MPM source/beaker and reduced fine lumen/small destination, sampled at100Hz.

Evidence:

- support: The actual plunger and reduced-fluid channels record aspiration followed by dispensing; cumulative aspirated and dispensed volumes differ.
  - [native__plunger_m](events/event_edd4231d3211b2cafaa5f36b014975260a1a897dabd423f98a21d0508bf099c0.json): samples 2400–2400, first = 0.010509175995614618.
  - [liquid__aspirated_m3](events/event_edd4231d3211b2cafaa5f36b014975260a1a897dabd423f98a21d0508bf099c0.json): samples 2400–2400, first = 0.0.
  - [liquid__aspirated_m3](events/event_edd4231d3211b2cafaa5f36b014975260a1a897dabd423f98a21d0508bf099c0.json): samples 2000–3500, last = 1.0558847332943077e-06.
  - [liquid__dispensed_m3](events/event_edd4231d3211b2cafaa5f36b014975260a1a897dabd423f98a21d0508bf099c0.json): samples 2000–3500, last = 1.0321549308873573e-06.
  - [liquid__tip_m3](events/event_edd4231d3211b2cafaa5f36b014975260a1a897dabd423f98a21d0508bf099c0.json): samples 2000–3500, last = 0.0.

### Tool grip and tip seating require separate observations

`pipette_mounting_and_tool_hold` · candidate experience

[This Schema JSON](schemas/pipette_mounting_and_tool_hold.json)

During mounting, the removable tip moves substantially relative to a still-gripped tool; the hand-tool contact and tip-tool insertion therefore describe different interactions.

**Use:** Check tip position relative to the nozzle through seating and withdrawal independently of the hand keeping its hold on the pipette body.

**Limits:** These sparse mounting snapshots do not prove a sealed fit, pull-out strength or eventual liquid accuracy.

**Observed scope:** Original supplied-scene v43 and impedance40 mounting diagnostics13–17.5s, before latest BOMEX model/trajectory.

Evidence:

- support: The tip-to-tool axial position changes through the mounting interval while middle-finger load remains present.
  - [tip_in_tool_z_m](events/event_6499cafa08b9fd517d71b12e4816f25a5cd9cfc2ddea8eb76cbc566d847ce5c3.json): samples 0–7, first = -0.08300624192926354.
  - [tip_in_tool_z_m](events/event_6499cafa08b9fd517d71b12e4816f25a5cd9cfc2ddea8eb76cbc566d847ce5c3.json): samples 0–7, last = -0.006504442037643898.
  - [middle_normal_N](events/event_6499cafa08b9fd517d71b12e4816f25a5cd9cfc2ddea8eb76cbc566d847ce5c3.json): samples 0–7, min = 8.592575909313773.
- boundary: The alternate drive trial also records tip-relative displacement; it is not an independent hardware repetition.
  - [tip_in_tool_z_m](events/event_7f2e919569c69a875d7b98240b694a7bf64044faf81fc53ab15842811c1daa0b.json): samples 0–7, delta = 0.0739252297825103.

### Executed tilt and receiver capture are separate

`pipette_pour_capture_accounting` · candidate experience

[This Schema JSON](schemas/pipette_pour_capture_accounting.json)

A held vessel reaching the pour orientation does not by itself establish complete receiver capture; this run places most, but not all, spatial reference volume inside the beaker region.

**Use:** Check receiver capture and material outside the receiver after tilt and settling, alongside grasp and vessel-pose records.

**Limits:** The geometric partition is a sparse reference-volume query, not measured fill volume or complete spill accounting; it does not establish a generally safe pour angle.

**Observed scope:** Same latest bomex250_guided_release_v6 run, with two differently sampled observations; not independent repetitions.

Evidence:

- support: Actual tube tilt and retained pinch feedback are recorded during the commanded pour.
  - [tilt_rad](events/event_6bfceb6ead26183cee129c422d860f09574498cbabfc9c575f69e7b2f0917fa2.json): samples 0–1880, max = 1.832812993923267.
  - [pinch_thumb_N](events/event_6bfceb6ead26183cee129c422d860f09574498cbabfc9c575f69e7b2f0917fa2.json): samples 1280–1280, first = 2.5495782059003167.
  - [pinch_index_N](events/event_6bfceb6ead26183cee129c422d860f09574498cbabfc9c575f69e7b2f0917fa2.json): samples 1280–1280, first = 2.6162044049542246.
- support: Most spatial reference volume enters the receiver partition, while some remains outside.
  - [receiver_reference_ml](events/event_e8b289fffa69707fe8c1cfd03b8503476f78e1b73ac3ca59d27ab1eb661fe05e.json): samples 0–10, first = 0.0.
  - [receiver_reference_ml](events/event_e8b289fffa69707fe8c1cfd03b8503476f78e1b73ac3ca59d27ab1eb661fe05e.json): samples 0–10, last = 38.46262188744731.

### Placement must remain stable through hand withdrawal

`pipette_rack_return_and_withdrawal` · candidate experience

[This Schema JSON](schemas/pipette_rack_return_and_withdrawal.json)

The first return branch is marked unstable after release despite reaching a low rack-area pose; the revised branch continues through hand clearance and return to pregrasp.

**Use:** Observe the pipette after release and clearance, rather than accepting arrival at the rack target. Compare the achieved tool trajectory and terminal stability diagnosis when revising the return.

**Limits:** The revision changes timing/path and does not isolate a single repair. Position-only traces and stop labels do not establish contact retention or repeated robustness.

**Observed scope:** Coarse original source_return_v1 and v2 full0–8.75s and0–12.89s controller histories, respectively. Their result metadata retain unstable versus sequence-complete stop reasons.

Evidence:

- support: The complete failed-return trace ends low while preserving its larger tracking deviation.
  - [pipette_origin_z](events/event_eeec3053066b034ca1b514122d57aee23a4ecb67e19b9f55e9a8064f74e0ec97.json): samples 0–875, last = 0.013186044185067499.
  - [tracking_error_m](events/event_eeec3053066b034ca1b514122d57aee23a4ecb67e19b9f55e9a8064f74e0ec97.json): samples 0–875, max = 0.007606685858043063.
- boundary: The revised trace includes the longer withdrawal sequence and a different terminal tool position.
  - [pipette_origin_z](events/event_747c9e24a067db719e0c33d03b5728fc1be52cd981ddea86124ba3f0e5262167.json): samples 0–1289, last = 0.01198269422008993.
  - [tracking_error_m](events/event_747c9e24a067db719e0c33d03b5728fc1be52cd981ddea86124ba3f0e5262167.json): samples 0–1289, max = 0.005112646572271905.

### A short static-fluid check need not cover longer handling

`pipette_static_test_horizon` · candidate experience

[This Schema JSON](schemas/pipette_static_test_horizon.json)

Both recorded grid variants pass the original short static check but develop larger COM errors at the longer observation horizon.

**Use:** Match the static-validation horizon to the intended holding or pouring duration. Keep later drift evidence when deciding whether a short stable preview supports a longer liquid operation.

**Limits:** These are two diagnostic horizons and two fixed grids, not a continuous convergence study or a demonstrated monotonic benefit from grid refinement.

**Observed scope:** Original MLS static-grid diagnostics at1.5s and5s under identical material and time step; no new simulation in this review.

Evidence:

- support: The finer-grid source COM error grows between1.5s and5s.
  - [COM_error_m](events/event_4b36febeb0ee4cf521e107de6c847e431c3e2c9c19d72a72e9ec479d88bdb7b3.json): samples 0–1, first = -0.0005989655831556348.
  - [COM_error_m](events/event_4b36febeb0ee4cf521e107de6c847e431c3e2c9c19d72a72e9ec479d88bdb7b3.json): samples 0–1, last = -0.0013591510188642533.
- counterexample: The1mm variant also has greater long-horizon COM error; both original reports retain the failed long check.
  - [COM_error_m](events/event_df41e5b399051cf1cf7f1c289d437529f7e651189e748ef4fca6adabd9d608e8.json): samples 0–1, first = -0.0005788949938333732.
  - [COM_error_m](events/event_df41e5b399051cf1cf7f1c289d437529f7e651189e748ef4fca6adabd9d608e8.json): samples 0–1, last = -0.0014529483521610945.

### A held pipette need not give the thumb plunger access

`pipette_thumb_access` · candidate experience

[This Schema JSON](schemas/pipette_thumb_access.json)

These earlier press attempts keep non-thumb tool contact while the reported thumb contact stays zero and achieved plunger travel remains small.

**Use:** When a press fails, inspect thumb-to-button contact and achieved plunger stroke before increasing the commanded press or inferring a fluid problem.

**Limits:** Sparse zero thumb readback does not prove no contact anywhere between samples; these are geometric/controller branches with changed impedance, not an isolated material test.

**Observed scope:** Original v46 and v46_imp20 sparse native press diagnostics; successful fluid response remains in the retained latest-version Events.

Evidence:

- support: The original press has zero reported thumb force at every supplied sample and limited stroke.
  - [thumb_normal_N](events/event_98f9c107fcfba1e902b6b46846a13f5f2940bacfb54c1f53460b9475f5534090.json): samples 0–7, max = 0.0.
  - [plunger_m](events/event_98f9c107fcfba1e902b6b46846a13f5f2940bacfb54c1f53460b9475f5534090.json): samples 0–7, max = 0.0005721932570350596.
  - [middle_normal_N](events/event_98f9c107fcfba1e902b6b46846a13f5f2940bacfb54c1f53460b9475f5534090.json): samples 0–7, max = 2.1037785498888235.
- counterexample: Changing drive impedance still leaves the reported thumb load zero and limited stroke.
  - [thumb_normal_N](events/event_5308c886d1210da0d05d75a5188c0dbe8a69b577bbff11d4ca2b219be3d0d24a.json): samples 0–7, max = 0.0.
  - [plunger_m](events/event_5308c886d1210da0d05d75a5188c0dbe8a69b577bbff11d4ca2b219be3d0d24a.json): samples 0–7, max = 0.0002933327396569002.

## Recorded Events

### Complete recorded tube-grasp attempt

[event_20358909e69c169c658906ad133270f10fa643fe130407cdd6b02991e119fcdc](events/event_20358909e69c169c658906ad133270f10fa643fe130407cdd6b02991e119fcdc.json)

Run: `historical_source_grip_v2`; source samples: `[0, 307]`.

state_time_s: 0.0–3.0699999999996583 s.

**Observed:** The original attempt retains every controller observation through its recorded terminal condition.

**Why retain:** Keep failed grasp and rack-return alternatives alongside the later complete sequence; no success from a stop label alone.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `grip_position_correction_m_x`, `grip_position_correction_m_y`, `grip_position_correction_m_z`, `grip_translation_limit_m`, `ik_position_error_m`, `ik_rotation_error_rad`, `index_normal_N`, `max_tracking_error_m`, `palm_target_x`, `palm_target_y`, `palm_target_z`, `preinsert_wait_s`, `thumb_normal_N`, `time_s`, `tube_origin_x`, `tube_origin_y`, `tube_origin_z`

Limitations:

- Controller snapshots at their native observation cadence; target position is not achieved pose. Coarse research branch, not current full coupled BOMEX rollout.

### Longer static observation reveals drift beyond the short gate

[event_4b36febeb0ee4cf521e107de6c847e431c3e2c9c19d72a72e9ec479d88bdb7b3](events/event_4b36febeb0ee4cf521e107de6c847e431c3e2c9c19d72a72e9ec479d88bdb7b3.json)

Run: `history_source_static_mls_fine_v2`; source samples: `[0, 1]`.

state_time_s: 1.5000000000003968–5.000000000001121 s.

**Observed:** The original short and long horizon checks retain different fluid COM errors.

**Why retain:** Retain the time-horizon limit of a short static validation rather than generalizing it to the whole pour.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `COM_error_m`, `level_error_m`

Limitations:

- Only two reported diagnostic horizons; intermediate motion not reconstructed. Short gate passes; longer COM criterion fails.

### Native plunger interaction in an earlier trial

[event_5308c886d1210da0d05d75a5188c0dbe8a69b577bbff11d4ca2b219be3d0d24a](events/event_5308c886d1210da0d05d75a5188c0dbe8a69b577bbff11d4ca2b219be3d0d24a.json)

Run: `historical_plunger_supplied_scene_cycle_v46_imp20`; source samples: `[0, 7]`.

state_time_s: 21.299999999928314–22.099999999909397 s.

**Observed:** Recorded joint travel, hand load and tip-relative motion span the complete supplied diagnostic window.

**Why retain:** Compare achieved tool and tip response with the intended plunger action; retain failure context and sparse timing.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `eject_m`, `index_normal_N`, `middle_normal_N`, `nose_in_hand_x_m`, `nose_in_hand_y_m`, `nose_in_hand_z_m`, `other_normal_N`, `pinky_normal_N`, `plunger_m`, `ring_normal_N`, `thumb_normal_N`, `tip_in_tool_x_m`, `tip_in_tool_y_m`, `tip_in_tool_z_m`

Limitations:

- Sparse selected native snapshots; gaps are not interpolated. These historical controls/model precede current BOMEX revision.

### Native mount interaction in an earlier trial

[event_6499cafa08b9fd517d71b12e4816f25a5cd9cfc2ddea8eb76cbc566d847ce5c3](events/event_6499cafa08b9fd517d71b12e4816f25a5cd9cfc2ddea8eb76cbc566d847ce5c3.json)

Run: `historical_mount_supplied_scene_cycle_v43`; source samples: `[0, 7]`.

state_time_s: 13.00000000003932–17.500000000018172 s.

**Observed:** Recorded joint travel, hand load and tip-relative motion span the complete supplied diagnostic window.

**Why retain:** Compare achieved tool and tip response with the intended mount action; retain failure context and sparse timing.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `eject_m`, `index_normal_N`, `middle_normal_N`, `nose_in_hand_x_m`, `nose_in_hand_y_m`, `nose_in_hand_z_m`, `other_normal_N`, `pinky_normal_N`, `plunger_m`, `ring_normal_N`, `thumb_normal_N`, `tip_in_tool_x_m`, `tip_in_tool_y_m`, `tip_in_tool_z_m`

Limitations:

- Sparse selected native snapshots; gaps are not interpolated. These historical controls/model precede current BOMEX revision.

### Eject stroke and socket separation

[event_6a036f31d983403a711e1e57321282d32ec3f020321276c90652bdaaca824281](events/event_6a036f31d983403a711e1e57321282d32ec3f020321276c90652bdaaca824281.json)

Run: `bomex250_guided_release_v6`; source samples: `[3850, 4650]`.

state_time_s: 38.49999999952159–46.49999999933242 s.

**Observed:** Eject travel increases while socket contacts persist initially, then socket contact count reaches zero and stays zero during subsequent retraction.

**Why retain:** Distinguish command onset from observed detachment.

**Window selection:** Keep baseline, response and subsequent state together: Eject travel increases while socket contacts persist initially, then socket contact count reaches zero and stays zero during subsequent retraction.

Channels: `liquid__aspirated_m3`, `liquid__dispensed_m3`, `liquid__flow_m3_s`, `liquid__hydraulic_dissipation_J`, `liquid__immersion_m`, `liquid__maximum_conservation_error_m3`, `liquid__minimum_volume_m3`, `liquid__mpm_source_region_m3`, `liquid__piston_nRT_Pam3`, `liquid__piston_pressure_Pa`, `liquid__piston_pressure_work_J`, `liquid__receiver_index`, `liquid__sealed`, `liquid__small_tube_m3`, `liquid__spill_reduced_m3`, `liquid__tip_m3`, `liquid__tip_nRT_Pam3`, `liquid__tip_pressure_Pa`, `liquid__vented_nRT_Pam3`, `liquid__waste_m3`, `native__eject_m`, `native__index_ejector_normal_N`, `native__large_x`, `native__large_y`, `native__large_z`, `native__max_normal_N`, `native__max_overlap_m`, `native__nonthumb_pipette_normal_N`, `native__pipette_com_x`, `native__pipette_com_y`, `native__pipette_com_z`, `native__pipette_qw`, `native__pipette_qx`, `native__pipette_qy`, `native__pipette_qz`, `native__pipette_x`, `native__pipette_y`, `native__pipette_z`, `native__plunger_m`, `native__right_contacts`, `native__small_hand_contacts`, `native__small_hand_normal_N`, `native__small_x`, `native__small_y`, `native__small_z`, `native__socket_contacts`, `native__thumb_eject_N`, `native__thumb_plunger_N`, `native__tip_all_contacts`, `native__tip_com_x`, `native__tip_com_y`, `native__tip_com_z`

Limitations:

- Fine lumen and small destination are reduced states, not spatially resolved particles. Preceding-step pressure telemetry differs from beginning-of-step geometry. Raw16kHz source identity retained separately; intermediate samples not in packet.
- Recovery lineage and constitutive/momentum limitations remain in source records. No general hardware success or long-term retention assertion.

### Loaded tube tilt and upright return

[event_6bfceb6ead26183cee129c422d860f09574498cbabfc9c575f69e7b2f0917fa2](events/event_6bfceb6ead26183cee129c422d860f09574498cbabfc9c575f69e7b2f0917fa2.json)

Run: `bomex250_guided_release_v6_pour`; source samples: `[0, 1880]`.

state_time_s: 60.29999999900609–79.09999999856153 s.

**Observed:** The tube is acquired, raised and rotated toward the receiving beaker; nonzero pinch feedback remains during the measured tilted pose and upright return.

**Why retain:** Keep actual pose and grasp response together; a pour command alone does not establish executed tilt or transferred volume.

**Window selection:** Keep baseline, response and subsequent state together: The tube is acquired, raised and rotated toward the receiving beaker; nonzero pinch feedback remains during the measured tilted pose and upright return.

Channels: `large_origin_x`, `large_origin_y`, `large_origin_z`, `pinch_index_N`, `pinch_thumb_N`, `tilt_rad`

Limitations:

- This packet contains actual tube pose and pinch-force feedback. No received-volume or spatial fluid surface measurement in this packet; pouring amount is not inferred from tilt.
- Separate sampling of same run is not an independent trial. Native contacts and MPM continuation remain unvalidated end-to-end.

### Native eject interaction in an earlier trial

[event_70d9247b3b8a897f1e485d287be8af0bcf6bb79b6212a349dcfa7b8e4054819b](events/event_70d9247b3b8a897f1e485d287be8af0bcf6bb79b6212a349dcfa7b8e4054819b.json)

Run: `historical_eject_supplied_scene_cycle_v46`; source samples: `[0, 7]`.

state_time_s: 37.29999999954997–39.99999999948612 s.

**Observed:** Recorded joint travel, hand load and tip-relative motion span the complete supplied diagnostic window.

**Why retain:** Compare achieved tool and tip response with the intended eject action; retain failure context and sparse timing.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `eject_m`, `index_normal_N`, `middle_normal_N`, `nose_in_hand_x_m`, `nose_in_hand_y_m`, `nose_in_hand_z_m`, `other_normal_N`, `pinky_normal_N`, `plunger_m`, `ring_normal_N`, `thumb_normal_N`, `tip_in_tool_x_m`, `tip_in_tool_y_m`, `tip_in_tool_z_m`

Limitations:

- Sparse selected native snapshots; gaps are not interpolated. These historical controls/model precede current BOMEX revision.

### Complete recorded rack-return attempt

[event_747c9e24a067db719e0c33d03b5728fc1be52cd981ddea86124ba3f0e5262167](events/event_747c9e24a067db719e0c33d03b5728fc1be52cd981ddea86124ba3f0e5262167.json)

Run: `historical_source_return_v2`; source samples: `[0, 1289]`.

state_time_s: 0.0–12.889999999992634 s.

**Observed:** The original attempt retains every controller observation through its recorded terminal condition.

**Why retain:** Keep failed grasp and rack-return alternatives alongside the later complete sequence; no success from a stop label alone.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `ik_position_error_m`, `ik_rotation_error_rad`, `palm_target_x`, `palm_target_y`, `palm_target_z`, `pipette_origin_x`, `pipette_origin_y`, `pipette_origin_z`, `time_s`, `tracking_error_m`

Limitations:

- Controller snapshots at their native observation cadence; target position is not achieved pose. Coarse research branch, not current full coupled BOMEX rollout.

### Native mount interaction in an earlier trial

[event_7f2e919569c69a875d7b98240b694a7bf64044faf81fc53ab15842811c1daa0b](events/event_7f2e919569c69a875d7b98240b694a7bf64044faf81fc53ab15842811c1daa0b.json)

Run: `historical_mount_supplied_scene_cycle_v43_imp40`; source samples: `[0, 7]`.

state_time_s: 13.00000000003932–17.500000000018172 s.

**Observed:** Recorded joint travel, hand load and tip-relative motion span the complete supplied diagnostic window.

**Why retain:** Compare achieved tool and tip response with the intended mount action; retain failure context and sparse timing.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `eject_m`, `index_normal_N`, `middle_normal_N`, `nose_in_hand_x_m`, `nose_in_hand_y_m`, `nose_in_hand_z_m`, `other_normal_N`, `pinky_normal_N`, `plunger_m`, `ring_normal_N`, `thumb_normal_N`, `tip_in_tool_x_m`, `tip_in_tool_y_m`, `tip_in_tool_z_m`

Limitations:

- Sparse selected native snapshots; gaps are not interpolated. These historical controls/model precede current BOMEX revision.

### Guided tube insertion and release

[event_964b16baa56cec7c4fb3c2736659feb5bb2e36cfe2f518993b3b2a3593823a3d](events/event_964b16baa56cec7c4fb3c2736659feb5bb2e36cfe2f518993b3b2a3593823a3d.json)

Run: `bomex250_guided_release_v6_pour`; source samples: `[2529, 3650]`.

state_time_s: 85.58999999840806–96.79999999814298 s.

**Observed:** The measured tube origin lowers into the rack; pinch loads then decrease to zero and the tube descends further.

**Why retain:** Review support transition using actual pose and force rather than hand opening alone.

**Window selection:** Keep baseline, response and subsequent state together: The measured tube origin lowers into the rack; pinch loads then decrease to zero and the tube descends further.

Channels: `large_origin_x`, `large_origin_y`, `large_origin_z`, `pinch_index_N`, `pinch_thumb_N`, `tilt_rad`

Limitations:

- This packet contains actual tube pose and pinch-force feedback. No received-volume or spatial fluid surface measurement in this packet; pouring amount is not inferred from tilt.
- Separate sampling of same run is not an independent trial. Native contacts and MPM continuation remain unvalidated end-to-end.

### Native plunger interaction in an earlier trial

[event_98f9c107fcfba1e902b6b46846a13f5f2940bacfb54c1f53460b9475f5534090](events/event_98f9c107fcfba1e902b6b46846a13f5f2940bacfb54c1f53460b9475f5534090.json)

Run: `historical_plunger_supplied_scene_cycle_v46`; source samples: `[0, 7]`.

state_time_s: 21.299999999928314–22.099999999909397 s.

**Observed:** Recorded joint travel, hand load and tip-relative motion span the complete supplied diagnostic window.

**Why retain:** Compare achieved tool and tip response with the intended plunger action; retain failure context and sparse timing.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `eject_m`, `index_normal_N`, `middle_normal_N`, `nose_in_hand_x_m`, `nose_in_hand_y_m`, `nose_in_hand_z_m`, `other_normal_N`, `pinky_normal_N`, `plunger_m`, `ring_normal_N`, `thumb_normal_N`, `tip_in_tool_x_m`, `tip_in_tool_y_m`, `tip_in_tool_z_m`

Limitations:

- Sparse selected native snapshots; gaps are not interpolated. These historical controls/model precede current BOMEX revision.

### Native eject interaction in an earlier trial

[event_d5f594e912704111a1f824292481149460e909b4ecccd23f5ed58583023e7f1d](events/event_d5f594e912704111a1f824292481149460e909b4ecccd23f5ed58583023e7f1d.json)

Run: `historical_eject_supplied_scene_cycle_v46_imp20`; source samples: `[0, 7]`.

state_time_s: 37.29999999954997–39.99999999948612 s.

**Observed:** Recorded joint travel, hand load and tip-relative motion span the complete supplied diagnostic window.

**Why retain:** Compare achieved tool and tip response with the intended eject action; retain failure context and sparse timing.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `eject_m`, `index_normal_N`, `middle_normal_N`, `nose_in_hand_x_m`, `nose_in_hand_y_m`, `nose_in_hand_z_m`, `other_normal_N`, `pinky_normal_N`, `plunger_m`, `ring_normal_N`, `thumb_normal_N`, `tip_in_tool_x_m`, `tip_in_tool_y_m`, `tip_in_tool_z_m`

Limitations:

- Sparse selected native snapshots; gaps are not interpolated. These historical controls/model precede current BOMEX revision.

### Macroscopic volume similarity coexists with microscopic recovery differences

[event_dc1bcb3b34d5f6ae610d0c708980643836b07da7205dd6dc523fbf30289ab687](events/event_dc1bcb3b34d5f6ae610d0c708980643836b07da7205dd6dc523fbf30289ab687.json)

Run: `history_pour_recovery_comparison_units2`; source samples: `[0, 0]`.

state_time_s: 72.00006249872942–72.00006249872942 s.

**Observed:** Recovered and reference pours have similar vessel inventories while particle-state comparison retains larger differences.

**Why retain:** Preserve failed recovery tolerances instead of calling similar rendered pours exact physics replay.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `beaker_difference_uL`, `fluid_particle_x`, `large_tube_difference_uL`, `native_qpos`, `outside_near_table_difference_uL`, `outside_vessels_difference_uL`, `total_spatial_difference_uL`

Limitations:

- A/B and reference used different physical V100 cards/nodes.
- Region classification is based on reference particle volumes; spatial material-volume errors remain separate.
- Macroscopic inventory similarity cannot override failed microscopic recovery gates.

### Longer static observation reveals drift beyond the short gate

[event_df41e5b399051cf1cf7f1c289d437529f7e651189e748ef4fca6adabd9d608e8](events/event_df41e5b399051cf1cf7f1c289d437529f7e651189e748ef4fca6adabd9d608e8.json)

Run: `history_source_static_mls_1mm_v2`; source samples: `[0, 1]`.

state_time_s: 1.5000000000003968–5.000000000001121 s.

**Observed:** The original short and long horizon checks retain different fluid COM errors.

**Why retain:** Retain the time-horizon limit of a short static validation rather than generalizing it to the whole pour.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `COM_error_m`, `level_error_m`

Limitations:

- Only two reported diagnostic horizons; intermediate motion not reconstructed. Short gate passes; longer COM criterion fails.

### Dose differs in the recorded inlet time-refinement comparison

[event_dfbc5f09aa257fdde7ee60802e7fcd570605fbb5dfc7e1623802e2b060721c45](events/event_dfbc5f09aa257fdde7ee60802e7fcd570605fbb5dfc7e1623802e2b060721c45.json)

Run: `history_inlet_timestep_refinement`; source samples: `[0, 0]`.

state_time_s: 0.0–0.0 s.

**Observed:** The paired refinement report records a dose difference under the original unchanged criteria.

**Why retain:** Do not mistake internal volume accounting for time-step-converged delivered dose.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `final_difference_uL`, `peak_difference_uL`, `source_impulse_relative_difference`

Limitations:

- Comparison summary, not physical time0. Native histories are in original referenced evidence. Both inlet checks pass but dose refinement criteria fail.

### Spatial transfer into receiving beaker

[event_e8b289fffa69707fe8c1cfd03b8503476f78e1b73ac3ca59d27ab1eb661fe05e](events/event_e8b289fffa69707fe8c1cfd03b8503476f78e1b73ac3ca59d27ab1eb661fe05e.json)

Run: `bomex250_guided_release_v6_spatial_partition`; source samples: `[0, 10]`.

state_time_s: 60.00006249901318–95.00006249818554 s.

**Observed:** The saved geometric receiver partition gains most, but not all, spatial reference volume during the pour.

**Why retain:** Distinguish delivered volume from tube tilt and account for material outside the receiver.

**Window selection:** Keep baseline, response and subsequent state together: The saved geometric receiver partition gains most, but not all, spatial reference volume during the pour.

Channels: `receiver_reference_ml`

Limitations:

- Sparse selected particle snapshots only. Reference volume is not actual deformed occupied volume. Residual particles outside receiver include spill; final fraction below100%.
- Not an independent run or complete hydrodynamic validation. Source particle fields not embedded in this observation.

### Piston stroke and fluid transfer

[event_edd4231d3211b2cafaa5f36b014975260a1a897dabd423f98a21d0508bf099c0](events/event_edd4231d3211b2cafaa5f36b014975260a1a897dabd423f98a21d0508bf099c0.json)

Run: `bomex250_guided_release_v6`; source samples: `[2000, 3500]`.

state_time_s: 19.999999999959055–34.999999999604356 s.

**Observed:** During aspiration and dispense strokes the saved reduced volumes change between tip and destination.

**Why retain:** Check transferred volume and residual volume separately from mechanism travel.

**Window selection:** Keep baseline, response and subsequent state together: During aspiration and dispense strokes the saved reduced volumes change between tip and destination.

Channels: `liquid__aspirated_m3`, `liquid__dispensed_m3`, `liquid__flow_m3_s`, `liquid__hydraulic_dissipation_J`, `liquid__immersion_m`, `liquid__maximum_conservation_error_m3`, `liquid__minimum_volume_m3`, `liquid__mpm_source_region_m3`, `liquid__piston_nRT_Pam3`, `liquid__piston_pressure_Pa`, `liquid__piston_pressure_work_J`, `liquid__receiver_index`, `liquid__sealed`, `liquid__small_tube_m3`, `liquid__spill_reduced_m3`, `liquid__tip_m3`, `liquid__tip_nRT_Pam3`, `liquid__tip_pressure_Pa`, `liquid__vented_nRT_Pam3`, `liquid__waste_m3`, `native__eject_m`, `native__index_ejector_normal_N`, `native__large_x`, `native__large_y`, `native__large_z`, `native__max_normal_N`, `native__max_overlap_m`, `native__nonthumb_pipette_normal_N`, `native__pipette_com_x`, `native__pipette_com_y`, `native__pipette_com_z`, `native__pipette_qw`, `native__pipette_qx`, `native__pipette_qy`, `native__pipette_qz`, `native__pipette_x`, `native__pipette_y`, `native__pipette_z`, `native__plunger_m`, `native__right_contacts`, `native__small_hand_contacts`, `native__small_hand_normal_N`, `native__small_x`, `native__small_y`, `native__small_z`, `native__socket_contacts`, `native__thumb_eject_N`, `native__thumb_plunger_N`, `native__tip_all_contacts`, `native__tip_com_x`, `native__tip_com_y`, `native__tip_com_z`

Limitations:

- Fine lumen and small destination are reduced states, not spatially resolved particles. Preceding-step pressure telemetry differs from beginning-of-step geometry. Raw16kHz source identity retained separately; intermediate samples not in packet.
- Recovery lineage and constitutive/momentum limitations remain in source records. No general hardware success or long-term retention assertion.

### Complete recorded rack-return attempt

[event_eeec3053066b034ca1b514122d57aee23a4ecb67e19b9f55e9a8064f74e0ec97](events/event_eeec3053066b034ca1b514122d57aee23a4ecb67e19b9f55e9a8064f74e0ec97.json)

Run: `historical_source_return_v1`; source samples: `[0, 875]`.

state_time_s: 0.0–8.750000000002283 s.

**Observed:** The original attempt retains every controller observation through its recorded terminal condition.

**Why retain:** Keep failed grasp and rack-return alternatives alongside the later complete sequence; no success from a stop label alone.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `ik_position_error_m`, `ik_rotation_error_rad`, `palm_target_x`, `palm_target_y`, `palm_target_z`, `pipette_origin_x`, `pipette_origin_y`, `pipette_origin_z`, `time_s`, `tracking_error_m`

Limitations:

- Controller snapshots at their native observation cadence; target position is not achieved pose. Coarse research branch, not current full coupled BOMEX rollout.

## Unassigned evidence and method

Primary-agent synthesis after full-history inventory and all saved result/diagnostic screening; selected physical episodes, failures and model boundaries reviewed, not a summary of the final video alone. Historical reports and full supplied sequences remain independently available. No new physics; rejected and unconverged steps are not observations of accepted states. These are candidate experiences, not automatically adopted scientific or hardware results. Empty physical_conditions does not imply universal validity.

- event_964b16baa56cec7c4fb3c2736659feb5bb2e36cfe2f518993b3b2a3593823a3d: Retained for historical comparison or model/release boundary; not independent evidence for an additional distinct transferable lesson.
- event_d5f594e912704111a1f824292481149460e909b4ecccd23f5ed58583023e7f1d: Retained for historical comparison or model/release boundary; not independent evidence for an additional distinct transferable lesson.
- event_70d9247b3b8a897f1e485d287be8af0bcf6bb79b6212a349dcfa7b8e4054819b: Retained for historical comparison or model/release boundary; not independent evidence for an additional distinct transferable lesson.
