# bread: Events and physical experience

9 selected Events; 5 candidate Schemas. Counts follow distinct evidence and practical use, not a quota.

Open [the interactive view](index.html) locally for all channel plots. JSON is the unchanged machine-readable record. Historical observations and unverified transfer limits remain explicit.

## Candidate experience

### A severed pair still needs sustained bilateral retention

`bread_cut_not_sustained_carry` · candidate experience

[This Schema JSON](schemas/bread_cut_not_sustained_carry.json)

The source with two dominant cut components later loses right-hand contact and right-half height during carrying, while the left half remains raised.

**Use:** After accepting the cut, recheck each half through the carry interval using material height, motion relative to the palm and achieved contact. A successful initial lift is insufficient.

**Limits:** The20Hz saved history has gaps; the later held snapshot is a separate local continuation and cannot erase the earlier failure or establish full carry continuity.

**Observed scope:** Original knife-cut Harness: observed_placing_full_pro_v1757 cut checks114/124s and full saved135.5–139.45s carry failure; latest local v2776 held snapshot204.5s.

Evidence:

- support: Two dominant material components and a gap precede carrying in this source.
  - [component0_mass_fraction](events/event_8276234c94a9474085a24d6a2e731db5951d0d32365181138c4811dc2721397f.json): samples 0–1, last = 0.521291915244169.
  - [component1_mass_fraction](events/event_8276234c94a9474085a24d6a2e731db5951d0d32365181138c4811dc2721397f.json): samples 0–1, last = 0.4785160803678717.
  - [bulk_gap_m](events/event_8276234c94a9474085a24d6a2e731db5951d0d32365181138c4811dc2721397f.json): samples 0–1, last = 0.00928025914437997.
- support: Right-half height and sampled hand load fall while its palm-relative drift rises.
  - [right_core_rise_m](events/event_0a834d1ba97431c3f3d45835f032d924682484b9be129068ac5566d7e0aa9ca5.json): samples 0–79, first = 0.08135242760181427.
  - [right_core_rise_m](events/event_0a834d1ba97431c3f3d45835f032d924682484b9be129068ac5566d7e0aa9ca5.json): samples 0–79, last = 0.010368667542934418.
  - [right_sampled_mean_hand_force_N](events/event_0a834d1ba97431c3f3d45835f032d924682484b9be129068ac5566d7e0aa9ca5.json): samples 0–79, last = 0.0.
  - [right_palm_local_core_center_drift_m](events/event_0a834d1ba97431c3f3d45835f032d924682484b9be129068ac5566d7e0aa9ca5.json): samples 0–79, last = 0.09016695048869987.
- counterexample: The other half remains elevated and loaded at the same final saved time.
  - [left_core_rise_m](events/event_0a834d1ba97431c3f3d45835f032d924682484b9be129068ac5566d7e0aa9ca5.json): samples 0–79, last = 0.07652543485164642.
  - [left_sampled_mean_hand_force_N](events/event_0a834d1ba97431c3f3d45835f032d924682484b9be129068ac5566d7e0aa9ca5.json): samples 0–79, last = 0.6364893192738637.
- boundary: The later local branch has a successful sampled bilateral held check, not a fresh full-run replication.
  - [right_core_rise_m](events/event_dfddcf15aa48bb3520d9eb607d1973db4ae2e2a4723ea529e5fcd9ea947b7672.json): samples 0–0, last = 0.07465116679668427.
  - [right_mean_actual_hand_force_N](events/event_dfddcf15aa48bb3520d9eb607d1973db4ae2e2a4723ea529e5fcd9ea947b7672.json): samples 0–0, last = 0.6861460208892822.

### Finger count does not describe how a knife is supported

`bread_digit_load_distribution` · candidate experience

[This Schema JSON](schemas/bread_digit_load_distribution.json)

The declared pinch and four-digit cut branches distribute contact loads differently, and a declared four-digit configuration does not load every finger continuously.

**Use:** Evaluate the achieved digit-wise forces and moments through cutting before accepting a nominal multi-finger grasp or adjusting a particular finger.

**Limits:** Cut-window aggregates do not provide simultaneous force peaks or hardware capacity. Both source runs later fail and are not full-task successes.

**Observed scope:** Complete declared cut-interval statistics100–114s and160–172s from two original finite-drive branches; different controls and states, not an isolated finger-count trial.

Evidence:

- support: Original pinch branch thumb and index mean loads are explicitly measured.
  - [thumb_mean_contact_normal_sum_N](events/event_02498469f737c594d49a26a3336d21c2edfe83e189e2055e20a889c04bbdda8a.json): samples 0–0, last = 41.906572925700125.
  - [index_mean_contact_normal_sum_N](events/event_02498469f737c594d49a26a3336d21c2edfe83e189e2055e20a889c04bbdda8a.json): samples 0–0, last = 36.10742223417408.
- support: The four-digit branch has distinct mean loads and less-than-continuous ring activity under the original10mN criterion.
  - [thumb_mean_contact_normal_sum_N](events/event_5f9334b0c57c96e17c43c36a68fe646e3195ab3958e9349239ca0b2059b7343f.json): samples 0–0, last = 17.536121893435276.
  - [middle_mean_contact_normal_sum_N](events/event_5f9334b0c57c96e17c43c36a68fe646e3195ab3958e9349239ca0b2059b7343f.json): samples 0–0, last = 5.208207516978707.
  - [ring_active_fraction_above_original10mN](events/event_5f9334b0c57c96e17c43c36a68fe646e3195ab3958e9349239ca0b2059b7343f.json): samples 0–0, last = 0.97625.

### Total tool loading does not isolate cutting resistance

`bread_force_source_separation` · candidate experience

[This Schema JSON](schemas/bread_force_source_separation.json)

A knife can sustain substantial rigid-contact load while its material-contact resultant is zero; tool loading must be separated by contact source before interpreting cutting resistance.

**Use:** Separate blade–material reaction from tool–robot and tool–table reactions when diagnosing whether cutting contact has begun or selecting a force limit.

**Limits:** Resultant cancellation, contact aggregation and different sample clocks prevent treating a total normal sum as blade resistance; no optimal cutting threshold is established.

**Observed scope:** Historical v2167 single-run knife preparation and cutting,95–176s; 100Hz exact subset with native1ms contact aggregation. Not a measurement of later repaired footage.

Evidence:

- support: During the saved preparation interval, rigid normal load is present and the sampled material resultant is zero.
  - [rigid_knife_sum_normal_N](events/event_55a7df155520711c33ebc52385797400ec34920750e24acf506f400ee1b3ea5f.json): samples 1300–6790, max = 68.16159733268414.
  - [material_knife_force_norm_N](events/event_55a7df155520711c33ebc52385797400ec34920750e24acf506f400ee1b3ea5f.json): samples 1300–6790, max = 0.0.
- support: Material reaction becomes nonzero in the later cutting interval while rigid contact remains loaded.
  - [material_knife_force_norm_N](events/event_55a7df155520711c33ebc52385797400ec34920750e24acf506f400ee1b3ea5f.json): samples 6800–9400, max = 4.4622931480407715.
  - [rigid_knife_sum_normal_N](events/event_55a7df155520711c33ebc52385797400ec34920750e24acf506f400ee1b3ea5f.json): samples 6800–9400, max = 48.11889621644099.

### Load and lift do not certify intact food handling

`bread_grip_damage_tradeoff` · candidate experience

[This Schema JSON](schemas/bread_grip_damage_tradeoff.json)

Passing a grip-load check and lifting the bulk can still violate material-preservation criteria; transport acceptance must consider damage as well as support.

**Use:** After establishing support, check material damage together with piece retention before accepting transport or increasing grasp load.

**Limits:** The observations do not isolate grasp force as the cause of damage and do not define a generally safe force.

**Observed scope:** Sparse readbacks from the original v2167 bread run, including failed continuation at204.5s; historical evidence, not an assertion about the newer repaired final video.

Evidence:

- support: Sparse original cut queries show separated bulk components.
  - [bulk_gap_m](events/event_03494600b0efdd6ff042b4f139bdf5606cf353d650a0ddfbdd82b8c6d6f290eb.json): samples 1–1, first = 0.007927255665280183.
  - [largest_component_fraction](events/event_03494600b0efdd6ff042b4f139bdf5606cf353d650a0ddfbdd82b8c6d6f290eb.json): samples 1–1, first = 0.5540012343143739.
  - [second_component_fraction](events/event_03494600b0efdd6ff042b4f139bdf5606cf353d650a0ddfbdd82b8c6d6f290eb.json): samples 1–1, first = 0.44595762188876625.
- counterexample: Loaded force gates and positive core rise coexist with a damage-fraction criterion violation at the retained failed continuation.
  - [left_thumb_N](events/event_03494600b0efdd6ff042b4f139bdf5606cf353d650a0ddfbdd82b8c6d6f290eb.json): samples 4–4, first = 1.4731652036329075.
  - [right_thumb_N](events/event_03494600b0efdd6ff042b4f139bdf5606cf353d650a0ddfbdd82b8c6d6f290eb.json): samples 4–4, first = 2.0266013652495616.
  - [left_core_rise_m](events/event_03494600b0efdd6ff042b4f139bdf5606cf353d650a0ddfbdd82b8c6d6f290eb.json): samples 5–5, first = 0.08158663660287857.
  - [right_core_rise_m](events/event_03494600b0efdd6ff042b4f139bdf5606cf353d650a0ddfbdd82b8c6d6f290eb.json): samples 5–5, first = 0.07866514474153519.
  - [held_damage_gt01_fraction](events/event_03494600b0efdd6ff042b4f139bdf5606cf353d650a0ddfbdd82b8c6d6f290eb.json): samples 5–5, first = 0.013234588219159295.
- boundary: An earlier partial lift exceeds the original damaged-mass criterion while core rise is still small.
  - [left_fixed_core_rise_m](events/event_7b8ec2b6dab4d0a465b45bfec59c9ee3768af4c2e298265fc5c0af5d28e9734a.json): samples 0–0, last = 0.01011897623538971.
  - [fraction_damage_increase_gt01](events/event_7b8ec2b6dab4d0a465b45bfec59c9ee3768af4c2e298265fc5c0af5d28e9734a.json): samples 0–0, last = 0.0066652952067475825.
  - [threshold_unchanged](events/event_7b8ec2b6dab4d0a465b45bfec59c9ee3768af4c2e298265fc5c0af5d28e9734a.json): samples 0–0, last = 0.005.

### Serving needs deposition and unloading beyond a held pose

`bread_serving_release_boundary` · candidate experience

[This Schema JSON](schemas/bread_serving_release_boundary.json)

The latest local serving endpoint combines plate mass deposition with zero robot-bread reaction and a slowly moving table-supported knife.

**Use:** At the end of serving, inspect the food on each receiver and actual unloading separately from earlier lifted geometry. Keep the knife-rest observation distinct from the food result.

**Limits:** A single endpoint and local continuation do not certify an independently repeated full pickup-cut-serve run; footprint mass is not itself a plate contact measurement.

**Observed scope:** Latest v2776 local184–216.5s continuation,terminal216.5s checks, original all72915-particle material; native gate also reports physical plate contact separately.

Evidence:

- support: Both plates contain recorded bread mass and the final robot-bread reaction is zero.
  - [plate0_outer_fraction](events/event_6fc61f51859b54e31a216430e5e775892c1f9d3dfa64d137f9bdfe481462f666.json): samples 0–0, last = 0.475800589727765.
  - [plate1_outer_fraction](events/event_6fc61f51859b54e31a216430e5e775892c1f9d3dfa64d137f9bdfe481462f666.json): samples 0–0, last = 0.5162586573407391.
  - [final_max_robot_bread_reaction_N](events/event_6fc61f51859b54e31a216430e5e775892c1f9d3dfa64d137f9bdfe481462f666.json): samples 0–0, last = 0.0.
- support: The knife has zero hand load, positive table load and low sampled speed.
  - [hand_normal_N](events/event_6fc61f51859b54e31a216430e5e775892c1f9d3dfa64d137f9bdfe481462f666.json): samples 0–0, last = 0.0.
  - [table_normal_N](events/event_6fc61f51859b54e31a216430e5e775892c1f9d3dfa64d137f9bdfe481462f666.json): samples 0–0, last = 0.5731262195415486.
  - [knife_speed_m_s](events/event_6fc61f51859b54e31a216430e5e775892c1f9d3dfa64d137f9bdfe481462f666.json): samples 0–0, last = 0.00042270351492180677.

## Recorded Events

### Knife-hand load distribution through an executed cut

[event_02498469f737c594d49a26a3336d21c2edfe83e189e2055e20a889c04bbdda8a](events/event_02498469f737c594d49a26a3336d21c2edfe83e189e2055e20a889c04bbdda8a.json)

Run: `historical_cut_centered_motion_full_maui_v1974`; source samples: `[0, 0]`.

state_time_s: 114.0–114.0 s.

**Observed:** The full cut interval has recorded digit loads and bread reaction on the free knife.

**Why retain:** Distinguish contacting several fingers from actual load distribution; retain the failed complete-run context.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `bread_RMS_force_N`, `bread_maximum_force_N`, `bread_maximum_moment_about_knife_COM_Nm`, `index_active_fraction_above_original10mN`, `index_maximum_contact_normal_sum_N`, `index_maximum_net_contact_moment_about_knife_COM_Nm`, `index_mean_contact_normal_sum_N`, `index_normal_impulse_Ns`, `left_hand_active_fraction_above_original10mN`, `left_hand_maximum_contact_normal_sum_N`, `left_hand_maximum_net_contact_moment_about_knife_COM_Nm`, `left_hand_mean_contact_normal_sum_N`, `left_hand_normal_impulse_Ns`, `little_active_fraction_above_original10mN`, `little_maximum_contact_normal_sum_N`, `little_maximum_net_contact_moment_about_knife_COM_Nm`, `little_mean_contact_normal_sum_N`, `little_normal_impulse_Ns`, `middle_active_fraction_above_original10mN`, `middle_maximum_contact_normal_sum_N`, `middle_maximum_net_contact_moment_about_knife_COM_Nm`, `middle_mean_contact_normal_sum_N`, `middle_normal_impulse_Ns`, `right_palm_active_fraction_above_original10mN`, `right_palm_maximum_contact_normal_sum_N`, `right_palm_maximum_net_contact_moment_about_knife_COM_Nm`, `right_palm_mean_contact_normal_sum_N`, `right_palm_normal_impulse_Ns`, `ring_active_fraction_above_original10mN`, `ring_maximum_contact_normal_sum_N`, `ring_maximum_net_contact_moment_about_knife_COM_Nm`, `ring_mean_contact_normal_sum_N`, `ring_normal_impulse_Ns`, `thumb_active_fraction_above_original10mN`, `thumb_maximum_contact_normal_sum_N`, `thumb_maximum_net_contact_moment_about_knife_COM_Nm`, `thumb_mean_contact_normal_sum_N`, `thumb_normal_impulse_Ns`

Limitations:

- Single aggregate of all native cut intervals; not continuous sample series.
- Source terminal failure after prefix remains preserved; executed cutting does not establish complete serving or hardware force capacity.

### Cut separation, loaded grasp and material damage

[event_03494600b0efdd6ff042b4f139bdf5606cf353d650a0ddfbdd82b8c6d6f290eb](events/event_03494600b0efdd6ff042b4f139bdf5606cf353d650a0ddfbdd82b8c6d6f290eb.json)

Run: `recovered_four_full_maui_v2167_readbacks`; source samples: `[0, 5]`.

state_time_s: 98.0–204.5 s.

**Observed:** Sparse cut readbacks show two bulk components; later force and lift readbacks coexist with an excessive damaged fraction and retained failed continuation.

**Why retain:** Avoid using cutting or grasp force alone as an intact food-handling criterion.

**Window selection:** Keep baseline, response and subsequent state together: Sparse cut readbacks show two bulk components; later force and lift readbacks coexist with an excessive damaged fraction and retained failed continuation.

Channels: `bulk_gap_m`, `held_damage_gt01_fraction`, `largest_component_fraction`, `left_core_rise_m`, `left_thumb_N`, `right_core_rise_m`, `right_thumb_N`, `second_component_fraction`

Limitations:

- Sparse readbacks only; null means this metric was not sampled in that snapshot. This is an older original run, not an asserted measurement of the later repaired displayed trajectory.
- FullTask failed at204.5s. Readback force does not establish retention; damage criterion also failed.

### One bread half loses the recorded carry response

[event_0a834d1ba97431c3f3d45835f032d924682484b9be129068ac5566d7e0aa9ca5](events/event_0a834d1ba97431c3f3d45835f032d924682484b9be129068ac5566d7e0aa9ca5.json)

Run: `historical_carry_loss1757`; source samples: `[0, 79]`.

state_time_s: 135.5–139.45 s.

**Observed:** The right half loses recorded hand force and rises less while its palm-relative drift increases; the other half remains raised in the same saved window.

**Why retain:** A completed cut and bilateral lift at the start do not establish sustained bilateral carrying.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `left_core_above40mm_fraction`, `left_core_rise_m`, `left_palm_local_core_center_drift_m`, `left_sampled_mean_hand_force_N`, `right_core_above40mm_fraction`, `right_core_rise_m`, `right_palm_local_core_center_drift_m`, `right_sampled_mean_hand_force_N`

Limitations:

- Saved interval135.5–139.45 ends at the failure prefix; later intended carry is unexecuted or unavailable.
- Force sampling has gaps and is not continuous200ms mean; mass/geometry from saved20Hz states.

### Knife loading before and during material cutting

[event_55a7df155520711c33ebc52385797400ec34920750e24acf506f400ee1b3ea5f](events/event_55a7df155520711c33ebc52385797400ec34920750e24acf506f400ee1b3ea5f.json)

Run: `v2167_knife_force_sources_100hz`; source samples: `[1300, 9400]`.

force_time_s: 95.0–176.0 s.

state_time_s: 95.0–176.0 s.

**Observed:** Rigid knife contacts are loaded before material-to-knife force begins; material reaction subsequently develops during the recorded cutting interval.

**Why retain:** Disambiguate tool loading against robot/table from measured blade-material resistance before interpreting a force threshold.

**Window selection:** Retains the before/after response of this interaction in one window; no branch boundary is crossed.

Channels: `material_knife_Fx_N`, `material_knife_Fy_N`, `material_knife_Fz_N`, `material_knife_force_norm_N`, `rigid_knife_Fx_N`, `rigid_knife_Fy_N`, `rigid_knife_Fz_N`, `rigid_knife_sum_normal_N`

Limitations:

- No new physical computation. Rigid-contact total includes table and hand contact; does not isolate knife/bread resistance. No causal estimate of required cutting force. Historical run, not proof of latest repaired render.

### Knife-hand load distribution through an executed cut

[event_5f9334b0c57c96e17c43c36a68fe646e3195ab3958e9349239ca0b2059b7343f](events/event_5f9334b0c57c96e17c43c36a68fe646e3195ab3958e9349239ca0b2059b7343f.json)

Run: `historical_cut_fresh_robust_four_early156_v2705`; source samples: `[0, 0]`.

state_time_s: 172.0–172.0 s.

**Observed:** The full cut interval has recorded digit loads and bread reaction on the free knife.

**Why retain:** Distinguish contacting several fingers from actual load distribution; retain the failed complete-run context.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `bread_RMS_force_N`, `bread_maximum_force_N`, `bread_maximum_moment_about_knife_COM_Nm`, `index_active_fraction_above_original10mN`, `index_maximum_contact_normal_sum_N`, `index_maximum_net_contact_moment_about_knife_COM_Nm`, `index_mean_contact_normal_sum_N`, `index_normal_impulse_Ns`, `left_hand_active_fraction_above_original10mN`, `left_hand_maximum_contact_normal_sum_N`, `left_hand_maximum_net_contact_moment_about_knife_COM_Nm`, `left_hand_mean_contact_normal_sum_N`, `left_hand_normal_impulse_Ns`, `little_active_fraction_above_original10mN`, `little_maximum_contact_normal_sum_N`, `little_maximum_net_contact_moment_about_knife_COM_Nm`, `little_mean_contact_normal_sum_N`, `little_normal_impulse_Ns`, `middle_active_fraction_above_original10mN`, `middle_maximum_contact_normal_sum_N`, `middle_maximum_net_contact_moment_about_knife_COM_Nm`, `middle_mean_contact_normal_sum_N`, `middle_normal_impulse_Ns`, `right_palm_active_fraction_above_original10mN`, `right_palm_maximum_contact_normal_sum_N`, `right_palm_maximum_net_contact_moment_about_knife_COM_Nm`, `right_palm_mean_contact_normal_sum_N`, `right_palm_normal_impulse_Ns`, `ring_active_fraction_above_original10mN`, `ring_maximum_contact_normal_sum_N`, `ring_maximum_net_contact_moment_about_knife_COM_Nm`, `ring_mean_contact_normal_sum_N`, `ring_normal_impulse_Ns`, `thumb_active_fraction_above_original10mN`, `thumb_maximum_contact_normal_sum_N`, `thumb_maximum_net_contact_moment_about_knife_COM_Nm`, `thumb_mean_contact_normal_sum_N`, `thumb_normal_impulse_Ns`

Limitations:

- Single aggregate of all native cut intervals; not continuous sample series.
- Source terminal failure after prefix remains preserved; executed cutting does not establish complete serving or hardware force capacity.

### Terminal plate deposition and knife unloading

[event_6fc61f51859b54e31a216430e5e775892c1f9d3dfa64d137f9bdfe481462f666](events/event_6fc61f51859b54e31a216430e5e775892c1f9d3dfa64d137f9bdfe481462f666.json)

Run: `latest_served_and_unloaded`; source samples: `[0, 0]`.

state_time_s: 216.5–216.5 s.

**Observed:** The terminal report records bread mass distribution, post-cut damage, zero robot-bread reaction and a slow table-supported knife.

**Why retain:** Require deposition and unloading evidence beyond the earlier knife cut or held pose.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `final_max_robot_bread_reaction_N`, `hand_normal_N`, `knife_angular_speed_rad_s`, `knife_speed_m_s`, `plate0_inner_fraction`, `plate0_outer_fraction`, `plate1_inner_fraction`, `plate1_outer_fraction`, `postcut_mass_fraction_damage_increase_gt01`, `postcut_mean_damage`, `table_normal_N`

Limitations:

- Terminal local continuation only; not fresh whole-task replication. Plate-footprint mass alone is not contact, and native gate separately checked physical support.

### Damage criterion is exceeded before a complete lift

[event_7b8ec2b6dab4d0a465b45bfec59c9ee3768af4c2e298265fc5c0af5d28e9734a](events/event_7b8ec2b6dab4d0a465b45bfec59c9ee3768af4c2e298265fc5c0af5d28e9734a.json)

Run: `historical_partial_damage606`; source samples: `[0, 0]`.

state_time_s: 121.7–121.7 s.

**Observed:** The saved partial-lift diagnosis records little core rise and a damaged-material fraction above its unchanged criterion.

**Why retain:** Preserve the failed grasp-damage tradeoff instead of treating a stronger grip as an automatic repair.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `fraction_damage_increase_gt01`, `left_fixed_core_rise_m`, `mean_damage_increase`, `threshold_unchanged`

Limitations:

- The run was deliberately stopped after an irreversible damage criterion failure, not after a complete successful lift.

### Two dominant bread components before the failed carry

[event_8276234c94a9474085a24d6a2e731db5951d0d32365181138c4811dc2721397f](events/event_8276234c94a9474085a24d6a2e731db5951d0d32365181138c4811dc2721397f.json)

Run: `historical_cut_before_carry_loss1757`; source samples: `[0, 1]`.

state_time_s: 114.0–124.0 s.

**Observed:** Both saved post-cut checks have two dominant material components and a recorded gap.

**Why retain:** Link the cut state to its own later carry failure rather than conflating severing with full service success.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `bulk_gap_m`, `component0_mass_fraction`, `component1_mass_fraction`, `component2_mass_fraction`

Limitations:

- Two saved cut checks; no interpolation or fresh repetition. Same source as later carry-loss Event.

### Both halves at the recorded carry check

[event_dfddcf15aa48bb3520d9eb607d1973db4ae2e2a4723ea529e5fcd9ea947b7672](events/event_dfddcf15aa48bb3520d9eb607d1973db4ae2e2a4723ea529e5fcd9ea947b7672.json)

Run: `latest_bilateral_carry`; source samples: `[0, 0]`.

state_time_s: 204.5–204.5 s.

**Observed:** The saved held-state report measures raised bread cores and actual hand contact on both halves.

**Why retain:** Separate achieved bilateral carry from commanded hand lifting.

**Window selection:** Keeps the complete supplied interaction or declared observation window, with its starting state, changes and ending response; native branch boundaries are not bridged.

Channels: `left_core_above40mm_fraction`, `left_core_rise_m`, `left_mean_actual_hand_force_N`, `right_core_above40mm_fraction`, `right_core_rise_m`, `right_mean_actual_hand_force_N`

Limitations:

- Sparse actual held-state check only; not continuous carry proof.

## Unassigned evidence and method

Primary-agent synthesis after full-history inventory and all saved result/diagnostic screening; selected physical episodes, failures and model boundaries reviewed, not a summary of the final video alone. Historical reports and full supplied sequences remain independently available. No new physics; rejected and unconverged steps are not observations of accepted states. These are candidate experiences, not automatically adopted scientific or hardware results. Empty physical_conditions does not imply universal validity.
