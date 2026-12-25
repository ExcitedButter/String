---
name: interaction-evidence
description: Query contact distribution, local sections, internal mechanics and perturbation response by finger, material region and time. Diagnose soft grasps, handoffs, passage, slip and release.
---

# Inspect interaction evidence

Choose an event and region. Identify the candidate, model, physical time, coordinate frame, material and force direction. Track the same material region where possible. The nearest point in space may change material identity between frames.

Use an existing query directly or list options with `bash harness.sh capabilities`. Reuse summaries when they are still valid. Context search is optional. Verify model and input support in the [simulator guide](../../../harness/docs/SIMULATOR.md). Run `bash harness.sh query <name> request.json` for a compact result and provenance. Keep large arrays in files. Native capture and isolated response use the Python API.

| Question | Method and limits |
| --- | --- |
| Where are the section and finger pad? | Use `mesh_section` and `pad_coordinates`. Respect mesh connectivity. A narrow band of points cannot establish connectivity or continuous collision detection. |
| How is the load distributed? | Use `contact_distribution` for forces, spatial moments and supported pressure. Opposing forces alone cannot show retention. Spatial moments leave multiple pressure fields possible. Pressure needs model-supported, disjoint current patch areas. Missing area gives `unavailable`. |
| How did the material deform? | Use `deformation_state`, `tetrahedron_states` and `neo_hookean`. Stress requires a constitutive law in addition to strain. Native state needs a solver hook. Keep a reference constitutive response separate from the active solver. |
| What changes after a perturbation? | Call `isolated_body_response` from Python with full initial state, controls and contacts. Report step-size checks and contact signature changes. A transient response cannot establish static compliance. |
| Where did energy go? | Define the system boundary for `energy_balance`. Count frictional work across the boundary once. Missing terms can contribute to the residual along with integration errors. |

For an augmented Lagrangian (AL) run, start with the runner's `diagnostic_summary` and [sampled packet references](../../../../String_World/harness/adapters/README.md#contact-loads-and-diagnostics). Query `contact_distribution` where applicable. Check the meanings of native lambda, mu and iteration counts before interpreting them. They do not directly establish contact force, friction or task success. Use the solver hook workflow for missing quantities.

Separate model predictions from physical observations. State which region changed, when it changed, what else could explain it and which experiment could distinguish the explanations. Validating a physical fit requires independent observations.
