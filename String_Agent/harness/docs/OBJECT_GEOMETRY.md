# Reference geometry, reconstruction and handoff to physics

Reference geometry starts [joint 4D reconstruction](JOINT_4D.md). It introduces no additional contact or physics stage.

## Default inputs and order

Look for a stationary, unobstructed view of the complete object on the table near the start of the permitted footage. Record the native timestamp, frame number and image for each camera. The view can precede the target action and need not be frame zero. Search the current material before requesting a new capture.

After calibration, transform valid depth clouds into a shared metric frame. Combine them with RGB and IR, masks and silhouettes to build the reference surface mesh. The reference, MANO and dynamic geometry must share coordinates and scale. An unobstructed object can still hide its underside or interior. Label completed regions and assumptions.

To reuse an existing model, check its provenance in the current permitted data, dimensions, topology and agreement with observations. A rod, capsule or shell with finite thickness may already represent the object. Provide its exportable surface and an explicit mapping. A bare centerline lacks the required surface.

## Modeling and geometry review

1. Separate object and table using validity and confidence masks. Combine geometry and images across cameras. Give low-quality depth appropriately low influence.
2. Match the representation to the object. A rope may use a centerline and an observed section to generate the surface. A garment can use a surface mesh.
3. Verify scale, length, width, thickness or arc length, ends, connectivity and surface shape. Save reference vertices and faces, transforms, dimensions and the identities of source frames and point clouds.
4. Project the exported surface into each camera. Compare with valid clouds and silhouettes. Report errors with units and identify unseen regions. A triangulated or convincingly colored mesh still needs this check.

Use the object's structure and image evidence to denoise, regularize and complete geometry. Constrain scale and visible shape with reliable views. A smooth centerline and circular section may explain noise on a rope if supported by the imagery. A sewn T-shirt needs front and back panels, sleeves, seams and the actual neck, cuff and hem openings. Treat these priors as testable assumptions. Preserve contrary observations and report uncertainty in inferred parameters and hidden details. This stage excludes material identification, dynamics and collision response.

Inspect the actual exported 3D surface beside source images. Check critical openings, connections, local sections and layers. Silhouette error, component counts and opening counts alone cannot establish structural fidelity. Height fields and offset duplicate surfaces can initialize a model. Review their structure and visible shape before adoption. Small folds may be simplified where the use permits. Repair missing key structures and large shape errors. Preserve real garment openings even when that leaves an open mesh.

Point clouds constrain geometric estimation. They do not attach the object to observations inside the simulator. A stationary object on a table can be stressed. Declare the assumed reference state later in the physical model.

Reference geometry and dynamic tracks can be refined together. Follow [quality targets](QUALITY_TARGETS.md) before formal delivery or fitting. State which views contribute only silhouettes and which depth was excluded, with reasons. On the actual exported or compiled surface, report per-view silhouette coverage, boundary deviations, visible depth or surface distances, key dimensions and local sections. A one-way point-in-silhouette check can miss thin, missing or extra geometry. Use neighboring stationary frames to check stability where useful. Distinguish optimization residuals from independent validation. Support simplifications such as constant thickness with current observations and error bounds. Mesh refinement checks discretization separately from shape.

## Joint 4D and geometric replay

Fit the object's world motion, surface deformation and required MANO hands at each instant. Keep one object identity and traceable connectivity or mapping. Version reference changes and recheck the affected observations.

**For geometric replay, set the MANO and object mesh state directly at each frame with dynamics stepping, collision detection and contact response disabled.** Leave stiffness, friction, damping and applied forces out of trajectory generation and correction. Resolve geometric errors in the observation fit.

Cover the complete target action by default. Deliver three-view 3D replay with projections and depth comparisons against the source film. Label the actual coverage of hand previews, centerlines, overlays and short windows. These are intermediate evidence. A later physical MANO reproduction requires a separate run.

Register these files and hashes as `target_4d` evidence.

- Reference frame and cloud provenance, calibration, frame definitions, reference surface, measurements and observation errors.
- Dynamic geometry, MANO, time mapping and coverage for the same object.
- Replay script and settings, full movie and execution record showing that dynamics stepping and collision response stayed disabled.
- Geometry inventory containing the reference mesh, asset identities and surface-to-solver mapping when available. `object_geometry.json` is a suggested name. Review the content.

## Fit the same object

Start the formal fit with the reviewed geometry. For a rod, shell or volume discretization, bind its mapping to the reference surface. Check shape, dimensions and topology before and after compilation. Freeze discretization for the search. Reference both surface and solver mesh hashes in the candidate and fitting evidence.

See the [fit gate](FIT_GATE.md) for boundaries, parameter search and freezing a unique model. Follow the [model and search limits](PHYSICAL_IDENTIFICATION.md#model-boundaries-and-search) for claims across events and meshes. Account for geometry changes separately from material improvement.

## Continue an existing task

If the user requests preserving the fit while completing reconstruction, retain the model and its validation scope. Fill gaps in reconstruction, replay and asset binding. Recheck only dependencies affected by geometry, calibration or boundary changes. Refit when evidence invalidates the old parameters. Leave unperformed historical checks open.
