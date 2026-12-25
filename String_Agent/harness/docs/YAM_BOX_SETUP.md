# Two MANO hands and the YAM box with Sharpa hands

The [shared setup](../config/dual_hand_yam_box.json) describes hardware and workflow across objects. It contains no fitted object answers. The default route starts with joint geometry for both hands, then explores robot actions and physical candidates directly. Physical MANO validation is optional. Keep the two-arm setup when changing objects unless the task explicitly changes the configuration.

Follow the [I2RT station description](https://github.com/i2rt-robotics/i2rt/blob/120c3c81400171174604e503943f8d1ebc891058/i2rt/robot_models/station/yambox_linear_4310_d405_decxin/README.md) for the fixed kinematic tree and the relationship between the arms. Combine public hand assets with a documented Sharpa adapter. Obtain missing dependencies from their original sources. An object-specific generated scene is unsuitable as a shared asset.

This package records the setup and sources. It excludes robot meshes, weights, earlier scenes and world transforms. `compiled_assets: null` means the new environment still has to resolve the assets. Reuse robot-only dependencies by hash after checking they contain no previous objects, trajectories or tuning results.

For each task, check the actual joints, collisions, relative base poses, adapters and world registration. Consider operator side, object orientation and clearance throughout the action, including approach and exit paths. Check key poses before fixing the station. Apply one rigid registration to the whole assembly. Keep both bases fixed relative to one another and fixed over time. Document any approximated enclosure or adapter, and investigate contacts near omitted geometry.

## Motion and drive limits

The default YAM target is kinematic feasibility. Check reachability, joint ranges, path continuity, self-collision, arm–arm collision and environmental collision along the executed path. Endpoint IK alone covers only the endpoints. Apply measured hardware torque, power, continuous duty and payload requirements when the task explicitly calls for hardware feasibility. Preserve the workstation placement.

With native arm dynamics, a sufficiently strong and numerically stable engineering servo may track the IK path. Version gains and finite limits as simulation settings. Adjust them for tracking and stability while checking joint-level aggregate force limits, actuator input and output ranges and controller clipping together. Inspect the effective limits to catch stale settings. Hardware actuator identification is optional for the default task. Simulated success cannot establish real YAM load capacity.

This approximation concerns arm drives only. Grasp, slip, passage and release between the Sharpa hands and object still require actual collision geometry and native contact. Allow the frozen object to evolve freely. Attaching it or overwriting dynamic state invalidates that contact claim. Check numerical stability and the full task separately.

## Contact parts and surface materials

Identify the current Sharpa variant, assembly and potential contact parts. Inspect pads, finger sides, palm and joint housings. Document the material of each exposed contact layer using manufacturer information, asset notes and visible construction. For coated metal or a rubber-covered substrate, model the outer layer. Neither visual color nor structural material alone identifies a finger pad. Aluminum and rubber are examples to investigate.

Store a mapping from collision geometry or region to surface material. For each pair with the current object, include parameters, evidence and remaining assumptions in the robot or contact configuration. Share a profile across identical materials and settings. Mark supported engineering approximations where exact data are unavailable. Review pairs on entry to the robot stage. Avoid copying MANO skin or table parameters to the hand or assuming one material everywhere.

Include the actual contact configuration in model dependencies and the execution version. Read back effective parameters and check short windows covering grip, slip and release. Follow the [freeze contract](FIT_GATE.md#what-to-freeze) for object changes. The task adapter implements the model and contact checks. A matching setup receipt and hashes establish identity only.

Each new task needs a setup review bound to the actual assets and registration. Platform checks leave hand–object reconstruction, fitting, physical MANO optimization, full reproduction and robot control to their respective reviews.
