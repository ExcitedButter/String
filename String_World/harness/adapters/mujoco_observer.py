"""MuJoCo 3.3.7 native single-stage observer and isolated response adapter.

Capture timing follows the earlier agentic4D_shoes/introspection.py observer,
with additional force directions, couples, material/flex metadata and native
passive-force components. Capture timing follows engine_forward.c at tag 3.3.7.
"""
import copy
import numpy as np
from harness.io import digest, finite, unavailable
from String_World.harness.measurements.common import array
from String_World.harness.measurements.response import directional_response


def integration_state(model, data):
    import mujoco
    spec = mujoco.mjtState.mjSTATE_INTEGRATION
    state = np.empty(mujoco.mj_stateSize(model, spec))
    mujoco.mj_getState(model, data, state, spec)
    return state


def _contact_side(model, contact, index, roles):
    import mujoco
    geom = int(contact.geom[index])
    flex = int(contact.flex[index])
    kind, native_id = ("geom", geom) if geom >= 0 else ("flex", flex)
    role = copy.deepcopy(roles.get(kind + ":" + str(native_id), {}))
    enum = mujoco.mjtObj.mjOBJ_GEOM if kind == "geom" else mujoco.mjtObj.mjOBJ_FLEX
    return {**role, "native_kind": kind, "native_id": native_id,
            "native_name": mujoco.mj_id2name(model, enum, native_id) if native_id >= 0 else None,
            "element_id": int(contact.elem[index]), "vertex_id": int(contact.vert[index])}


def capture_after_step(model, data, *, step_started_at_s, model_identity, roles,
                       velocity_before_step=None):
    """Copy cache immediately after Euler/implicit/implicitfast native mj_step.

No integration or forward calls. Caller attests to timing; a mjData object cannot
prove there was no intervening forward() or parameter mutation. roles maps
geom:<id>/flex:<id> to entity and, when defensible, stable material_region.
"""
    import mujoco
    integrators = {mujoco.mjtIntegrator.mjINT_EULER: "euler",
                   mujoco.mjtIntegrator.mjINT_IMPLICIT: "implicit",
                   mujoco.mjtIntegrator.mjINT_IMPLICITFAST: "implicitfast"}
    if model.opt.integrator not in integrators:
        raise ValueError("Only Euler/implicit/implicitfast cache timing is supported; do not change physics for this observer")
    integrator = integrators[model.opt.integrator]
    start, end, dt = float(step_started_at_s), float(data.time), float(model.opt.timestep)
    if not np.isfinite([start, end]).all() or abs(end-start-dt) > 1e-9 or not model_identity:
        raise ValueError("Capture must follow exactly one native step with a model identity")
    before = integration_state(model, data)
    contacts = []
    for i in range(data.ncon):
        contact = data.contact[i]
        force = np.zeros(6)
        mujoco.mj_contactForce(model, data, i, force)
        frame = contact.frame.reshape(3, 3)
        contacts.append({"contact_index": i, "side_a": _contact_side(model, contact, 0, roles),
                         "side_b": _contact_side(model, contact, 1, roles),
                         "position_world_m": contact.pos.copy().tolist(),
                         "force_on_b_world_N": (frame.T @ force[:3]).tolist(),
                         "couple_on_b_world_Nm": (frame.T @ force[3:]).tolist(),
                         "normal_a_to_b_world": frame[0].copy().tolist(),
                         "normal_load_N": float(force[0]), "signed_gap_m": float(contact.dist),
                         "contact_dimension": int(contact.dim), "constraint_address": int(contact.efc_address),
                         "friction": contact.friction.copy().tolist()})
    force_names = ("qfrc_actuator", "qfrc_passive", "qfrc_spring", "qfrc_damper", "qfrc_gravcomp",
                   "qfrc_fluid", "qfrc_constraint", "qfrc_applied")
    components = {name: getattr(data, name).copy().tolist() for name in force_names if hasattr(data, name)}
    powers = unavailable("generalized_power", "Pre-step velocity not supplied")
    if velocity_before_step is not None:
        velocity = array(velocity_before_step, (model.nv,))
        powers = {"status": "computed", "time_s": start,
                  "power_W": {name: float(np.dot(value, velocity)) for name, value in components.items()},
                  "accounting_note": "qfrc_passive includes passive subcomponents; do not sum it again. Constraint power includes multiple constraint types. Applied Cartesian body forces are separate."}
    flexes = []
    for f in range(model.nflex):
        first, count = int(model.flex_edgeadr[f]), int(model.flex_edgenum[f])
        rest = model.flexedge_length0[first:first+count].copy()
        length = data.flexedge_length[first:first+count].copy()
        speed = data.flexedge_velocity[first:first+count].copy()
        strain = [float(a/b - 1) if b > 0 else None for a, b in zip(length, rest)]
        flexes.append({"flex_id": f, "name": mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_FLEX, f),
                       "edge_native_ids": list(range(first, first+count)), "time_s": start,
                       "reference_length_m": rest.tolist(), "current_length_m": length.tolist(),
                       "length_rate_m_per_s": speed.tolist(), "engineering_edge_strain": strain,
                       "model_edge_stiffness_native": float(model.flex_edgestiffness[f]),
                       "model_edge_damping_native": float(model.flex_edgedamping[f]),
                       "stress": unavailable("flex_stress", "No validated native element-stress hook in this adapter"),
                       "young_modulus": unavailable("young_modulus", "Compiled edge/stiffness data is not a unique material Young's modulus")})
    enabled = bool(int(model.opt.enableflags) & int(mujoco.mjtEnableBit.mjENBL_ENERGY))
    energy = ({"status": "native_model_prediction", "potential_J": float(data.energy[0]),
               "kinetic_J": float(data.energy[1]), "time_s": start,
               "coverage": "Native MuJoCo energy terms; custom elastic plugin coverage must be verified"}
              if enabled else unavailable("native_energy", "Energy computation not enabled in original model"))
    snapshot = {"schema_version": 2, "backend": "mujoco", "backend_version": mujoco.__version__,
                "nature": "native_model_prediction", "identity": model_identity,
                "kind": "native_" + integrator + "_post_step", "integrator": integrator,
                "state_time_s": end, "force_time_s": start,
                "contact_geometry_time_s": start, "coverage": "all_contacts", "contacts": contacts,
                "contact_semantics": "Point contacts without area; caller maps geom/flex regions. Element indices alone do not prove material correspondence.",
                "generalized_forces": components,
                "generalized_force_units": "N for translational DOFs, N*m for rotational DOFs",
                "powers": powers, "energy": energy, "flex_edge_state": flexes,
                "native_integration_state_sha256": digest(before.tolist()),
                "observer_physics_steps": 0, "observer_forward_calls": 0}
    snapshot["entities"] = sorted({role["entity"] for role in roles.values() if role.get("entity")})
    snapshot["material_regions"] = {
        entity: sorted({role["material_region"] for role in roles.values()
                        if role.get("entity") == entity and role.get("material_region") is not None})
        for entity in snapshot["entities"]}
    if not np.array_equal(before, integration_state(model, data)):
        raise RuntimeError("Observer changed integration state")
    if not finite(snapshot):
        raise ValueError("Nonfinite native snapshot")
    return snapshot


def capture_after_euler_step(model, data, **arguments):
    """Keep the original Euler-only entry point and rejection behavior."""
    import mujoco
    if model.opt.integrator != mujoco.mjtIntegrator.mjINT_EULER:
        raise ValueError("Only Euler cache timing is supported; use capture_after_step for supported implicit integrators")
    return capture_after_step(model, data, **arguments)


def isolated_body_response(model, data, *, body_id, point_local_m, generalized_force_direction,
                           epsilon, steps, model_identity, control_sequence=None):
    """Measured displacement/N of a body point over a fixed rollout horizon.

The direction may only address translational slide or free-joint translation
DOFs, so epsilon has one unambiguous unit N. No custom callbacks/plugins or
closed-loop Python controllers are claimed to be captured by this adapter.
Pure native actuators, contacts, springs, damping and equality constraints remain.
"""
    import mujoco
    if model.nplugin:
        raise ValueError("Plugin replay requires an adapter that checkpoints all plugin state")
    for name in dir(mujoco):
        if name.startswith("get_mjcb_") and name != "get_mjcb_time" and getattr(mujoco, name)() is not None:
            raise ValueError("Custom callback must have an explicit isolated controller/RNG adapter: " + name)
    if not isinstance(steps, int) or steps <= 0 or not 0 < body_id < model.nbody:
        raise ValueError("Positive steps and a non-world body required")
    point = array(point_local_m, (3,))
    direction = array(generalized_force_direction, (model.nv,))
    if not np.isclose(np.linalg.norm(direction), 1, atol=1e-10, rtol=0):
        raise ValueError("Force direction must be normalized")
    translational = set()
    for j in range(model.njnt):
        address, kind = int(model.jnt_dofadr[j]), int(model.jnt_type[j])
        if kind == mujoco.mjtJoint.mjJNT_SLIDE:
            translational.add(address)
        elif kind == mujoco.mjtJoint.mjJNT_FREE:
            translational.update(range(address, address + 3))
    if any(i not in translational for i in np.flatnonzero(direction)):
        raise ValueError("Mixed torque/force units unsupported; choose translational generalized-force DOFs")
    controls = (np.tile(data.ctrl.copy(), (steps, 1)) if control_sequence is None else
                array(control_sequence, (steps, model.nu)))
    before = integration_state(model, data).copy()
    identity = {"model": model_identity, "integration_state": digest(before.tolist()),
                "controls": digest(controls.tolist()), "steps": steps, "dt_s": float(model.opt.timestep)}
    checkpoint_model, checkpoint_data = copy.copy(model), copy.copy(data)
    def replay(amount):
        # Copies include warm start, applied forces, mocap, actuator and integration
        # state. Each call gets a distinct model/data pair; no live forward writes.
        local_model, local_data = copy.copy(checkpoint_model), copy.copy(checkpoint_data)
        base_force = local_data.qfrc_applied.copy()
        signatures = []
        for step in range(steps):
            local_data.ctrl[:] = controls[step]
            local_data.qfrc_applied[:] = base_force + amount * direction
            mujoco.mj_step(local_model, local_data)
            signatures.append(sorted([[*map(int, c.geom), *map(int, c.flex), *map(int, c.elem), int(c.dim)]
                                      for c in local_data.contact]))
        # Forward only on this new replay to refresh end-state geometry.
        mujoco.mj_forward(local_model, local_data)
        output = local_data.xpos[body_id] + local_data.xmat[body_id].reshape(3, 3) @ point
        return {"output": output.tolist(), "contact_signature": signatures,
                "checkpoint_identity": identity,
                "provenance": {"state_time_s": float(local_data.time), "native_steps": steps,
                               "end_state_geometry_refresh": "scratch mj_forward"}}
    result = directional_response(replay, epsilon, "N", "m", identity)
    if not np.array_equal(before, integration_state(model, data)):
        raise RuntimeError("Response probe changed the live simulation state")
    result.update(backend="mujoco", backend_version=mujoco.__version__,
                  horizon_s=steps * float(model.opt.timestep), body_id=body_id,
                  point_local_m=point.tolist(), live_state_unchanged=True,
                  interpretation="Directional fixed-horizon dynamic displacement response; not equilibrium compliance")
    return result
