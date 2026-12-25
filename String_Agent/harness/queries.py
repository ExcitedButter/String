"""One JSON query envelope for backend-neutral mechanics and geometry tools."""
import inspect
from importlib.util import find_spec
from .resources import CONFIG
from harness.humanoid.contact_timing import contact_timing
from String_World.harness.measurements.loads import contact_distribution
from String_World.harness.measurements.material import (deformation_state, tetrahedron_states, neo_hookean,
                                thickness_compression, rod_geometry)
from String_World.harness.measurements.geometry import mesh_section, pad_coordinates
from String_World.harness.measurements.energy import energy_balance
from harness.manipulation.garment import relax_garment
from harness.manipulation.shoelace import lace_crossings, grasp_drift
from harness.manipulation.aperture import lace_threading
from harness.manipulation.tail_length import lace_tail_lengths
from harness.manipulation.release import lace_release
from .compare import compare_prefix
from .robot_arm.utra550 import utra550_motion
from .robot_arm.utra550_reach import utra550_reach
from .reference_alignment import reference_alignment
from .camera import project_landmarks
from .io import digest, read_json

QUERIES = {f.__name__: f for f in (contact_distribution, deformation_state, tetrahedron_states,
           neo_hookean, thickness_compression, rod_geometry, mesh_section,
           pad_coordinates, energy_balance, compare_prefix, relax_garment,
           lace_crossings, grasp_drift, lace_threading, lace_tail_lengths, lace_release, contact_timing,
           utra550_motion, utra550_reach, reference_alignment, project_landmarks)}


def resolve_query(name, backend=None, capabilities=None):
    """Describe an existing interface, never certify a model or execute a query.

    Callers resolving several case hints may supply the already-read capability
    list. There is no cross-request cache, new registry, or guessed adapter for
    unmet diagnostics. Required Python arguments are not proof of valid data.
    """
    if capabilities is None:
        path = CONFIG / "capabilities.json"
        capabilities = read_json(path)["capabilities"]
    by_id = {item["id"]: item for item in capabilities}
    result = {"name": name, "status": "unavailable", "interface": None,
              "target": None, "required_arguments": [], "optional_arguments": [],
              "input_status": "unknown", "executable": False, "limits": []}
    if name == "capabilities":
        result.update(status="interface_available", interface="cli_registry",
                      target="bash harness.sh capabilities",
                      limits=["Lists implementations and limits; does not certify model or data availability."])
        return result
    capability = by_id.get(name)
    if capability:
        result["limits"].append(capability["limits"])
        result["registry_implementation"] = capability.get("implementation")
        if not capability.get("implementation"):
            result["reason"] = "Capability has no implemented runtime interface."
            return result
    native_targets = {
        "native_mujoco_observer": "String_World.harness.adapters.mujoco_observer.capture_after_step",
        "capture_after_step": "String_World.harness.adapters.mujoco_observer.capture_after_step",
        "native_dynamic_response": "String_World.harness.adapters.mujoco_observer.isolated_body_response",
        "isolated_body_response": "String_World.harness.adapters.mujoco_observer.isolated_body_response",
    }
    aliases = {"represented_thickness": "thickness_compression"}
    target = aliases.get(name, name)
    implementation = capability.get("implementation") if capability else None
    functions = {function.__module__ + "." + function.__name__: function
                 for function in QUERIES.values()}
    function = QUERIES.get(target) or functions.get(implementation)
    if capability and implementation == "contact_distribution.pressure":
        function = QUERIES["contact_distribution"]
        result["result_field"] = "pressure"
    native_target = native_targets.get(name)
    if native_target:
        if implementation and implementation != native_target:
            result["reason"] = "Registry implementation does not match the existing native interface."
            return result
        if backend is not None and backend != "mujoco":
            result["reason"] = "This native interface requires the MuJoCo backend."
            return result
        if find_spec("mujoco") is None:
            result["reason"] = "MuJoCo dependency is unavailable in this Python environment."
            return result
        from String_World.harness.adapters import mujoco_observer as native
        function = getattr(native, native_target.rsplit(".", 1)[1], None)
        if not callable(function):
            result["reason"] = "Native Python function is unavailable."
            return result
        result.update(status="unverified" if backend is None else "interface_available",
                      interface="python_api", target=native_target)
        if not result["limits"]:
            cap_id = "native_mujoco_observer" if native_target.endswith(".capture_after_step") else "native_dynamic_response"
            if cap_id in by_id:
                result["limits"].append(by_id[cap_id]["limits"])
        result["limits"].append("Actual model, integrator, callback/plugin state and input availability have not been checked.")
    elif function is not None:
        if (capability and implementation != function.__module__ + "." + function.__name__
                and implementation != "contact_distribution.pressure"):
            result["reason"] = "Registry implementation does not match the existing query function."
            return result
        result.update(status="interface_available", interface="cli_query", target=function.__name__)
        result["limits"].append("Requires a nonempty provenance and arguments JSON envelope; data validity is checked by the actual query.")
    else:
        result["reason"] = ("Registry entry does not name a callable query; select an actual supported function."
                            if capability else "No existing CLI query or supported Python API resolves this diagnostic hint.")
        return result
    for argument in inspect.signature(function).parameters.values():
        key = "required_arguments" if argument.default is inspect.Parameter.empty else "optional_arguments"
        result[key].append(argument.name)
    return result


def query(name, request):
    if name not in QUERIES:
        raise ValueError("Unknown query: " + name)
    if not request.get("provenance") or not isinstance(request.get("arguments"), dict):
        raise ValueError("Query envelope needs provenance and arguments")
    result = QUERIES[name](**request["arguments"])
    return {"schema_version": 1, "query": name, "request_sha256": digest(request),
            "provenance": request["provenance"], **result}
