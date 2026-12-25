"""Spatial moments of discrete force vectors, independent couples, area traction.

Spatial second moments do not uniquely identify a contact/pressure distribution.
No area is inferred from collision radius, penetration, or contact-point counts.
"""
import numpy as np
from .common import array, rotation
from harness.io import digest, unavailable


def contact_distribution(packet, entity, material_regions=None, origin_world_m=None,
                         world_from_query=None):
    if not entity:
        raise ValueError("Specify the entity receiving the force")
    if packet.get("coverage") != "all_contacts" or not isinstance(packet.get("contacts"), list):
        return unavailable("contact_distribution", "Complete contact coverage is absent")
    if not packet.get("identity") or packet.get("force_time_s") is None:
        return unavailable("contact_distribution", "Force time or model/input identity is absent")
    if packet.get("force_time_s") != packet.get("contact_geometry_time_s"):
        return unavailable("contact_distribution", "Force and contact geometry are not time-aligned")
    known_entities = packet.get("entities")
    if known_entities is None:
        # Nonempty contact rows can prove presence, never absence. For a valid
        # zero-load answer an explicit model entity catalog is necessary.
        known_entities = {row.get(side, {}).get("entity") for row in packet["contacts"]
                          for side in ("side_a", "side_b") if row.get(side)}
    if entity not in known_entities:
        return unavailable("contact_distribution", "Queried entity is absent from the recorded entity catalog; cannot assert zero load")
    origin = array([0, 0, 0] if origin_world_m is None else origin_world_m, (3,))
    frame = rotation(np.eye(3) if world_from_query is None else world_from_query)
    region_set = None if material_regions is None else set(material_regions)
    if region_set is not None and not region_set:
        raise ValueError("Empty material-region selection")
    if region_set is not None:
        known_regions = packet.get("material_regions", {}).get(entity)
        if known_regions is None or not region_set <= set(known_regions):
            return unavailable("contact_distribution", "Unknown or unrecorded material-region selection; cannot assert zero load")
    positions, forces, couples, normals, selected = [], [], [], [], []
    excluded_internal = 0
    for row in packet["contacts"]:
        sides = [row.get("side_a"), row.get("side_b")]
        if any(not s or not s.get("entity") for s in sides):
            return unavailable("contact_distribution", "Contact entity mapping is incomplete")
        matches = []
        for side in sides:
            match = side["entity"] == entity
            if match and region_set is not None:
                if side.get("material_region") is None:
                    return unavailable("contact_distribution", "Stable material-region mapping is absent")
                match = side["material_region"] in region_set
            matches.append(match)
        if all(matches):
            excluded_internal += 1
            continue  # Both sides lie inside the queried system boundary.
        if not any(matches):
            continue
        sign = 1 if matches[1] else -1
        # Native distributed constraints may apply equal/opposite nodal loads at
        # distinct points. Preserve each side's spatial moments rather than
        # pretending finite-gap contact acts at a shared midpoint.
        positions.append(array(row.get("position_on_b_world_m" if matches[1] else "position_on_a_world_m",
                                       row["position_world_m"]), (3,)))
        forces.append(sign * array(row["force_on_b_world_N"], (3,)))
        if "couple_on_b_world_Nm" not in row:
            return unavailable("contact_distribution", "Independent contact couple not recorded; missing is not zero")
        couples.append(sign * array(row["couple_on_b_world_Nm"], (3,)))
        normal = float(row["normal_load_N"])
        if not np.isfinite(normal) or normal < 0:
            raise ValueError("Normal compressive load must be finite and nonnegative")
        normals.append(normal)
        selected.append(row)
    p = np.asarray(positions).reshape(-1, 3)
    f = np.asarray(forces).reshape(-1, 3) @ frame
    c = np.asarray(couples).reshape(-1, 3) @ frame
    r = (p - origin) @ frame
    weights = np.asarray(normals)
    total_weight = float(weights.sum())
    m1 = np.einsum("ni,nj->ij", r, f)
    m2 = np.einsum("ni,nj,nk->ijk", r, r, f)
    force_torque = np.cross(r, f).sum(axis=0)
    independent_couple = c.sum(axis=0)
    distribution = {"normal_load_N": total_weight, "center_world_m": None,
                    "center_query_m": None, "covariance_query_m2": None,
                    "principal_rms_width_m": None, "principal_axes_query_columns": None}
    if total_weight > 0:
        center = np.einsum("n,ni->i", weights, r) / total_weight
        covariance = np.einsum("n,ni,nj->ij", weights, r - center, r - center) / total_weight
        eig, axes = np.linalg.eigh(covariance)
        order = np.argsort(eig)[::-1]
        distribution.update(center_world_m=(origin + frame @ center).tolist(),
                            center_query_m=center.tolist(), covariance_query_m2=covariance.tolist(),
                            principal_rms_width_m=np.sqrt(np.maximum(eig[order], 0)).tolist(),
                            principal_axes_query_columns=axes[:, order].tolist())
    else:
        distribution["undefined_reason"] = "Zero scalar normal load; center and covariance are undefined"
    # Only declared quadrature areas enable pointwise traction/pressure averages.
    pressure = unavailable("pressure", "Model-supported contact areas are not recorded",
                           ["area_m2", "area_semantics=nonoverlapping_current_surface_quadrature"])
    if selected and all(row.get("area_semantics") == "nonoverlapping_current_surface_quadrature"
                        and row.get("area_source") and row.get("area_m2") is not None for row in selected):
        areas = array([row["area_m2"] for row in selected])
        if np.any(areas <= 0):
            raise ValueError("Contact quadrature areas must be positive")
        values = weights / areas
        ordered = np.argsort(values)
        cumulative = np.cumsum(areas[ordered]) / areas.sum()
        quantiles = {str(q): float(values[ordered[min(np.searchsorted(cumulative, q), len(values)-1)]])
                     for q in (0.5, 0.9, 0.99)}
        pressure = {"status": "computed", "nature": "model_area_quadrature", "area_m2": float(areas.sum()),
                    "cell_mean_pressure_Pa": values.tolist(),
                    "cell_mean_traction_query_Pa": (f / areas[:, None]).tolist(),
                    "area_weighted_pressure_quantiles_Pa": quantiles,
                    "max_cell_mean_pressure_Pa": float(values.max()),
                    "limitation": "Cell averages, not a resolved subcell peak or measured real pressure",
                    "area_sources": [row["area_source"] for row in selected]}
    return {"schema_version": 1, "query": "contact_distribution", "status": "computed",
            "nature": "discrete_load_summary", "source_sha256": digest(packet),
            "identity": packet["identity"], "force_time_s": packet["force_time_s"],
            "entity": entity, "material_regions": material_regions,
            "origin_world_m": origin.tolist(), "world_from_query": frame.tolist(),
            "contact_count": len(selected), "internal_pairs_excluded": excluded_internal,
            "resultant_force_query_N": f.sum(axis=0).tolist(),
            "first_spatial_force_moment_query_Nm": m1.tolist(),
            "second_spatial_force_moment_query_Nm2": m2.tolist(),
            "force_moment_torque_query_Nm": force_torque.tolist(),
            "independent_couple_query_Nm": independent_couple.tolist(),
            "total_torque_query_Nm": (force_torque + independent_couple).tolist(),
            "normal_load_distribution": distribution, "pressure": pressure,
            "scope": "External contact loads on this material system; not force closure or grasp success"}
