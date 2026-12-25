"""Material-coordinate kinematics and a named reference constitutive evaluator.

The reference law is optional and explicit. It is never silently substituted for
the backend's actual law, nor used to claim identification of a real object's E.
"""
import numpy as np
from .common import array
from harness.io import unavailable


def deformation_state(F, first_piola_Pa=None):
    F = array(F, (3, 3), "deformation gradient")
    J = float(np.linalg.det(F))
    if J <= 0:
        raise ValueError("Inverted or singular material element")
    values, vectors = np.linalg.eigh(F.T @ F)
    result = {"status": "computed", "nature": "material_kinematics", "F": F.tolist(),
              "volume_ratio_J": J, "green_lagrange_strain": (0.5 * (F.T @ F - np.eye(3))).tolist(),
              "principal_stretches": np.sqrt(np.maximum(values, 0)).tolist(),
              "principal_material_directions_columns": vectors.tolist(),
              "stress": unavailable("stress", "Geometry alone does not specify constitutive stress")}
    if first_piola_Pa is not None:
        P = array(first_piola_Pa, (3, 3), "first Piola stress")
        stress = P @ F.T / J
        # Do not silently symmetrize physically inconsistent supplied stress.
        symmetric = np.allclose(stress, stress.T, rtol=1e-8, atol=1e-10)
        result["stress"] = {"status": "computed", "measure": "Cauchy", "unit": "Pa",
                            "configuration": "current", "tensor": stress.tolist(),
                            "symmetric": bool(symmetric),
                            "principal_values_Pa": np.linalg.eigvalsh(stress).tolist() if symmetric else None}
    return result


def tetrahedron_states(reference_vertices_m, current_vertices_m, tetrahedra, material_ids):
    X, x = array(reference_vertices_m), array(current_vertices_m)
    raw = np.asarray(tetrahedra)
    if X.ndim != 2 or X.shape[1] != 3 or x.shape != X.shape or raw.ndim != 2 or raw.shape[1] != 4:
        raise ValueError("Matched vertices Nx3 and material tetrahedra Mx4 required")
    if not np.issubdtype(raw.dtype, np.integer) or np.any(raw < 0) or np.any(raw >= len(X)):
        raise ValueError("Invalid topology indices")
    if len(material_ids) != len(raw) or len(set(material_ids)) != len(material_ids):
        raise ValueError("Unique stable material element IDs required")
    records = []
    for mid, tet in zip(material_ids, raw):
        rest = (X[tet[1:]] - X[tet[0]]).T
        current = (x[tet[1:]] - x[tet[0]]).T
        scale = np.linalg.norm(rest)
        if scale == 0 or abs(np.linalg.det(rest)) <= 1e-12 * scale**3:
            raise ValueError("Degenerate reference tetrahedron " + str(mid))
        state = deformation_state(np.linalg.solve(rest.T, current.T).T)
        state.update(material_id=mid, reference_volume_m3=abs(float(np.linalg.det(rest))) / 6)
        records.append(state)
    return {"status": "computed", "query": "tetrahedron_states", "elements": records,
            "assumption": "Identical material connectivity; reference geometry need not be stress-free"}


def neo_hookean(F, young_modulus_Pa, poisson_ratio):
    """Compressible isotropic log-J law, energy per reference volume.

Psi = mu/2 (tr(F^T F)-3) - mu log J + lambda/2 (log J)^2.
Tangent indices A[i,J,k,L] = dP[i,J]/dF[k,L].
"""
    F = array(F, (3, 3))
    E, nu = float(young_modulus_Pa), float(poisson_ratio)
    if not np.isfinite([E, nu]).all() or E <= 0 or not -1 < nu < 0.5:
        raise ValueError("Require E > 0 and -1 < nu < 0.5")
    state = deformation_state(F)
    J = state["volume_ratio_J"]
    mu = E / (2 * (1 + nu))
    lam = E * nu / ((1 + nu) * (1 - 2 * nu))
    inverse_transpose = np.linalg.inv(F).T
    logJ = np.log(J)
    alpha = lam * logJ - mu
    P = mu * F + alpha * inverse_transpose
    tangent = (mu * np.einsum("ik,JL->iJkL", np.eye(3), np.eye(3)) +
               lam * np.einsum("iJ,kL->iJkL", inverse_transpose, inverse_transpose) -
               alpha * np.einsum("iL,kJ->iJkL", inverse_transpose, inverse_transpose))
    psi = mu / 2 * (np.sum(F * F) - 3) - mu * logJ + lam / 2 * logJ**2
    state = deformation_state(F, P)
    state.update(query="neo_hookean", nature="explicit_reference_constitutive_evaluation",
                 law="compressible_isotropic_logJ_neo_hookean",
                 parameters={"E_Pa": E, "nu": nu, "mu_Pa": mu, "lambda_Pa": lam,
                             "provenance": "caller_supplied_model_parameters"},
                 first_piola_Pa=P.tolist(), tangent_dP_dF_Pa=tangent.tolist(),
                 energy_density_reference_J_per_m3=float(psi),
                 limitation="Not a hook into the existing rope/cloth constitutive solver")
    return state


def thickness_compression(reference_thickness_m=None, current_thickness_m=None,
                          representation=None, material_region=None):
    if representation not in {"material_face_separation", "explicit_thickness_dof"}:
        return unavailable("thickness_compression", "This representation does not track material thickness",
                           ["Explicit thickness DOF or matched material faces"])
    if reference_thickness_m is None or current_thickness_m is None or not material_region:
        return unavailable("thickness_compression", "Reference/current thickness or material identity absent")
    h0, h = float(reference_thickness_m), float(current_thickness_m)
    if not np.isfinite([h0, h]).all() or h0 <= 0 or h <= 0:
        raise ValueError("Thickness must be finite and positive")
    return {"status": "computed", "query": "thickness_compression", "nature": "represented_material_geometry",
            "material_region": material_region, "representation": representation,
            "reference_thickness_m": h0, "current_thickness_m": h,
            "engineering_compression": 1 - h / h0,
            "sign_convention": "positive in compression; negative in thickness expansion"}


def rod_geometry(points_m, reference_edge_lengths_m, material_ids):
    points = array(points_m)
    if points.ndim != 2 or points.shape[1] != 3 or len(points) < 2:
        raise ValueError("Ordered material centerline Nx3 required")
    edges = np.diff(points, axis=0)
    lengths = np.linalg.norm(edges, axis=1)
    rest = array(reference_edge_lengths_m, lengths.shape)
    if np.any(rest <= 0) or np.any(lengths <= 0) or len(material_ids) != len(lengths):
        raise ValueError("Nondegenerate edges with reference lengths and material IDs required")
    tangent = edges / lengths[:, None]
    dot = np.einsum("ni,ni->n", tangent[:-1], tangent[1:])
    if np.any(1 + dot < 1e-10):
        raise ValueError("180-degree turn makes discrete curvature binormal singular")
    kb = 2 * np.cross(tangent[:-1], tangent[1:]) / (1 + dot)[:, None]
    dual_length = (rest[:-1] + rest[1:]) / 2
    return {"status": "computed", "query": "rod_geometry", "nature": "material_centerline_kinematics",
            "material_edge_ids": material_ids, "arc_length_m": float(lengths.sum()),
            "edge_stretch": (lengths / rest).tolist(), "engineering_axial_strain": (lengths/rest - 1).tolist(),
            "curvature_binormal_world_per_reference_m": (kb / dual_length[:, None]).tolist(),
            "tension": unavailable("rod_section_force", "Centerline shape/end distance does not determine tension"),
            "twist": unavailable("material_twist", "Requires transported material directors and reference twist")}
