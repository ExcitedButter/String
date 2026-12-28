"""Offline ChArUco measurements. Also usable in a separate OpenCV interpreter."""
import hashlib
import json
from pathlib import Path
import sys

import cv2 as cv
import numpy as np

SPEC = dict(columns=9, rows=6, square_mm=28.0, marker_mm=20.0,
            dictionary="DICT_4X4_50", legacy_pattern=False)
BOARD = cv.aruco.CharucoBoard((9, 6), 28., 20., cv.aruco.getPredefinedDictionary(cv.aruco.DICT_4X4_50))
POINTS = BOARD.getChessboardCorners()


def detect(path):
    data = path.read_bytes()
    gray = cv.imdecode(np.frombuffer(data, np.uint8), cv.IMREAD_GRAYSCALE | cv.IMREAD_IGNORE_ORIENTATION)
    if gray is None:
        raise ValueError("Unreadable camera frame: " + path.name)
    c, ids, _, marks = cv.aruco.CharucoDetector(BOARD).detectBoard(gray)
    info = dict(name=path.name, sha256=hashlib.sha256(data).hexdigest(),
                width=gray.shape[1], height=gray.shape[0],
                markers=0 if marks is None else len(marks), corners=0 if ids is None else len(ids))
    if ids is None or len(ids) < 8 or len(set(ids.ravel())) != len(ids):
        return info, None
    obj = POINTS[ids.ravel()].copy()
    if np.linalg.matrix_rank(obj[:, :2]-obj[0, :2]) < 2:
        return info, None
    return info, (obj, c.reshape(-1, 2))


def estimate(views, checks, size):
    """Fit OpenCV's standard five-term distortion model using only the fit set."""
    if len(views) < 10 or len(checks) < 3:
        return dict(status="incomplete", reason="need 10 fit views and 3 separate checks")
    # A repeated or fronto-parallel view does not constrain intrinsics adequately.
    patterns = []
    for xyz, xy in views:
        h = cv.findHomography(xyz[:, :2], xy)[0]
        if h is None:
            return dict(status="incomplete", reason="degenerate plane")
        probes = cv.perspectiveTransform(POINTS[:, :2].reshape(-1, 1, 2), h)
        patterns.append(probes.reshape(-1))
    basis = np.stack(patterns)
    if np.linalg.matrix_rank(basis - basis.mean(axis=0), tol=1.0) < 4:
        return dict(status="incomplete", reason="insufficient viewpoint diversity")
    rms, K, dist, rotations, _, std, _, per_view = cv.calibrateCameraExtended(
        [p for p, _ in views], [x for _, x in views], size, None, None)
    normals = np.array([cv.Rodrigues(rv)[0][:, 2] for rv in rotations])
    if (not np.isfinite(K).all() or not np.isfinite(dist).all() or not np.isfinite(rms)
            or min(K[0, 0], K[1, 1]) <= 0 or not 0 < K[0, 2] < size[0]
            or not 0 < K[1, 2] < size[1] or np.linalg.norm(np.ptp(normals, axis=0)) < .15):
        return dict(status="incomplete", reason="check model, image geometry and tilt variation")
    residuals = []
    for obj, pix in checks:
        ok, r, t = cv.solvePnP(obj, pix, K, dist)
        if not ok or ((obj @ cv.Rodrigues(r)[0].T + t.ravel())[:, 2] <= 0).any():
            return dict(status="incomplete", reason="invalid check pose")
        pred = cv.projectPoints(obj, r, t, K, dist)[0].reshape(-1, 2)
        residuals.append(float(np.sqrt(np.mean(np.sum((pred - pix) ** 2, axis=1)))))
    return dict(status="needs_review", model="opencv_radtan5", size=list(size), K=K.tolist(),
                distortion=dist.ravel().tolist(), fit_rms_px=rms, per_view_rms_px=per_view.ravel().tolist(),
                check_rms_px=residuals, sigma_fx_fy_cx_cy_px=std.ravel()[:4].tolist(),
                check_scope="Held-out views fitted for board pose only. Pixel residuals are not physical accuracy.")


def reference_candidates(view, solution):
    """Return alternate camera-from-board hypotheses, never select an arm pose."""
    obj, pix = view
    K, dist = np.array(solution["K"]), np.array(solution["distortion"])
    n, rotations, translations, _ = cv.solvePnPGeneric(obj, pix, K, dist, flags=cv.SOLVEPNP_IPPE)
    candidates = []
    for i in range(n):
        r, t = rotations[i], translations[i]
        rot = cv.Rodrigues(r)[0]
        if np.min((obj @ rot.T + t.ravel())[:, 2]) <= 0:
            continue
        pred = cv.projectPoints(obj, r, t, K, dist)[0].reshape(-1, 2)
        mat = np.eye(4)
        mat[:3, :3], mat[:3, 3] = rot, t.ravel()
        candidates.append(dict(optical_from_board_mm=mat.tolist(),
                               rms_px=float(np.sqrt(np.mean(np.sum((pred-pix)**2, axis=1))))))
    return candidates


def survey_check(record, hypotheses):
    """Compare a surveyed planar board with held-out base observations, without motion."""
    if not isinstance(record, dict) or set(record) != {"fit", "check", "reference_sha256"}:
        raise ValueError("Survey requires fit and check corners for the actual reference image")
    used = set()

    def pairs(rows, minimum):
        if not isinstance(rows, list) or len(rows) < minimum:
            raise ValueError("Insufficient survey corners")
        source, target = [], []
        for row in rows:
            idx, xyz = row["corner_id"], row["base_xyz_mm"]
            if type(idx) is not int or not 0 <= idx < len(POINTS) or idx in used:
                raise ValueError("Duplicate or invalid ChArUco corner")
            if not isinstance(xyz, list) or len(xyz) != 3 or any(type(v) not in (int,float) for v in xyz):
                raise ValueError("Expected surveyed XYZ in mm")
            used.add(idx)
            source.append(POINTS[idx])
            target.append(xyz)
        a, b = np.asarray(source, dtype=float), np.asarray(target, dtype=float)
        if (not np.isfinite(b).all() or np.linalg.matrix_rank(a-a.mean(axis=0)) < 2
                or np.linalg.matrix_rank(b-b.mean(axis=0)) < 2):
            raise ValueError("Invalid or collinear survey points")
        return a, b

    a, b = pairs(record["fit"], 4)
    c, d = pairs(record["check"], 3)
    u, _, vt = np.linalg.svd((a-a.mean(axis=0)).T @ (b-b.mean(axis=0)))
    r = vt.T @ np.diag([1.0, 1.0, np.sign(np.linalg.det(vt.T @ u.T))]) @ u.T
    t = b.mean(axis=0) - r @ a.mean(axis=0)
    base_from_board = np.eye(4)
    base_from_board[:3, :3], base_from_board[:3, 3] = r, t
    return dict(status="needs_review", fit_errors_mm=np.linalg.norm(a @ r.T+t-b, axis=1).tolist(),
                check_errors_mm=np.linalg.norm(c @ r.T+t-d, axis=1).tolist(),
                base_from_board_mm=base_from_board.tolist(),
                base_from_optical_hypotheses_mm=[
                    (base_from_board @ np.linalg.inv(item["optical_from_board_mm"])).tolist()
                    for item in hypotheses], selected=None)


def _radial(theta, name, model):
    if name == "ds":
        s, z = np.sin(theta), np.cos(theta) + model["xi"]
        alpha = model["alpha"]
        return s / (alpha * np.hypot(s, z) + (1. - alpha) * z)
    if name == "kb4":
        return theta * (1. + sum(model["k%d" % i] * theta**(2*i) for i in range(1,5)))
    raise ValueError("Unknown fisheye model")


def board_residuals(view, name, model):
    """Evaluate supplied optics on a forward-facing board. Never export a pose."""
    obj, pix = [np.ascontiguousarray(v, dtype=np.float64) for v in view]
    pin = model["pinhole"]
    center = np.array([pin["cx"], pin["cy"]])
    focal = np.array([pin["fx"], pin["fy"]])
    vector = (pix - center) / focal
    radius = np.linalg.norm(vector, axis=1)
    limit = np.radians(80.)
    grid = _radial(np.linspace(0., limit, 321), name, model)
    if (not np.isfinite(grid).all() or not (np.diff(grid) > 0).all() or
            not np.isfinite(radius).all() or np.max(radius) > grid[-1]):
        return dict(status="outside_forward_domain", rms_px=[])
    lo, hi = np.zeros_like(radius), np.full_like(radius, limit)
    for _ in range(48):
        mid = (lo + hi) / 2.
        small = _radial(mid, name, model) < radius
        lo, hi = np.where(small, mid, lo), np.where(small, hi, mid)
    rays = vector * (np.tan((lo+hi)/2.) / np.maximum(radius, 1e-14))[:, None]
    count, rotations, translations, _ = cv.solvePnPGeneric(
        obj, rays, np.eye(3), None, flags=cv.SOLVEPNP_IPPE)
    rms = []
    for i in range(count):
        xyz = obj @ cv.Rodrigues(rotations[i])[0].T + translations[i].ravel()
        r = np.linalg.norm(xyz[:, :2], axis=1)
        theta = np.arctan2(r, xyz[:, 2])
        if not np.isfinite(xyz).all() or np.max(theta) > limit:
            continue
        scale = _radial(theta, name, model) / np.maximum(r, 1e-14)
        pred = center + focal * xyz[:, :2] * scale[:, None]
        rms.append(float(np.sqrt(np.mean(np.sum((pred-pix)**2, axis=1)))))
    return dict(status="comparison_only" if rms else "unresolved", rms_px=rms)


def check_vkl(report, config, samples, size, vkl):
    """Review pre-existing KB4/DS optics separately from the radtan fitting path."""
    if (config.get("native_size") != vkl["size"] or config.get("stream") != vkl["topic"]
            or size and list(size) != vkl["size"] or config.get("model") == "opencv_radtan5"):
        raise ValueError("Check the original VKL image size, model and stream")
    report["native_size"] = vkl["size"]
    report["sensor_idx"] = vkl["sensor_idx"]
    report["board_model_checks"] = [
        {name: board_residuals(view, name, model) for name,model in vkl["models"].items()}
        for view in samples["check"]]
    report["scope"] = ("Native fisheye lens candidates only. Each check fits the board pose "
                       "and measures the same corners. No lens or pose is selected.")
    missing = report["missing"]
    if not isinstance(config.get("camera_id"), str) or not config["camera_id"].strip():
        missing.append("camera_id")
    if config.get("scale_verified") is not True:
        missing.append("verify_physical_board_scale_in_both_axes")
    if len(samples["check"]) < 3:
        missing.append("check_views")
    if config.get("mount") != "fixed":
        missing.append("fixed_mount_or_separate_moving_camera_model")
    if len(samples["reference"]) != 1:
        missing.append("one_stationary_reference_view")
    missing.extend(["validate_vkl_lens_model", "left_base_registration", "right_base_registration"])
    report["survey"] = {}
    return report


def run(config, groups, vkl=None):
    report = dict(board=SPEC, camera_id=config.get("camera_id"), stream=config.get("stream"),
                  opencv=cv.__version__, images=[], status="incomplete", missing=[],
                  intrinsic=None, reference_hypotheses=[], base_from_optical=None,
                  deployment_approved=False, hardware_commands=False)
    seen = set()
    samples = {k: [] for k in groups}
    size = None
    for key in groups:
        for p in groups[key]:
            info, pair = detect(Path(p))
            report["images"].append(dict(group=key, **info))
            if info["sha256"] in seen:
                raise ValueError("Repeated frame in calibration data")
            seen.add(info["sha256"])
            wh = info["width"], info["height"]
            if size and size != wh:
                raise ValueError("Mixed image sizes")
            size = wh
            if pair is not None:
                samples[key].append(pair)
    if vkl is not None:
        return check_vkl(report, config, samples, size, vkl)
    missing = report["missing"]
    for field in ("camera_id", "stream"):
        if not isinstance(config.get(field), str) or not config[field].strip():
            missing.append(field)
    if config.get("model") != "opencv_radtan5":
        missing.append("confirm_lens_model_for_this_stream")
    if not size or list(size) != config.get("native_size"):
        missing.append("verified_native_image_size")
    if config.get("scale_verified") is not True:
        missing.append("verify_physical_board_scale_in_both_axes")
    if len(samples["fit"]) < 10:
        missing.append("fit_views")
    if len(samples["check"]) < 3:
        missing.append("check_views")
    if not missing:
        solution = estimate(samples["fit"], samples["check"], size)
        report["intrinsic"] = solution
        if solution["status"] == "needs_review":
            report["status"] = "needs_review"
            if config.get("mount") == "fixed" and len(samples["reference"]) == 1:
                report["reference_hypotheses"] = reference_candidates(samples["reference"][0], solution)
        else:
            missing.append(solution["reason"])
    if config.get("mount") != "fixed":
        missing.append("fixed_mount_or_separate_moving_camera_model")
    if len(samples["reference"]) != 1:
        missing.append("one_stationary_reference_view")
    survey = config.get("survey_mm") or {}
    report["survey"] = {}
    if samples["reference"] and not report["reference_hypotheses"]:
        missing.append("unresolved_board_pose")
    for side in ("left", "right"):
        if not survey.get(side) or not report["reference_hypotheses"]:
            missing.append(side+"_base_registration")
            continue
        reference = [row["sha256"] for row in report["images"] if row["group"] == "reference"]
        if len(reference) != 1 or survey[side]["reference_sha256"] != reference[0]:
            raise ValueError("Survey and reference do not match")
        report["survey"][side] = survey_check(survey[side], report["reference_hypotheses"])
    if missing:
        report["status"] = "incomplete"
    return report


if __name__ == "__main__":
    cv.setNumThreads(1)
    request = json.load(sys.stdin)
    print(json.dumps(run(**request), allow_nan=False))
