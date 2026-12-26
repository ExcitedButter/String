"""Fit a scene candidate to manual image landmarks and export its surfaces.

This is geometric fitting with nominal shape/scale priors. It is not a camera
calibration certificate, a dense reconstruction, or a physical simulation.
"""
import argparse
import copy
import json
import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import trimesh

from prepare import HERE, external_output, sha256, write_json
from scene import build_scene, landmarks
from hood_door import door_frames, door_points, set_door_pose


def look_at_cv(eye, target):
    eye, target = np.asarray(eye), np.asarray(target)
    forward = target - eye
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0., 0., 1.])
    right /= np.linalg.norm(right)
    down = np.cross(forward, right)
    r = np.stack([right, down, forward])
    return np.r_[Rotation.from_matrix(r).as_rotvec(), -r @ eye]


def project(points, camera, focal, width, height):
    k = np.array([[focal, 0, width / 2], [0, focal, height / 2], [0, 0, 1.]])
    return cv2.projectPoints(np.ascontiguousarray(points, dtype=np.float64), camera[:3], camera[3:], k, None)[0].reshape(-1, 2)


HOOD_KEYS = ("center_x", "half_width", "front_y", "back_y", "opening", "handle_x",
             "handle_height_above_edge", "handle_width")
HOOD_PRIOR = np.array([0., .36, .02, .58, .30, .03, .23, .19])


def hood_features(hood):
    if isinstance(hood,dict):
        features = hood_features([hood[k] for k in HOOD_KEYS])
        if "door" in hood:
            features["edge"],features["handle"] = door_points(hood)
            top,lower = door_frames(hood)
            for name,frame in (("top",top),("middle",lower)):
                for side,sign in (("left",-1),("right",1)):
                    half_span = hood["door"].get("hinge_span",2*hood["half_width"]-.036)/2
                    center = frame @ [sign*half_span,0,0,1.]
                    features[name+"_"+side+"_hinge"] = [center[:3]]
        return features
    cx, half, front, back, opening, hx, offset, width = hood
    left, right = cx - half, cx + half
    handle = [[hx + sign * width / 2, front - .008, opening + offset] for sign in [-1, 1]]
    return {"front": [[left, front, 0], [right, front, 0]],
            "edge": [[left, front, opening], [right, front, opening]],
            "rails_left": [[left, front, .008], [left, back, .008]],
            "rails_right": [[right, front, .008], [right, back, .008]], "handle": handle}


def hood_errors(hood, camera, focal, size, annotations):
    errors = {}
    features = hood_features(hood)
    for name, observations in annotations.items():
        predicted = project(features[name], camera, focal, *size)
        if name == "handle" or name.endswith("_hinge"):
            errors[name] = (predicted - observations).ravel()
        else:
            # Endpoints may be clipped in the image. Only constrain distance
            # perpendicular to the projected line, never fictitious 3D corners.
            a, b = predicted
            normal = np.array([a[1] - b[1], b[0] - a[0]])
            errors[name] = (np.asarray(observations) - a) @ normal / np.linalg.norm(normal)
    return errors


def fit_layout(config, views, sizes):
    base = copy.deepcopy(config["objects"])
    # Fix rack pose/size as the coordinate and scale gauge. Keep nominal object
    # dimensions; optimize table layout and camera poses from the current clips.
    names = [n for n in base if n not in {"rack", "counting_slide"}]
    initial_xy = np.array([base[n]["xy"] for n in names]).ravel()
    yaw_names = ["rack", "flask_left", "flask_right", "tipbox_red", "tipbox_blue", "marker", "table_pipette"]
    yaw_names.extend(n for n in ("controller","serological_wrapper") if base.get(n,{}).get("catalog"))
    initial_yaw = np.array([base[n].get("yaw_rad", .40 if n == "rack" else 0.) for n in yaw_names])
    poses = np.tile(look_at_cv([.04, -.55, .64], [0., .36, .12]), (len(views), 1))
    initial = np.r_[math.log(560), initial_xy, initial_yaw, HOOD_PRIOR, .23, poses.ravel()]
    count = len(initial_xy)
    lower = np.r_[math.log(250), np.tile([-.40, .06], len(names)), np.full(len(yaw_names), -1.3), [-.22,.21,-.28,.46,.10,-.25,.10,.08,.09], np.full(6 * len(views), -np.inf)]
    upper = np.r_[math.log(1300), np.tile([.40, .67], len(names)), np.full(len(yaw_names), 1.3), [.22,.54,.18,.84,.55,.25,.46,.35,.55], np.full(6 * len(views), np.inf)]
    measurements = config["scale"].get("measured_mm",{})
    reference = config.get("hood_reference")
    index = 1+count+len(yaw_names)
    angle_index = len(initial)
    if reference:
        initial = np.r_[initial,-.101,-3.04]
        lower,upper = np.r_[lower,-.85,-math.pi],np.r_[upper,.025,-1.65]
    free_rack = "worktop_width" in measurements and "rack_length" not in measurements
    if free_rack:
        initial = np.r_[initial,0.]
        lower,upper = np.r_[lower,-2.],np.r_[upper,2.]
    free = np.ones(len(initial),dtype=bool)
    if reference:
        width,depth,height = np.array(reference["working_area_lwh_mm"])/1000
        for field in ("back_y","opening","handle_height_above_edge"):
            free[index+HOOD_KEYS.index(field)] = False
    if reference or "worktop_width" in measurements:
        i = index+HOOD_KEYS.index("half_width")
        initial[i] = measurements["worktop_width"]/2000 if "worktop_width" in measurements else width/2
        free[i] = False

    def cabinet(p):
        hood = dict(zip(HOOD_KEYS,p[index:index+len(HOOD_KEYS)]))
        if reference:
            hood.update({"back_y":hood["front_y"]+depth,"height":height,"product_id":reference["product_id"],
                         "scale_status":config["scale"]["status"],"door":{**reference["geometry_priors_m"],
                         "upper_angle_rad":p[angle_index],"fold_angle_rad":p[angle_index+1]}})
            set_door_pose(hood)
        return hood

    def unpack(p):
        objects = copy.deepcopy(base)
        for i, name in enumerate(names):
            objects[name]["xy"] = p[1 + 2 * i:3 + 2 * i].tolist()
        for i, name in enumerate(yaw_names):
            objects[name]["yaw_rad"] = float(p[1 + count + i])
        index = 1 + count + len(yaw_names)
        for k in ("wall_pipette_left", "wall_pipette_right"):
            objects[k]["base_z"] = float(p[index+len(HOOD_KEYS)])
        if free_rack:
            objects["rack"]["size"] = (np.asarray(base["rack"]["size"])*math.exp(p[-1])).tolist()
        cam_start = index + len(HOOD_KEYS) + 1
        return objects, p[cam_start:cam_start+6*len(views)].reshape(-1,6), math.exp(p[0]), cabinet(p)

    def residual(p):
        objects, cameras, focal, hood = unpack(p)
        pts = landmarks(objects)
        values = []
        for view, cam in zip(views, cameras):
            keys = list(view["points"])
            prediction = project([pts[k] for k in keys], cam, focal, *sizes[view["video"]])
            values.extend(((prediction - np.array([view["points"][k] for k in keys])) / 3).ravel())
            annotations = config["hood_observations"]["views"][view["id"]]
            for name, errors in hood_errors(hood, cam, focal, sizes[view["video"]], annotations).items():
                values.extend(errors / (5 if name.startswith("rails") else 3))
        hood = np.asarray([hood[k] for k in HOOD_KEYS])
        values.extend((hood - HOOD_PRIOR) / [.12,.15,.18,.13,.18,.15,.06,.08])
        if reference:
            values.extend((p[angle_index:angle_index+2]-[-.101,-3.04])/[.13,.26])
        values.append((objects["wall_pipette_left"]["base_z"] - .23) / .10)
        for name in ["rack","tipbox_blue","tipbox_red","flask_left","flask_right","controller"]:
            item = objects[name]
            width, depth = item["size"][:2]
            yaw = item.get("yaw_rad", 0)
            radius_x = (abs(np.cos(yaw))*width + abs(np.sin(yaw))*depth)/2
            radius_y = (abs(np.cos(yaw))*depth + abs(np.sin(yaw))*width)/2
            x, y = item["xy"]
            values.extend([max(0, abs(x-hood[0])+radius_x+.005-hood[1])/.001,
                           max(0, y+radius_y+.005-hood[3])/.001,
                           max(0, hood[2]+.005-y+radius_y)/.001])
        controller = objects["controller"]
        if controller.get("catalog"):
            # The stand is under the grip. The nose extends far to one side
            # of that origin. Constrain the actual silhouette extremities.
            _,depth,height = controller["size"]
            scale = (height-.019)/275
            local = np.array([[dx*scale,sgn*depth/2] for dx in [-268.,54.] for sgn in [-1,1]])
            yaw = controller["yaw_rad"]
            rot = np.array([[math.cos(yaw),-math.sin(yaw)],[math.sin(yaw),math.cos(yaw)]])
            footprint = local@rot.T+controller["xy"]
            values.extend(np.maximum(0,np.abs(footprint[:,0]-hood[0])+0.001-hood[1])/.0005)
            values.extend(np.maximum(0,footprint[:,1]+.001-hood[3])/.0005)
        for name in ["wall_pipette_left", "wall_pipette_right"]:
            values.append((objects[name]["xy"][1] - (hood[3] - .025)) / .012)
        # Weak layout/focal priors prevent underconstrained views from drifting;
        # these priors and nominal sizes must remain in the exported provenance.
        values.extend((p[1:1 + count] - initial_xy) / .09)
        values.extend((p[1 + count:1 + count + len(yaw_names)] - initial_yaw) / .65)
        values.append((p[0] - initial[0]) / .5)
        if free_rack:
            values.append(p[-1]/.7)
        return np.asarray(values)

    def full_parameters(variable):
        full = initial.copy()
        full[free] = variable
        return full
    result = least_squares(lambda x:residual(full_parameters(x)), initial[free], bounds=(lower[free],upper[free]), loss="soft_l1", max_nfev=800,
                           ftol=1e-6, xtol=1e-6, gtol=1e-7)
    objects, cameras, focal, hood = unpack(full_parameters(result.x))
    return objects, cameras, focal, hood, {"success": bool(result.success), "message": result.message,
                                     "function_evaluations": result.nfev, "robust_cost": result.cost}


def export_scene(parts, out, variant, scale_status="nominal_unmeasured"):
    directory = out / variant
    (directory / "meshes").mkdir(parents=True, exist_ok=True)
    scene = trimesh.Scene()
    model = ET.Element("mujoco", model=f"pipette_lab_{variant}_geometry_only")
    ET.SubElement(model, "compiler", angle="radian", meshdir="meshes")
    ET.SubElement(model, "option", gravity="0 0 0")
    # MuJoCo 2.3.x cannot allocate a zero-length contact arena even when all
    # collision masks are zero. A positive capacity does not enable contacts.
    ET.SubElement(model, "size", njmax="1000", nconmax="1")
    visual = ET.SubElement(model, "visual")
    ET.SubElement(visual, "global", offwidth="1280", offheight="1280")
    asset = ET.SubElement(model, "asset")
    world = ET.SubElement(model, "worldbody")
    ET.SubElement(world, "light", pos="0 0 1.5", dir="0 0 -1", diffuse="0.8 0.8 0.8")
    records = []
    for i, part in enumerate(parts):
        name = f"g{i:04d}"
        file = f"{name}.obj"
        mesh = part["mesh"]
        # Strip texture metadata from OBJ; color is explicit on the MJCF geom.
        raw = trimesh.Trimesh(vertices=mesh.vertices, faces=mesh.faces, process=False)
        (directory / "meshes" / file).write_text(trimesh.exchange.obj.export_obj(raw, include_color=False))
        scene.add_geometry(mesh, node_name=part["name"], geom_name=part["name"])
        ET.SubElement(asset, "mesh", name=name, file=file)
        ET.SubElement(world, "geom", name=name, type="mesh", mesh=name,
                      rgba=" ".join(map(str, part["rgba"])), contype="0", conaffinity="0", group="0")
        records.append({"name": part["name"], "object_id": part["object_id"], "mesh": f"meshes/{file}",
                        "rgba": part["rgba"], "vertices": len(mesh.vertices), "faces": len(mesh.faces),
                        "bounds_m": mesh.bounds.tolist(), "sha256": sha256(directory / "meshes" / file)})
        if "decal" in part:
            records[-1]["decal"] = part["decal"]
    ET.indent(model)
    ET.ElementTree(model).write(directory / "scene.xml", encoding="unicode")
    scene.export(directory / "scene.glb")
    write_json(directory / "geometry.json", {"variant": variant, "parts": records,
               "dynamics_enabled": False, "collision_enabled": False,
               "scale_status": scale_status, "surface_status": "RGB_landmark_and_shape_prior_candidate"})
    return records


def run(out, config, input_directory=None):
    input_directory = input_directory or out
    inputs = json.loads((input_directory / "inputs.json").read_text())
    write_json(out / "config_used.json", config)
    sizes = {r["id"].replace("clip", ""): (r["video"]["width"], r["video"]["height"])
             for r in inputs["datasets"]}
    report = {"task_id": config["task_id"], "status": "INCOMPLETE",
              "claim": "scene geometry candidate", "scale": config["scale"], "layouts": {},
              "limits": config["limits"], "dynamics_steps": 0, "collision_response": False,
              "input_manifest_sha256": sha256(input_directory / "inputs.json"),
              "input_directory": str(input_directory),
              "config_sha256": sha256(out / "config_used.json")}
    for layout in ["clip1", "clip2"]:
        views = [v for v in config["views"] if v["layout"] == layout]
        clip_config = copy.deepcopy(config)
        if layout == "clip1" and clip_config["objects"]["tipbox_red"].get("catalog"):
            clip_config["objects"]["tipbox_red"]["lid_state"] = "off_rack_location_unobserved"
        objects, cameras, focal, hood, optimizer = fit_layout(clip_config, views, sizes)
        points = landmarks(objects)
        if "measured_mm" in config["scale"]:
            hood["scale_status"] = config["scale"]["status"]
        records = export_scene(build_scene(objects, layout, hood=hood), out, layout,hood.get("scale_status","nominal_unmeasured"))
        write_json(out / layout / "hood.json", hood)
        entry = {"hood": hood, "objects": objects, "optimizer": optimizer, "focal_px": focal,
                 "views": {}, "mesh_parts": len(records)}
        for view, camera in zip(views, cameras):
            width, height = sizes[view["video"]]
            source = input_directory / f"frames/clip{view['video']}_{view['time_s']:08.3f}.png"
            im = cv2.imread(str(source))
            if im is None:
                raise FileNotFoundError(source)
            detail = {"image": os.path.relpath(source, out), "width": width, "height": height,
                      "world_to_camera_rotvec": camera[:3].tolist(),
                      "world_to_camera_translation_m": camera[3:].tolist(),
                      "K": [[focal, 0, width / 2], [0, focal, height / 2], [0, 0, 1]],
                      "status": "uncalibrated_camera_fit", "source_view": view["id"]}
            r = Rotation.from_rotvec(camera[:3]).as_matrix()
            detail["camera_center_world_m"] = (-r.T @ camera[3:]).tolist()
            hood_residuals = hood_errors(hood, camera, focal, (width, height),
                                         config["hood_observations"]["views"][view["id"]])
            detail["hood_fit_residuals_px"] = {k: np.round(v, 3).tolist() for k, v in hood_residuals.items()}
            detail["hood_review_errors_px"] = {
                k:float(np.linalg.norm(project(hood_features(hood)[k],camera,focal,width,height)[0]-pixel))
                for k,pixel in view.get("review_hood",{}).items()}
            for field, color in [("points", (30, 220, 30)), ("review_points", (255, 160, 0))]:
                keys = list(view[field])
                pred = project([points[k] for k in keys], camera, focal, width, height)
                obs = np.asarray([view[field][k] for k in keys])
                errors = np.linalg.norm(pred - obs, axis=1)
                detail[field] = {"rmse_px": float(np.sqrt(np.mean(errors ** 2))),
                                 "max_px": float(errors.max()), "count": len(keys),
                                 "per_landmark": {k: {"observed_px": obs[i].tolist(),
                                                       "projected_px": pred[i].tolist(), "error_px": float(errors[i])}
                                                  for i, k in enumerate(keys)}}
                for a, b in zip(obs, pred):
                    a, b = tuple(np.rint(a).astype(int)), tuple(np.rint(b).astype(int))
                    cv2.circle(im, a, 4, color, 1)
                    cv2.drawMarker(im, b, (0, 70, 255), cv2.MARKER_CROSS, 7, 1)
                    cv2.line(im, a, b, (0, 200, 255), 1)
            cv2.putText(im, "CANDIDATE: circles=RGB, crosses=3D", (7, 18), cv2.FONT_HERSHEY_SIMPLEX, .38, (255, 255, 255), 1)
            cv2.imwrite(str(out / layout / f"{view['id']}_landmarks.png"), im)
            entry["views"][view["id"]] = detail
        write_json(out / layout / "cameras.json", entry["views"])
        write_json(out / layout / "layout.json", objects)
        report["layouts"][layout] = entry
    # The interaction layout is a separate candidate, not an observation-backed
    # trajectory: the target slide is absent from the initial reference images.
    objects = report["layouts"]["clip2"]["objects"]
    hood = report["layouts"]["clip2"]["hood"]
    export_scene(build_scene(objects, "clip2", show_slide=True, hood=hood), out, "interaction_candidate",hood.get("scale_status","nominal_unmeasured"))
    write_json(out / "interaction_candidate" / "layout.json", objects)
    write_json(out / "interaction_candidate" / "hood.json", report["layouts"]["clip2"]["hood"])
    write_json(out / "reconstruction_report.json", report)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--inputs", type=Path, help="Existing prepare.py output; use a fresh --out for each revision")
    parser.add_argument("--rack-length-mm",type=float,help="Measured outer long side of pink rack")
    parser.add_argument("--worktop-width-mm",type=float,help="Measured clear width between the two side rails at bench height")
    args = parser.parse_args()
    measurements = {k:v for k,v in (("rack_length",args.rack_length_mm),("worktop_width",args.worktop_width_mm)) if v is not None}
    config = json.loads((HERE / "config.json").read_text())
    reference = json.loads((HERE / "hood_reference.json").read_text())
    config["hood_reference"] = reference
    config["scale"] = {**config["scale"],"status":"manufacturer_hood_dimensions_and_rack_prior",
                       "hood_source":reference["source"],"working_area_lwh_mm":reference["working_area_lwh_mm"]}
    if measurements:
        if any(not math.isfinite(v) or v<=0 for v in measurements.values()):
            parser.error("Measurements must be finite positive millimeter values")
        if args.rack_length_mm:
            size = np.asarray(config["objects"]["rack"]["size"])
            config["objects"]["rack"]["size"] = (size*(args.rack_length_mm/1000)/size[0]).tolist()
        config["scale"] = {"status":"user_length_anchor_camera_fit","measured_mm":measurements,
                           "basis":"Supplied lengths constrain the fit. Rack proportions, other unmeasured dimensions and camera poses remain estimates."}
    if (args.out/"reconstruction_report.json").exists():
        parser.error("Use a fresh output directory to preserve existing fitted results")
    report = run(external_output(args.out), config,
                 args.inputs.resolve() if args.inputs else None)
    print(json.dumps({"status": report["status"], "layouts": {
        name: {"focal_px": row["focal_px"], "optimizer": row["optimizer"],
               "views": {v: {k: x[k]["rmse_px"] for k in ["points", "review_points"]}
                         for v, x in row["views"].items()}} for name, row in report["layouts"].items()}}, indent=2))
