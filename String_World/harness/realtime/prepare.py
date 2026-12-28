"""Generate reduced FEM and AERO timing cases in a fresh external directory."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np

from String_World import paths

SOLVERS = Path(paths.SOLVER) / "solvers"


def faces(width, height):
    """Use the alternating diagonal and winding of the original card OBJ."""
    for row in range(height - 1):
        for col in range(width - 1):
            a = row * width + col + 1
            b = a + width
            if (row + col) % 2:
                yield a, b, a + 1
                yield a + 1, b, b + 1
            else:
                yield a, b + 1, a + 1
                yield a, b, b + 1


def deck(scene, out, vertices, step_ms):
    cols = [0, 1, 6, 10, 14] if vertices == 10 else [0, 1, 14]
    rows = [0, 3, 6] if vertices == 9 else [0, 6]
    keep = [15 * row + col for row in rows for col in cols]
    stride = step_ms // 2
    substeps = 20 // step_ms
    meshes = {}
    for card in scene["bodies"]:
        src = Path(card["file"])
        if src not in meshes:
            lines = src.read_text().splitlines()
            if (not all(line.startswith("v ") for line in lines[:105])
                    or [tuple(map(int, line.split()[1:])) for line in lines[105:]] != list(faces(15, 7))):
                raise ValueError(f"Unexpected card mesh in {src}")
            mesh = [lines[i] for i in keep]
            mesh.extend(f"f {a} {b} {c}" for a, b, c in faces(len(cols), len(rows)))
            meshes[src] = out / src.name
            meshes[src].write_text("\n".join(mesh) + "\n")
        card["file"] = str(meshes[src])
        for col, group in enumerate(card["dirichlet"]):
            if group["select"] != list(range(col, 105, 15)) or group["release_frame"] % stride:
                raise ValueError("Unexpected held column or release time")
            group["select"] = [col + r * len(cols) for r in range(len(rows))]
            group["release_frame"] //= stride
            motion = group["motion"]
            path = Path(motion["file"])
            keys = np.load(path, allow_pickle=False)
            if keys.shape[1:] != (7, 3) or motion["substeps"] != 10:
                raise ValueError("Unexpected grip keys")
            np.save(out / path.name, keys[:, rows, :])
            motion.update(file=str(out / path.name), substeps=substeps)
    for hand in scene["colliders"]:
        if hand["motion"]["substeps"] != 10:
            raise ValueError("Unexpected hand clock")
        hand["motion"]["substeps"] = substeps
    scene["simulation"].update(dt=step_ms / 1000, frames=363 * substeps,
                               save_every=substeps, checkpoint_every=3630)
    scene["contact"]["ccd"]["float_screen"] = True


def absolute_assets(node, base):
    if isinstance(node, list):
        for item in node:
            absolute_assets(item, base)
    elif isinstance(node, dict):
        if "file" in node:
            path = (base / node["file"]).resolve(strict=True)
            if not path.is_relative_to(base.resolve()) or not path.is_file():
                raise ValueError(f"Unexpected asset {path}")
            node["file"] = str(path)
        for child in node.values():
            absolute_assets(child, base)


def harp(scene, solver, out):
    """Coarsen each string independently, keeping both endpoints and the contact rig."""
    absolute_assets(scene["colliders"], solver / "asset")
    strings = scene["strings"]
    data = json.loads((solver / "asset" / strings["file"]).read_text())
    for string in data["strings"]:
        string["n"] = max(4, 1 + math.ceil((string["n"] - 1) / 10))
    if len(data["strings"]) != 47 or sum(s["n"] for s in data["strings"]) != 807:
        raise ValueError("Unexpected harp resolution")
    path = out / "harp_strings.json"
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
    strings["file"] = str(path)
    strings["audio"]["rate"] = 0
    scene["simulation"].update(save_every=1127, checkpoint_every=11270)


def folded_dart(scene, solver, out):
    """Generate AERO's ten-panel dart and transfer the original strip poses."""
    tools = solver / "tool/plane"
    assets = out / "aero"
    assets.mkdir()
    path, meta = assets / "air23.obj", assets / "air23.json"
    subprocess.run([sys.executable, "-B", tools / "gen_paper_plane.py",
                    "--h-mesh", "23", "--strip-height", "25", "--out-obj", path, "--out-json", meta],
                   cwd=out, check=True, stdout=sys.stderr)
    spec = json.loads(meta.read_text())
    sys.path.insert(0, str(tools))
    try:
        import gen_teaser_scene as rig
    finally:
        sys.path.pop(0)
    body, = scene["bodies"]
    body["file"] = str(path)
    previous = rig.ASSET_ROOT
    try:
        rig.ASSET_ROOT = str(out)
        body["air_triangles"] = rig.air_triangle_ranges(spec, ",".join(rig.AIR_PANELS))
        body["mass_scale"] = rig.nose_clip(spec, rig.CLIP_GRAMS)["ranges"]
        vertices, _ = rig.plane_mesh(spec)
    finally:
        rig.ASSET_ROOT = previous

    held, = body["dirichlet"]
    held["select"] = spec["held_strip"]["vertices"]
    points = vertices[held["select"]]
    if body["rotation"][:2] != [0, 0]:
        raise ValueError("The rig expects an initial rotation about z")
    yaw = np.radians(body["rotation"][2])
    c, s = np.cos(yaw), np.sin(yaw)
    points = points @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) + body["translation"]
    keys = np.load(held["motion"]["file"], allow_pickle=False)
    # Fit a proper rotation at every key. Reject motion that is not rigid.
    relative = keys - keys.mean(1, keepdims=True)
    u, _, vt = np.linalg.svd(relative[0].T @ relative)
    u[:, :, 2] *= np.linalg.det(u @ vt)[:, None]
    rotation = u @ vt
    if not np.max(abs(relative - relative[0] @ rotation)) < 1e-5:
        raise ValueError("Inconsistent grip poses")
    new_keys = (points - keys[0].mean(0)) @ rotation + keys.mean(1, keepdims=True)
    np.save(out / "held.npy", new_keys)
    held["motion"]["file"] = str(out / "held.npy")


def prepare(task, out, coarse_shell=False, card_vertices=None, step_ms=None, air_level=None,
            optimized=False, air_dump_stride=None):
    if optimized:
        if (card_vertices is not None or step_ms is not None or coarse_shell
                or air_level is not None or air_dump_stride is not None):
            raise ValueError("Use the measured preset without mesh, grid, dump or step overrides")
        if task == "shuffle":
            card_vertices, step_ms = 10, 4
        elif task == "paper_plane":
            coarse_shell, air_level, air_dump_stride = True, 3, 0
    if task != "shuffle" and (card_vertices is not None or step_ms is not None):
        raise ValueError("Card resolution and step size apply only to shuffle")
    if air_dump_stride is not None and air_dump_stride < 0:
        raise ValueError("Negative air dump stride")
    if (coarse_shell or air_level is not None or air_dump_stride is not None) and task != "paper_plane":
        raise ValueError("Air grid and shell options apply only to paper_plane")
    if out.is_relative_to(Path(paths.ROOT)):
        raise ValueError("Choose a directory outside the checkout")
    if task in ("shuffle", "harp"):
        solver = Path(paths.FEM)
        file = "harp_play.json" if task == "harp" else "hand_shuffle_phys.json"
    else:
        solver, file = SOLVERS / "AERO", "aero/teaser_rig_h100.json"
    scene = json.loads((solver / "app/config" / file).read_text())
    out.mkdir(parents=True, exist_ok=False)
    if task == "harp":
        harp(scene, solver, out)
    else:
        absolute_assets(scene, solver / "asset")
    if optimized and task != "harp":
        # Refresh the active set and duals after each Newton direction.
        scene["newton"]["inner_max_iters"] = 1
        scene["logging"]["debug_check_penetration"] = True
        scene["logging"]["timing"] = False
    if task == "shuffle":
        deck(scene, out, card_vertices or 10, step_ms or 20)
    elif task == "paper_plane":
        if coarse_shell:
            folded_dart(scene, solver, out)
        grid = scene["air"]["scene"]
        grid.update(coarse_level=1, fine_level=air_level or 1)
        grid["box"]["particles_per_cell"] = 1
        scene["coupling"]["k_max"] = 24
        if optimized:
            scene["coupling"].update(h0=scene["simulation"]["dt"], c_s=1, n_redo=0, snapshot="never")
        if air_dump_stride is not None:
            grid["dump_stride"] = air_dump_stride
    path = out / "scene.json"
    path.write_text(json.dumps(scene, indent=2, allow_nan=False) + "\n")
    return path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=("harp", "shuffle", "paper_plane"))
    parser.add_argument("out", type=Path)
    parser.add_argument("--coarse-shell", action="store_true", help="Generate the 168-node AERO dart")
    parser.add_argument("--card-vertices", type=int, choices=(6, 9, 10), help="Nodes per card (default 10)")
    parser.add_argument("--step-ms", type=int, choices=(10, 20), help="FEM integration step (default 20)")
    parser.add_argument("--measured", "--optimized", dest="optimized", action="store_true",
                        help="Prepare the measured input settings. Does not select a solver.")
    parser.add_argument("--air-dump-stride", type=int, help="Air snapshots every N output frames (0 disables)")
    parser.add_argument("--air-level", type=int, choices=(1, 2, 3), help="AERO fine grid level (default 1)")
    args = parser.parse_args()
    print(prepare(args.task, args.out.expanduser().resolve(), args.coarse_shell,
                  args.card_vertices, args.step_ms, args.air_level, args.optimized, args.air_dump_stride))
