"""Measure the paper box opening angle from the replay's two sets of panels."""
import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np


def panel_normal(root, objects, frames, panel):
    """Sum area-weighted triangle normals oriented up on the flat blank."""
    normal = np.zeros((len(frames), 3))
    for part in objects:
        if not part["name"].startswith(f"panel_{panel}_triangle_"):
            continue
        # Each triangular panel has two parallel faces separated by its thickness.
        # Use mid-surface vertices and the mesh variant selected at each frame.
        faces = {}
        for variant in part["variants"]:
            name = variant["file"]
            with np.load(root / name, allow_pickle=False) as mesh:
                vertices = mesh["v"].astype(float)
            if vertices.shape != (6, 3):
                raise ValueError(f"Unexpected panel geometry in {name}")
            faces[name] = (vertices[:3] + vertices[3:]) / 2
        key = part["capture_key"]
        local = np.stack([faces[f["objects"][key]["file"]] for f in frames])
        poses = np.load(root / part["pose_file"], allow_pickle=False)
        # Translation cancels when forming the edge vectors.
        edges = (local[:, 1:] - local[:, :1]) @ poses[:, :3, :3].transpose(0, 2, 1)
        cross = np.cross(edges[:, 0], edges[:, 1])
        normal += cross if cross[0, 2] > 0 else -cross
    lengths = np.linalg.norm(normal, axis=1)
    if not np.isfinite(lengths).all() or np.any(lengths == 0):
        raise ValueError(f"Missing or invalid {panel} panels")
    return normal / lengths[:, None]


def angles(root):
    scene = json.loads((root / "manifest.json").read_text())
    frames = json.loads((root / scene["frame_index"]).read_text())
    if scene["case"] != "box" or len(frames) != scene["frames"] or scene["fps"] <= 0:
        raise ValueError("Expected a complete box recording")
    lid, base = (panel_normal(root, scene["objects"], frames, p) for p in ("lid", "base"))
    cosine = np.clip((lid * base).sum(axis=1), -1, 1)
    return scene["fps"], np.degrees(np.arccos(-cosine))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("replay", type=Path, help="Box replay directory containing manifest.json")
    args = parser.parse_args()
    fps, opening = angles(args.replay)
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(("frame_index", "time_s", "opening_deg"))
    for i, angle in enumerate(opening):
        writer.writerow((i, f"{i / fps:.6f}", f"{angle:.6f}"))
