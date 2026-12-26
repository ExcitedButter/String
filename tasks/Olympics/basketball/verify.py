"""Check the two O01 edits and their frame records, optionally against MuJoCo and media."""
import argparse
import csv
import json
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

from court import (
    CATALOG, FPS, HZ, INDEX, JOINTS, LINKS, ROOT, TASKS, digest, folder, metadata,
    opponent, poses, read_json, require, scene,
)


def check_cut(name, keys, total, media):
    base = ROOT / "cuts" / name
    cut = read_json(base.with_suffix(".json"))
    ffmeta = base.with_suffix(".ffmeta").read_text(encoding="utf-8").split("[CHAPTER]\n")
    require(ffmeta[0] == ";FFMETADATA1\n" and cut["fps"] == FPS, name + " timebase")
    start = 0
    for key, part, lines in zip(keys, cut["chapters"], ffmeta[1:], strict=True):
        end = start + part["frames"]
        bounds = dict(line.split("=", 1) for line in lines.splitlines())
        require(part["start"] == start and bounds == {
            "TIMEBASE": f"1/{FPS}", "START": str(start), "END": str(end), "title": part["name"]
        }, f"{name} chapter {key}")
        if name == "A-Court":
            meta = metadata(key)
            require((meta["movie"], meta["sha256"], meta["frames"], TASKS[key]["title"]) ==
                    (part["file"], part["sha256"], part["frames"], part["name"]), key)
        else:
            require([start, part["name"]] == metadata("Special")["chapters"][key],
                    f"Special chapter {key}")
            require(part["frames"] == TASKS["Special"]["segments"][key]["frames"],
                    f"Special length {key}")
        if media:
            path = media / folder(key if name == "A-Court" else "Special").name / part["file"]
            require(digest(path) == part["sha256"], str(path))
        start = end
    require(start == total == cut["frames"], name + " total")
    if media:
        require(digest(media / "cuts" / (name + ".mp4")) == cut["sha256"], name + " movie")
    if name == "A-Special":
        require(cut["sha256"] == metadata("Special")["sha256"], "Special edit")


def normal(v):
    return math.isclose(math.hypot(*v), 1.0, abs_tol=1e-8)


def kinematic_check(xml):
    import mujoco as mj
    from source.press_heights import Heights
    model = mj.MjModel.from_xml_string(xml.decode())
    require(model.nq == 157 and model.njnt == 145, "model dimensions")
    require([model.joint(i).name for i in range(1, 72)] == JOINTS, "G1/W02 joint order")
    return Heights(model)


def check_task(key, kinematics=False, media=None):
    task, meta = TASKS[key], metadata(key)
    count, path = task["frames"], folder(key)
    require(meta["frames"] == count and meta["fps"] == FPS, key + " film clock")
    require(meta["traceID"] == ("extra" if key == "Special" else key), key + " trace")
    require(re.fullmatch("[0-9a-f]{64}", meta["sha256"]), key + " movie digest")
    chapters = [i for i, _ in meta["chapters"]]
    require(chapters == sorted(set(chapters)) and chapters[0] == 0 and chapters[-1] < count,
            key + " cues")
    if media:
        file = media / path.name / meta["movie"]
        require(file.stat().st_size == meta["expectedSize"] and digest(file) == meta["sha256"],
                str(file))
    xml = scene(key)
    require(len(ET.fromstring(xml).find("keyframe/key").get("qpos").split()) == 157,
            key + " home pose")
    meter = kinematic_check(xml) if kinematics else None
    max_gap = 0.0
    with (path / meta["table"]).open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        columns = [x[0] for x in meta["columns"]]
        require(reader.fieldnames == ["frame_0", "film_s", *columns], key + " columns")
        for i, (row, q) in enumerate(zip(reader, poses(key), strict=True)):
            at = f"{key} frame {i}"
            require(int(row["frame_0"]) == i and float(row["film_s"]) == i / FPS, at)
            require(all(math.isfinite(x) for x in q) and normal(q[3:7]) and normal(q[153:]),
                    at + " pose")
            require(all(math.isfinite(float(row[k])) for k in columns), at + " measurements")
            values = {"ball_z_m": q[152], "pelvis_z_m": q[2]}
            if meter:
                values, clearance = meter.measure(q)
                require(all(math.isfinite(x) for x in clearance), at + " sole clearance")
            for field, actual in values.items():
                if field in row:
                    gap = abs(actual - float(row[field]))
                    require(gap <= 0.000501, f"{at} {field} differs by {gap} m")
                    max_gap = max(max_gap, float(gap))
    return max_gap


def verify(kinematics=False, media=None, packs=None):
    records = (ROOT / "SHA256SUMS").read_text(encoding="utf-8").splitlines()
    for line in records:
        expected, name = line.split("  ", 1)
        require(digest(ROOT / name) == expected, name + " checksum")
    require((FPS, HZ, len(JOINTS), len(LINKS)) == (50, 500, 71, 52), "O01 dimensions")
    require(INDEX["render_fps"] == FPS and INDEX["pose_hz"] == HZ, "original clock")
    keys = [f"A{i}" for i in range(1, 9)]
    require(list(TASKS) == keys + ["Special"], "O01 edit order")
    check_cut("A-Court", keys, 2307, media)
    check_cut("A-Special", [0, 1], 608, media)
    gaps = {key: check_task(key, kinematics, media) for key in TASKS}
    for i, row in enumerate(opponent()):
        require(all(math.isfinite(x) for x in row) and
                all(normal(row[k + 3:k + 7]) for k in range(0, len(row), 7)),
                f"player 37 frame {i}")
    if packs:
        for name, info in CATALOG["packs"].items():
            require((packs / name).stat().st_size == info["bytes"] and
                    digest(packs / name) == info["sha256"], name)
    return dict(tasks=len(keys), main_frames=2307, special_frames=608,
                max_height_error_mm=round(max(gaps.values()) * 1000, 6),
                clips={key: dict(frames=TASKS[key]["frames"], max_height_error_mm=1000*gap)
                       for key, gap in gaps.items()}, fps=FPS, dynamics_steps=0,
                kinematics=kinematics, original_media=bool(media), all_packs=bool(packs))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kinematics", action="store_true", help="also recompute wrist heights")
    parser.add_argument("--media", type=Path, help="original A directory with the two edits")
    parser.add_argument("--packs", type=Path, help="directory with all four source archives")
    parser.add_argument("--report", type=Path, help="Fresh external JSON report")
    args = parser.parse_args()
    if args.report and args.report.resolve().is_relative_to(ROOT.parents[2]):
        parser.error("Use a report outside the checkout")
    result = json.dumps(verify(args.kinematics, args.media, args.packs), allow_nan=False, indent=2)
    if args.report:
        with args.report.open("x") as stream:
            stream.write(result + "\n")
    print(result)
