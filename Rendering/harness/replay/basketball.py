"""Inspect a film frame, replay its recorded poses, or save a MuJoCo still."""
import argparse
import json
import os
from pathlib import Path
import queue
import time

import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tasks/Olympics/basketball"))
from court import FPS, HZ, JOINTS, LINKS, ROOT, TASKS, opponent, poses, schedule, scene


def frame_info(task, index, q):
    segment, tick = list(schedule(task))[index]
    return {
        "task": task, "frame_0": index, "film_s": index / FPS,
        "view": segment["view"], "source": segment["source"], "tick": tick,
        "source_s": tick / HZ, "base_xyz_m": q[:3], "ball_xyz_m": q[150:153],
        "joint_position_rad": dict(zip(JOINTS, q[7:78], strict=True)),
    }


def player_segments():
    """Connect the recorded centres of player 37's links for a skeleton overlay."""
    yield ["Hips", "Spine", "Spine1", "Spine2", "Neck", "Head"], .085
    for side in ("Left", "Right"):
        yield ["Hips"] + [side + x for x in ("UpLeg", "Leg", "Foot", "ToeBase")], .055
        yield ["Spine2"] + [side + x for x in ("Shoulder", "Arm", "ForeArm", "Hand")], .043
        for finger in ("Thumb", "Index", "Middle", "Ring", "Pinky"):
            hand = side + "Hand"
            yield [hand] + [hand + finger + str(n) for n in range(1, 4)], .008


def add_player(mj, space, row):
    import numpy as np
    links = np.asarray(row).reshape(len(LINKS), 7)
    xyz = dict(zip(LINKS, links[:, :3], strict=True))
    capsule = mj.mjtGeom.mjGEOM_CAPSULE
    for chain, radius in player_segments():
        for first, second in zip(chain, chain[1:]):
            geom = space.geoms[space.ngeom]
            mj.mjv_initGeom(geom, capsule, np.zeros(3), np.zeros(3), np.eye(3).ravel(),
                            np.array([.04, .48, .64, 1], dtype=np.float32))
            mj.mjv_connector(geom, capsule, radius, xyz[first], xyz[second])
            space.ngeom += 1


def display_model(mj, task):
    # Add lighting only to the display copy. Simulation checks load the original XML.
    xml = scene(task).decode().replace(
        "<asset>",
        '<asset><texture type="skybox" builtin="gradient" rgb1=".09 .18 .27" '
        'rgb2=".44 .56 .64" width="512" height="512"/>', 1,
    ).replace(
        "<worldbody>",
        '<worldbody><light pos="0 -1 8" dir=".15 .18 -1" directional="true" '
        'diffuse=".61 .58 .53" specular=".1 .1 .1"/>', 1,
    )
    model = mj.MjModel.from_xml_string(xml)
    light = model.vis.headlight
    light.ambient[:] = [.49, .51, .55]
    light.diffuse[:] = [.48, .49, .51]
    light.specular[:] = [.14, .14, .14]
    model.geom("floor").rgba[:] = [.79, .60, .41, 1]
    return model


def set_camera(cam, rows):
    import numpy as np
    q = np.asarray(rows)
    left, right = q[:, [0, 150]].min() - .5, q[:, [0, 150]].max() + .5
    high = max(q[:, 152].max() + .45, 2.25)
    cam.lookat[:] = [(left + right) / 2, 0, high * .46]
    cam.distance = max(2.95, high * 1.39, (right - left) * .82)
    cam.azimuth, cam.elevation = 81, -12


def update(mj, model, state, rows, index):
    state.qpos[:] = rows[index]
    state.time = index / FPS
    mj.mj_forward(model, state)


def save_still(mj, model, state, rows, people, index, output):
    from PIL import Image
    model.vis.global_.offwidth = 1280
    model.vis.global_.offheight = 720
    cam = mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    set_camera(cam, rows)
    update(mj, model, state, rows, index)
    with mj.Renderer(model, height=720, width=1280) as renderer:
        renderer.update_scene(state, camera=cam)
        if people:
            add_player(mj, renderer.scene, people[index])
        image = Image.fromarray(renderer.render())
    output.parent.mkdir(exist_ok=True, parents=True)
    with output.open("xb") as dest:
        image.save(dest, format="PNG")
    print(output)


def play(mj, model, state, rows, people, index):
    import mujoco.viewer
    keys = queue.SimpleQueue()
    paused = False
    with mujoco.viewer.launch_passive(model, state, key_callback=keys.put,
                                       show_left_ui=False, show_right_ui=False) as viewer:
        with viewer.lock():
            set_camera(viewer.cam, rows)
        while viewer.is_running():
            start = time.monotonic()
            while not keys.empty():
                key = keys.get_nowait()
                if key == 32:
                    paused = not paused
                elif key in (262, 263):
                    paused = True
                    index = (index + (1 if key == 262 else -1)) % len(rows)
            with viewer.lock():
                update(mj, model, state, rows, index)
                if people:
                    viewer.user_scn.ngeom = 0
                    add_player(mj, viewer.user_scn, people[index])
            viewer.sync()
            if not paused:
                index = (index + 1) % len(rows)
            time.sleep(max(0, start + 1 / FPS - time.monotonic()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=TASKS)
    parser.add_argument("--frame", type=int, default=0, help="zero-based film frame")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--play", action="store_true", help="interactive desktop window")
    mode.add_argument("--still", action="store_true", help="save a PNG under SW_OUT/basketball")
    args = parser.parse_args()
    rows = list(poses(args.task))
    if not 0 <= args.frame < len(rows):
        parser.error(f"frame must be in [0, {len(rows) - 1}]")
    if not (args.play or args.still):
        print(json.dumps(frame_info(args.task, args.frame, rows[args.frame]), indent=2))
        return
    if args.still:
        if not os.environ.get("SW_OUT"):
            parser.error("set SW_OUT to a directory outside the repository")
        output = (Path(os.environ["SW_OUT"]) / "basketball" /
                  f"{args.task}-{args.frame:04d}.png").resolve()
        if output.is_relative_to(ROOT.parents[1]):
            parser.error("SW_OUT must be outside the repository")
        if output.exists():
            parser.error(f"already exists: {output}")
    import mujoco as mj
    model = display_model(mj, args.task)
    state = mj.MjData(model)
    people = list(opponent()) if args.task == "Special" else None
    if args.play:
        play(mj, model, state, rows, people, args.frame)
    else:
        save_still(mj, model, state, rows, people, args.frame, output)


if __name__ == "__main__":
    main()
