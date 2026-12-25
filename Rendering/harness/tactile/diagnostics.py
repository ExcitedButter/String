"""Compose a tactile inspection clip from an existing numerical run."""
import argparse
import json
from pathlib import Path
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="One recorded scene containing states.npz and tacmap.npz")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[3]
    sys.path.insert(0, str(root))
    output = args.output.expanduser().absolute()
    if output.resolve().is_relative_to(root) or output.exists() or output.is_symlink():
        parser.error("Select a new external output file")
    if output.suffix != ".mp4":
        parser.error("Use the .mp4 extension")

    import mujoco
    import numpy as np
    from Rendering.harness.tactile.viz import compose

    folder = args.folder.resolve()
    view = json.loads((folder / "view.json").read_text())
    model = mujoco.MjModel.from_xml_path(str(folder / (folder.name + ".xml")))
    data = mujoco.MjData(model)
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = [1, 1, 1, 0, 0, 0]
    with (np.load(folder / "states.npz", allow_pickle=False) as states,
          np.load(folder / "tacmap.npz", allow_pickle=False) as trace):
        times = states["time_s"]
        if not np.array_equal(times, trace["time_s"]):
            raise ValueError("State and contact sample times differ")
        poses = {name: states[name] for name in ("qpos", "mocap_pos", "mocap_quat")}
        if any(len(samples) != len(times) for samples in poses.values()):
            raise ValueError("Truncated state sequence")
        names = [name.removeprefix("right_").title() for name in trace["sensors"]]
        # Draw one sample at a time. No step or new sensor measurements.
        with mujoco.Renderer(model, height=540, width=720) as renderer:
            class Frames:
                def __getitem__(self, index):
                    data.time = times[index]
                    for name, samples in poses.items():
                        getattr(data, name)[:] = samples[index]
                    mujoco.mj_forward(model, data)
                    renderer.update_scene(data, camera="main", scene_option=opt)
                    return renderer.render()

            output.parent.mkdir(parents=True, exist_ok=True)
            compose(str(output), frames=Frames(), t=times, deform=trace["deform"], depth=trace["depth_mm"],
                    fn=trace["force_normal_N"], ft=trace["force_tangential_N"], valid=trace["valid"],
                    names=names, extra=trace["extra"] if view["extra_label"] else None, **view)


if __name__ == "__main__":
    main()
