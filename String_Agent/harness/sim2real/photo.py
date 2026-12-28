"""Offline, pixel-only review of an orange fixture. No robot or camera transport."""
from hashlib import sha256
import os
from pathlib import Path
import shutil
import subprocess
import sys

from ..io import atomic_json, read_json
from . import ROOT


def decode(data, decoder):
    import numpy as np
    if not data.startswith(b"\xff\xd8") or len(data) > 24_000_000:
        raise ValueError("Expected a JPEG up to 24 MB")
    # Match the displayed image to the coded raster without guessing orientation.
    pos = 2
    dims = None
    while pos + 4 <= len(data) and data[pos] == 255:
        marker = data[pos+1]
        if marker == 255:
            pos += 1
            continue
        n = int.from_bytes(data[pos+2:pos+4], "big")
        if n < 2 or pos + 2 + n > len(data):
            raise ValueError("Invalid JPEG segment")
        if marker == 0xe1 and data[pos+4:pos+10] == b"Exif\0\0":
            raise ValueError("Use an upright JPEG without EXIF metadata")
        if marker in (0xc0, 0xc1, 0xc2) and n >= 8:
            dims = (int.from_bytes(data[pos+7:pos+9], "big"),
                    int.from_bytes(data[pos+5:pos+7], "big"))
        if marker == 0xda:
            break
        pos += n + 2
    if not dims or min(dims) < 1 or dims[0] * dims[1] > 16_000_000:
        raise ValueError("Expected a baseline or progressive JPEG up to 16 megapixels")
    p = subprocess.run([decoder, "-rgb"], input=data, capture_output=True, timeout=15)
    if p.returncode:
        raise ValueError("djpeg could not decode the image cleanly")
    w, h = dims
    header = f"P6\n{w} {h}\n255\n".encode()
    if not p.stdout.startswith(header) or len(p.stdout) != len(header) + w*h*3:
        raise ValueError("Unexpected raster dimensions or format")
    return np.frombuffer(p.stdout, dtype=np.uint8, offset=len(header)).reshape(h, w, 3)


def regions(rgb, red_floor):
    import numpy as np
    from scipy.ndimage import binary_closing, find_objects, label
    r, g, b = rgb.astype(np.int16).transpose(2, 0, 1)
    mask = (r >= red_floor) & (r-g > 65) & (g-b > 20) & (b < 115) & (g > 30)
    components, _ = label(binary_closing(mask, iterations=2))
    counts = np.bincount(components.ravel())
    boxes = find_objects(components)
    results = []
    for index in counts[1:].argsort()[::-1][:10] + 1:
        if counts[index] < max(64, mask.size // 10000):
            break
        y, x = boxes[index-1]
        results.append(dict(box=[x.start, y.start, x.stop, y.stop], pixels=int(counts[index])))
    return results


def validate_review(notes, digest, width, height):
    if not isinstance(notes, dict) or set(notes) != {"image_sha256", "regions"}:
        raise ValueError("Provide image_sha256 and regions")
    if notes["image_sha256"] != digest:
        raise ValueError("Annotations belong to another image")
    rows = notes["regions"]
    if not isinstance(rows, list) or len(rows) > 64:
        raise ValueError("Expected up to 64 regions")
    for item in rows:
        if not isinstance(item, dict) or set(item) != {"box", "label", "note"}:
            raise ValueError("Expected a box, label and note per region")
        if any(not isinstance(item[k], str) or not item[k].strip() for k in ("label", "note")):
            raise ValueError("Empty region description")
        b = item["box"]
        if (not isinstance(b, list) or len(b) != 4 or any(type(v) is not int for v in b)
                or not (0 <= b[0] < b[2] <= width and 0 <= b[1] < b[3] <= height)):
            raise ValueError("Invalid pixel box")
    return rows


def inspect(image, decoder, notes=None):
    data = image.read_bytes()
    digest = sha256(data).hexdigest()
    rgb = decode(data, decoder)
    h, w = rgb.shape[:2]
    manual = validate_review(notes, digest, w, h) if notes is not None else []
    return dict(image_sha256=digest, size=[w, h], frame="jpeg_pixels_top_left_xyxy_half_open",
                manual_regions=manual, orange_regions_by_red_floor={str(v): regions(rgb, v) for v in (135,155,175)},
                target=None, hardware_commands=False, deployment_approved=False,
                scope="Offline color candidates. No cap labels, depth, registration or robot targets inferred.")


def submit_photo(args):
    from ..runner import run_experiment
    root = args.directory.resolve()
    if root.exists() or root.is_relative_to(ROOT):
        raise ValueError("Choose a new external output directory")
    exe = shutil.which("djpeg")
    if not exe:
        raise ValueError("Install libjpeg-turbo with djpeg on PATH")
    image = args.image.resolve(strict=True)
    here = Path(__file__).resolve()
    argv = [sys.executable, "-B", "-m", "harness.sim2real.photo", str(image), exe]
    files = [dict(path=str(here), role="code"), dict(path=str(image), role="image"),
             dict(path=str(Path(exe).resolve()), role="decoder")]
    if args.review:
        argv.append(str(args.review.resolve(strict=True)))
        files.append(dict(path=argv[-1], role="review"))
    spec = dict(phase="infrastructure", question="Which orange regions and manual notes are visible in the JPEG?",
                identity=dict(workflow="sim2real-photo", hardware_commands=False),
                task_revision=1, cwd=str(here.parents[2]), wall_timeout_s=45, argv=argv, files=files,
                expected_outputs=[dict(path="photo.json", format="json",
                                       required_keys=["image_sha256", "manual_regions", "orange_regions_by_red_floor"],
                                       required_values=dict(hardware_commands=False, deployment_approved=False,
                                                            target=None))])
    run = run_experiment(spec, root)
    if run["status"] != "completed":
        return dict(status=run["status"], stderr=(root / "stderr.log").read_text()[-650:]), 1
    return dict(status="completed", directory=str(root), **read_json(root / "photo.json")), 0


if __name__ == "__main__":
    notes = read_json(Path(sys.argv[3])) if len(sys.argv) == 4 else None
    atomic_json(Path(os.environ["H4D_RUN_DIR"]) / "photo.json", inspect(Path(sys.argv[1]), sys.argv[2], notes))
