"""Run fresh FEM scenes or checkpointed segments in a single CUDA process."""
import argparse
import atexit
import json
import os
from pathlib import Path
import subprocess
import threading


class SegmentDriver:
    """Keep CUDA loaded. Every command still enters the native file runner anew."""

    def __init__(self, solver, cwd):
        self.binary = Path(solver).with_name("cs_segments")
        self.cwd = cwd
        self.process = None
        atexit.register(self.close)

    def close(self):
        process, self.process = self.process, None
        if process is not None:
            try:
                process.stdin.close()
            except BrokenPipeError:
                pass
            process.stdout.close()
            process.wait()

    def run(self, config, log, timeout=None):
        path = str(Path(config).absolute())
        if "\n" in path or "\r" in path:
            raise ValueError("A segment path must occupy one line")
        if self.process is None:
            self.process = subprocess.Popen(
                [self.binary], cwd=self.cwd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, text=True, errors="replace", bufsize=1)
        child = self.process
        expired = threading.Event()

        def stop():
            expired.set()
            child.kill()

        timer = threading.Timer(timeout, stop) if timeout is not None else None
        if timer:
            timer.start()
        code = None
        try:
            child.stdin.write(path + "\n")
            child.stdin.flush()
            for line in child.stdout:
                if line.startswith("STRING_SEGMENT_EXIT "):
                    code = int(line.split()[1])
                    break
                log.write(line)
        finally:
            if timer:
                timer.cancel()
                timer.join()
            if code != 0 or expired.is_set():
                self.close()
        if expired.is_set():
            raise subprocess.TimeoutExpired([str(self.binary), path], timeout)
        if code is None:
            raise RuntimeError(f"FEM worker exited without completing {path} (exit {child.returncode})")
        return code


def batch(work, configs, logs, count, solver):
    """Run independent generated configs, keeping each simulation and log separate."""
    fem = Path(__file__).resolve().parents[2] / "solvers/FEM"
    work = work.resolve()
    root, target = (work / configs).resolve(), (work / logs).resolve()
    if (work.is_relative_to(fem.parents[2]) or not root.is_relative_to(work)
            or not target.is_relative_to(work) or (work / "fem").is_symlink()):
        raise ValueError("The FEM queue needs an external, isolated run directory")
    jobs = sorted(root.glob("*.json"))
    if count <= 0 or len(jobs) != count:
        raise ValueError(f"Found {len(jobs)} configurations, expected {count}")
    outputs = set()
    for config in jobs:
        if config.is_symlink():
            raise ValueError("Use a regular configuration file")
        scene = json.loads(config.read_text())
        folder = Path(scene["simulation"]["output_dir"])
        if (not folder.is_absolute() or folder.resolve().parent != work / "fem"
                or folder.exists() or folder.is_symlink() or folder.resolve() in outputs):
            raise ValueError(f"Missing, duplicate or reused simulation directory {folder}")
        outputs.add(folder.resolve())
    (work / "fem").mkdir(exist_ok=True)
    target.mkdir(exist_ok=True, parents=True)
    driver = SegmentDriver(solver, fem)
    try:
        for config in jobs:
            log = target / (config.stem + ".sim.log")
            print(f"Solving {config.name}", flush=True)
            with log.open("x") as output:
                status = driver.run(config, output)
            if status:
                raise RuntimeError(f"FEM exited with {status} on {config.name}. See {log}")
    finally:
        driver.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("configs", type=Path)
    parser.add_argument("logs", type=Path)
    parser.add_argument("count", type=int)
    args = parser.parse_args()
    batch(Path(os.environ["SW_OUT"]), args.configs, args.logs, args.count, os.environ["SW_CS_RUN"])
