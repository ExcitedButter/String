"""Render the concealed listening view once and the verification view for each case."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from String_World import paths


def mux(video, audio, output, pad):
    filters = []
    if pad:
        seconds = subprocess.check_output(
            ['ffprobe', '-v', 'error', '-select_streams', 'v:0', '-show_entries',
             'stream=duration', '-of', 'csv=p=0', video], text=True).strip()
        filters = ['-af', f'apad=whole_dur={seconds}']
    subprocess.run(['ffmpeg', '-nostdin', '-y', '-loglevel', 'error', '-i', video, '-i', audio,
                    '-map', '0:v:0', '-map', '1:a:0', '-c:v', 'copy', *filters,
                    '-c:a', 'aac', '-b:a', '192k', output], check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('task', choices=('tabledrop', 'clutter', 'selfdrop'))
    parser.add_argument('--robot', action='store_true', help='selfdrop with the visual robot')
    args = parser.parse_args()
    clutter = args.task == 'clutter'
    selfdrop = args.task == 'selfdrop'
    if args.robot and not selfdrop:
        parser.error('--robot requires selfdrop')
    task = Path(paths.AUDIO) / args.task
    base = Path(paths.OUT) / args.task
    renderer = Path(__file__).resolve().parent / 'scenes' / (args.task + '.py')
    names = paths.scene_names(task, 'acc_*.json' if clutter else 'drop_*_s*.json')
    # The original selfdrop comparison uses two audio mixes with the same pictures.
    mixes = [('out', 'out')]
    if selfdrop:
        mixes = [('out_phys', 'out_robot')] if args.robot else [('out_phys', 'out_phys'), ('out', 'out')]
        names = [n for n in names if (base/'out_phys'/f'{n}.wav').is_file()]
    if not names:
        parser.error(f'No cases with matching inputs in {base}')
    for source, destination in mixes:
        for name in names:
            track = base / source / f'{name}.wav'
            if not track.is_file():
                parser.error(f'Missing sound track {track}')
        (base / destination).mkdir(exist_ok=True, parents=True)
    reference = 'acc_LFR' if clutter else 'drop_left_s0'
    if reference not in names:
        reference = names[0]
    selected = os.getenv('CUDA_VISIBLE_DEVICES', '').replace(',', ' ').split()
    if selfdrop and not selected:
        selected = os.getenv('GPUS', '1 2').split()
    devices = selected or [str(i) for i in range(1, 7 if clutter else 8)]
    front_device = '7' if clutter and not selected else devices[0]
    jobs = int(os.getenv('JOBS', '4' if selfdrop else str(len(devices))))

    def render(name, view, gpu, output):
        cmd = [os.getenv('SW_PY') or sys.executable, renderer, name,
               '--view', view, '--gpu', gpu, '--out', output]
        if args.robot:
            cmd.append('--robot')
        if view == 'top':
            cmd.extend(['--label', name])
        subprocess.run(cmd, check=True)

    with tempfile.TemporaryDirectory(dir=base, prefix='views-') as work:
        front = Path(work) / 'front.mp4'
        render(reference, 'front', front_device, front)

        def pair(index_name):
            index, name = index_name
            check = Path(work) / f'{name}.mp4'
            render(name, 'verify' if clutter else 'top', devices[index % len(devices)], check)
            for source, destination in mixes:
                for view, video in [('front', front), ('verify', check)]:
                    movie = Path(work) / f'{name}_{view}.mp4'
                    mux(video, base/source/f'{name}.wav', movie, selfdrop)
                    movie.replace(base / destination / movie.name)
            check.unlink()

        with ThreadPoolExecutor(max_workers=jobs) as pool:
            list(pool.map(pair, enumerate(names)))
    if args.robot:
        shutil.copyfile(base/'out_phys/labels.json', base/'out_robot/labels.json')


if __name__ == '__main__':
    main()
