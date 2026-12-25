"""Synthetic camera and CLI checks with no dependency on a capture workspace."""
import json
import os
from pathlib import Path
import subprocess
import sys
import unittest

import numpy as np

from harness.camera import project_landmarks
from harness.reference_alignment import reference_alignment

ROOT = Path(__file__).resolve().parents[2]


def args():
    return json.loads((ROOT / 'harness/examples/project_landmarks.json').read_text())['arguments']


class CameraTests(unittest.TestCase):
    def test_static_calibration_and_masks(self):
        r = project_landmarks(**args())
        self.assertEqual(r['counts'], {'occluded': 1, 'unobserved': 1, 'projected': 4})
        self.assertEqual(r['projected_px'], [[[320., 180.], [332.5, 192.5]],
                                            [[332.5, 180.], None], [[345., 180.], None]])
        self.assertEqual(r['time_s'], [0., .04, .087])
        r = reference_alignment(r['time_s'], r['landmarks'],
                                [None, [[333., 180.], [350., 190.]], None], r['projected_px'])
        self.assertEqual(r['landmarks']['centre']['position_error_px']['max'], .5)
        self.assertEqual(r['landmarks']['corner']['missing_projection'], 1)

    def test_moving_camera_and_changing_intrinsics(self):
        record = args()
        cam = np.repeat(np.array(record['camera_from_world'])[None], 3, axis=0)
        lens = np.repeat(np.array(record['intrinsics_px'])[None], 3, axis=0)
        cam[0, 0, 3] = .02
        cam[1, :2, :2] = [[0., -1.], [1., 0.]]
        lens[1, 1, 1] = 200
        lens[1, 0, 1] = 40
        lens[2, 0, 2] = 300
        r = project_landmarks(**{**record, 'camera_from_world': cam, 'intrinsics_px': lens})
        self.assertEqual([row[0] for row in r['projected_px']], [[345., 180.], [321., 185.], [325., 180.]])

    def test_distortion_order(self):
        record = args()
        record['world_m'][0][0] = [.2, 0., 0.]
        record['distortion'] = [[.1, .01, .03, .02, -.03], [0.]*5, [0.]*5]
        r = project_landmarks(**record)
        u, v = r['projected_px'][0][0]
        self.assertAlmostEqual(u, 320+250*(1+.1/4+.01/16-.03/64)+500*.02*.75)
        self.assertAlmostEqual(v, 180+500*.03*.25)
        self.assertEqual(r['projected_px'][1][0], [332.5, 180.])

    def test_missing_does_not_become_an_origin(self):
        record = args()
        record['world_m'] = [None, [[0., 0., -.4], [1., 1., -.4]], [[0., 0., -.9], [0., 1., 0.]]]
        r = project_landmarks(**record)
        self.assertEqual(r['counts'], {'unobserved': 2, 'occluded': 1, 'outside': 1, 'behind_or_on_plane': 2})
        self.assertEqual(r['projected_px'], [[None, None]]*3)

    def test_invalid_observations(self):
        record = args()
        for k, v in (('time_s', [0., .12, .12]), ('landmarks', ['a', 'a']),
                     ('camera_from_world', np.diag([1., 1., -1., 1.])),
                     ('camera_from_world', np.eye(3)), ('intrinsics_px', np.zeros((3, 3))),
                     ('image_size', [100, 0]), ('visible', [[1, 0]]*3),
                     ('visible', [True, False]), ('world_m', [[None]]*3),
                     ('world_m', [None, None, [[0., 0., np.nan], None]]),
                     ('distortion', [0.]*4), ('distortion', [0., 0., np.inf, 0., 0.])):
            with self.subTest(k=k), self.assertRaises(ValueError):
                project_landmarks(**{**record, k: v})

    def test_real_cli_entry_points(self):
        for name in ('utra550_motion', 'utra550_reach', 'reference_alignment', 'project_landmarks'):
            with self.subTest(name=name):
                p = subprocess.run(['bash', 'harness.sh', 'query', name, f'harness/examples/{name}.json'],
                                   cwd=ROOT, capture_output=True, text=True,
                                   env={**os.environ, 'H4D_PYTHON': sys.executable})
                self.assertEqual(p.returncode, 0, p.stderr)
                r = json.loads(p.stdout)
                self.assertEqual((r['query'], r['status']), (name, 'computed'))
                self.assertEqual(r['provenance']['kind'], 'synthetic')


if __name__ == '__main__':
    unittest.main()
