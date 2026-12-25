import copy
import json
import unittest
from unittest.mock import patch
import numpy as np
from harness.io import atomic_json, file_record, read_json
from harness.physics_gate import authorize
from harness.temporal import trajectory_metrics, replay_metrics
from harness.runner import run_experiment
from test_physics_gate import GateFixture


class TemporalMetricsTests(unittest.TestCase):
    def test_top_ten_keeps_stable_ties_and_flat_point_indices(self):
        p = np.zeros((3, 2, 12, 3))
        p[1, ..., 0] = 1
        p.reshape(3, 24, 3)[1, [1, 7, 20], 0] = 2
        result = trajectory_metrics([0, 1, 2], p)
        self.assertEqual(result['worst_deviations'], [
            {'time_s': 1., 'flat_point_index': j, 'deviation_m': 2. if j in (1, 7, 20) else 1.}
            for j in (1, 7, 20, 0, 2, 3, 4, 5, 6, 8)])

    def test_selection_matches_full_sort_for_uneven_multiaxis_tracks(self):
        rng = np.random.default_rng(229)
        times = np.cumsum(rng.uniform(.01, .1, 31))
        positions = rng.normal(scale=.01, size=(31, 2, 5, 3))
        for masked in (False, True):
            with self.subTest(masked=masked):
                valid = rng.random(positions.shape[:-1]) > .2 if masked else None
                points = positions.copy()
                if masked:
                    points[~valid] = np.nan
                result = trajectory_metrics(times, points, valid)
                # Compare the changed selector against its pre-optimization behavior.
                with patch('harness.temporal.heapq.nlargest', side_effect=lambda n, items, key:
                           sorted(items, key=key, reverse=True)[:n]):
                    expected = trajectory_metrics(times, points, valid)
                self.assertEqual(result, expected)

    def test_all_invalid_tracks_have_no_worst_deviations(self):
        result = trajectory_metrics([0, .2, .5, .9], np.full((4, 2, 3, 3), np.nan),
                                    np.zeros((4, 2, 3), dtype=bool))
        self.assertEqual(result['worst_deviations'], [])
        self.assertEqual(result['valid_point_samples'], 0)
        for metric in ('step_m', 'speed_m_s', 'acceleration_m_s2',
                       'neighbor_interpolation_deviation_m'):
            self.assertEqual(result[metric], {'count': 0, 'p50': None, 'p95': None, 'max': None})

    def test_overflowed_residuals_preserve_original_sort_order(self):
        rng = np.random.default_rng(774)
        times = np.arange(7, dtype=float)
        points = rng.choice([-1e308, 0., 1e308], size=(7, 12, 3))
        with np.errstate(all='ignore'):
            residual = np.linalg.norm(points[1:-1] - (points[:-2] + (points[2:] - points[:-2]) / 2),
                                      axis=-1)
            self.assertFalse(np.isfinite(residual).all())
            locations = np.argwhere(np.ones(residual.shape, dtype=bool)).tolist()
            worst = sorted(locations, key=lambda ij: residual[tuple(ij)], reverse=True)[:10]
            expected = [{'time_s': float(times[i + 1]), 'flat_point_index': j,
                         'deviation_m': float(residual[i, j])} for i, j in worst]
            with patch('harness.temporal.heapq.nlargest', side_effect=AssertionError('Expected full-sort fallback')):
                result = trajectory_metrics(times, points)
        # NaN does not compare equal to itself; serialization retains the legacy values/order.
        self.assertEqual(json.dumps(result['worst_deviations']), json.dumps(expected))

    def test_uneven_constant_velocity_is_not_jitter(self):
        t = np.array([0, .07, .18, .2, .5])
        p = t[:, None, None] * np.array([[[1., 2., 0.]]])
        result = trajectory_metrics(t, p)
        self.assertLess(result['neighbor_interpolation_deviation_m']['max'], 1e-14)
        self.assertLess(result['acceleration_m_s2']['max'], 1e-12)
        self.assertAlmostEqual(result['speed_m_s']['p50'], np.sqrt(5))

    def test_alternating_motion_is_measured_without_a_noise_verdict(self):
        t = np.arange(7) * .1
        p = np.zeros((7, 1, 3)); p[:, 0, 0] = .01 * (-1.) ** np.arange(7)
        result = trajectory_metrics(t, p)
        self.assertAlmostEqual(result['neighbor_interpolation_deviation_m']['p50'], .02)
        self.assertAlmostEqual(result['acceleration_m_s2']['p50'], 4.)
        self.assertNotIn('status', result)

    def test_invalid_identity_gap_is_not_interpolated(self):
        t = np.arange(5, dtype=float)
        p = np.zeros((5, 1, 3)); p[2] = np.nan
        valid = np.ones((5, 1), bool); valid[2] = False
        result = trajectory_metrics(t, p, valid)
        self.assertEqual(result['step_m']['count'], 2)
        self.assertEqual(result['acceleration_m_s2']['count'], 0)
        self.assertIsNone(result['acceleration_m_s2']['max'])

    def test_bad_times_and_unmasked_nan_are_rejected(self):
        for times in ([0, 0, 1], [0, 2, 1], [0, 1, float('nan')]):
            with self.assertRaises(ValueError):
                trajectory_metrics(times, np.zeros((3, 1, 3)))
        with self.assertRaises(ValueError):
            trajectory_metrics([0, 1, 2], np.full((3, 1, 3), np.nan))

    def test_repeated_playback_is_reported_separately(self):
        result = replay_metrics([0, .1, .2], np.arange(7) / 30, [0, 0, 1, 1, 1, 2, 2])
        self.assertEqual(result['repeated_frames'], 4)
        self.assertEqual(result['maximum_held_frames'], 3)
        self.assertAlmostEqual(result['mean_output_rate_hz'], 30)
        with self.assertRaises(ValueError):
            replay_metrics([0, .1, .2], [0, .1, .2], [0, 2, 1])


class TemporalGateTests(GateFixture, unittest.TestCase):
    def test_boolean_only_cannot_launch_adopt_or_freeze(self):
        frozen = self.candidate()
        p = self.ws.root / 'prerequisites/target_4d.json'
        receipt = read_json(p); receipt.pop('temporal_review'); atomic_json(p, receipt)
        with self.assertRaisesRegex(ValueError, 'Missing structured temporal'):
            run_experiment(self.spec('physics_fit'), self.root / 'not_launched')
        self.assertFalse((self.root / 'not_launched').exists())
        with self.assertRaisesRegex(ValueError, 'Missing structured temporal'):
            self.ws.adopt('fit1', 'working')
        with self.assertRaisesRegex(ValueError, 'Missing structured temporal'):
            self.ws.freeze_physics(frozen)

    def test_incomplete_stale_and_unbound_reviews_are_rejected(self):
        self.policy()
        p = self.ws.root / 'prerequisites/target_4d.json'
        receipt = read_json(p)
        rpath = receipt['temporal_review']['path']
        original = read_json(rpath)
        for case in ('jitter', 'scope', 'video', 'sampling', 'metrics', 'visual', 'check'):
            with self.subTest(case=case):
                r = copy.deepcopy(original)
                if case == 'jitter': r['unresolved_issues'] = ['visible oscillation']
                if case == 'scope': r['window_s'] = [2, 3]
                if case == 'video': r['replay']['sha256'] = '0' * 64
                if case == 'sampling': r['sampling']['mean_state_rate_hz'] = 0
                if case == 'metrics': r['metrics'] = []
                if case == 'visual': r['visual_evidence'] = []
                if case == 'check': r['checks']['residual_jitter_acceptable'] = False
                atomic_json(rpath, r)
                receipt['temporal_review'] = file_record(rpath); atomic_json(p, receipt)
                with self.assertRaisesRegex(ValueError, 'TEMPORAL_REVIEW'):
                    authorize(self.spec('physics_fit'))

    def test_changed_temporal_evidence_invalidates_run(self):
        self.policy()
        path = self.root / 'synthetic_temporal_metrics.json'
        self.worker.write_text(
            "import os\nfrom pathlib import Path\nfrom harness.io import atomic_json\n"
            f"atomic_json({str(path)!r}, {{'altered': True}})\n"
            "atomic_json(Path(os.environ['H4D_RUN_DIR'])/'result.json', {'ok': True})\n")
        result = run_experiment(self.spec('physics_fit'), self.root / 'changed_evidence')
        self.assertEqual(result['status'], 'invalid_output_or_identity')
        self.assertIn('Artifact changed', str(result['errors']))
