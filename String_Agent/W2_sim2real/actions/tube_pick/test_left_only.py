"""Synthetic evidence only. No camera recordings, controller or network access."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import review


def reports(mode=0, monitored=True):
    rows = []
    for sample in (1, 2, 3):
        diagnostics = dict(mode_flags_agree=True, is_reduced_mode=True)
        if monitored:
            diagnostics['tool_monitor_raw'] = {'state': 1}
        rows.append(dict(
            received_ns=sample * 200_000_000, axes=6, robot_type=9,
            joints_rad=[0.0]*6, mode=mode, state=2, cmd_num=0,
            error_code=0, warn_code=0, diagnostics=diagnostics,
            collision_tool_type=1, self_collision_detection=True,
            collision_sensitivity=3, tcp_payload_kg=0.2,
            tcp_offset_mm_rad=[0., 0., 50., 0., 0., 0.],
            tcp_center_of_mass_raw=[0., 0., 20.]))
    return rows


def capture(**arms):
    return dict(hardware_commands=False, port=30002, reports_per_arm=3, arms=arms)


def scene():
    return dict(rack_regions={k: dict(total=6, detections=6) for k in 'abd'},
                main_view_loops=[dict(repeat_frames=6)])


class LeftOnly(unittest.TestCase):
    def assert_left_hold(self, result):
        self.assertEqual(set(result['roles']), {'left'})
        self.assertNotIn('different_controller_modes', result['issues'])
        self.assertFalse(any(k.startswith('right.') for k in result['issues']))
        self.assertEqual(result['decision'], 'HOLD')
        self.assertIsNone(result['selected_tube'])
        self.assertIs(result['hardware_commands'], False)
        self.assertIs(result['deployment_approved'], False)

    def test_default_scope_matches_explicit_left(self):
        data = capture(left=reports())
        arms = review.arm_summary(data)
        self.assertEqual(set(arms), {'left'})
        self.assertEqual(arms, review.arm_summary(data, scope='left'))
        self.assertEqual(arms['left']['frames'], 3)
        result = review.decide(scene(), arms, {})
        self.assertEqual(result, review.decide(scene(), arms, {}, scope='left'))
        self.assert_left_hold(result)

    def test_missing_left_never_substitutes_right(self):
        for data in (capture(), capture(right=reports())):
            with self.subTest(keys=list(data['arms'])):
                with self.assertRaises(ValueError):
                    review.arm_summary(data)
                with self.assertRaises(ValueError):
                    review.arm_summary(data, scope='left')

    def test_empty_or_truncated_left_capture(self):
        for left in ([], reports()[:1], reports()[:2]):
            with self.subTest(count=len(left)):
                with self.assertRaises(ValueError):
                    review.arm_summary(capture(left=left, right=reports()))

    def test_corrupt_right_archive_cannot_affect_left(self):
        baseline = review.arm_summary(capture(left=reports()))
        for right in (None, [], [{'invalid': 1}], 'unexpected'):
            with self.subTest(right=right):
                summary = review.arm_summary(capture(left=reports(), right=right))
                self.assertEqual(summary, baseline)
                self.assert_left_hold(review.decide(scene(), summary, {}))

    def test_left_decision_ignores_right_even_in_mixed_summaries(self):
        left = review.arm_summary(capture(left=reports()))
        baseline = review.decide(scene(), left, {})
        for right in (None, {'last': {'mode': 1}, 'issues': ['not_ready']}):
            mixed = dict(left, right=right)
            result = review.decide(scene(), mixed, {}, scope='left')
            self.assertEqual(result, baseline)
            self.assert_left_hold(result)

    def test_missing_left_tool_feedback_is_visible(self):
        arms = review.arm_summary(capture(left=reports(monitored=False), right=reports()))
        self.assertIn('missing_tool_monitor', arms['left']['issues'])
        result = review.decide(scene(), arms, {})
        self.assertIn('left.missing_tool_monitor', result['issues'])
        self.assert_left_hold(result)

    def test_explicit_dual_keeps_original_checks(self):
        with self.assertRaises(ValueError):
            review.arm_summary(capture(left=reports()), scope='dual')
        both = capture(left=reports(), right=reports(mode=1, monitored=False))
        summary = review.arm_summary(both, scope='dual')
        self.assertEqual(set(summary), {'left', 'right'})
        result = review.decide(scene(), summary, {}, scope='dual')
        self.assertEqual(set(result['roles']), {'left', 'right'})
        self.assertIn('different_controller_modes', result['issues'])
        self.assertIn('right.missing_tool_monitor', result['issues'])
        self.assertEqual(result['decision'], 'HOLD')
        self.assertFalse(result['hardware_commands'] or result['deployment_approved'])
        self.assert_left_hold(review.decide(scene(), summary, {}))

    def test_active_or_non_report_source_is_rejected(self):
        for changed in ({'hardware_commands': True}, {'port': 502}):
            with self.assertRaises(ValueError):
                review.arm_summary(dict(capture(left=reports()), **changed))


if __name__ == '__main__':
    unittest.main()
