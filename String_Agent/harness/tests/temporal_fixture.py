"""Analytic temporal evidence for control-flow tests, never real-video acceptance."""
from harness.io import atomic_json, file_record
from harness.temporal import REVIEW_CHECKS, trajectory_metrics


def make_review(root, receipt, geometry, replay):
    lo, hi = receipt['window_s']
    times = [lo, (lo + hi) / 2, hi]
    metrics = root / 'synthetic_temporal_metrics.json'
    atomic_json(metrics, trajectory_metrics(times, [[t, 0, 0] for t in times]))
    report = {k: receipt[k] for k in ('task_revision', 'pipeline_digest', 'dataset', 'window_s')}
    report.update(schema_version=1, status='PASS', assessment='Analytic constant velocity synthetic fixture',
                  checks=dict.fromkeys(REVIEW_CHECKS, True), geometry=geometry, replay=replay,
                  metrics=[file_record(metrics)], visual_evidence=[replay], unresolved_issues=[],
                  sampling=dict(state_count=3, output_frames=3, mean_state_rate_hz=2 / (hi - lo),
                                mean_output_rate_hz=2 / (hi - lo), maximum_gap_s=(hi - lo) / 2,
                                repeated_frame_fraction=0, interpolation='analytic fixture'))
    path = root / 'synthetic_temporal_review.json'
    atomic_json(path, report)
    return file_record(path)
