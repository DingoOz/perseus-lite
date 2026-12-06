"""Unit tests for terrain PathEstimator ported from simple_nav_plan_b."""

from __future__ import annotations

import numpy as np

from perseus_human_nav.terrain import PathEstimator


def test_path_estimator_steers_toward_smooth_trail():
    classes = [
        'Smooth Trail',
        'Rough Trail',
        'Small Vegetation',
        'Forest',
        'Sky',
        'Obstacle',
    ]
    est = PathEstimator(classes, ema_alpha=1.0)

    # Left half obstacle (5), right half smooth trail (0)
    mask = np.full((100, 160), 5, dtype=np.uint8)
    mask[:, 85:] = 0
    info = est.estimate(mask)
    assert info['blocked'] is False
    assert info['direction'] == 'RIGHT'
    assert info['angle_deg'] > 6.0


def test_path_estimator_reports_blocked_on_all_obstacle():
    classes = ['Smooth Trail', 'Obstacle']
    est = PathEstimator(classes, ema_alpha=1.0)
    mask = np.ones((100, 160), dtype=np.uint8)
    info = est.estimate(mask)
    assert info['blocked'] is True
    assert info['direction'] == 'BLOCKED'
