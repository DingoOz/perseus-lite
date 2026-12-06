"""Unit tests for HumanNavController: hand controls, safe human following, and lidar safety."""

from __future__ import annotations

import math

from perseus_human_nav.controller import (
    ControllerConfig,
    HumanNavController,
    compute_forward_min_range,
    scan_to_base_xy,
)
from perseus_human_nav.pose_signals import HumanObservation


def _human(cx: float = 0.5, dist_m: float = 2.6) -> HumanObservation:
    return HumanObservation(
        index=0,
        center_x=cx,
        center_y=0.5,
        torso_height=0.22,
        bbox=(max(0.0, cx - 0.1), 0.2, min(1.0, cx + 0.1), 0.9),
        estimated_distance_m=dist_m,
        confidence=0.95,
    )


def _pose_result(
    active_command: str = 'NONE',
    nearest_human: HumanObservation | None = None,
    emergency_stop: bool = False,
    emergency_stop_command: str = 'NONE',
) -> dict:
    return {
        'active_command': active_command,
        'nearest_human': nearest_human,
        'emergency_stop': emergency_stop,
        'emergency_stop_command': emergency_stop_command,
    }


def test_hand_control_movement_instructions():
    ctrl = HumanNavController(
        ControllerConfig(
            mode='hand_control', hand_linear_speed=0.3, hand_angular_speed=0.5
        )
    )

    out = ctrl.step(_pose_result('MOVE OUT'), now=0.0)
    assert out.linear_x == 0.3
    assert out.angular_z == 0.0
    assert out.should_publish is True

    out = ctrl.step(_pose_result('FLANK LEFT'), now=0.1)
    assert out.linear_x == 0.0
    assert out.angular_z == 0.5

    out = ctrl.step(_pose_result('FLANK RIGHT'), now=0.2)
    assert out.linear_x == 0.0
    assert out.angular_z == -0.5

    out = ctrl.step(_pose_result('HALT'), now=0.3)
    assert out.linear_x == 0.0
    assert out.angular_z == 0.0
    assert out.active_mode == 'STOP'


def test_follow_mode_tracks_and_stops_safely():
    ctrl = HumanNavController(
        ControllerConfig(
            mode='follow',
            follow_target_distance_m=1.8,
            follow_min_distance_m=1.2,
            follow_distance_deadband_m=0.25,
            target_lost_timeout_sec=0.5,
        )
    )

    # Human at 3.0 m to the left of center -> move forward and turn left (+angular_z)
    out = ctrl.step(_pose_result(nearest_human=_human(cx=0.30, dist_m=3.0)), now=1.0)
    assert out.active_mode == 'FOLLOW'
    assert out.linear_x > 0.0
    assert out.angular_z > 0.0

    # Human too close (1.0 m) -> stop forward motion immediately
    ctrl.reset_follow_filter()
    out = ctrl.step(_pose_result(nearest_human=_human(cx=0.50, dist_m=1.0)), now=2.0)
    assert out.linear_x == 0.0
    assert out.status == 'FOLLOW_TOO_CLOSE'

    # Human lost beyond timeout -> full stop
    out = ctrl.step(_pose_result(nearest_human=None), now=3.0)
    assert out.linear_x == 0.0
    assert out.angular_z == 0.0
    assert out.status == 'FOLLOW_TARGET_LOST'


def test_hybrid_mode_switches_to_follow_and_emergency_stops():
    ctrl = HumanNavController(ControllerConfig(mode='hybrid'))

    # Start in hand control; FILE enters follow mode
    out = ctrl.step(
        _pose_result('FILE', nearest_human=_human(cx=0.5, dist_m=3.0)), now=0.0
    )
    assert ctrl.is_following is True
    assert out.active_mode == 'FOLLOW'
    assert out.linear_x > 0.0

    # Emergency stop (even without arming) halts and exits follow mode
    out = ctrl.step(
        _pose_result(
            'NONE',
            nearest_human=_human(cx=0.5, dist_m=3.0),
            emergency_stop=True,
            emergency_stop_command='FREEZE',
        ),
        now=0.2,
    )
    assert ctrl.is_following is False
    assert out.linear_x == 0.0
    assert out.angular_z == 0.0
    assert out.active_mode == 'STOP'


def test_lidar_safety_slows_and_stops_forward_motion():
    ctrl = HumanNavController(
        ControllerConfig(
            mode='hand_control',
            hand_linear_speed=0.4,
            safety_stop_distance_m=0.85,
            safety_slow_distance_m=1.50,
            require_lidar=True,
        )
    )

    # Clear ahead -> full speed
    out = ctrl.step(
        _pose_result('MOVE OUT'), now=0.0, lidar_min_range_m=2.5, lidar_age_sec=0.1
    )
    assert out.linear_x == 0.4
    assert out.lidar_status == 'OK'

    # Inside slow zone -> reduced speed
    out = ctrl.step(
        _pose_result('MOVE OUT'), now=0.1, lidar_min_range_m=1.175, lidar_age_sec=0.1
    )
    assert 0.15 < out.linear_x < 0.25
    assert out.lidar_status == 'SLOW'

    # Inside stop zone -> zero forward speed
    out = ctrl.step(
        _pose_result('MOVE OUT'), now=0.2, lidar_min_range_m=0.70, lidar_age_sec=0.1
    )
    assert out.linear_x == 0.0
    assert out.lidar_status == 'STOP'

    # Stale lidar when require_lidar=True -> blocked
    out = ctrl.step(
        _pose_result('MOVE OUT'), now=2.0, lidar_min_range_m=3.0, lidar_age_sec=2.5
    )
    assert out.linear_x == 0.0
    assert out.lidar_status == 'NO_SCAN_STOP'


def test_compute_forward_min_range_ignores_side_and_inf():
    # 360 rays from -pi to +pi at 1-degree increments
    n = 360
    angle_min = -math.pi
    angle_inc = 2.0 * math.pi / n
    ranges = [math.inf] * n
    # Put close obstacle at +90 deg (side, outside +/-35 deg cone)
    ranges[int((math.pi / 2.0 - angle_min) / angle_inc)] = 0.6
    # Put obstacle at +10 deg (inside forward cone)
    ranges[int((math.radians(10.0) - angle_min) / angle_inc)] = 1.25

    min_r = compute_forward_min_range(
        ranges,
        angle_min,
        angle_inc,
        range_min=0.5,
        range_max=12.0,
        sector_half_angle_deg=35.0,
    )
    assert min_r is not None
    assert abs(min_r - 1.25) < 1e-6


def test_scan_to_base_xy_flips_y_for_upside_down_lidar():
    # Single ray at +90 deg in lidar frame -> with rpy=(pi,0,0) this is -y (right) in base_link
    pts = scan_to_base_xy(
        [2.0],
        angle_min=math.pi / 2.0,
        angle_increment=0.1,
        range_min=0.5,
        range_max=12.0,
        upside_down=True,
    )
    assert len(pts) == 1
    assert abs(pts[0][0]) < 0.05
    assert abs(pts[0][1] - (-2.0)) < 0.05
