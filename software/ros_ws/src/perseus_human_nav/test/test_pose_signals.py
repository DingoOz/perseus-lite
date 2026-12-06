"""Unit tests for TC 3-21.60 pose/hand signals and nearest-human estimation."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

from perseus_human_nav.pose_signals import (
    PoseSignalTracker,
    select_nearest_human,
)


def _lm(x: float, y: float, z: float = 0.0, visibility: float = 1.0):
    return SimpleNamespace(x=x, y=y, z=z, visibility=visibility)


def _make_pose(
    cx: float = 0.5,
    sh_y: float = 0.35,
    torso_h: float = 0.28,
    l_wr: tuple[float, float, float] | None = None,
    r_wr: tuple[float, float, float] | None = None,
) -> list:
    lms = [_lm(cx, sh_y - 0.12) for _ in range(33)]
    half_sh = torso_h * 0.35
    lms[0] = _lm(cx, sh_y - 0.12)
    lms[11] = _lm(cx - half_sh, sh_y)
    lms[12] = _lm(cx + half_sh, sh_y)
    lms[13] = _lm(cx - half_sh - 0.05, sh_y + 0.10)
    lms[14] = _lm(cx + half_sh + 0.05, sh_y + 0.10)
    lms[15] = _lm(*(l_wr or (cx - half_sh - 0.05, sh_y + 0.22, 0.0)))
    lms[16] = _lm(*(r_wr or (cx + half_sh + 0.05, sh_y + 0.22, 0.0)))
    lms[23] = _lm(cx - half_sh * 0.8, sh_y + torso_h)
    lms[24] = _lm(cx + half_sh * 0.8, sh_y + torso_h)
    return lms


def _make_pointing_hand(z_tip: float = -0.10) -> list:
    hlm = [_lm(0.5, 0.5, 0.0) for _ in range(21)]
    hlm[5] = _lm(0.5, 0.5, -0.02)
    hlm[8] = _lm(0.5, 0.4, z_tip)
    hlm[12] = _lm(0.55, 0.5, 0.0)
    hlm[16] = _lm(0.60, 0.5, 0.0)
    return hlm


def _gesture(name: str, score: float = 0.9):
    return [SimpleNamespace(category_name=name, score=score)]


def test_select_nearest_human_picks_largest_torso():
    far_person = _make_pose(cx=0.25, sh_y=0.35, torso_h=0.14)
    near_person = _make_pose(cx=0.70, sh_y=0.25, torso_h=0.35)
    mid_person = _make_pose(cx=0.50, sh_y=0.30, torso_h=0.22)

    nearest, all_obs = select_nearest_human([far_person, near_person, mid_person])
    assert nearest is not None
    assert len(all_obs) == 3
    assert nearest.index == 1
    assert abs(nearest.center_x - 0.70) < 0.05
    assert nearest.estimated_distance_m < all_obs[0].estimated_distance_m
    assert nearest.estimated_distance_m < all_obs[2].estimated_distance_m


def test_precursor_arming_and_hand_command():
    tracker = PoseSignalTracker(
        Path('.'),
        require_precursor=True,
        precursor_hold_sec=0.5,
        arm_timeout_sec=5.0,
        min_votes=3,
        _skip_model_load=True,
    )
    pose = _make_pose()
    pointing_hand = _make_pointing_hand(z_tip=-0.12)

    # Idle before precursor
    st = tracker._update_arming_and_command(pose, [], [], now=0.0)
    assert st['arm_state'] == 'IDLE'
    assert st['active_command'] == 'NONE'

    # Hold pointing at camera -> ARMING -> ARMED
    st = tracker._update_arming_and_command(pose, [pointing_hand], [], now=1.0)
    assert st['arm_state'] == 'ARMING'
    st = tracker._update_arming_and_command(pose, [pointing_hand], [], now=1.6)
    assert st['arm_state'] == 'ARMED'

    # Show Thumb_Up for 3 frames -> MOVE OUT
    for i in range(3):
        st = tracker._update_arming_and_command(
            pose, [], [_gesture('Thumb_Up')], now=2.0 + 0.1 * i
        )
    assert st['active_command'] == 'MOVE OUT'


def test_emergency_stop_triggers_even_when_idle():
    tracker = PoseSignalTracker(
        Path('.'),
        require_precursor=True,
        min_votes=3,
        _skip_model_load=True,
    )
    pose = _make_pose()
    for i in range(3):
        st = tracker._update_arming_and_command(
            pose, [], [_gesture('Closed_Fist')], now=0.1 * i
        )
    assert st['arm_state'] == 'IDLE'
    assert st['active_command'] == 'NONE'
    assert st['emergency_stop'] is True
    assert st['emergency_stop_command'] == 'FREEZE'


def test_arm_signals_flank_and_halt():
    tracker = PoseSignalTracker(
        Path('.'),
        require_precursor=False,
        min_votes=2,
        _skip_model_load=True,
    )
    # Single arm extended to the left
    flank_left_pose = _make_pose(l_wr=(0.15, 0.35, 0.0))
    for i in range(2):
        st = tracker._update_arming_and_command(flank_left_pose, [], [], now=0.1 * i)
    assert st['active_command'] == 'FLANK LEFT'

    # Both arms raised above shoulders -> HALT
    halt_pose = _make_pose(l_wr=(0.40, 0.15, 0.0), r_wr=(0.60, 0.15, 0.0))
    for i in range(3):
        st = tracker._update_arming_and_command(halt_pose, [], [], now=1.0 + 0.1 * i)
    assert st['active_command'] == 'HALT'
