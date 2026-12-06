"""Unit tests for the pure helpers of human_nav_tui."""

from __future__ import annotations

from perseus_human_nav.human_nav_tui import (
    PRESETS,
    build_launch_argv,
    format_velocity_bar,
)


def test_build_launch_argv_contains_expected_args():
    argv = build_launch_argv(
        mode='follow',
        enable_cmd_vel=True,
        require_precursor=False,
        require_lidar=True,
        web_stream_port=8090,
    )
    assert argv[:4] == ['ros2', 'launch', 'perseus_human_nav', 'human_nav.launch.py']
    assert 'mode:=follow' in argv
    assert 'enable_cmd_vel:=True' in argv
    assert 'require_precursor:=False' in argv
    assert 'require_lidar:=True' in argv
    assert 'web_stream_port:=8090' in argv


def test_format_velocity_bar_direction_and_bounds():
    zero_bar = format_velocity_bar(0.0, 1.0, width=10)
    pos_bar = format_velocity_bar(0.8, 1.0, width=10)
    neg_bar = format_velocity_bar(-0.8, 1.0, width=10)
    assert '|' in zero_bar
    assert '>' in pos_bar and '<' not in pos_bar
    assert '<' in neg_bar and '>' not in neg_bar


def test_presets_have_valid_modes():
    assert set(PRESETS.keys()) == {'1', '2', '3', '4'}
    assert PRESETS['1']['enable_cmd_vel'] is False
    assert PRESETS['2']['mode'] == 'hand_control'
    assert PRESETS['3']['mode'] == 'follow'
    assert PRESETS['4']['mode'] == 'hybrid'
