"""Unit tests for mission state machine, smart waypoint give-up, and recorder."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from perseus_mission_planner.mission_core import (
    MissionPhase,
    MissionState,
    Waypoint,
    WaypointProgressMonitor,
    WaypointStatus,
    format_military_dtg,
    render_map_snapshot,
)


def test_progress_monitor_resets_when_moving() -> None:
    """Moving >= min_progress_m should keep action == CONTINUE."""
    mon = WaypointProgressMonitor(
        default_timeout_s=60.0,
        stuck_timeout_s=10.0,
        min_progress_m=0.15,
        max_retries=1,
    )
    wp = Waypoint(id=1, name='WP-01', x=5.0, y=0.0, timeout_s=60.0)
    mon.start_waypoint(wp, now=100.0, robot_xy=(0.0, 0.0))

    # Advance 0.3 m every 6 seconds -> never stuck
    assert mon.evaluate(106.0, (0.3, 0.0)).action == 'CONTINUE'
    assert mon.evaluate(112.0, (0.6, 0.0)).action == 'CONTINUE'
    assert mon.evaluate(118.0, (0.9, 0.0)).action == 'CONTINUE'


def test_progress_monitor_retry_then_skip_stuck() -> None:
    """Being stationary for stuck_timeout_s retries once, then gives up as SKIP_STUCK."""
    mon = WaypointProgressMonitor(
        default_timeout_s=90.0,
        stuck_timeout_s=12.0,
        min_progress_m=0.15,
        max_retries=1,
    )
    wp = Waypoint(id=1, name='WP-01', x=5.0, y=0.0, timeout_s=90.0)
    mon.start_waypoint(wp, now=10.0, robot_xy=(0.0, 0.0))

    # Not yet stuck at +11s
    assert mon.evaluate(21.0, (0.02, 0.0)).action == 'CONTINUE'
    # At +12.5s -> RETRY
    dec1 = mon.evaluate(22.5, (0.02, 0.0))
    assert dec1.action == 'RETRY'
    mon.note_retry(22.5, (0.02, 0.0))
    assert mon.attempts == 2

    # Still stuck 12.5s after retry -> SKIP_STUCK
    dec2 = mon.evaluate(35.0, (0.03, 0.0))
    assert dec2.action == 'SKIP_STUCK'
    assert 'stuck' in dec2.reason.lower()


def test_progress_monitor_hard_timeout() -> None:
    """Exceeding waypoint timeout triggers SKIP_TIMEOUT even if slowly moving."""
    mon = WaypointProgressMonitor(
        default_timeout_s=30.0,
        stuck_timeout_s=15.0,
        min_progress_m=0.10,
        max_retries=1,
    )
    wp = Waypoint(id=1, name='WP-01', x=10.0, y=0.0, timeout_s=25.0)
    mon.start_waypoint(wp, now=0.0, robot_xy=(0.0, 0.0))

    assert mon.evaluate(10.0, (1.0, 0.0)).action == 'CONTINUE'
    assert mon.evaluate(20.0, (2.0, 0.0)).action == 'CONTINUE'
    dec = mon.evaluate(25.1, (2.5, 0.0))
    assert dec.action == 'SKIP_TIMEOUT'


def test_mission_lifecycle_events_and_captures(tmp_path: Path) -> None:
    """Full mission lifecycle logs events, captures images, and saves mission_log.json."""
    state = MissionState(missions_dir=tmp_path)
    state.update_robot_pose(0.0, 0.0, 0.0)

    wp1 = state.add_waypoint(1.0, 0.0, 0.0)
    wp2 = state.add_waypoint(3.0, 2.0, 1.57)
    assert state.reorder_waypoint(wp2.id, -1)
    assert state.waypoints[0].id == wp2.id
    assert state.reorder_waypoint(wp2.id, 1)
    assert state.waypoints[0].id == wp1.id

    first = state.start_mission(mission_name='Alpha Patrol', now=100.0)
    assert first is not None and first.id == wp1.id
    assert state.phase == MissionPhase.EXECUTING
    assert state.mission_dir is not None

    # Record a human and an item capture
    dummy_img = np.full((120, 160, 3), (40, 80, 120), dtype=np.uint8)
    state.update_robot_pose(0.8, 0.1, 0.2)
    cap_h = state.record_capture(
        dummy_img, 'human', 'person', 0.91, (10, 10, 50, 90), now=105.0
    )
    cap_i = state.record_capture(
        dummy_img, 'item', 'backpack', 0.77, (60, 40, 90, 85), now=106.0
    )
    assert (state.mission_dir / cap_h.image_relpath).is_file()
    assert (state.mission_dir / cap_i.image_relpath).is_file()

    # Reach WP1, skip WP2 on timeout -> mission completes
    nxt = state.mark_waypoint_outcome(WaypointStatus.REACHED, 'Arrived', now=115.0)
    assert nxt is not None and nxt.id == wp2.id
    end = state.mark_waypoint_outcome(
        WaypointStatus.SKIPPED_TIMEOUT, 'Timeout', now=175.0
    )
    assert end is None
    assert state.phase == MissionPhase.COMPLETED

    log_path = state.mission_dir / 'mission_log.json'
    assert log_path.is_file()
    saved = json.loads(log_path.read_text(encoding='utf-8'))
    assert saved['waypoint_counts']['reached'] == 1
    assert saved['waypoint_counts']['skipped_timeout'] == 1
    assert len(saved['captures']) == 2
    assert len(saved['events']) >= 6

    events_jsonl = (
        (state.mission_dir / 'events.jsonl').read_text(encoding='utf-8').splitlines()
    )
    assert len(events_jsonl) == len(saved['events'])


def test_render_map_snapshot_and_dtg() -> None:
    """Map snapshot renders cleanly and military DTG format is valid."""
    grid = np.full((60, 80), -1, dtype=np.int8)
    grid[10:50, 10:70] = 0
    grid[10, 10:70] = 100
    wps = [Waypoint(id=1, name='WP-01', x=1.0, y=1.0, status=WaypointStatus.REACHED)]
    img = render_map_snapshot(
        grid_data=grid,
        resolution=0.05,
        origin_x=0.0,
        origin_y=0.0,
        trail=[(0.5, 0.5), (1.0, 1.0)],
        waypoints=wps,
        captures=[],
    )
    assert img.ndim == 3 and img.shape[2] == 3
    assert img.shape[0] > 60 and img.shape[1] > 80

    dtg = format_military_dtg('2026-12-06T17:12:00Z')
    assert dtg == '061712ZDEC26'
