"""Pure-Python mission state machine, smart waypoint give-up monitor, and recorder."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from enum import Enum
import json
import math
from pathlib import Path
import re
import threading
import time
from typing import Any

import cv2
import numpy as np


class MissionPhase(str, Enum):
    """High-level lifecycle phases of a recon mission."""

    MAPPING = 'MAPPING'
    PLANNING = 'PLANNING'
    EXECUTING = 'EXECUTING'
    PAUSED = 'PAUSED'
    GENERATING_AAR = 'GENERATING_AAR'
    COMPLETED = 'COMPLETED'
    ABORTED = 'ABORTED'


class WaypointStatus(str, Enum):
    """Execution outcome for a single planned waypoint."""

    PENDING = 'PENDING'
    ACTIVE = 'ACTIVE'
    REACHED = 'REACHED'
    SKIPPED_TIMEOUT = 'SKIPPED_TIMEOUT'
    SKIPPED_STUCK = 'SKIPPED_STUCK'
    SKIPPED_MANUAL = 'SKIPPED_MANUAL'
    FAILED = 'FAILED'
    CANCELLED = 'CANCELLED'


@dataclass
class RobotPose:
    """2D robot pose in the map frame."""

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    valid: bool = False

    def to_dict(self) -> dict[str, Any]:
        """Serialize pose to a plain JSON-safe dictionary."""
        return {
            'x': round(float(self.x), 3),
            'y': round(float(self.y), 3),
            'yaw': round(float(self.yaw), 3),
            'valid': bool(self.valid),
        }


@dataclass
class Waypoint:
    """Single 2D navigation waypoint in the map frame."""

    id: int
    name: str
    x: float
    y: float
    yaw: float = 0.0
    timeout_s: float = 60.0
    status: WaypointStatus = WaypointStatus.PENDING
    attempts: int = 0
    started_at: str = ''
    finished_at: str = ''
    duration_s: float = 0.0
    reason: str = ''

    def to_dict(self) -> dict[str, Any]:
        """Serialize waypoint to a plain JSON-safe dictionary."""
        return {
            'id': int(self.id),
            'name': str(self.name),
            'x': round(float(self.x), 3),
            'y': round(float(self.y), 3),
            'yaw': round(float(self.yaw), 3),
            'timeout_s': float(self.timeout_s),
            'status': self.status.value,
            'attempts': int(self.attempts),
            'started_at': self.started_at,
            'finished_at': self.finished_at,
            'duration_s': round(float(self.duration_s), 2),
            'reason': self.reason,
        }


@dataclass
class MissionEvent:
    """Single chronological event entry in the mission log."""

    seq: int
    timestamp_iso: str
    elapsed_s: float
    event_type: str
    message: str
    robot_pose: dict[str, Any] = field(default_factory=dict)
    details: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        """Serialize event to a plain dictionary."""
        return asdict(self)


@dataclass
class CaptureRecord:
    """Captured ISR sighting (human or YOLO item of interest)."""

    capture_id: int
    timestamp_iso: str
    elapsed_s: float
    category: str  # 'human' or 'item'
    label: str
    confidence: float
    robot_x: float
    robot_y: float
    robot_yaw: float
    image_relpath: str
    bbox_px: tuple[int, int, int, int] = (0, 0, 0, 0)
    waypoint_name: str = ''

    def to_dict(self) -> dict[str, Any]:
        """Serialize capture record to a plain dictionary."""
        return {
            'capture_id': int(self.capture_id),
            'timestamp_iso': self.timestamp_iso,
            'elapsed_s': round(float(self.elapsed_s), 2),
            'category': self.category,
            'label': self.label,
            'confidence': round(float(self.confidence), 3),
            'robot_x': round(float(self.robot_x), 3),
            'robot_y': round(float(self.robot_y), 3),
            'robot_yaw': round(float(self.robot_yaw), 3),
            'image_relpath': self.image_relpath,
            'bbox_px': list(self.bbox_px),
            'waypoint_name': self.waypoint_name,
        }


@dataclass(frozen=True)
class ProgressDecision:
    """Decision returned by WaypointProgressMonitor.evaluate()."""

    action: str  # 'CONTINUE', 'RETRY', 'SKIP_TIMEOUT', 'SKIP_STUCK'
    reason: str = ''
    elapsed_s: float = 0.0
    stalled_s: float = 0.0
    distance_remaining_m: float = 0.0


def utc_now_iso() -> str:
    """Return current UTC timestamp in ISO-8601 format."""
    return datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')


def format_military_dtg(iso_timestamp: str | None = None) -> str:
    """Format a UTC timestamp as a US military Date-Time Group (DDHHMMZMONYY)."""
    if iso_timestamp:
        try:
            dt = datetime.strptime(iso_timestamp, '%Y-%m-%dT%H:%M:%SZ').replace(
                tzinfo=timezone.utc
            )
        except ValueError:
            dt = datetime.now(timezone.utc)
    else:
        dt = datetime.now(timezone.utc)
    return dt.strftime('%d%H%MZ%b%y').upper()


def sanitize_slug(text: str, fallback: str = 'mission') -> str:
    """Convert arbitrary user text into a safe filesystem slug."""
    cleaned = re.sub(r'[^a-zA-Z0-9_-]+', '_', text.strip()).strip('_')
    return cleaned[:48] or fallback


class WaypointProgressMonitor:
    """Monitors active waypoint progress to detect timeouts and stuck conditions."""

    def __init__(
        self,
        default_timeout_s: float = 60.0,
        stuck_timeout_s: float = 18.0,
        min_progress_m: float = 0.12,
        max_retries: int = 1,
    ) -> None:
        self.default_timeout_s = max(5.0, float(default_timeout_s))
        self.stuck_timeout_s = max(3.0, float(stuck_timeout_s))
        self.min_progress_m = max(0.02, float(min_progress_m))
        self.max_retries = max(0, int(max_retries))

        self._wp: Waypoint | None = None
        self._start_time: float = 0.0
        self._last_progress_time: float = 0.0
        self._anchor_xy: tuple[float, float] = (0.0, 0.0)
        self._best_goal_dist: float = math.inf
        self._attempts: int = 0

    def start_waypoint(
        self,
        waypoint: Waypoint,
        now: float,
        robot_xy: tuple[float, float],
    ) -> None:
        """Begin tracking a newly dispatched waypoint."""
        self._wp = waypoint
        self._start_time = float(now)
        self._last_progress_time = float(now)
        self._anchor_xy = (float(robot_xy[0]), float(robot_xy[1]))
        self._best_goal_dist = math.hypot(
            waypoint.x - robot_xy[0], waypoint.y - robot_xy[1]
        )
        self._attempts = 1

    def note_retry(self, now: float, robot_xy: tuple[float, float]) -> None:
        """Record a waypoint retry and reset the stuck timer (keeps total timeout)."""
        self._attempts += 1
        self._last_progress_time = float(now)
        self._anchor_xy = (float(robot_xy[0]), float(robot_xy[1]))
        if self._wp is not None:
            self._best_goal_dist = math.hypot(
                self._wp.x - robot_xy[0], self._wp.y - robot_xy[1]
            )

    def clear(self) -> None:
        """Stop monitoring any active waypoint."""
        self._wp = None

    @property
    def attempts(self) -> int:
        """Number of dispatch attempts for the active waypoint."""
        return self._attempts

    def evaluate(self, now: float, robot_xy: tuple[float, float]) -> ProgressDecision:
        """Evaluate whether to continue, retry, or give up on the active waypoint."""
        if self._wp is None:
            return ProgressDecision(action='CONTINUE')

        now = float(now)
        rx, ry = float(robot_xy[0]), float(robot_xy[1])
        elapsed = max(0.0, now - self._start_time)
        dist_remaining = math.hypot(self._wp.x - rx, self._wp.y - ry)

        # Check progress since anchor
        moved = math.hypot(rx - self._anchor_xy[0], ry - self._anchor_xy[1])
        closer = self._best_goal_dist - dist_remaining
        if moved >= self.min_progress_m or closer >= self.min_progress_m:
            self._anchor_xy = (rx, ry)
            self._best_goal_dist = min(self._best_goal_dist, dist_remaining)
            self._last_progress_time = now

        stalled = max(0.0, now - self._last_progress_time)
        wp_timeout = (
            float(self._wp.timeout_s)
            if self._wp.timeout_s > 0
            else self.default_timeout_s
        )

        # Hard total timeout takes precedence
        if elapsed >= wp_timeout:
            return ProgressDecision(
                action='SKIP_TIMEOUT',
                reason=(
                    f'Exceeded {wp_timeout:.0f}s waypoint time limit '
                    f'({dist_remaining:.2f}m remaining)'
                ),
                elapsed_s=elapsed,
                stalled_s=stalled,
                distance_remaining_m=dist_remaining,
            )

        # Stuck detection (no meaningful progress for stuck_timeout_s)
        if stalled >= self.stuck_timeout_s:
            if self._attempts <= self.max_retries:
                return ProgressDecision(
                    action='RETRY',
                    reason=(
                        f'No progress (>={self.min_progress_m:.2f}m) for '
                        f'{stalled:.1f}s; retrying goal (attempt '
                        f'{self._attempts + 1}/{self.max_retries + 1})'
                    ),
                    elapsed_s=elapsed,
                    stalled_s=stalled,
                    distance_remaining_m=dist_remaining,
                )
            return ProgressDecision(
                action='SKIP_STUCK',
                reason=(
                    f'Robot stuck for {stalled:.1f}s after {self._attempts} '
                    f'attempt(s) ({dist_remaining:.2f}m remaining)'
                ),
                elapsed_s=elapsed,
                stalled_s=stalled,
                distance_remaining_m=dist_remaining,
            )

        return ProgressDecision(
            action='CONTINUE',
            elapsed_s=elapsed,
            stalled_s=stalled,
            distance_remaining_m=dist_remaining,
        )


def render_map_snapshot(
    grid_data: np.ndarray,
    resolution: float,
    origin_x: float,
    origin_y: float,
    trail: list[tuple[float, float]],
    waypoints: list[Waypoint],
    captures: list[CaptureRecord],
    robot_pose: RobotPose | None = None,
    max_dim: int = 960,
) -> np.ndarray:
    """Render an annotated BGR map image with robot trail, waypoints, and ISR pins."""
    height, width = grid_data.shape
    # OccupancyGrid: -1 unknown, 0 free, 100 occupied
    canvas = np.full((height, width, 3), (30, 36, 44), dtype=np.uint8)
    free_mask = (grid_data >= 0) & (grid_data < 50)
    occ_mask = grid_data >= 50
    canvas[free_mask] = (225, 232, 240)
    canvas[occ_mask] = (20, 24, 30)

    # Flip vertically so +Y points up (standard map convention)
    canvas = np.flipud(canvas).copy()

    scale = 1.0
    if max(height, width) < 480:
        scale = 480.0 / max(1, max(height, width))
    elif max(height, width) > max_dim:
        scale = max_dim / float(max(height, width))

    if abs(scale - 1.0) > 1e-3:
        new_w = max(1, int(round(width * scale)))
        new_h = max(1, int(round(height * scale)))
        canvas = cv2.resize(canvas, (new_w, new_h), interpolation=cv2.INTER_NEAREST)

    out_h, out_w = canvas.shape[:2]

    def world_to_px(wx: float, wy: float) -> tuple[int, int]:
        gx = (wx - origin_x) / resolution
        gy = (wy - origin_y) / resolution
        px = int(round(gx * scale))
        py = int(round((height - 1 - gy) * scale))
        return (max(0, min(out_w - 1, px)), max(0, min(out_h - 1, py)))

    # Draw driven breadcrumb trail
    if len(trail) >= 2:
        pts = np.array([world_to_px(x, y) for x, y in trail], dtype=np.int32)
        cv2.polylines(canvas, [pts], False, (220, 140, 40), 2, cv2.LINE_AA)

    # Draw planned route lines between waypoints
    if len(waypoints) >= 2:
        wp_pts = np.array([world_to_px(w.x, w.y) for w in waypoints], dtype=np.int32)
        cv2.polylines(canvas, [wp_pts], False, (160, 120, 40), 1, cv2.LINE_AA)

    # Draw waypoints color-coded by status
    status_colors = {
        WaypointStatus.REACHED: (72, 187, 120),
        WaypointStatus.ACTIVE: (56, 189, 248),
        WaypointStatus.PENDING: (180, 190, 200),
        WaypointStatus.SKIPPED_TIMEOUT: (75, 195, 240),
        WaypointStatus.SKIPPED_STUCK: (80, 120, 245),
        WaypointStatus.SKIPPED_MANUAL: (160, 160, 190),
        WaypointStatus.FAILED: (80, 80, 245),
        WaypointStatus.CANCELLED: (130, 130, 150),
    }
    for idx, wp in enumerate(waypoints, start=1):
        px, py = world_to_px(wp.x, wp.y)
        color = status_colors.get(wp.status, (180, 190, 200))
        cv2.circle(canvas, (px, py), 9, color, -1, cv2.LINE_AA)
        cv2.circle(canvas, (px, py), 9, (15, 20, 25), 2, cv2.LINE_AA)
        cv2.putText(
            canvas,
            str(idx),
            (px - 4, py + 4),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.42,
            (10, 14, 18),
            1,
            cv2.LINE_AA,
        )

    # Draw ISR capture pins (humans = bright green diamond, items = orange triangle)
    for cap in captures:
        px, py = world_to_px(cap.robot_x, cap.robot_y)
        if cap.category == 'human':
            pts = np.array(
                [(px, py - 8), (px + 8, py), (px, py + 8), (px - 8, py)],
                dtype=np.int32,
            )
            cv2.fillPoly(canvas, [pts], (60, 230, 90))
            cv2.polylines(canvas, [pts], True, (15, 20, 25), 1, cv2.LINE_AA)
        else:
            pts = np.array(
                [(px, py - 8), (px + 7, py + 6), (px - 7, py + 6)], dtype=np.int32
            )
            cv2.fillPoly(canvas, [pts], (40, 180, 255))
            cv2.polylines(canvas, [pts], True, (15, 20, 25), 1, cv2.LINE_AA)

    # Draw robot final pose
    if robot_pose is not None and robot_pose.valid:
        rx, ry = world_to_px(robot_pose.x, robot_pose.y)
        hx = int(round(rx + 16 * math.cos(robot_pose.yaw)))
        hy = int(round(ry - 16 * math.sin(robot_pose.yaw)))
        cv2.arrowedLine(
            canvas, (rx, ry), (hx, hy), (255, 220, 60), 2, cv2.LINE_AA, tipLength=0.35
        )
        cv2.circle(canvas, (rx, ry), 6, (255, 220, 60), -1, cv2.LINE_AA)

    # Legend bar at bottom
    bar_h = 26
    legend = np.full((bar_h, out_w, 3), (18, 24, 32), dtype=np.uint8)
    cv2.putText(
        legend,
        'Legend: [Circle]=Waypoints  [Green Diamond]=Human  [Orange Tri]=Item  [Blue Line]=Track',
        (10, 18),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.42,
        (215, 225, 235),
        1,
        cv2.LINE_AA,
    )
    return np.vstack([canvas, legend])


class MissionState:
    """Thread-safe mission state, waypoint queue, event log, and disk persistence."""

    def __init__(
        self,
        missions_dir: str | Path,
        unit_designation: str = 'PERSEUS-LITE UGV RECON ELEMENT',
        classification_banner: str = 'UNCLASSIFIED // FOR TRAINING / EXERCISE USE',
        area_of_operations: str = 'LOCAL TEST RANGE',
        default_waypoint_timeout_s: float = 60.0,
        stuck_timeout_s: float = 18.0,
        min_progress_m: float = 0.12,
        max_retries: int = 1,
    ) -> None:
        self._lock = threading.RLock()
        self.missions_dir = Path(missions_dir).expanduser()
        self.missions_dir.mkdir(parents=True, exist_ok=True)

        self.unit_designation = unit_designation
        self.classification_banner = classification_banner
        self.area_of_operations = area_of_operations

        self.phase: MissionPhase = MissionPhase.MAPPING
        self.mission_id: str = ''
        self.mission_name: str = 'Recon Mission'
        self.mission_dir: Path | None = None
        self.started_at_iso: str = ''
        self.ended_at_iso: str = ''
        self._started_mono: float = 0.0

        self.waypoints: list[Waypoint] = []
        self._next_wp_id: int = 1
        self.active_wp_index: int = -1

        self.events: list[MissionEvent] = []
        self._next_event_seq: int = 1
        self.captures: list[CaptureRecord] = []
        self._next_capture_id: int = 1
        self.trail: list[tuple[float, float]] = []
        self.robot_pose = RobotPose()

        self.saved_map_path: str = ''
        self.aar_md_path: str = ''
        self.aar_pdf_path: str = ''
        self.aar_status: str = 'IDLE'
        self.aar_error: str = ''

        self.monitor = WaypointProgressMonitor(
            default_timeout_s=default_waypoint_timeout_s,
            stuck_timeout_s=stuck_timeout_s,
            min_progress_m=min_progress_m,
            max_retries=max_retries,
        )

    # --- Pose & trail tracking ------------------------------------------------

    def update_robot_pose(self, x: float, y: float, yaw: float) -> None:
        """Update robot map-frame pose and append to breadcrumb trail if moved."""
        with self._lock:
            self.robot_pose = RobotPose(x=x, y=y, yaw=yaw, valid=True)
            if self.phase in {MissionPhase.MAPPING, MissionPhase.EXECUTING}:
                if not self.trail:
                    self.trail.append((x, y))
                else:
                    lx, ly = self.trail[-1]
                    if math.hypot(x - lx, y - ly) >= 0.15:
                        self.trail.append((x, y))

    # --- Waypoint CRUD --------------------------------------------------------

    def add_waypoint(
        self,
        x: float,
        y: float,
        yaw: float = 0.0,
        name: str = '',
        timeout_s: float | None = None,
    ) -> Waypoint:
        """Append a waypoint to the planned mission."""
        with self._lock:
            wp_id = self._next_wp_id
            self._next_wp_id += 1
            wp = Waypoint(
                id=wp_id,
                name=name.strip() or f'WP-{wp_id:02d}',
                x=float(x),
                y=float(y),
                yaw=float(yaw),
                timeout_s=float(
                    timeout_s
                    if timeout_s is not None and timeout_s > 0
                    else self.monitor.default_timeout_s
                ),
            )
            self.waypoints.append(wp)
            if self.phase == MissionPhase.MAPPING:
                self.phase = MissionPhase.PLANNING
            return wp

    def remove_waypoint(self, wp_id: int) -> bool:
        """Delete a waypoint by ID (only while not actively executing)."""
        with self._lock:
            if self.phase == MissionPhase.EXECUTING:
                return False
            before = len(self.waypoints)
            self.waypoints = [w for w in self.waypoints if w.id != wp_id]
            return len(self.waypoints) < before

    def reorder_waypoint(self, wp_id: int, direction: int) -> bool:
        """Move a waypoint up (-1) or down (+1) in the queue."""
        with self._lock:
            if self.phase == MissionPhase.EXECUTING:
                return False
            idx = next((i for i, w in enumerate(self.waypoints) if w.id == wp_id), -1)
            if idx < 0:
                return False
            new_idx = idx + (-1 if direction < 0 else 1)
            if not (0 <= new_idx < len(self.waypoints)):
                return False
            self.waypoints[idx], self.waypoints[new_idx] = (
                self.waypoints[new_idx],
                self.waypoints[idx],
            )
            return True

    def clear_waypoints(self) -> bool:
        """Remove all planned waypoints (not allowed while executing)."""
        with self._lock:
            if self.phase == MissionPhase.EXECUTING:
                return False
            self.waypoints.clear()
            self.active_wp_index = -1
            return True

    def update_timeouts(
        self,
        default_timeout_s: float | None = None,
        stuck_timeout_s: float | None = None,
    ) -> None:
        """Update global waypoint timeout and stuck thresholds."""
        with self._lock:
            if default_timeout_s is not None and default_timeout_s >= 5.0:
                self.monitor.default_timeout_s = float(default_timeout_s)
                for wp in self.waypoints:
                    if wp.status == WaypointStatus.PENDING:
                        wp.timeout_s = float(default_timeout_s)
            if stuck_timeout_s is not None and stuck_timeout_s >= 3.0:
                self.monitor.stuck_timeout_s = float(stuck_timeout_s)

    # --- Mission lifecycle ----------------------------------------------------

    def start_mission(
        self,
        mission_name: str = '',
        area_of_operations: str = '',
        now: float | None = None,
    ) -> Waypoint | None:
        """Initialize mission directory, reset statuses, and return the first waypoint."""
        with self._lock:
            if not self.waypoints:
                return None
            now_mono = time.monotonic() if now is None else float(now)
            ts_slug = datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%SZ')
            if mission_name.strip():
                self.mission_name = mission_name.strip()
            if area_of_operations.strip():
                self.area_of_operations = area_of_operations.strip()

            self.mission_id = f'{ts_slug}_{sanitize_slug(self.mission_name)}'
            self.mission_dir = self.missions_dir / self.mission_id
            (self.mission_dir / 'captures').mkdir(parents=True, exist_ok=True)

            self.started_at_iso = utc_now_iso()
            self.ended_at_iso = ''
            self._started_mono = now_mono
            self.events.clear()
            self._next_event_seq = 1
            self.captures.clear()
            self._next_capture_id = 1
            self.trail = (
                [(self.robot_pose.x, self.robot_pose.y)]
                if self.robot_pose.valid
                else []
            )
            self.aar_md_path = ''
            self.aar_pdf_path = ''
            self.aar_status = 'IDLE'
            self.aar_error = ''

            for wp in self.waypoints:
                wp.status = WaypointStatus.PENDING
                wp.attempts = 0
                wp.started_at = ''
                wp.finished_at = ''
                wp.duration_s = 0.0
                wp.reason = ''

            self.phase = MissionPhase.EXECUTING
            self.active_wp_index = 0
            self.record_event(
                'MISSION_STARTED',
                f'Mission "{self.mission_name}" started with {len(self.waypoints)} waypoint(s).',
                details={
                    'mission_id': self.mission_id,
                    'waypoint_count': len(self.waypoints),
                },
                now=now_mono,
            )
            wp = self._activate_current_waypoint(now_mono)
            self.save_mission_log()
            return wp

    def _activate_current_waypoint(self, now: float) -> Waypoint | None:
        if not (0 <= self.active_wp_index < len(self.waypoints)):
            return None
        wp = self.waypoints[self.active_wp_index]
        wp.status = WaypointStatus.ACTIVE
        wp.attempts = 1
        wp.started_at = utc_now_iso()
        self.monitor.start_waypoint(wp, now, (self.robot_pose.x, self.robot_pose.y))
        self.record_event(
            'WAYPOINT_DISPATCHED',
            f'Navigating to {wp.name} ({wp.x:.2f}, {wp.y:.2f}, timeout {wp.timeout_s:.0f}s).',
            details={'waypoint_id': wp.id, 'waypoint_name': wp.name},
            now=now,
        )
        return wp

    def active_waypoint(self) -> Waypoint | None:
        """Return the currently active waypoint, if any."""
        with self._lock:
            if 0 <= self.active_wp_index < len(self.waypoints):
                return self.waypoints[self.active_wp_index]
            return None

    def mark_waypoint_outcome(
        self,
        status: WaypointStatus,
        reason: str = '',
        now: float | None = None,
    ) -> Waypoint | None:
        """Finalize active waypoint and advance to the next, or complete mission."""
        with self._lock:
            now_mono = time.monotonic() if now is None else float(now)
            wp = self.active_waypoint()
            if wp is None:
                return None

            wp.status = status
            wp.finished_at = utc_now_iso()
            wp.reason = reason
            if wp.started_at:
                try:
                    t0 = datetime.strptime(wp.started_at, '%Y-%m-%dT%H:%M:%SZ')
                    t1 = datetime.strptime(wp.finished_at, '%Y-%m-%dT%H:%M:%SZ')
                    wp.duration_s = max(0.0, (t1 - t0).total_seconds())
                except ValueError:
                    wp.duration_s = 0.0

            event_type = f'WAYPOINT_{status.value}'
            self.record_event(
                event_type,
                f'{wp.name}: {status.value}' + (f' ({reason})' if reason else ''),
                details={
                    'waypoint_id': wp.id,
                    'waypoint_name': wp.name,
                    'status': status.value,
                    'reason': reason,
                },
                now=now_mono,
            )

            self.active_wp_index += 1
            if self.active_wp_index < len(self.waypoints):
                next_wp = self._activate_current_waypoint(now_mono)
                self.save_mission_log()
                return next_wp

            # All waypoints processed -> finish mission
            self.monitor.clear()
            self.active_wp_index = -1
            self.phase = MissionPhase.COMPLETED
            self.ended_at_iso = utc_now_iso()
            self.record_event(
                'MISSION_COMPLETED',
                self._summary_line(),
                details=self.waypoint_counts(),
                now=now_mono,
            )
            self.save_mission_log()
            return None

    def note_waypoint_retry(
        self, reason: str, now: float | None = None
    ) -> Waypoint | None:
        """Increment retry counter on active waypoint and log event."""
        with self._lock:
            now_mono = time.monotonic() if now is None else float(now)
            wp = self.active_waypoint()
            if wp is None:
                return None
            self.monitor.note_retry(now_mono, (self.robot_pose.x, self.robot_pose.y))
            wp.attempts = self.monitor.attempts
            self.record_event(
                'WAYPOINT_RETRY',
                f'{wp.name}: {reason}',
                details={'waypoint_id': wp.id, 'attempts': wp.attempts},
                now=now_mono,
            )
            self.save_mission_log()
            return wp

    def pause_mission(self, now: float | None = None) -> bool:
        """Pause an executing mission."""
        with self._lock:
            if self.phase != MissionPhase.EXECUTING:
                return False
            self.phase = MissionPhase.PAUSED
            self.record_event('MISSION_PAUSED', 'Mission paused by operator.', now=now)
            self.save_mission_log()
            return True

    def resume_mission(self, now: float | None = None) -> Waypoint | None:
        """Resume a paused mission from the current waypoint."""
        with self._lock:
            if self.phase != MissionPhase.PAUSED:
                return None
            now_mono = time.monotonic() if now is None else float(now)
            self.phase = MissionPhase.EXECUTING
            self.record_event(
                'MISSION_RESUMED', 'Mission resumed by operator.', now=now_mono
            )
            wp = self.active_waypoint()
            if wp is not None:
                self.monitor.start_waypoint(
                    wp, now_mono, (self.robot_pose.x, self.robot_pose.y)
                )
            self.save_mission_log()
            return wp

    def abort_mission(
        self, reason: str = 'Ended by operator', now: float | None = None
    ) -> None:
        """End/abort the current mission and mark remaining waypoints cancelled."""
        with self._lock:
            now_mono = time.monotonic() if now is None else float(now)
            if self.mission_dir is None:
                # Allow ending even if user only drove around mapping without waypoints
                ts_slug = datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%SZ')
                self.mission_id = f'{ts_slug}_{sanitize_slug(self.mission_name)}'
                self.mission_dir = self.missions_dir / self.mission_id
                (self.mission_dir / 'captures').mkdir(parents=True, exist_ok=True)
                self.started_at_iso = self.started_at_iso or utc_now_iso()
                self._started_mono = self._started_mono or now_mono

            for wp in self.waypoints:
                if wp.status in {WaypointStatus.PENDING, WaypointStatus.ACTIVE}:
                    wp.status = WaypointStatus.CANCELLED
                    wp.finished_at = utc_now_iso()
                    wp.reason = reason

            self.monitor.clear()
            self.active_wp_index = -1
            self.phase = MissionPhase.ABORTED
            self.ended_at_iso = utc_now_iso()
            self.record_event(
                'MISSION_ENDED',
                f'Mission ended: {reason}. {self._summary_line()}',
                details={'reason': reason, **self.waypoint_counts()},
                now=now_mono,
            )
            self.save_mission_log()

    # --- Event & Capture Recording -------------------------------------------

    def record_event(
        self,
        event_type: str,
        message: str,
        details: dict[str, Any] | None = None,
        now: float | None = None,
    ) -> MissionEvent:
        """Append an event to memory and crash-safe events.jsonl."""
        with self._lock:
            now_mono = time.monotonic() if now is None else float(now)
            elapsed = (
                max(0.0, now_mono - self._started_mono)
                if self._started_mono > 0
                else 0.0
            )
            ev = MissionEvent(
                seq=self._next_event_seq,
                timestamp_iso=utc_now_iso(),
                elapsed_s=round(elapsed, 2),
                event_type=event_type,
                message=message,
                robot_pose=self.robot_pose.to_dict(),
                details=details or {},
            )
            self._next_event_seq += 1
            self.events.append(ev)

            if self.mission_dir is not None:
                events_file = self.mission_dir / 'events.jsonl'
                with events_file.open('a', encoding='utf-8') as fh:
                    fh.write(json.dumps(ev.to_dict()) + '\n')
            return ev

    def record_capture(
        self,
        frame_bgr: np.ndarray,
        category: str,
        label: str,
        confidence: float,
        bbox_px: tuple[int, int, int, int] = (0, 0, 0, 0),
        now: float | None = None,
    ) -> CaptureRecord:
        """Save an annotated JPEG image and record a human or item sighting."""
        with self._lock:
            now_mono = time.monotonic() if now is None else float(now)
            if self.mission_dir is None:
                ts_slug = datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%SZ')
                self.mission_id = f'{ts_slug}_{sanitize_slug(self.mission_name)}'
                self.mission_dir = self.missions_dir / self.mission_id
                (self.mission_dir / 'captures').mkdir(parents=True, exist_ok=True)
                self.started_at_iso = self.started_at_iso or utc_now_iso()
                self._started_mono = self._started_mono or now_mono

            cap_id = self._next_capture_id
            self._next_capture_id += 1
            ts_iso = utc_now_iso()
            ts_compact = datetime.now(timezone.utc).strftime('%H%M%S')
            safe_label = sanitize_slug(label, fallback='object')
            filename = f'{cap_id:03d}_{category}_{safe_label}_{ts_compact}.jpg'
            relpath = f'captures/{filename}'
            out_path = self.mission_dir / relpath
            cv2.imwrite(str(out_path), frame_bgr, [cv2.IMWRITE_JPEG_QUALITY, 88])

            wp = self.active_waypoint()
            elapsed = (
                max(0.0, now_mono - self._started_mono)
                if self._started_mono > 0
                else 0.0
            )
            rec = CaptureRecord(
                capture_id=cap_id,
                timestamp_iso=ts_iso,
                elapsed_s=elapsed,
                category=category,
                label=label,
                confidence=float(confidence),
                robot_x=self.robot_pose.x,
                robot_y=self.robot_pose.y,
                robot_yaw=self.robot_pose.yaw,
                image_relpath=relpath,
                bbox_px=bbox_px,
                waypoint_name=wp.name if wp is not None else '',
            )
            self.captures.append(rec)

            ev_type = 'HUMAN_DETECTED' if category == 'human' else 'ITEM_DETECTED'
            self.record_event(
                ev_type,
                (
                    f'Captured {category.upper()} ({label}, {confidence * 100:.0f}%) '
                    f'at ({rec.robot_x:.2f}, {rec.robot_y:.2f}) -> {relpath}'
                ),
                details=rec.to_dict(),
                now=now_mono,
            )
            self.save_mission_log()
            return rec

    # --- Persistence & Export ------------------------------------------------

    def waypoint_counts(self) -> dict[str, int]:
        """Return counts of waypoints by outcome category."""
        counts = {
            'total': len(self.waypoints),
            'reached': 0,
            'skipped_timeout': 0,
            'skipped_stuck': 0,
            'skipped_manual': 0,
            'failed': 0,
            'cancelled': 0,
            'pending': 0,
        }
        for wp in self.waypoints:
            if wp.status == WaypointStatus.REACHED:
                counts['reached'] += 1
            elif wp.status == WaypointStatus.SKIPPED_TIMEOUT:
                counts['skipped_timeout'] += 1
            elif wp.status == WaypointStatus.SKIPPED_STUCK:
                counts['skipped_stuck'] += 1
            elif wp.status == WaypointStatus.SKIPPED_MANUAL:
                counts['skipped_manual'] += 1
            elif wp.status == WaypointStatus.FAILED:
                counts['failed'] += 1
            elif wp.status == WaypointStatus.CANCELLED:
                counts['cancelled'] += 1
            else:
                counts['pending'] += 1
        return counts

    def _summary_line(self) -> str:
        c = self.waypoint_counts()
        humans = sum(1 for cap in self.captures if cap.category == 'human')
        items = sum(1 for cap in self.captures if cap.category == 'item')
        skipped = c['skipped_timeout'] + c['skipped_stuck'] + c['skipped_manual']
        return (
            f'Waypoints: {c["reached"]}/{c["total"]} reached, {skipped} skipped. '
            f'ISR captures: {humans} human(s), {items} item(s).'
        )

    def to_mission_dict(self) -> dict[str, Any]:
        """Serialize the complete mission state for JSON storage & AAR generation."""
        with self._lock:
            duration_s = 0.0
            if self.started_at_iso:
                end_iso = self.ended_at_iso or utc_now_iso()
                try:
                    t0 = datetime.strptime(self.started_at_iso, '%Y-%m-%dT%H:%M:%SZ')
                    t1 = datetime.strptime(end_iso, '%Y-%m-%dT%H:%M:%SZ')
                    duration_s = max(0.0, (t1 - t0).total_seconds())
                except ValueError:
                    duration_s = 0.0

            return {
                'mission_id': self.mission_id,
                'mission_name': self.mission_name,
                'phase': self.phase.value,
                'unit_designation': self.unit_designation,
                'classification_banner': self.classification_banner,
                'area_of_operations': self.area_of_operations,
                'started_at_iso': self.started_at_iso,
                'ended_at_iso': self.ended_at_iso,
                'duration_s': round(duration_s, 1),
                'saved_map_path': self.saved_map_path,
                'robot_pose': self.robot_pose.to_dict(),
                'waypoint_counts': self.waypoint_counts(),
                'waypoints': [w.to_dict() for w in self.waypoints],
                'captures': [c.to_dict() for c in self.captures],
                'events': [e.to_dict() for e in self.events],
                'trail_points': len(self.trail),
                'aar_status': self.aar_status,
                'aar_md_path': self.aar_md_path,
                'aar_pdf_path': self.aar_pdf_path,
                'aar_error': self.aar_error,
            }

    def save_mission_log(self) -> Path | None:
        """Persist mission_log.json to the active mission directory."""
        with self._lock:
            if self.mission_dir is None:
                return None
            out = self.mission_dir / 'mission_log.json'
            out.write_text(
                json.dumps(self.to_mission_dict(), indent=2), encoding='utf-8'
            )
            return out
