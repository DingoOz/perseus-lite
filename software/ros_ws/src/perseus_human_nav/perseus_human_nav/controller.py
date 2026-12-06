"""Motion controller for TC 3-21.60 hand controls, safe human following, and lidar safety."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

from perseus_human_nav.pose_signals import HumanObservation, STOP_COMMANDS


@dataclass
class ControllerConfig:
    """Tunable parameters for hand control, human following, and lidar safety."""

    mode: str = 'hybrid'  # 'hand_control', 'follow', or 'hybrid'
    hand_linear_speed: float = 0.25
    hand_angular_speed: float = 0.60
    invert_turn: bool = False

    follow_target_distance_m: float = 1.4
    follow_min_distance_m: float = 0.95
    follow_distance_deadband_m: float = 0.20
    follow_center_deadband: float = 0.08
    follow_linear_kp: float = 0.35
    follow_angular_kp: float = 1.6
    follow_max_linear_speed: float = 0.35
    follow_max_angular_speed: float = 0.70
    follow_ema_alpha: float = 0.35
    target_lost_timeout_sec: float = 0.8

    safety_stop_distance_m: float = 0.58
    safety_slow_distance_m: float = 0.85
    safety_sector_half_angle_deg: float = 25.0
    lidar_timeout_sec: float = 1.0
    require_lidar: bool = False


@dataclass(frozen=True)
class ControlOutput:
    """Velocity command and telemetry produced on each control step."""

    linear_x: float
    angular_z: float
    active_mode: str
    status: str
    lidar_status: str
    lidar_min_range_m: float | None
    should_publish: bool


def compute_forward_min_range(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    sector_half_angle_deg: float = 35.0,
) -> float | None:
    """Return minimum finite range (m) inside the forward +/- sector around 0 rad."""
    if not ranges or angle_increment == 0.0:
        return None
    half_rad = math.radians(max(1.0, float(sector_half_angle_deg)))
    best: float | None = None
    for idx, r in enumerate(ranges):
        if not math.isfinite(r):
            continue
        if r < range_min or (range_max > 0.0 and r > range_max):
            continue
        angle = angle_min + idx * angle_increment
        # Normalize angle to [-pi, pi] so scans starting at 0..2pi also work.
        angle = math.atan2(math.sin(angle), math.cos(angle))
        if abs(angle) <= half_rad:
            if best is None or r < best:
                best = float(r)
    return best


def scan_to_base_xy(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    upside_down: bool = True,
    max_points: int = 240,
) -> list[list[float]]:
    """Project LaserScan rays to [[x_fwd, y_left], ...] in base_link meters.

    Perseus Lite's RPLidar C1 is mounted upside down (rpy=(pi, 0, 0)), which
    keeps +x forward and negates y relative to the lidar's own frame.
    """
    if not ranges or angle_increment == 0.0:
        return []
    step = max(1, len(ranges) // max(1, int(max_points)))
    y_sign = -1.0 if upside_down else 1.0
    pts: list[list[float]] = []
    for idx in range(0, len(ranges), step):
        r = ranges[idx]
        if not math.isfinite(r):
            continue
        if r < range_min or (range_max > 0.0 and r > range_max):
            continue
        angle = angle_min + idx * angle_increment
        x_fwd = r * math.cos(angle)
        y_left = y_sign * r * math.sin(angle)
        pts.append([round(float(x_fwd), 2), round(float(y_left), 2)])
    return pts


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


class HumanNavController:
    """Stateful controller combining hand-signal commands, human following, and lidar safety."""

    def __init__(self, config: ControllerConfig | None = None) -> None:
        self.cfg = config or ControllerConfig()
        mode = self.cfg.mode.strip().lower()
        if mode not in {'hand_control', 'follow', 'hybrid'}:
            raise ValueError(f'Unsupported mode: {self.cfg.mode}')
        self._base_mode = mode
        self._following = mode == 'follow'
        self._smooth_cx: float | None = None
        self._smooth_dist: float | None = None
        self._last_seen_at: float | None = None
        self._last_angular_z: float = 0.0
        self._stopped_by_signal = False

    @property
    def is_following(self) -> bool:
        return self._following

    def reset_follow_filter(self) -> None:
        self._smooth_cx = None
        self._smooth_dist = None
        self._last_seen_at = None
        self._last_angular_z = 0.0

    def _apply_lidar_safety(
        self,
        linear_x: float,
        lidar_min_range_m: float | None,
        lidar_age_sec: float | None,
    ) -> tuple[float, str]:
        lidar_fresh = (
            lidar_age_sec is not None and lidar_age_sec <= self.cfg.lidar_timeout_sec
        )
        if not lidar_fresh:
            if self.cfg.require_lidar and linear_x > 0.0:
                return 0.0, 'NO_SCAN_STOP'
            return linear_x, 'NO_LIDAR'

        if lidar_min_range_m is None:
            return linear_x, 'CLEAR'

        if lidar_min_range_m <= self.cfg.safety_stop_distance_m:
            return min(linear_x, 0.0), 'STOP'

        if lidar_min_range_m < self.cfg.safety_slow_distance_m and linear_x > 0.0:
            span = max(
                0.05,
                self.cfg.safety_slow_distance_m - self.cfg.safety_stop_distance_m,
            )
            scale = (lidar_min_range_m - self.cfg.safety_stop_distance_m) / span
            return linear_x * _clamp(scale, 0.0, 1.0), 'SLOW'

        return linear_x, 'OK'

    def _compute_hand_twist(self, command: str) -> tuple[float, float, str]:
        turn_sign = -1.0 if self.cfg.invert_turn else 1.0
        if command == 'MOVE OUT':
            return self.cfg.hand_linear_speed, 0.0, 'HAND_FORWARD'
        if command == 'FLANK LEFT':
            return 0.0, turn_sign * self.cfg.hand_angular_speed, 'HAND_TURN_LEFT'
        if command == 'FLANK RIGHT':
            return 0.0, -turn_sign * self.cfg.hand_angular_speed, 'HAND_TURN_RIGHT'
        if command in STOP_COMMANDS:
            return 0.0, 0.0, f'HAND_{command}'
        if command == 'OBSERVE':
            return 0.0, 0.0, 'HAND_HOLD'
        if command in {'LINE', 'WEDGE'}:
            return 0.0, 0.0, f'HAND_{command}'
        return 0.0, 0.0, 'HAND_IDLE'

    def _compute_follow_twist(
        self, nearest_human: HumanObservation | None, now: float
    ) -> tuple[float, float, str]:
        if nearest_human is None:
            if (
                self._last_seen_at is None
                or (now - self._last_seen_at) > self.cfg.target_lost_timeout_sec
            ):
                self._last_angular_z = 0.0
                return 0.0, 0.0, 'FOLLOW_TARGET_LOST'
            # Grace period: stop forward motion immediately, decay yaw gently.
            self._last_angular_z *= 0.5
            return 0.0, self._last_angular_z, 'FOLLOW_TARGET_COAST'

        self._last_seen_at = now
        if self._smooth_cx is None or self._smooth_dist is None:
            self._smooth_cx = nearest_human.center_x
            self._smooth_dist = nearest_human.estimated_distance_m
        else:
            a = _clamp(self.cfg.follow_ema_alpha, 0.05, 1.0)
            self._smooth_cx = (1.0 - a) * self._smooth_cx + a * nearest_human.center_x
            self._smooth_dist = (
                1.0 - a
            ) * self._smooth_dist + a * nearest_human.estimated_distance_m

        # Positive err_x means human is on the left side of the camera -> turn left (+z).
        err_x = 0.5 - self._smooth_cx
        turn_sign = -1.0 if self.cfg.invert_turn else 1.0
        if abs(err_x) < self.cfg.follow_center_deadband:
            angular_z = 0.0
        else:
            angular_z = _clamp(
                turn_sign * self.cfg.follow_angular_kp * err_x,
                -self.cfg.follow_max_angular_speed,
                self.cfg.follow_max_angular_speed,
            )

        dist = self._smooth_dist
        if dist <= self.cfg.follow_min_distance_m:
            linear_x = 0.0
            status = 'FOLLOW_TOO_CLOSE'
        else:
            err_d = dist - self.cfg.follow_target_distance_m
            if err_d <= self.cfg.follow_distance_deadband_m:
                linear_x = 0.0
                status = 'FOLLOW_HOLD_DISTANCE'
            else:
                raw_lin = self.cfg.follow_linear_kp * (
                    err_d - self.cfg.follow_distance_deadband_m
                )
                # Reduce forward speed while turning sharply toward an off-center human.
                align_scale = _clamp(1.0 - max(0.0, abs(err_x) - 0.15) * 2.5, 0.2, 1.0)
                linear_x = _clamp(
                    raw_lin * align_scale, 0.0, self.cfg.follow_max_linear_speed
                )
                status = 'FOLLOW_TRACKING'

        self._last_angular_z = angular_z
        return linear_x, angular_z, status

    def step(
        self,
        pose_result: dict,
        now: float,
        lidar_min_range_m: float | None = None,
        lidar_age_sec: float | None = None,
    ) -> ControlOutput:
        """Compute one safe velocity command from pose/hand state and lidar clearance."""
        active_cmd = str(pose_result.get('active_command', 'NONE'))
        emergency_stop = bool(pose_result.get('emergency_stop', False))
        emergency_cmd = str(pose_result.get('emergency_stop_command', 'NONE'))
        nearest_human: HumanObservation | None = pose_result.get('nearest_human')

        # Emergency stop always wins, even if not armed or while following.
        if emergency_stop or active_cmd in STOP_COMMANDS:
            stop_label = emergency_cmd if emergency_stop else active_cmd
            if self._base_mode == 'hybrid':
                self._following = False
            self._stopped_by_signal = True
            self.reset_follow_filter()
            _, lidar_status = self._apply_lidar_safety(
                0.0, lidar_min_range_m, lidar_age_sec
            )
            return ControlOutput(
                linear_x=0.0,
                angular_z=0.0,
                active_mode='STOP',
                status=f'EMERGENCY_STOP:{stop_label}',
                lidar_status=lidar_status,
                lidar_min_range_m=lidar_min_range_m,
                should_publish=True,
            )

        # Resume from stop once operator gives a non-stop command (or in follow mode,
        # when stop gesture is lowered and MOVE OUT / RALLY / FILE is given, or immediately
        # if stop gesture is cleared in pure follow mode after non-stop frame).
        if self._base_mode == 'follow' and self._stopped_by_signal:
            if active_cmd in {'MOVE OUT', 'RALLY', 'FILE'}:
                self._stopped_by_signal = False
                self._following = True
        elif self._base_mode != 'follow':
            self._stopped_by_signal = False

        # Hybrid mode transitions via TC 3-21.60 signals.
        if self._base_mode == 'hybrid':
            if active_cmd in {'RALLY', 'FILE'}:
                if not self._following:
                    self.reset_follow_filter()
                self._following = True
            elif active_cmd in {'OBSERVE', 'MOVE OUT', 'FLANK LEFT', 'FLANK RIGHT'}:
                self._following = False

        if self._following and not self._stopped_by_signal:
            raw_lin, raw_ang, status = self._compute_follow_twist(nearest_human, now)
            active_mode = 'FOLLOW'
            should_publish = True
        elif self._base_mode == 'follow' and self._stopped_by_signal:
            raw_lin, raw_ang, status = 0.0, 0.0, 'FOLLOW_PAUSED_BY_SIGNAL'
            active_mode = 'STOP'
            should_publish = True
        else:
            raw_lin, raw_ang, status = self._compute_hand_twist(active_cmd)
            active_mode = 'HAND_CONTROL'
            should_publish = active_cmd != 'NONE'

        safe_lin, lidar_status = self._apply_lidar_safety(
            raw_lin, lidar_min_range_m, lidar_age_sec
        )
        if lidar_status in {'STOP', 'NO_SCAN_STOP'} and raw_lin > 0.0:
            status = f'{status}_LIDAR_BLOCKED'

        return ControlOutput(
            linear_x=round(safe_lin, 4),
            angular_z=round(raw_ang, 4),
            active_mode=active_mode,
            status=status,
            lidar_status=lidar_status,
            lidar_min_range_m=lidar_min_range_m,
            should_publish=should_publish,
        )
