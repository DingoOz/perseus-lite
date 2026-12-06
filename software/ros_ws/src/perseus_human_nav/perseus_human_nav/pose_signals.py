"""U.S. Army TC 3-21.60 visual signals + multi-person nearest-human pose tracking.

Ported from simple_nav_plan_b and extended for Perseus Lite with:
- Multi-person pose detection (num_poses > 1)
- Monocular nearest-human selection & pinhole distance estimation (Logitech C920)
- Emergency stop signal extraction even while in STANDBY/IDLE
"""

from __future__ import annotations

from collections import Counter, deque
from dataclasses import dataclass
import math
from pathlib import Path
import time

import cv2
import numpy as np

# MediaPipe 33-landmark body pose skeleton connections.
POSE_CONNECTIONS: tuple[tuple[int, int], ...] = (
    (11, 12),
    (11, 13),
    (13, 15),
    (12, 14),
    (14, 16),
    (11, 23),
    (12, 24),
    (23, 24),
    (23, 25),
    (25, 27),
    (24, 26),
    (26, 28),
    (27, 29),
    (29, 31),
    (28, 30),
    (30, 32),
)

# MediaPipe 21-landmark hand skeleton connections.
HAND_CONNECTIONS: tuple[tuple[int, int], ...] = (
    (0, 1),
    (1, 2),
    (2, 3),
    (3, 4),
    (0, 5),
    (5, 6),
    (6, 7),
    (7, 8),
    (5, 9),
    (9, 10),
    (10, 11),
    (11, 12),
    (9, 13),
    (13, 14),
    (14, 15),
    (15, 16),
    (13, 17),
    (17, 18),
    (18, 19),
    (19, 20),
    (0, 17),
)

# TC 3-21.60 tactical priority order (safety/stop commands override movement/formation).
COMMAND_PRIORITY: dict[str, int] = {
    'NONE': 0,
    'OBSERVE': 1,
    'MOVE OUT': 2,
    'FILE': 3,
    'LINE': 3,
    'WEDGE': 3,
    'FLANK LEFT': 4,
    'FLANK RIGHT': 4,
    'RALLY': 5,
    'GET DOWN': 6,
    'HALT': 7,
    'FREEZE': 8,
}

STOP_COMMANDS: frozenset[str] = frozenset({'FREEZE', 'HALT', 'GET DOWN'})

COMMAND_COLORS_BGR: dict[str, tuple[int, int, int]] = {
    'FREEZE': (45, 45, 245),
    'HALT': (50, 60, 235),
    'GET DOWN': (60, 80, 230),
    'RALLY': (40, 185, 245),
    'OBSERVE': (50, 200, 240),
    'FLANK LEFT': (240, 205, 60),
    'FLANK RIGHT': (240, 205, 60),
    'WEDGE': (240, 215, 80),
    'LINE': (240, 215, 80),
    'FILE': (240, 215, 80),
    'MOVE OUT': (70, 220, 85),
}

GESTURE_MAP: dict[str, tuple[str, str]] = {
    'Closed_Fist': ('FREEZE', 'Closed Fist'),
    'Open_Palm': ('HALT', 'Open Palm'),
    'Thumb_Up': ('MOVE OUT', 'Roger / Thumb Up'),
    'Thumb_Down': ('GET DOWN', 'Take Cover / Down'),
    'Pointing_Up': ('FILE', 'File / Follow'),
    'Victory': ('OBSERVE', 'Eyes / Hold'),
}


@dataclass(frozen=True)
class HumanObservation:
    """Normalized image-space observation and monocular range estimate for one human."""

    index: int
    center_x: float
    center_y: float
    torso_height: float
    bbox: tuple[float, float, float, float]
    estimated_distance_m: float
    confidence: float


def _vis(lm) -> float:
    v = getattr(lm, 'visibility', 1.0)
    return 1.0 if v is None else float(v)


def _z(lm) -> float:
    val = getattr(lm, 'z', 0.0)
    return 0.0 if val is None else float(val)


def _torso_height(l_sh, r_sh, l_hip, r_hip) -> float:
    sh_y = 0.5 * (l_sh.y + r_sh.y)
    if _vis(l_hip) >= 0.4 and _vis(r_hip) >= 0.4:
        return max(0.05, abs(0.5 * (l_hip.y + r_hip.y) - sh_y))
    return max(0.06, abs(l_sh.x - r_sh.x) * 1.4)


def estimate_human_observation(
    pose_lms: list,
    index: int = 0,
    camera_vfov_deg: float = 49.0,
    known_torso_m: float = 0.52,
) -> HumanObservation | None:
    """Compute center, bounding box, and pinhole monocular distance for a pose."""
    if len(pose_lms) < 25:
        return None
    l_sh, r_sh = pose_lms[11], pose_lms[12]
    l_hip, r_hip = pose_lms[23], pose_lms[24]
    sh_vis = min(_vis(l_sh), _vis(r_sh))
    if sh_vis < 0.35:
        return None

    torso_h = _torso_height(l_sh, r_sh, l_hip, r_hip)
    cx = 0.5 * (float(l_sh.x) + float(r_sh.x))
    cy = 0.5 * (float(l_sh.y) + float(r_sh.y))
    if _vis(l_hip) >= 0.4 and _vis(r_hip) >= 0.4:
        cx = 0.5 * (cx + 0.5 * (float(l_hip.x) + float(r_hip.x)))
        cy = 0.5 * (cy + 0.5 * (float(l_hip.y) + float(r_hip.y)))

    vis_pts = [(float(lm.x), float(lm.y)) for lm in pose_lms if _vis(lm) >= 0.35]
    if not vis_pts:
        return None
    xs = [p[0] for p in vis_pts]
    ys = [p[1] for p in vis_pts]
    bbox = (
        max(0.0, min(xs)),
        max(0.0, min(ys)),
        min(1.0, max(xs)),
        min(1.0, max(ys)),
    )

    half_vfov_rad = math.radians(max(10.0, min(120.0, camera_vfov_deg)) * 0.5)
    focal_y_norm = 0.5 / math.tan(half_vfov_rad)
    est_dist_m = (known_torso_m * focal_y_norm) / max(torso_h, 0.04)
    est_dist_m = float(max(0.3, min(15.0, est_dist_m)))

    return HumanObservation(
        index=index,
        center_x=float(min(1.0, max(0.0, cx))),
        center_y=float(min(1.0, max(0.0, cy))),
        torso_height=float(torso_h),
        bbox=bbox,
        estimated_distance_m=round(est_dist_m, 2),
        confidence=round(float(sh_vis), 3),
    )


def select_nearest_human(
    all_poses: list[list],
    camera_vfov_deg: float = 49.0,
    known_torso_m: float = 0.52,
) -> tuple[HumanObservation | None, list[HumanObservation]]:
    """Return (nearest_human, all_observations) from a list of MediaPipe pose landmarks."""
    observations: list[HumanObservation] = []
    for idx, pose_lms in enumerate(all_poses):
        obs = estimate_human_observation(
            pose_lms,
            index=idx,
            camera_vfov_deg=camera_vfov_deg,
            known_torso_m=known_torso_m,
        )
        if obs is not None:
            observations.append(obs)
    if not observations:
        return None, []
    nearest = min(observations, key=lambda o: o.estimated_distance_m)
    return nearest, observations


def _detect_point_at_camera(pose_lms: list, hand_lms: list) -> str | None:
    """Detect whether the user is pointing at the camera (finger close-range or arm long-range)."""
    for hlm in hand_lms:
        if len(hlm) < 17:
            continue
        z0, z5, z8 = _z(hlm[0]), _z(hlm[5]), _z(hlm[8])
        z12, z16 = _z(hlm[12]), _z(hlm[16])
        if z8 < z5 - 0.035 and z8 < z0 - 0.05 and z8 < z12 - 0.02 and z8 < z16 - 0.02:
            return 'Finger->Camera'

    if len(pose_lms) >= 25:
        l_sh, r_sh = pose_lms[11], pose_lms[12]
        l_el, r_el = pose_lms[13], pose_lms[14]
        l_wr, r_wr = pose_lms[15], pose_lms[16]
        l_hip, r_hip = pose_lms[23], pose_lms[24]

        if _vis(l_sh) >= 0.5 and _vis(r_sh) >= 0.5:
            torso_h = max(0.12, _torso_height(l_sh, r_sh, l_hip, r_hip))
            for sh, el, wr in ((l_sh, l_el, l_wr), (r_sh, r_el, r_wr)):
                if _vis(wr) < 0.5 or _vis(el) < 0.4:
                    continue
                if (
                    _z(wr) < _z(sh) - 0.18
                    and _z(el) < _z(sh) - 0.06
                    and abs(wr.y - sh.y) < 0.45 * torso_h
                    and abs(wr.x - sh.x) < 0.45 * torso_h
                ):
                    return 'Arm->Camera'

    return None


def _has_overhead_wave(xs: list[float | None], torso_h: float) -> bool:
    """Detect side-to-side overhead waving (TC 3-21.60 RALLY / ASSEMBLE)."""
    valid = [x for x in xs if x is not None]
    if len(valid) < 6:
        return False
    if (max(valid) - min(valid)) < 0.25 * torso_h:
        return False

    jitter = 0.025 * torso_h
    reversals = 0
    last_dir = 0
    anchor = valid[0]
    for x in valid[1:]:
        diff = x - anchor
        if abs(diff) >= jitter:
            cur_dir = 1 if diff > 0 else -1
            if last_dir != 0 and cur_dir != last_dir:
                reversals += 1
            last_dir = cur_dir
            anchor = x
    return reversals >= 2


def _classify_arm_signal(
    lms: list, wrist_history: deque[tuple[float | None, float | None]] | None = None
) -> tuple[str, str] | None:
    """Classify TC 3-21.60 long-range arm & formation visual signals from 33 pose landmarks."""
    if len(lms) < 25:
        if wrist_history is not None:
            wrist_history.append((None, None))
        return None

    nose = lms[0]
    l_sh, r_sh = lms[11], lms[12]
    l_wr, r_wr = lms[15], lms[16]
    l_hip, r_hip = lms[23], lms[24]

    if _vis(l_sh) < 0.5 or _vis(r_sh) < 0.5:
        if wrist_history is not None:
            wrist_history.append((None, None))
        return None

    torso_h = max(0.12, _torso_height(l_sh, r_sh, l_hip, r_hip))
    l_ok = _vis(l_wr) >= 0.5
    r_ok = _vis(r_wr) >= 0.5

    nose_y = nose.y if _vis(nose) >= 0.5 else min(l_sh.y, r_sh.y) - 0.15 * torso_h
    l_overhead = l_ok and (l_wr.y < nose_y - 0.05 * torso_h)
    r_overhead = r_ok and (r_wr.y < nose_y - 0.05 * torso_h)

    if wrist_history is not None:
        wrist_history.append(
            (l_wr.x if l_overhead else None, r_wr.x if r_overhead else None)
        )

    # 1. Both wrists raised above shoulders -> HALT
    if (
        l_ok
        and r_ok
        and l_wr.y < l_sh.y - 0.15 * torso_h
        and r_wr.y < r_sh.y - 0.15 * torso_h
    ):
        return ('HALT', 'Both Arms Up')

    min_sh_x = min(l_sh.x, r_sh.x)
    max_sh_x = max(l_sh.x, r_sh.x)
    sh_y = 0.5 * (l_sh.y + r_sh.y)

    # 2. Both arms extended straight horizontally to sides -> LINE formation
    if l_ok and r_ok:
        l_horiz = abs(l_wr.y - l_sh.y) < 0.30 * torso_h
        r_horiz = abs(r_wr.y - r_sh.y) < 0.30 * torso_h
        if l_horiz and r_horiz:
            left_x = min(l_wr.x, r_wr.x)
            right_x = max(l_wr.x, r_wr.x)
            if (
                left_x < min_sh_x - 0.45 * torso_h
                and right_x > max_sh_x + 0.45 * torso_h
            ):
                return ('LINE', 'Both Arms Horizontal')

        # 3. Both arms extended downward & outward ~45 deg -> WEDGE formation
        l_down_out = 0.35 * torso_h <= (l_wr.y - sh_y) <= 1.15 * torso_h
        r_down_out = 0.35 * torso_h <= (r_wr.y - sh_y) <= 1.15 * torso_h
        if l_down_out and r_down_out:
            left_x = min(l_wr.x, r_wr.x)
            right_x = max(l_wr.x, r_wr.x)
            if (
                left_x < min_sh_x - 0.28 * torso_h
                and right_x > max_sh_x + 0.28 * torso_h
            ):
                return ('WEDGE', 'Arms 45 deg Down')

    # 4. Single arm extended horizontally -> FLANK LEFT / FLANK RIGHT
    for wr, sh in ((l_wr, l_sh), (r_wr, r_sh)):
        if _vis(wr) < 0.5:
            continue
        if abs(wr.y - sh.y) < 0.35 * torso_h:
            if wr.x < sh.x - 0.55 * torso_h:
                return ('FLANK LEFT', 'Arm Left')
            if wr.x > sh.x + 0.55 * torso_h:
                return ('FLANK RIGHT', 'Arm Right')

    # 5. Overhead wrist: oscillating wave -> RALLY; static vertical -> HALT
    if l_overhead or r_overhead:
        if wrist_history is not None:
            l_hist = [p[0] for p in wrist_history]
            r_hist = [p[1] for p in wrist_history]
            if _has_overhead_wave(l_hist, torso_h) or _has_overhead_wave(
                r_hist, torso_h
            ):
                return ('RALLY', 'Overhead Wave')
        return ('HALT', 'Arm Raised')

    return None


def _classify_hand_signals(
    gestures_list: list, hand_lms_list: list
) -> list[tuple[str, str]]:
    """Map close-range hand gestures to TC 3-21.60 small-formation commands."""
    signals: list[tuple[str, str]] = []
    for idx, gest_cats in enumerate(gestures_list):
        if not gest_cats:
            continue
        cat = gest_cats[0]
        name = getattr(cat, 'category_name', '') or ''
        score = float(getattr(cat, 'score', 0.0) or 0.0)
        if not name or name == 'None' or score < 0.45:
            continue

        mapped = GESTURE_MAP.get(name)
        if mapped is None:
            continue
        cmd, src = mapped
        if name == 'Pointing_Up' and idx < len(hand_lms_list):
            hlm = hand_lms_list[idx]
            if len(hlm) >= 9:
                dx = float(hlm[8].x - hlm[5].x)
                dy = float(hlm[8].y - hlm[5].y)
                if abs(dx) > 1.3 * abs(dy) and abs(dx) > 0.06:
                    if dx < 0:
                        cmd, src = 'FLANK LEFT', 'Point Left'
                    else:
                        cmd, src = 'FLANK RIGHT', 'Point Right'
        signals.append((cmd, src))
    return signals


class PoseSignalTracker:
    """Real-time MediaPipe TC 3-21.60 visual signals + multi-person nearest-human tracker."""

    def __init__(
        self,
        model_dir: Path,
        num_poses: int = 3,
        num_hands: int = 2,
        debounce_window: int = 5,
        min_votes: int = 3,
        require_precursor: bool = True,
        precursor_hold_sec: float = 0.6,
        arm_timeout_sec: float = 6.0,
        camera_vfov_deg: float = 49.0,
        known_torso_m: float = 0.52,
        _skip_model_load: bool = False,
    ) -> None:
        self._pose = None
        self._gesture = None
        self._mp = None
        if not _skip_model_load:
            import mediapipe as mp
            from mediapipe.tasks import python as mp_python
            from mediapipe.tasks.python import vision

            self._mp = mp
            pose_path = model_dir / 'pose_landmarker_lite.task'
            gest_path = model_dir / 'gesture_recognizer.task'
            if not pose_path.exists() or not gest_path.exists():
                raise FileNotFoundError(
                    f'Missing MediaPipe .task models in {model_dir}. '
                    'Run: scripts/download_pose_models.sh'
                )

            pose_opts = vision.PoseLandmarkerOptions(
                base_options=mp_python.BaseOptions(model_asset_path=str(pose_path)),
                running_mode=vision.RunningMode.IMAGE,
                num_poses=max(1, int(num_poses)),
                min_pose_detection_confidence=0.5,
                min_pose_presence_confidence=0.5,
                min_tracking_confidence=0.5,
            )
            self._pose = vision.PoseLandmarker.create_from_options(pose_opts)

            gest_opts = vision.GestureRecognizerOptions(
                base_options=mp_python.BaseOptions(model_asset_path=str(gest_path)),
                running_mode=vision.RunningMode.IMAGE,
                num_hands=max(1, int(num_hands)),
                min_hand_detection_confidence=0.5,
                min_hand_presence_confidence=0.5,
                min_tracking_confidence=0.5,
            )
            self._gesture = vision.GestureRecognizer.create_from_options(gest_opts)

        self._history: deque[tuple[str, str]] = deque(maxlen=debounce_window)
        self._stop_history: deque[str] = deque(maxlen=debounce_window)
        self._wrist_history: deque[tuple[float | None, float | None]] = deque(maxlen=15)
        self._min_votes = min_votes

        self.require_precursor = require_precursor
        self.precursor_hold_sec = max(0.05, float(precursor_hold_sec))
        self.arm_timeout_sec = max(0.5, float(arm_timeout_sec))
        self.camera_vfov_deg = float(camera_vfov_deg)
        self.known_torso_m = float(known_torso_m)

        self._arm_state = 'IDLE' if require_precursor else 'ARMED'
        self._arming_started_at: float | None = None
        self._last_precursor_at: float | None = None
        self._armed_until: float | None = None

    def _update_arming_and_command(
        self,
        pose_lms: list,
        hand_lms: list,
        gestures_list: list,
        now: float,
    ) -> dict:
        precursor_src = _detect_point_at_camera(pose_lms, hand_lms)
        precursor_detected = precursor_src is not None

        arm_sig = (
            _classify_arm_signal(pose_lms, self._wrist_history) if pose_lms else None
        )
        hand_sigs = _classify_hand_signals(gestures_list, hand_lms)

        candidates: list[tuple[str, str]] = []
        if arm_sig is not None:
            candidates.append(arm_sig)
        candidates.extend(hand_sigs)

        if candidates:
            raw_cmd, raw_src = max(
                candidates, key=lambda c: COMMAND_PRIORITY.get(c[0], 0)
            )
        else:
            raw_cmd, raw_src = 'NONE', ''

        # Track debounced emergency stop even when IDLE (safety bypass).
        self._stop_history.append(raw_cmd if raw_cmd in STOP_COMMANDS else 'NONE')
        stop_votes = [c for c in self._stop_history if c in STOP_COMMANDS]
        emergency_stop = False
        emergency_stop_cmd = 'NONE'
        if stop_votes:
            top_stop, top_cnt = Counter(stop_votes).most_common(1)[0]
            if top_cnt >= self._min_votes:
                emergency_stop = True
                emergency_stop_cmd = top_stop

        arm_progress = 0.0
        arm_remaining = 0.0

        if not self.require_precursor:
            self._arm_state = 'ARMED'
            arm_progress = 1.0
            arm_remaining = self.arm_timeout_sec
        else:
            if self._arm_state == 'IDLE':
                if precursor_detected:
                    self._arm_state = 'ARMING'
                    self._arming_started_at = now
                    self._last_precursor_at = now
            elif self._arm_state == 'ARMING':
                if precursor_detected:
                    self._last_precursor_at = now
                    held = now - (self._arming_started_at or now)
                    arm_progress = float(min(1.0, held / self.precursor_hold_sec))
                    if held >= self.precursor_hold_sec:
                        self._arm_state = 'ARMED'
                        self._armed_until = now + self.arm_timeout_sec
                        self._history.clear()
                        self._wrist_history.clear()
                        arm_progress = 1.0
                        arm_remaining = self.arm_timeout_sec
                else:
                    if (
                        self._last_precursor_at is None
                        or (now - self._last_precursor_at) > 0.25
                    ):
                        self._arm_state = 'IDLE'
                        self._arming_started_at = None
                        self._last_precursor_at = None
                    else:
                        held = now - (self._arming_started_at or now)
                        arm_progress = float(min(1.0, held / self.precursor_hold_sec))
            elif self._arm_state == 'ARMED':
                if now >= (self._armed_until or 0.0):
                    self._arm_state = 'IDLE'
                    self._armed_until = None
                    self._arming_started_at = None
                    self._last_precursor_at = None
                    self._history.clear()
                    self._wrist_history.clear()
                else:
                    arm_progress = 1.0
                    if precursor_detected:
                        self._armed_until = now + self.arm_timeout_sec

        active_cmd = 'NONE'
        active_src = ''
        if self._arm_state == 'ARMED':
            self._history.append((raw_cmd, raw_src))
            non_none = [c for c, _ in self._history if c != 'NONE']
            if non_none:
                counts = Counter(non_none)
                best_cmd, best_cnt = counts.most_common(1)[0]
                if best_cnt >= self._min_votes:
                    active_cmd = best_cmd
                    for c, s in reversed(self._history):
                        if c == best_cmd:
                            active_src = s
                            break
                    if self.require_precursor and raw_cmd == active_cmd:
                        self._armed_until = now + self.arm_timeout_sec

            if self.require_precursor:
                arm_remaining = max(0.0, (self._armed_until or now) - now)

        return {
            'arm_signal': f'{arm_sig[0]} ({arm_sig[1]})' if arm_sig else None,
            'hand_signals': [f'{c} ({s})' for c, s in hand_sigs],
            'raw_command': raw_cmd,
            'active_command': active_cmd,
            'command_source': active_src,
            'emergency_stop': emergency_stop,
            'emergency_stop_command': emergency_stop_cmd,
            'arm_state': self._arm_state,
            'arm_progress': round(arm_progress, 3),
            'arm_remaining_sec': round(arm_remaining, 2),
            'precursor_detected': precursor_detected,
            'precursor_source': precursor_src or '',
        }

    def process(self, frame_bgr: np.ndarray) -> dict:
        """Detect all humans, nearest human, hand gestures, precursor arming, and command."""
        if self._pose is None or self._gesture is None or self._mp is None:
            raise RuntimeError(
                'PoseSignalTracker initialized with _skip_model_load=True'
            )

        t0 = time.perf_counter()
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        mp_image = self._mp.Image(image_format=self._mp.ImageFormat.SRGB, data=rgb)

        pose_res = self._pose.detect(mp_image)
        gest_res = self._gesture.recognize(mp_image)
        pose_ms = (time.perf_counter() - t0) * 1000.0

        all_poses = [list(p) for p in (pose_res.pose_landmarks or [])]
        nearest_human, all_humans = select_nearest_human(
            all_poses,
            camera_vfov_deg=self.camera_vfov_deg,
            known_torso_m=self.known_torso_m,
        )
        primary_pose = (
            all_poses[nearest_human.index]
            if nearest_human is not None
            else (all_poses[0] if all_poses else [])
        )
        hand_lms = [list(h) for h in (gest_res.hand_landmarks or [])]
        gestures_list = list(gest_res.gestures or [])

        state = self._update_arming_and_command(
            primary_pose, hand_lms, gestures_list, time.monotonic()
        )
        return {
            'pose_detected': bool(all_poses),
            'humans_detected': len(all_humans),
            'nearest_human': nearest_human,
            'all_humans': all_humans,
            'hands_detected': len(hand_lms),
            'pose_landmarks': primary_pose,
            'all_pose_landmarks': all_poses,
            'hand_landmarks': hand_lms,
            'pose_ms': round(pose_ms, 2),
            **state,
        }

    def draw(
        self,
        canvas: np.ndarray,
        result: dict,
        x_offset: int = 0,
        panel_w: int | None = None,
    ) -> None:
        """Render skeletons, nearest-human target box, arming state, and signal banner."""
        h = canvas.shape[0]
        w = panel_w if panel_w is not None else canvas.shape[1]

        all_poses = result.get('all_pose_landmarks')
        if all_poses is None:
            single = result.get('pose_landmarks') or []
            all_poses = [single] if single else []

        nearest: HumanObservation | None = result.get('nearest_human')
        nearest_idx = nearest.index if nearest is not None else 0

        for idx, pose_lms in enumerate(all_poses):
            is_nearest = idx == nearest_idx
            line_color = (70, 235, 110) if is_nearest else (175, 165, 120)
            pts: dict[int, tuple[int, int]] = {}
            for lm_idx, lm in enumerate(pose_lms):
                if _vis(lm) >= 0.4:
                    pts[lm_idx] = (
                        x_offset + int(round(lm.x * w)),
                        int(round(lm.y * h)),
                    )
            for a, b in POSE_CONNECTIONS:
                if a in pts and b in pts:
                    cv2.line(canvas, pts[a], pts[b], line_color, 2, cv2.LINE_AA)
            for lm_idx, pt in pts.items():
                if lm_idx >= 11 or lm_idx == 0:
                    cv2.circle(canvas, pt, 4, (255, 255, 255), -1, cv2.LINE_AA)

        for obs in result.get('all_humans') or []:
            x0, y0, x1, y1 = obs.bbox
            px0 = x_offset + int(round(x0 * w))
            py0 = int(round(y0 * h))
            px1 = x_offset + int(round(x1 * w))
            py1 = int(round(y1 * h))
            is_nearest = nearest is not None and obs.index == nearest.index
            box_color = (60, 235, 90) if is_nearest else (140, 140, 160)
            thickness = 2 if is_nearest else 1
            cv2.rectangle(canvas, (px0, py0), (px1, py1), box_color, thickness)
            tag = (
                f'NEAREST ~{obs.estimated_distance_m:.1f}m'
                if is_nearest
                else f'HUMAN ~{obs.estimated_distance_m:.1f}m'
            )
            cv2.putText(
                canvas,
                tag,
                (px0 + 4, max(20, py0 - 6)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.48,
                box_color,
                1,
                cv2.LINE_AA,
            )

        for hlm in result.get('hand_landmarks') or []:
            hpts = [
                (x_offset + int(round(lm.x * w)), int(round(lm.y * h))) for lm in hlm
            ]
            for a, b in HAND_CONNECTIONS:
                if a < len(hpts) and b < len(hpts):
                    cv2.line(canvas, hpts[a], hpts[b], (220, 90, 245), 2, cv2.LINE_AA)
            for pt in hpts:
                cv2.circle(canvas, pt, 3, (80, 235, 255), -1, cv2.LINE_AA)

        arm_state = result.get('arm_state', 'ARMED')
        cmd = result.get('active_command', 'NONE')
        cx = x_offset + w // 2

        if cmd and cmd != 'NONE':
            src = result.get('command_source', '')
            rem = result.get('arm_remaining_sec', 0.0)
            tail = f' [{rem:.1f}s]' if self.require_precursor else ''
            banner = f'SIGNAL: {cmd}' + (f' ({src})' if src else '') + tail
            color = COMMAND_COLORS_BGR.get(cmd, (240, 200, 60))
            (tw, th), _ = cv2.getTextSize(banner, cv2.FONT_HERSHEY_SIMPLEX, 0.58, 2)
            bx0 = max(x_offset + 8, cx - tw // 2 - 14)
            bx1 = min(x_offset + w - 8, cx + tw // 2 + 14)
            cv2.rectangle(canvas, (bx0, 12), (bx1, 18 + th + 12), (16, 16, 16), -1)
            cv2.rectangle(canvas, (bx0, 12), (bx1, 18 + th + 12), color, 2)
            cv2.putText(
                canvas,
                banner,
                (bx0 + 12, 16 + th),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.58,
                color,
                2,
                cv2.LINE_AA,
            )
        elif arm_state == 'ARMING':
            prog = float(result.get('arm_progress', 0.0))
            banner = f'ARMING... {int(prog * 100)}% (Point at camera)'
            color = (240, 210, 60)
            (tw, th), _ = cv2.getTextSize(banner, cv2.FONT_HERSHEY_SIMPLEX, 0.50, 1)
            bx0 = max(x_offset + 8, cx - tw // 2 - 14)
            bx1 = min(x_offset + w - 8, cx + tw // 2 + 14)
            cv2.rectangle(canvas, (bx0, 12), (bx1, 24 + th + 14), (16, 16, 16), -1)
            cv2.rectangle(canvas, (bx0, 12), (bx1, 24 + th + 14), color, 1)
            cv2.putText(
                canvas,
                banner,
                (bx0 + 12, 16 + th),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.50,
                color,
                1,
                cv2.LINE_AA,
            )
            bar_w = max(10, bx1 - bx0 - 24)
            fill_w = int(round(bar_w * min(max(prog, 0.0), 1.0)))
            cv2.rectangle(
                canvas,
                (bx0 + 12, 22 + th),
                (bx0 + 12 + bar_w, 28 + th),
                (45, 55, 70),
                -1,
            )
            cv2.rectangle(
                canvas,
                (bx0 + 12, 22 + th),
                (bx0 + 12 + fill_w, 28 + th),
                color,
                -1,
            )
        elif arm_state == 'ARMED' and self.require_precursor:
            rem = result.get('arm_remaining_sec', 0.0)
            banner = f'ARMED ({rem:.1f}s) - Show TC 3-21.60 signal'
            color = (80, 235, 255)
            (tw, th), _ = cv2.getTextSize(banner, cv2.FONT_HERSHEY_SIMPLEX, 0.48, 1)
            bx0 = max(x_offset + 8, cx - tw // 2 - 12)
            bx1 = min(x_offset + w - 8, cx + tw // 2 + 12)
            cv2.rectangle(canvas, (bx0, 12), (bx1, 18 + th + 10), (16, 16, 16), -1)
            cv2.rectangle(canvas, (bx0, 12), (bx1, 18 + th + 10), color, 1)
            cv2.putText(
                canvas,
                banner,
                (bx0 + 10, 15 + th),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.48,
                color,
                1,
                cv2.LINE_AA,
            )
        elif self.require_precursor:
            banner = 'SIGNALS: STANDBY (Point at camera to arm)'
            (tw, th), _ = cv2.getTextSize(banner, cv2.FONT_HERSHEY_SIMPLEX, 0.44, 1)
            bx0 = max(x_offset + 8, cx - tw // 2 - 10)
            bx1 = min(x_offset + w - 8, cx + tw // 2 + 10)
            cv2.rectangle(canvas, (bx0, 12), (bx1, 16 + th + 8), (18, 18, 18), -1)
            cv2.rectangle(canvas, (bx0, 12), (bx1, 16 + th + 8), (95, 110, 130), 1)
            cv2.putText(
                canvas,
                banner,
                (bx0 + 9, 14 + th),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.44,
                (180, 195, 215),
                1,
                cv2.LINE_AA,
            )

    def close(self) -> None:
        if self._pose is not None:
            self._pose.close()
        if self._gesture is not None:
            self._gesture.close()
