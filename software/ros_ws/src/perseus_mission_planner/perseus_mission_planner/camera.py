"""Logitech C920 V4L2 camera helper for Perseus Lite mission planner."""

from __future__ import annotations

from pathlib import Path

import cv2

DEFAULT_C920_BY_ID = '/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920-video-index0'


def resolve_camera_device(device: str) -> int | str:
    """Resolve a camera device specification, preferring Logitech C920 by-id."""
    cleaned = device.strip()
    if cleaned.lower() in {'', 'auto', 'c920'}:
        c920 = Path(DEFAULT_C920_BY_ID)
        if c920.exists():
            return str(c920.resolve())
        by_id_dir = Path('/dev/v4l/by-id')
        if by_id_dir.is_dir():
            for entry in sorted(by_id_dir.iterdir()):
                if 'c920' in entry.name.lower() and 'index0' in entry.name.lower():
                    return str(entry.resolve())
        return 0
    if cleaned.isdigit():
        return int(cleaned)
    return cleaned


def open_camera(
    device: str = 'auto',
    width: int = 640,
    height: int = 480,
    fps: float = 20.0,
    use_mjpg: bool = True,
) -> tuple[cv2.VideoCapture, str]:
    """Open a V4L2 webcam (preferring Logitech C920) with low-latency settings."""
    resolved = resolve_camera_device(device)
    cap = cv2.VideoCapture(resolved, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap.release()
        cap = cv2.VideoCapture(resolved)
    if not cap.isOpened():
        raise RuntimeError(
            f'Failed to open camera device: {device} (resolved={resolved})'
        )

    if use_mjpg:
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(width))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(height))
    cap.set(cv2.CAP_PROP_FPS, float(fps))
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    actual_fps = float(cap.get(cv2.CAP_PROP_FPS))
    desc = f'{resolved} ({actual_w}x{actual_h}@{actual_fps:.0f}fps)'
    return cap, desc
