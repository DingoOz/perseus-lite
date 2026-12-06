"""Unit tests for YOLO ONNX decoding, filtering, and capture deduplication."""

from __future__ import annotations

import numpy as np

from perseus_mission_planner.detector import (
    CaptureDeduplicator,
    annotate_detections,
    decode_yolov8_output,
    letterbox_image,
)


def test_letterbox_preserves_aspect_ratio() -> None:
    """640x480 image letterboxed to 640x640 should have scale 1.0 and vertical pad 80."""
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    padded, scale, pad_w, pad_h = letterbox_image(img, target_size=640)
    assert padded.shape == (640, 640, 3)
    assert abs(scale - 1.0) < 1e-6
    assert pad_w == 0
    assert pad_h == 80


def test_decode_yolov8_output_filters_items_and_humans() -> None:
    """Decode (1, 84, 10) tensor: keep person & backpack, drop non-interest chair."""
    raw = np.zeros((1, 84, 10), dtype=np.float32)

    # Anchor 0: person (class 0) at center (320, 320) size 100x200, conf 0.92
    raw[0, 0:4, 0] = [320.0, 320.0, 100.0, 200.0]
    raw[0, 4 + 0, 0] = 0.92

    # Anchor 1: duplicate overlapping person with lower conf 0.70 (suppressed by NMS)
    raw[0, 0:4, 1] = [322.0, 322.0, 100.0, 200.0]
    raw[0, 4 + 0, 1] = 0.70

    # Anchor 2: backpack (class 24) at (120, 260) size 60x80, conf 0.85
    raw[0, 0:4, 2] = [120.0, 260.0, 60.0, 80.0]
    raw[0, 4 + 24, 2] = 0.85

    # Anchor 3: chair (class 56) conf 0.90 -> NOT in items_of_interest, should be filtered
    raw[0, 0:4, 3] = [500.0, 300.0, 80.0, 120.0]
    raw[0, 4 + 56, 3] = 0.90

    dets = decode_yolov8_output(
        raw_output=raw,
        frame_shape=(480, 640),
        scale=1.0,
        pad_w=0,
        pad_h=80,
        conf_threshold=0.45,
        iou_threshold=0.45,
        items_of_interest={'backpack', 'bottle'},
    )
    assert len(dets) == 2
    assert dets[0].label == 'person' and dets[0].category == 'human'
    assert dets[1].label == 'backpack' and dets[1].category == 'item'

    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    annotated = annotate_detections(
        frame, dets, robot_x=1.2, robot_y=3.4, timestamp_label='12:00:00Z'
    )
    assert annotated.shape == frame.shape
    assert np.any(annotated > 0)


def test_capture_deduplicator_cooldown_and_spatial_grid() -> None:
    """Same object in same cell is throttled; new cell or expired cooldown passes."""
    dedup = CaptureDeduplicator(cooldown_s=8.0, spatial_grid_m=1.0)
    assert dedup.should_capture('person', 0.2, 0.3, now=10.0) is True
    # Same cell 2s later -> throttled
    assert dedup.should_capture('person', 0.5, 0.4, now=12.0) is False
    # Different object in same cell -> allowed
    assert dedup.should_capture('backpack', 0.5, 0.4, now=12.0) is True
    # Same object in different 1m grid cell -> allowed
    assert dedup.should_capture('person', 1.8, 0.4, now=12.5) is True
    # Original cell after cooldown -> allowed again
    assert dedup.should_capture('person', 0.2, 0.3, now=19.0) is True
