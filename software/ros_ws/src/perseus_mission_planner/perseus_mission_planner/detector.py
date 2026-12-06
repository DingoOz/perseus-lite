"""Lightweight YOLO ONNX (OpenCV DNN) + HOG fallback human & item-of-interest detector."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import time

import cv2
import numpy as np

# Standard 80-class object index mapping (class_id -> label).
_COCO_INDEX_TO_NAME: dict[int, str] = {
    0: 'person',
    1: 'bicycle',
    2: 'car',
    3: 'motorcycle',
    4: 'airplane',
    5: 'bus',
    6: 'train',
    7: 'truck',
    8: 'boat',
    9: 'traffic light',
    10: 'fire hydrant',
    11: 'stop sign',
    12: 'parking meter',
    13: 'bench',
    14: 'bird',
    15: 'cat',
    16: 'dog',
    17: 'horse',
    18: 'sheep',
    19: 'cow',
    20: 'elephant',
    21: 'bear',
    22: 'zebra',
    23: 'giraffe',
    24: 'backpack',
    25: 'umbrella',
    26: 'handbag',
    27: 'tie',
    28: 'suitcase',
    29: 'frisbee',
    30: 'skis',
    31: 'snowboard',
    32: 'sports ball',
    33: 'kite',
    34: 'baseball bat',
    35: 'baseball glove',
    36: 'skateboard',
    37: 'surfboard',
    38: 'tennis racket',
    39: 'bottle',
    40: 'wine glass',
    41: 'cup',
    42: 'fork',
    43: 'knife',
    44: 'spoon',
    45: 'bowl',
    46: 'banana',
    47: 'apple',
    48: 'sandwich',
    49: 'orange',
    50: 'broccoli',
    51: 'carrot',
    52: 'hot dog',
    53: 'pizza',
    54: 'donut',
    55: 'cake',
    56: 'chair',
    57: 'couch',
    58: 'potted plant',
    59: 'bed',
    60: 'dining table',
    61: 'toilet',
    62: 'tv',
    63: 'laptop',
    64: 'mouse',
    65: 'remote',
    66: 'keyboard',
    67: 'cell phone',
    68: 'microwave',
    69: 'oven',
    70: 'toaster',
    71: 'sink',
    72: 'refrigerator',
    73: 'book',
    74: 'clock',
    75: 'vase',
    76: 'scissors',
    77: 'teddy bear',
    78: 'hair drier',
    79: 'toothbrush',
}

DEFAULT_ITEMS_OF_INTEREST: tuple[str, ...] = (
    'person',
    'backpack',
    'handbag',
    'suitcase',
    'bottle',
    'laptop',
    'cell phone',
    'knife',
    'scissors',
    'bicycle',
    'car',
    'motorcycle',
    'truck',
)


@dataclass(frozen=True)
class Detection:
    """Single detected object or human in pixel coordinates."""

    class_id: int
    label: str
    category: str  # 'human' or 'item'
    confidence: float
    bbox_px: tuple[int, int, int, int]  # (x1, y1, x2, y2)


def letterbox_image(
    frame_bgr: np.ndarray, target_size: int = 640
) -> tuple[np.ndarray, float, int, int]:
    """Resize with aspect ratio preserved and pad to a square target_size."""
    h, w = frame_bgr.shape[:2]
    scale = min(target_size / float(w), target_size / float(h))
    new_w = max(1, int(round(w * scale)))
    new_h = max(1, int(round(h * scale)))
    resized = cv2.resize(frame_bgr, (new_w, new_h), interpolation=cv2.INTER_LINEAR)

    pad_w = (target_size - new_w) // 2
    pad_h = (target_size - new_h) // 2
    padded = np.full((target_size, target_size, 3), 114, dtype=np.uint8)
    padded[pad_h : pad_h + new_h, pad_w : pad_w + new_w] = resized
    return padded, scale, pad_w, pad_h


def decode_yolov8_output(
    raw_output: np.ndarray,
    frame_shape: tuple[int, int],
    scale: float,
    pad_w: int,
    pad_h: int,
    conf_threshold: float = 0.45,
    iou_threshold: float = 0.45,
    items_of_interest: set[str] | None = None,
) -> list[Detection]:
    """Decode YOLOv8/YOLO11 (1, 4+C, N) tensor into filtered NMS Detections."""
    arr = np.squeeze(raw_output)
    if arr.ndim != 2:
        return []
    # Expect shape (4 + num_classes, num_anchors); transpose to (N, 4 + num_classes)
    if arr.shape[0] == 4 + len(_COCO_INDEX_TO_NAME) or arr.shape[0] < arr.shape[1]:
        arr = arr.T
    if arr.shape[1] < 5:
        return []

    boxes_xywh = arr[:, :4]
    class_scores = arr[:, 4:]
    class_ids = np.argmax(class_scores, axis=1)
    confidences = class_scores[np.arange(len(class_ids)), class_ids]

    keep = confidences >= float(conf_threshold)
    if not np.any(keep):
        return []

    boxes_xywh = boxes_xywh[keep]
    class_ids = class_ids[keep]
    confidences = confidences[keep]

    frame_h, frame_w = frame_shape
    nms_boxes: list[list[int]] = []
    nms_scores: list[float] = []
    candidates: list[tuple[int, str, str, float, tuple[int, int, int, int]]] = []

    allowed = (
        {s.strip().lower() for s in items_of_interest}
        if items_of_interest is not None
        else None
    )

    for (cx, cy, bw, bh), cid, conf in zip(boxes_xywh, class_ids, confidences):
        cid_int = int(cid)
        label = _COCO_INDEX_TO_NAME.get(cid_int, f'class_{cid_int}')
        is_human = label == 'person'
        if not is_human and allowed is not None and label.lower() not in allowed:
            continue

        x1 = int(round(((float(cx) - float(bw) * 0.5) - pad_w) / scale))
        y1 = int(round(((float(cy) - float(bh) * 0.5) - pad_h) / scale))
        x2 = int(round(((float(cx) + float(bw) * 0.5) - pad_w) / scale))
        y2 = int(round(((float(cy) + float(bh) * 0.5) - pad_h) / scale))

        x1 = max(0, min(frame_w - 1, x1))
        y1 = max(0, min(frame_h - 1, y1))
        x2 = max(x1 + 1, min(frame_w, x2))
        y2 = max(y1 + 1, min(frame_h, y2))

        nms_boxes.append([x1, y1, x2 - x1, y2 - y1])
        nms_scores.append(float(conf))
        candidates.append(
            (
                cid_int,
                label,
                'human' if is_human else 'item',
                float(conf),
                (x1, y1, x2, y2),
            )
        )

    if not nms_boxes:
        return []

    indices = cv2.dnn.NMSBoxes(
        nms_boxes, nms_scores, float(conf_threshold), float(iou_threshold)
    )
    if len(indices) == 0:
        return []

    results: list[Detection] = []
    for raw_idx in np.array(indices).flatten():
        cid_int, label, category, conf, bbox = candidates[int(raw_idx)]
        results.append(
            Detection(
                class_id=cid_int,
                label=label,
                category=category,
                confidence=round(conf, 3),
                bbox_px=bbox,
            )
        )
    results.sort(key=lambda d: (0 if d.category == 'human' else 1, -d.confidence))
    return results


class ReconDetector:
    """Runs lightweight YOLOv8n ONNX via OpenCV DNN, with HOG person fallback."""

    def __init__(
        self,
        model_path: str | Path = '',
        input_size: int = 640,
        conf_threshold: float = 0.45,
        iou_threshold: float = 0.45,
        items_of_interest: list[str] | tuple[str, ...] = DEFAULT_ITEMS_OF_INTEREST,
    ) -> None:
        self.model_path = Path(model_path).expanduser() if model_path else Path('')
        self.input_size = int(input_size)
        self.conf_threshold = float(conf_threshold)
        self.iou_threshold = float(iou_threshold)
        self.items_of_interest: set[str] = {
            s.strip().lower() for s in items_of_interest if s.strip()
        }
        self.items_of_interest.add('person')

        self._net: cv2.dnn.Net | None = None
        self._hog: cv2.HOGDescriptor | None = None
        self.backend_name: str = 'uninitialized'
        self.load_error: str = ''
        self._load()

    def _load(self) -> None:
        if self.model_path and self.model_path.is_file():
            try:
                self._net = cv2.dnn.readNetFromONNX(str(self.model_path))
                self._net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
                self._net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
                self.backend_name = f'yolov8-onnx ({self.model_path.name})'
                self.load_error = ''
                return
            except Exception as exc:  # noqa: BLE001
                self.load_error = f'Failed to load ONNX model: {exc}'

        # Graceful fallback so human capture still works before downloading YOLO ONNX
        self._hog = cv2.HOGDescriptor()
        self._hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        self.backend_name = 'hog-person-fallback'
        if not self.load_error:
            self.load_error = (
                f'YOLO ONNX model not found at {self.model_path}. '
                'Run download_yolo_model.sh for full item-of-interest detection.'
            )

    def set_items_of_interest(self, items: list[str]) -> None:
        """Update the active item-of-interest filter list (person always kept)."""
        cleaned = {s.strip().lower() for s in items if s.strip()}
        cleaned.add('person')
        self.items_of_interest = cleaned

    def detect(self, frame_bgr: np.ndarray) -> list[Detection]:
        """Run object + human detection on a BGR image."""
        if frame_bgr is None or frame_bgr.size == 0:
            return []
        if self._net is not None:
            padded, scale, pad_w, pad_h = letterbox_image(frame_bgr, self.input_size)
            blob = cv2.dnn.blobFromImage(
                padded,
                scalefactor=1.0 / 255.0,
                size=(self.input_size, self.input_size),
                swapRB=True,
                crop=False,
            )
            self._net.setInput(blob)
            raw_out = self._net.forward()
            return decode_yolov8_output(
                raw_out,
                frame_shape=(frame_bgr.shape[0], frame_bgr.shape[1]),
                scale=scale,
                pad_w=pad_w,
                pad_h=pad_h,
                conf_threshold=self.conf_threshold,
                iou_threshold=self.iou_threshold,
                items_of_interest=self.items_of_interest,
            )

        if self._hog is not None:
            rects, weights = self._hog.detectMultiScale(
                frame_bgr, winStride=(8, 8), padding=(8, 8), scale=1.06
            )
            detections: list[Detection] = []
            for (x, y, w, h), weight in zip(rects, weights):
                conf = float(1.0 / (1.0 + math.exp(-float(weight))))
                if conf >= self.conf_threshold:
                    detections.append(
                        Detection(
                            class_id=0,
                            label='person',
                            category='human',
                            confidence=round(conf, 3),
                            bbox_px=(int(x), int(y), int(x + w), int(y + h)),
                        )
                    )
            return detections
        return []


class CaptureDeduplicator:
    """Rate-limits captures per (label, spatial grid cell) to avoid duplicate spam."""

    def __init__(self, cooldown_s: float = 8.0, spatial_grid_m: float = 1.0) -> None:
        self.cooldown_s = max(0.5, float(cooldown_s))
        self.spatial_grid_m = max(0.2, float(spatial_grid_m))
        self._last_seen: dict[tuple[str, int, int], float] = {}

    def should_capture(
        self, label: str, robot_x: float, robot_y: float, now: float | None = None
    ) -> bool:
        """Return True if this detection should trigger a new saved image capture."""
        ts = time.monotonic() if now is None else float(now)
        gx = int(math.floor(float(robot_x) / self.spatial_grid_m))
        gy = int(math.floor(float(robot_y) / self.spatial_grid_m))
        key = (label.strip().lower(), gx, gy)
        prev = self._last_seen.get(key)
        if prev is not None and (ts - prev) < self.cooldown_s:
            return False
        self._last_seen[key] = ts
        return True

    def reset(self) -> None:
        """Clear all cooldown history (e.g. when starting a new mission)."""
        self._last_seen.clear()


def annotate_detections(
    frame_bgr: np.ndarray,
    detections: list[Detection],
    robot_x: float = 0.0,
    robot_y: float = 0.0,
    timestamp_label: str = '',
) -> np.ndarray:
    """Return a copy of frame_bgr annotated with bounding boxes and HUD telemetry."""
    out = frame_bgr.copy()
    for det in detections:
        x1, y1, x2, y2 = det.bbox_px
        color = (72, 220, 95) if det.category == 'human' else (40, 185, 255)
        cv2.rectangle(out, (x1, y1), (x2, y2), color, 2)
        tag = f'{det.label.upper()} {det.confidence * 100:.0f}%'
        (tw, th), _ = cv2.getTextSize(tag, cv2.FONT_HERSHEY_SIMPLEX, 0.52, 1)
        y_top = max(0, y1 - th - 8)
        cv2.rectangle(out, (x1, y_top), (x1 + tw + 8, y_top + th + 6), color, -1)
        cv2.putText(
            out,
            tag,
            (x1 + 4, y_top + th + 2),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (12, 16, 20),
            1,
            cv2.LINE_AA,
        )

    hud = f'POS ({robot_x:.2f}, {robot_y:.2f})'
    if timestamp_label:
        hud = f'{timestamp_label} | {hud}'
    cv2.rectangle(out, (0, 0), (out.shape[1], 26), (14, 18, 24), -1)
    cv2.putText(
        out,
        hud,
        (8, 18),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.5,
        (220, 232, 242),
        1,
        cv2.LINE_AA,
    )
    return out
