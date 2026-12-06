"""Optional off-road terrain segmentation, safest-path estimator, and capture recorder.

Ported from simple_nav_plan_b/src/simple_nav/realtime.py so Perseus Lite supports
the full CaT/CaSSeD terrain segmentation + safest-path arrow pipeline whenever
exported ONNX or OpenVINO models are provided.
"""

from __future__ import annotations

from datetime import datetime, timezone
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

SAFETY_WEIGHTS: dict[str, float] = {
    'smooth trail': 1.0,
    'rough trail': 0.75,
    'small vegetation': 0.25,
    'forest': 0.0,
    'sky': 0.0,
    'obstacle': -1.0,
    'sedan': 1.0,
    'pickup': 0.80,
    'off-road': 0.50,
    'background': 0.0,
}


class TerrainInferenceEngine:
    """Wrapper around ONNX Runtime or OpenVINO for static-shape segmentation models."""

    def __init__(
        self, model_dir: Path, backend: str = 'onnx', device: str = 'CPU'
    ) -> None:
        meta_path = model_dir / 'model_meta.json'
        if not meta_path.exists():
            raise FileNotFoundError(f'Missing model metadata: {meta_path}')
        self.meta = json.loads(meta_path.read_text(encoding='utf-8'))

        self.dataset_name: str = str(self.meta.get('dataset', model_dir.name))
        self.img_h = int(self.meta['img_height'])
        self.img_w = int(self.meta['img_width'])
        self.mean = np.array(self.meta['mean'], dtype=np.float32).reshape(1, 1, 3)
        self.std = np.array(self.meta['std'], dtype=np.float32).reshape(1, 1, 3)
        self.class_names: list[str] = list(self.meta['class_names'])
        colors_rgb = np.array(self.meta['class_colors_rgb'], dtype=np.uint8)
        self.lut_bgr = colors_rgb[:, ::-1].copy()

        self.backend, self.device_label, self._infer_fn = self._init_backend(
            model_dir, backend, device
        )

    def _init_backend(self, model_dir: Path, backend: str, device: str):
        ov_xml = model_dir / 'openvino' / 'model.xml'
        onnx_path = model_dir / 'model.onnx'

        if backend == 'openvino':
            try:
                import openvino as ov

                if ov_xml.exists():
                    core = ov.Core()
                    model = core.read_model(str(ov_xml))
                    compiled = core.compile_model(model, device.upper())
                    output_layer = compiled.output(0)

                    def run_ov(inp: np.ndarray) -> np.ndarray:
                        return compiled({0: inp})[output_layer]

                    return 'openvino', device.upper(), run_ov
            except Exception as exc:
                print(
                    f'[warn] OpenVINO init failed ({exc}); falling back to ONNX Runtime.',
                    file=sys.stderr,
                )

        if onnx_path.exists():
            import onnxruntime as ort

            sess = ort.InferenceSession(
                str(onnx_path), providers=['CPUExecutionProvider']
            )
            input_name = sess.get_inputs()[0].name
            output_name = sess.get_outputs()[0].name

            def run_onnx(inp: np.ndarray) -> np.ndarray:
                return sess.run([output_name], {input_name: inp})[0]

            return 'onnx', 'CPU', run_onnx

        raise FileNotFoundError(
            f'No usable model found in {model_dir} (checked {ov_xml} and {onnx_path})'
        )

    def predict(self, frame_bgr: np.ndarray) -> tuple[np.ndarray, float]:
        """Run segmentation on one BGR frame; return (label_mask_hw, infer_ms)."""
        resized = cv2.resize(
            frame_bgr, (self.img_w, self.img_h), interpolation=cv2.INTER_LINEAR
        )
        rgb = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        norm = (rgb - self.mean) / self.std
        chw = np.transpose(norm, (2, 0, 1))[np.newaxis, ...].copy()

        t0 = time.perf_counter()
        logits = self._infer_fn(chw)
        infer_ms = (time.perf_counter() - t0) * 1000.0

        mask = np.argmax(logits[0], axis=0).astype(np.uint8)
        return mask, infer_ms


class PathEstimator:
    """Compute smoothed safest-path-forward vector from a semantic segmentation mask."""

    def __init__(self, class_names: list[str], ema_alpha: float = 0.25) -> None:
        weights = [
            SAFETY_WEIGHTS.get(name.strip().lower(), 0.0) for name in class_names
        ]
        self.weight_lut = np.array(weights, dtype=np.float32)
        self.ema_alpha = ema_alpha
        self._smooth_x: float | None = None
        self._smooth_conf: float | None = None

    def estimate(self, mask_hw: np.ndarray) -> dict:
        h, w = mask_hw.shape
        y0 = int(h * 0.45)
        y1 = max(y0 + 1, int(h * 0.95))
        roi = mask_hw[y0:y1, :]

        clipped = np.clip(roi, 0, len(self.weight_lut) - 1)
        safety_map = self.weight_lut[clipped]

        row_weights = np.linspace(0.6, 1.4, safety_map.shape[0], dtype=np.float32)[
            :, None
        ]
        col_profile = (safety_map * row_weights).sum(axis=0) / float(row_weights.sum())

        win = max(3, int(round(w * 0.12)) | 1)
        kernel = np.ones(win, dtype=np.float32) / float(win)
        smoothed = np.convolve(col_profile, kernel, mode='same')

        x_norms = np.linspace(-1.0, 1.0, w, dtype=np.float32)
        biased = smoothed * (1.0 - 0.08 * np.abs(x_norms))

        best_col = int(np.argmax(biased))
        raw_x = float(x_norms[best_col])
        raw_conf = float(np.clip(smoothed[best_col], 0.0, 1.0))

        if self._smooth_x is None:
            self._smooth_x = raw_x
            self._smooth_conf = raw_conf
        else:
            a = self.ema_alpha
            self._smooth_x = (1.0 - a) * self._smooth_x + a * raw_x
            self._smooth_conf = (1.0 - a) * self._smooth_conf + a * raw_conf

        angle_deg = float(self._smooth_x * 45.0)
        conf = float(self._smooth_conf)
        blocked = conf < 0.15
        if blocked:
            direction = 'BLOCKED'
        elif abs(angle_deg) < 6.0:
            direction = 'STRAIGHT'
        elif angle_deg < 0.0:
            direction = 'LEFT'
        else:
            direction = 'RIGHT'

        return {
            'target_x_norm': round(self._smooth_x, 4),
            'angle_deg': round(angle_deg, 2),
            'confidence': round(conf, 4),
            'blocked': blocked,
            'direction': direction,
        }


def draw_safe_path_arrow(
    canvas: np.ndarray,
    frame_w: int,
    frame_h: int,
    path_info: dict,
    human_command: str = 'NONE',
) -> None:
    """Draw safest-path-forward vector arrow and status pill at bottom-center."""
    anchor_x = frame_w // 2
    anchor_y = int(frame_h * 0.90)

    conf = float(path_info['confidence'])
    blocked = bool(path_info['blocked'])
    angle_deg = float(path_info['angle_deg'])
    direction = str(path_info['direction'])

    override_stop = human_command in ('FREEZE', 'HALT', 'GET DOWN')
    if override_stop:
        label = f'PATH: [HUMAN OVERRIDE: {human_command}]'
        pill_color = (
            (50, 50, 240) if human_command in ('FREEZE', 'HALT') else (40, 185, 245)
        )
    elif blocked:
        label = 'PATH: STOP / BLOCKED'
        pill_color = (40, 40, 220)
    else:
        if conf >= 0.55:
            color = (60, 220, 80)
        elif conf >= 0.20:
            color = (40, 190, 245)
        else:
            color = (50, 70, 235)

        length = int(frame_h * (0.14 + 0.24 * min(conf, 1.0)))
        rad = np.deg2rad(angle_deg)
        tip_x = int(round(anchor_x + length * np.sin(rad)))
        tip_y = int(round(anchor_y - length * np.cos(rad)))

        cv2.circle(canvas, (anchor_x, anchor_y), 7, (0, 0, 0), -1, cv2.LINE_AA)
        cv2.circle(canvas, (anchor_x, anchor_y), 4, color, -1, cv2.LINE_AA)
        cv2.arrowedLine(
            canvas,
            (anchor_x, anchor_y),
            (tip_x, tip_y),
            (0, 0, 0),
            7,
            cv2.LINE_AA,
            tipLength=0.28,
        )
        cv2.arrowedLine(
            canvas,
            (anchor_x, anchor_y),
            (tip_x, tip_y),
            color,
            3,
            cv2.LINE_AA,
            tipLength=0.28,
        )
        label = f'PATH: {direction} ({angle_deg:+.1f} deg) | Safe: {conf * 100:.0f}%'
        pill_color = color

    (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.52, 1)
    px0 = max(8, anchor_x - tw // 2 - 12)
    px1 = min(frame_w - 8, anchor_x + tw // 2 + 12)
    py0 = max(8, frame_h - th - 18)
    py1 = frame_h - 6
    cv2.rectangle(canvas, (px0, py0), (px1, py1), (16, 16, 16), -1)
    cv2.rectangle(canvas, (px0, py0), (px1, py1), pill_color, 1)
    cv2.putText(
        canvas,
        label,
        (px0 + 10, py1 - 6),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.52,
        (245, 245, 245),
        1,
        cv2.LINE_AA,
    )


class CaptureSession:
    """Record raw video, annotated video, and per-frame JSONL telemetry."""

    def __init__(
        self,
        base_dir: Path,
        source_desc: str,
        dataset_name: str = 'human_nav',
        fps_hint: float = 20.0,
    ) -> None:
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.session_dir = base_dir / f'{dataset_name}_{stamp}'
        self.session_dir.mkdir(parents=True, exist_ok=True)
        self.source_desc = source_desc
        self.fps_hint = fps_hint
        self.frame_count = 0
        self.raw_writer: cv2.VideoWriter | None = None
        self.ann_writer: cv2.VideoWriter | None = None
        self.log_file = (self.session_dir / 'telemetry.jsonl').open(
            'w', encoding='utf-8'
        )

    def write_frame(
        self,
        raw_bgr: np.ndarray,
        annotated_bgr: np.ndarray,
        record: dict,
    ) -> None:
        self.frame_count += 1
        fourcc = cv2.VideoWriter_fourcc(*'mp4v')
        if self.raw_writer is None:
            rh, rw = raw_bgr.shape[:2]
            self.raw_writer = cv2.VideoWriter(
                str(self.session_dir / 'raw.mp4'), fourcc, self.fps_hint, (rw, rh)
            )
        if self.ann_writer is None:
            ah, aw = annotated_bgr.shape[:2]
            self.ann_writer = cv2.VideoWriter(
                str(self.session_dir / 'annotated.mp4'),
                fourcc,
                self.fps_hint,
                (aw, ah),
            )
        self.raw_writer.write(raw_bgr)
        self.ann_writer.write(annotated_bgr)
        rec = {
            'frame_idx': self.frame_count,
            'timestamp': datetime.now(timezone.utc).isoformat(),
            **record,
        }
        self.log_file.write(json.dumps(rec) + '\n')
        if self.frame_count % 15 == 0:
            self.log_file.flush()

    def close(self) -> None:
        if self.raw_writer is not None:
            self.raw_writer.release()
            self.raw_writer = None
        if self.ann_writer is not None:
            self.ann_writer.release()
            self.ann_writer = None
        if not self.log_file.closed:
            self.log_file.flush()
            self.log_file.close()
