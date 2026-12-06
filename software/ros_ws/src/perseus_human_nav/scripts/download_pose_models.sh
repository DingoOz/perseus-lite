#!/usr/bin/env bash
set -euo pipefail

POSE_DIR="${1:-$HOME/.cache/perseus_human_nav/models/pose}"
mkdir -p "$POSE_DIR"

echo "=== Downloading MediaPipe PoseLandmarker Lite (float16) ==="
curl -4 -fL \
  "https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_lite/float16/latest/pose_landmarker_lite.task" \
  -o "$POSE_DIR/pose_landmarker_lite.task"

echo "=== Downloading MediaPipe GestureRecognizer (float16) ==="
curl -4 -fL \
  "https://storage.googleapis.com/mediapipe-models/gesture_recognizer/gesture_recognizer/float16/latest/gesture_recognizer.task" \
  -o "$POSE_DIR/gesture_recognizer.task"

ls -lh "$POSE_DIR"
