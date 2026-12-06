#!/usr/bin/env bash
set -euo pipefail

MODEL_DIR="${1:-$HOME/.cache/perseus_mission_planner/models}"
mkdir -p "$MODEL_DIR"
OUT_PATH="$MODEL_DIR/yolov8n.onnx"

echo "=== Downloading lightweight YOLOv8n ONNX (COCO 80-class, ~12.8 MB) ==="
# Primary: Hugging Face mirror of official Ultralytics YOLOv8n ONNX (opset 12, 640x640).
URLS=(
  "https://huggingface.co/SpotLab/YOLOv8Detection/resolve/main/yolov8n.onnx"
  "https://huggingface.co/Kalray/yolov8/resolve/main/yolov8n.onnx"
)

DOWNLOADED=0
for url in "${URLS[@]}"; do
  echo "Trying: $url"
  if curl -4 -fL --connect-timeout 15 --max-time 180 "$url" -o "$OUT_PATH.tmp"; then
    SIZE=$(stat -c%s "$OUT_PATH.tmp" 2>/dev/null || echo 0)
    if [ "$SIZE" -gt 5000000 ]; then
      mv "$OUT_PATH.tmp" "$OUT_PATH"
      DOWNLOADED=1
      break
    fi
    rm -f "$OUT_PATH.tmp"
  fi
done

if [ "$DOWNLOADED" -ne 1 ]; then
  echo "ERROR: Could not download yolov8n.onnx from any mirror." >&2
  echo "You can export it manually with: yolo export model=yolov8n.pt format=onnx opset=12" >&2
  echo "and copy it to: $OUT_PATH" >&2
  exit 1
fi

ls -lh "$OUT_PATH"
echo "YOLOv8n ONNX ready at: $OUT_PATH"
