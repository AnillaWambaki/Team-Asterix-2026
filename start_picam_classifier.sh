#!/usr/bin/env bash
# Start the Asterix waste detector with the browser preview (Raspberry Pi camera).
#
#   ./start_picam_classifier.sh               Robotics Dojo YOLO26n on the AI HAT+ (default
#                                             when ~/hailo/models/rdj_yolo26n_hailo8l.hef exists)
#   ./start_picam_classifier.sh --classifier  the original TFLite classifier on the CPU
#
# Uses the first virtualenv that can load the TFLite model: $ASTERIX_VENV if set, then
# ~/RDJ-2026/asterix-venv, then ~/asterix-venv.
set -euo pipefail

ROOT="${HOME}/RDJ-2026"
MODEL_DIR="$ROOT/src/vision/model/asterix"

if [[ ! -d "$MODEL_DIR" ]]; then
  echo "Missing model directory: $MODEL_DIR" >&2
  exit 1
fi

has_runtime() {
  "$1/bin/python" -c "
try:
    import tflite_runtime.interpreter
except ImportError:
    import ai_edge_litert.interpreter
" >/dev/null 2>&1
}

VENV=""
for candidate in "${ASTERIX_VENV:-}" "$ROOT/asterix-venv" "$HOME/asterix-venv"; do
  [[ -n "$candidate" && -x "$candidate/bin/python" ]] || continue
  if has_runtime "$candidate"; then
    VENV="$candidate"
    break
  fi
  echo "note: $candidate has no TFLite runtime (ai-edge-litert / tflite-runtime)" >&2
done

if [[ -z "$VENV" ]]; then
  echo "No virtualenv with a TFLite runtime found. Install one (needs internet):" >&2
  echo "  $ROOT/asterix-venv/bin/pip install -r $MODEL_DIR/requirements-picam.txt" >&2
  exit 1
fi

echo "using $VENV"
cd "$MODEL_DIR"
HEF="${ASTERIX_HEF:-$HOME/hailo/models/rdj_yolo26n_hailo8l.hef}"
if [[ "${1:-}" == "--classifier" ]]; then
  shift
  echo "model: TFLite classifier (CPU)"
  exec "$VENV/bin/python" classify_picam.py --preview --interval 0.2 "$@"
elif [[ -f "$HEF" ]]; then
  echo "model: Robotics Dojo YOLO26n on the AI HAT ($HEF)"
  exec "$VENV/bin/python" classify_picam.py --preview --interval 0.1 --hef "$HEF" "$@"
else
  echo "no $HEF - falling back to the TFLite classifier (CPU)"
  exec "$VENV/bin/python" classify_picam.py --preview --interval 0.2 "$@"
fi
