#!/usr/bin/env bash
# Start the Asterix waste classifier with the browser preview (Raspberry Pi camera).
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
exec "$VENV/bin/python" classify_picam.py --preview --interval 0.2
