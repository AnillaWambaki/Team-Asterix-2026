#!/usr/bin/env bash
set -euo pipefail

ROOT="${HOME}/RDJ-2026"
MODEL_DIR="$ROOT/src/vision/model/asterix"
VENV="${HOME}/asterix-venv"

if [[ ! -d "$MODEL_DIR" ]]; then
  echo "Missing model directory: $MODEL_DIR" >&2
  exit 1
fi

if [[ ! -x "$VENV/bin/python" ]]; then
  echo "Missing venv: $VENV" >&2
  exit 1
fi

cd "$MODEL_DIR"
exec "$VENV/bin/python" classify_picam.py --preview --interval 0.2
