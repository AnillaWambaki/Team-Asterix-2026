#!/bin/bash
# Compile the Robotics Dojo YOLO26n waste detector (metal/organic/plastic) for the
# Raspberry Pi AI HAT+ (Hailo-8L). Run in WSL/x86-64 Linux, not on the Pi.
#
# Needs, in $DOWNLOADS:
#   hailo_dataflow_compiler-3.34.0-*.whl   (Hailo Developer Zone, login)
#   the Roboflow rdj2026 v2 dataset, "YOLOv8" format zip (universe.roboflow.com/nikita-kamau/rdj2026)
# and the re-exported ONNX (end2end, one2one head) at $WORK/ours/rdj_yolo26n.onnx.
#
#   bash compile_rdj_yolo26n.sh            # compile only
#   bash compile_rdj_yolo26n.sh --to-pi    # also copy the .hef to the Pi (ssh host "asterix")
set -euo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
WORK=${WORK:-$HOME/hailo_dfc}
DOWNLOADS=${DOWNLOADS:-/mnt/c/Users/Jimmy/OneDrive/Documents/Downloads}
MZ_TAG=v2.20.0            # Hailo-8/8L line; pins DFC 3.34.0
DFC_VERSION=3.34.0
ONNX=$WORK/ours/rdj_yolo26n.onnx
ALLS=$HERE/rdj_yolo26n_hailo8l_cpu.alls
export PATH="$HOME/.local/bin:$PATH"

die() { echo "ERROR: $*" >&2; exit 1; }

# --- inputs -----------------------------------------------------------------------
WHEEL=$(ls "$DOWNLOADS"/hailo_dataflow_compiler-${DFC_VERSION}-*.whl 2>/dev/null | head -1 || true)
[ -n "$WHEEL" ] || die "no hailo_dataflow_compiler-${DFC_VERSION}-*.whl in $DOWNLOADS"
[ -f "$ONNX" ] || die "missing $ONNX (re-export the .pt with end2end=True, opset 21)"
command -v uv >/dev/null || die "uv not installed (curl -LsSf https://astral.sh/uv/install.sh | sh)"

# The compiler needs pygraphviz, which builds against Graphviz headers. Without sudo for
# libgraphviz-dev, unpack that package into $WORK/gvdev and build against it.
cd "$WORK"
[ -d dfc_env ] || uv venv -q -p 3.12 dfc_env
if ! dfc_env/bin/python -c "import pygraphviz" 2>/dev/null; then
    G=$WORK/gvdev; mkdir -p "$G" && (cd "$G" && apt download libgraphviz-dev && for d in *.deb; do dpkg -x "$d" root; done)
    CFLAGS="-I$G/root/usr/include" LDFLAGS="-L$G/root/usr/lib/x86_64-linux-gnu" \
        uv pip install -p dfc_env/bin/python --no-cache pygraphviz
fi

# --- calibration images ---------------------------------------------------------------
# Reuses $WORK/calib if it already has >= 64 images (e.g. the generic coco128 set);
# delete it to rebuild from the Roboflow rdj2026 dataset, which gives better accuracy.
CALIB=$WORK/calib
if [ ! -d "$CALIB" ] || [ "$(ls "$CALIB" | wc -l)" -lt 64 ]; then
    DATAZIP=""
    for z in "$DOWNLOADS"/*.zip; do
        if unzip -l "$z" 2>/dev/null | grep -qE "train/images/.*\.(jpg|jpeg|png)"; then DATAZIP=$z; break; fi
    done
    [ -n "$DATAZIP" ] || die "no Roboflow YOLOv8 dataset zip (with train/images/) found in $DOWNLOADS"
    echo "dataset: $DATAZIP"
    rm -rf "$WORK/dataset" "$CALIB" && mkdir -p "$WORK/dataset" "$CALIB"
    unzip -q "$DATAZIP" -d "$WORK/dataset"
    find "$WORK/dataset" -path "*train/images/*" -type f \( -iname "*.jpg" -o -iname "*.jpeg" -o -iname "*.png" \) \
        | shuf --random-source=<(yes) | head -512 | while read -r f; do cp "$f" "$CALIB/"; done
fi
echo "calibration images: $(ls "$CALIB" | wc -l)"

# --- compiler + model zoo -----------------------------------------------------------
cd "$WORK"
if ! dfc_env/bin/python -c "import hailo_sdk_client" 2>/dev/null; then
    uv pip install -p dfc_env/bin/python "$WHEEL"
fi
[ -d mz_v2 ] || git clone -q --depth 1 --branch $MZ_TAG https://github.com/hailo-ai/hailo_model_zoo.git mz_v2
dfc_env/bin/python -c "import hailo_model_zoo" 2>/dev/null || uv pip install -p dfc_env/bin/python -e mz_v2

# --- compile ------------------------------------------------------------------------
mkdir -p "$WORK/out" && cd "$WORK/out"
echo "compiling (CPU, this takes a while)..."
"$WORK/dfc_env/bin/hailomz" compile yolo26n \
    --ckpt "$ONNX" \
    --hw-arch hailo8l \
    --calib-path "$CALIB" \
    --classes 3 \
    --model-script "$ALLS" 2>&1 | tee "$WORK/out/compile.log"
HEF=$(ls -t "$WORK"/out/*.hef 2>/dev/null | head -1 || true)
[ -n "$HEF" ] || die "no .hef produced, see $WORK/out/compile.log"
cp "$HEF" "$WORK/out/rdj_yolo26n_hailo8l.hef"
echo "OK: $WORK/out/rdj_yolo26n_hailo8l.hef"

if [ "${1:-}" = "--to-pi" ]; then
    scp "$WORK/out/rdj_yolo26n_hailo8l.hef" asterix:~/hailo/models/ && echo "copied to the Pi: ~/hailo/models/"
fi
