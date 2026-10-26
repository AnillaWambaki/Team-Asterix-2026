#!/bin/bash
# Compile the Robotics Dojo YOLO26n waste detector (metal/organic/plastic) for the
# Raspberry Pi AI HAT+ (Hailo-8L). Run in WSL/x86-64 Linux, not on the Pi.
#
# Needs, in $DOWNLOADS:
#   hailo_dataflow_compiler-3.34.0-*.whl or -3.33.1-*.whl  (Hailo Developer Zone, login;
#   choose device Hailo-8/8L - the default Hailo-10 filter only shows DFC 5.x)
#   the Roboflow rdj2026 v2 dataset, "YOLOv8" format zip (universe.roboflow.com/nikita-kamau/rdj2026)
# and the re-exported ONNX (end2end, one2one head) at $WORK/ours/rdj_yolo26n.onnx.
#
#   bash compile_rdj_yolo26n.sh            # compile only
#   bash compile_rdj_yolo26n.sh --to-pi    # also copy the .hef to the Pi (ssh host "asterix")
set -euo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
WORK=${WORK:-$HOME/hailo_dfc}
DOWNLOADS=${DOWNLOADS:-/mnt/c/Users/Jimmy/OneDrive/Documents/Downloads}
ONNX=$WORK/ours/rdj_yolo26n.onnx
ALLS=$HERE/rdj_yolo26n_hailo8l_cpu.alls
export PATH="$HOME/.local/bin:$PATH"

die() { echo "ERROR: $*" >&2; exit 1; }

# --- inputs -----------------------------------------------------------------------
# Hailo-8/8L compilers that have a YOLO26n recipe, and their Model Zoo release:
#   DFC 3.34.0 -> Model Zoo v2.20.0     DFC 3.33.1 -> Model Zoo v2.18
WHEEL=""; MZ_TAG=""
for v in 3.34.0 3.33.1; do
    w=$(ls "$DOWNLOADS"/hailo_dataflow_compiler-$v-*.whl 2>/dev/null | head -1 || true)
    if [ -n "$w" ]; then WHEEL=$w; [ $v = 3.34.0 ] && MZ_TAG=v2.20.0 || MZ_TAG=v2.18; break; fi
done
[ -n "$WHEEL" ] || die "no hailo_dataflow_compiler-3.34.0 or -3.33.1 .whl in $DOWNLOADS ($(ls "$DOWNLOADS" | grep -i dataflow_compiler || echo 'none found'))"
echo "compiler: $(basename "$WHEEL")  ->  Model Zoo $MZ_TAG"
# Installing straight from /mnt/c (OneDrive) fails with "Cannot allocate memory" while
# extracting the ~500 MB wheel; copy it onto the Linux filesystem first.
mkdir -p "$WORK/wheels"
LOCAL_WHEEL="$WORK/wheels/$(basename "$WHEEL")"
if [ "$(stat -Lc %s "$LOCAL_WHEEL" 2>/dev/null)" != "$(stat -Lc %s "$WHEEL")" ] && [ "$(readlink -f "$WHEEL")" != "$(readlink -f "$LOCAL_WHEEL")" ]; then
    cp "$WHEEL" "$LOCAL_WHEEL"
fi
WHEEL=$LOCAL_WHEEL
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
        # not "grep -q": it exits early, unzip dies of SIGPIPE and pipefail hides the match
        if [ "$(unzip -Z1 "$z" 2>/dev/null | grep -cE "train/images/.*\.(jpg|jpeg|png)$")" -gt 0 ]; then DATAZIP=$z; break; fi
    done
    [ -n "$DATAZIP" ] || die "no Roboflow YOLOv8 dataset zip (with train/images/) found in $DOWNLOADS"
    echo "dataset: $DATAZIP"
    rm -rf "$WORK/dataset" "$CALIB" && mkdir -p "$WORK/dataset" "$CALIB"
    unzip -q -o "$DATAZIP" -d "$WORK/dataset"   # -o: Roboflow zips repeat data.yaml
    find "$WORK/dataset" -path "*train/images/*" -type f \( -iname "*.jpg" -o -iname "*.jpeg" -o -iname "*.png" \) \
        | shuf --random-source=<(yes) | head -512 | while read -r f; do cp "$f" "$CALIB/"; done
fi
echo "calibration images: $(ls "$CALIB" | wc -l)"

# --- compiler + model zoo -----------------------------------------------------------
cd "$WORK"
if ! dfc_env/bin/python -c "import hailo_sdk_client" 2>/dev/null; then
    uv pip install -p dfc_env/bin/python "$WHEEL"
fi
# Hailo's install check: the hailo CLI runs and the hailo packages are installed
dfc_env/bin/hailo -h > /dev/null || die "the hailo CLI does not run after installing $WHEEL"
uv pip list -p dfc_env/bin/python 2>/dev/null | grep -i hailo
MZ=mz_$MZ_TAG
[ -d "$MZ" ] || git clone -q --depth 1 --branch $MZ_TAG https://github.com/hailo-ai/hailo_model_zoo.git "$MZ"
# check for the CLI, not "import hailo_model_zoo": any hailo_model_zoo/ folder in $WORK fakes that
[ -x dfc_env/bin/hailomz ] || uv pip install -p dfc_env/bin/python -e "$MZ"

# --- compile ------------------------------------------------------------------------
mkdir -p "$WORK/out" && cd "$WORK/out"
# Capped at CALIB_MAX (default 256): Bias Correction keeps the whole set in memory (~9 GB
# at 512 images), which crashed the 12 GB WSL VM outright.
CALIB_MAX=${CALIB_MAX:-256}
N_CALIB=$(ls "$CALIB" | wc -l); [ "$N_CALIB" -gt "$CALIB_MAX" ] && N_CALIB=$CALIB_MAX
sed "s/calibset_size=[0-9]*/calibset_size=$N_CALIB/" "$ALLS" > "$WORK/out/model.alls"
ALLS=$WORK/out/model.alls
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
