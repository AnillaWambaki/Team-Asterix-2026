# Vision: waste detection model

*Asterix - Robotics Dojo 2026. Technical report section: perception.*

**Author:** Andrew Muchangi - Software team, Computer Vision

The robot must drive to a display screen, recognise the waste shown on it - **plastic, metal or organic** - and act on it (evaluation guide, Waste Detection: classification accuracy 6 pts, detection speed 6 pts, navigation to the screen 3 pts). The class then decides the loading bay and the deposit bin (Blue plastic, Green organic, Red metal).

This section describes the two models we built, why we moved from the first to the second, how the second was compiled for the Raspberry Pi AI HAT+ (Hailo-8L), how it runs on the robot, and what we measured.

| | Model 1 - custom classifier | Model 2 - Dojo detector (current) |
|---|---|---|
| Task | Image classification (one label per frame) | Object detection (boxes + class + score) |
| Architecture | MobileNetV2 (transfer learning) | YOLO26n, end-to-end one2one head (NMS-free) |
| Training data | Kaggle Custom Waste Classification Dataset (plastic, metal, organic) | Robotics Dojo `rdj2026` (Roboflow), pretrained by the Dojo |
| Input | 224 x 224 RGB | 640 x 640 RGB (letterboxed) |
| Runs on | Pi 5 CPU (TFLite) | Hailo-8L NPU on the AI HAT+ (`.hef`) |
| File | `src/vision/model/asterix/model.tflite` (2.5 MB) | `~/hailo/models/rdj_yolo26n_hailo8l.hef` |
| "Nothing there" | Cannot say it - always picks a class | No detection -> `none` |
| Status | Fallback (`backend: tflite`) | Default (`backend: auto` when the `.hef` exists) |

---

## 1. Model 1: custom classifier (Kaggle dataset)

**Why first:** a classifier is the quickest way to get a working "what waste is this?" answer on the robot, and transfer learning from ImageNet needs only a few hundred images per class.

**Model.** MobileNetV2 backbone with a 3-class head (`plastic`, `metal`, `organic` - `src/vision/model/asterix/labels.txt`), exported to TensorFlow Lite (`model.tflite`, 2.5 MB). The MobileNetV2 preprocessing (`x / 127.5 - 1`) is baked into the model, so the robot feeds raw 0-255 RGB resized to 224 x 224 (`classify_picam.py: preprocess()`).

**Training data.** The [Custom Waste Classification Dataset](https://www.kaggle.com/datasets/wasifmahmood01/custom-waste-classification-dataset) on Kaggle (wasifmahmood01), using its plastic, metal and organic images - the three classes the competition uses - to train a single three-class model. This was our first model, built before the Robotics Dojo released its pretrained detector.

**Inference scripts** (`src/vision/model/asterix/`):

| File | Purpose |
|---|---|
| `model.tflite`, `labels.txt` | The trained model and its `plastic`, `metal`, `organic` labels |
| `classify_picam.py` | Raspberry Pi CSI-camera inference, with an optional headless browser preview |
| `classify_webcam.py` | Desktop USB-webcam inference, for testing on a laptop |
| `requirements-picam.txt` | Lightweight Raspberry Pi inference dependencies (installed into `~/asterix-venv`) |

**Camera access.** `classify_picam.py` uses Picamera2 when it can import it, and otherwise falls back to Raspberry Pi's `cam` command-line tool (libcamera), reading the frames it writes. The fallback matters on our headless Ubuntu install, where the Python environment cannot import the system `libcamera` modules.

**Headless preview.** With no monitor on the robot, `classify_picam.py --preview --interval 0.2` serves the camera stream with the live prediction as an MJPEG page on the Pi's loopback interface (port 8765) only. A laptop views it through an SSH tunnel (`ssh -N -L 8765:127.0.0.1:8765 asterix@<pi>`, then `http://localhost:8765`), so nothing is exposed on the network. A `start_picam_classifier` shell function launches it from any Pi terminal.

**On the robot.** `vision_publisher.py` (backend `tflite`) runs it every 0.5 s; a frame whose top score is below 0.60 counts as `uncertain`, and a label is only published once most of the last 5 frames agree.

**Why we moved on - the limitation.** A classifier must put every frame into one of its three classes. It has **no "empty" or "other" class**, so when no waste is in view it still answers plastic, metal or organic; confidence thresholding reduced but did not remove these false answers (`model/asterix/README.md`, "Model limitation"). For a robot that has to *find* the screen and decide *when* it is looking at waste, that is the wrong tool: a detector answers "there is plastic here" or "nothing" and also says where in the frame it is. It also ran on the CPU, competing with SLAM and Nav2.

## 2. Model 2: Robotics Dojo YOLO26n detector (current)

**Source model.** The Robotics Dojo's pretrained YOLO26n waste detector, release `v0.1.0` alpha (`v0.1.0_yolo26n_2026-10-07_07-08-alpha.onnx`), trained on the competition's own `rdj2026` dataset (Roboflow, `universe.roboflow.com/nikita-kamau/rdj2026`, v2). Classes, in model order: `metal`, `organic`, `plastic`.

**Why YOLO26n:**
- **Detector, not classifier** - reports "nothing" when no waste is visible, and gives a box and a score per object.
- **Trained on competition data** - same display screen, lighting and items as the arena.
- **NMS-free one2one head** - YOLO26's end-to-end head outputs final detections directly (top-k scores, no non-maximum suppression), which keeps post-processing cheap and deterministic on the Pi.
- **"n" (nano) size** - fits the Hailo-8L comfortably at full frame rate.

### 2.1 Compiling for the Hailo-8L (`src/vision/hailo/compile_rdj_yolo26n.sh`)

The AI HAT+ only runs Hailo Executable Format (`.hef`) files, produced by Hailo's Dataflow Compiler (DFC) on an x86-64 machine (we used WSL on a laptop):

```
.pt  --(Ultralytics export: end2end=True, opset 21)-->  rdj_yolo26n.onnx
     --(Hailo DFC 3.34.0 + Model Zoo v2.20.0 yolo26n recipe)-->  parse -> optimize (quantize) -> compile
     -->  rdj_yolo26n_hailo8l.hef   (copied to the Pi: ~/hailo/models/)
```

| Step | Choice | Why |
|---|---|---|
| Compiler | DFC **3.34.0** (3.33.1 also accepted), Model Zoo **v2.20.0** | The Hailo-8/8L compiler versions with a YOLO26n recipe (DFC 5.x is for Hailo-10 only) |
| ONNX export | `end2end=True`, opset 21 | Keeps YOLO26's one2one head; the `.hef` ends at the six head convolutions |
| Calibration data | `rdj2026` v2 training images, **256** (`CALIB_MAX`; the script overrides the recipe's 512) | Quantisation statistics from competition images. Bias correction keeps the whole set in memory - ~9 GB at 512 images, which crashed the 12 GB WSL VM |
| Optimisation | `optimization_level=1`, `compression_level=0`, **no AdaRound** (`rdj_yolo26n_hailo8l_cpu.alls`) | The Model Zoo default (level 4 + AdaRound) needs a GPU; we compiled on CPU |
| Precision | 8-bit, with **16-bit (a16_w16)** kept for the depthwise layers, the head convolutions and all six outputs | Detection heads lose most of their accuracy when quantised to 8 bit |
| Normalisation | on-chip (`normalization([0,0,0],[255,255,255])`) | The robot feeds raw uint8 RGB |

Problems solved on the way (recorded in the compile script's commits): the ~500 MB compiler wheel cannot be installed from OneDrive (`/mnt/c`) - it is copied to the Linux filesystem first; `pygraphviz` is built without sudo; dataset detection broke on a SIGPIPE; and the calibration set size had to be capped for memory.

### 2.2 Decoding the outputs (`src/vision/hailo/yolo26_decode.py`)

The compiled model has no on-chip post-processing. It returns six raw tensors - for each stride 8, 16 and 32 a box map `[H, W, 4]` (left/top/right/bottom distances in grid cells) and a class map `[H, W, 3]` (logits; the sigmoid is applied on the CPU). The decoder letterboxes the camera frame to 640 x 640 (Ultralytics style, pad value 114), runs the chip, converts distances to boxes, applies the sigmoid, keeps the top-k scores (no NMS - the one2one head is trained not to need it) and maps boxes back to the camera image.

**Validation:** on 40 images the decoder reproduces the float ONNX model's end-to-end output with boxes within **0.00003 px** - the decoding adds no error of its own (commit `ee00f9b`).

### 2.3 Running on the robot

```
OV5647 CSI camera --libcamera (cam CLI)--> RGB frame
   --> HailoYolo26Detector.detect()          Hailo-8L, device kept open        (hailo_detector.py)
   --> boxes (conf >= 0.25)
   --> top detection's class, majority vote over the last 5 frames
   --> /vision/waste_type   plastic | metal | organic | none | uncertain       (vision_publisher.py)
       /vision/detections   JSON: class, score, box per object
   --> mission tree: ClassifyWaste waits for 3 matching labels -> loading bay + bin
```

- `vision_publisher.py` (ROS 2 node, `vision` package) picks the backend automatically: the Hailo detector when the `.hef` exists (`backend: auto`), otherwise the TFLite classifier - so the robot still classifies if the AI HAT is not detected.
- Settings in `src/vision/config/vision.yaml`: `interval` 0.5 s, `detect_conf` 0.25, `vote_window` 5.
- The mission tree's `ClassifyWaste` accepts a type after 3 matching labels; it bridges short `none` flickers between them, and after `classify_timeout` can fall back to a default type so the run never freezes at the screen.
- The same node also publishes the gate status and the deposit-bin colour from HSV colour masks (`color_mask.py`), which use the camera but not the neural network.

## 3. Results

| Measurement | Value | How |
|---|---|---|
| Detector accuracy, float ONNX on CPU, `rdj2026` v2 test split (153 images, 269 objects) | **precision 0.68, recall 0.72** - recall per class: metal 0.96, plastic 0.80, organic 0.51 | `eval_yolo26_hailo.py`, IoU >= 0.5, same class (commit `53126bb`) |
| Decoder vs float ONNX | boxes within 0.00003 px (40 images) | `hailo_yolo26_test.py` |
| Inference on the Hailo-8L | **~23 ms** per frame (`detect()`, device open) | `hailo_detector.py` |
| Throughput on the Hailo-8L | **43 fps** streaming | `hailortcli run rdj_yolo26n_hailo8l.hef` (2026-10-26) |
| Live, camera to boxes | **~38 ms** per frame | `classify_picam.py --hef` on the Pi (commit `a7817d1`) |
| Time to a confirmed label | ~1.5 s once the item is in view (3 labels at 2 Hz) | mission tree log |
| Live behaviour on the robot | metal and plastic held steady for 10-20+ consecutive labels; `uncertain` only while items were swapped; organic not yet tested live | `/vision/waste_type`, 2026-10-26 |

The same script measures the compiled `.hef` on the AI HAT against the test split (`eval_yolo26_hailo.py --hef ... --onnx ... --data test/`), showing what 8-bit quantisation costs relative to the float model.

**Reading the numbers.** Metal is recognised almost perfectly (recall 0.96); **organic is the weak class** (0.51) - organic items vary most in shape and colour, and it is the class to test hardest on the real screen. Speed is not a constraint any more: the chip needs 23 ms per frame, so the 0.5 s publishing interval, not the model, sets how fast a label is confirmed.

## 4. Lessons learned

- **Detector beats classifier for a robot.** "None of the above" matters as much as the three classes.
- **Train on the competition's data.** The Dojo's `rdj2026` images match the arena; our Kaggle images did not.
- **Keep the heads in 16 bit.** The Hailo recipe's mixed precision protects detection accuracy at almost no speed cost.
- **Compiling without a GPU is possible** with a lower optimisation level and no AdaRound, trading some quantisation accuracy for a compile that fits a laptop.
- **Validate each stage separately.** Checking the decoder against the float ONNX (0.00003 px) meant any later accuracy loss could only come from quantisation.
- **Integration issues we hit on the robot:** the AI HAT was not detected on one boot until its PCIe ribbon cable was reseated; and the `cam` CLI camera fallback kept writing frames to `/tmp` after its node was killed and filled the SD card (now cleaned up by `src/bringup/tools/start_robot.sh`).

## Files

| File | Purpose |
|---|---|
| `src/vision/scripts/vision_publisher.py` | ROS 2 node: camera -> `/vision/waste_type`, `/vision/detections`, `/vision/gate_status`, `/vision/bin_colour` |
| `src/vision/config/vision.yaml` | Backend, thresholds, voting, colour ranges |
| `src/vision/hailo/compile_rdj_yolo26n.sh` | ONNX -> `.hef` compile script (WSL / x86-64) |
| `src/vision/hailo/rdj_yolo26n_hailo8l_cpu.alls` | Hailo optimisation recipe (CPU-only variant) |
| `src/vision/hailo/yolo26_decode.py` | Raw head outputs -> detections |
| `src/vision/hailo/hailo_detector.py` | Keeps the Hailo-8L open; `detect(rgb)` |
| `src/vision/hailo/hailo_yolo26_test.py` | Runs the `.hef`, times it, compares with the CPU |
| `src/vision/hailo/eval_yolo26_hailo.py` | Precision / recall vs labelled images (AI HAT and CPU) |
| `src/vision/model/asterix/` | Model 1: `model.tflite`, labels, Pi / webcam scripts |

*Note (2026-10-26): the `/vision/bin_colour` output, the mission tree's classifier fallback and `src/bringup/tools/start_robot.sh` exist in the robot's (Pi) working copy and are not yet committed to this repository.*
