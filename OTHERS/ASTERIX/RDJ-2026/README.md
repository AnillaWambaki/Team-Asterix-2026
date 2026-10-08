# Asterix Pi waste classifier

This folder contains the Raspberry Pi headless camera pipeline and the trained waste classifier used to classify `plastic`, `metal`, and `organic` items from the Pi CSI camera.

## What is in this folder

- `src/vision/model/asterix/classify_picam.py` — live headless inference script for the Pi camera
- `src/vision/model/asterix/model.tflite` — trained TensorFlow Lite model
- `src/vision/model/asterix/labels.txt` — class labels for the model
- `src/vision/model/asterix/requirements-picam.txt` — minimal Pi runtime dependencies
- `start_picam_classifier.sh` — launcher for the live classifier on the Pi

## What we did to get here

1. Connected the Raspberry Pi to the phone hotspot named `AsterixHotspot`.
2. Confirmed the Pi was reachable on the hotspot network at `10.165.5.26`.
3. Verified the CSI camera was a libcamera / PiSP device, not a standard USB webcam.
4. Installed the minimal inference stack needed for the Pi (`tflite_runtime` / `ai_edge_litert`, `numpy`, `Pillow`).
5. Confirmed the camera could capture real frames and classify them correctly.
6. Switched from a GUI preview to a headless browser preview served from the Pi and viewed through an SSH tunnel.
7. Stored the working, validated setup in this repo so it can be copied to the Pi and run without a monitor.

## Headless preview workflow

From a laptop/desktop:

```bash
ssh -N -L 8765:127.0.0.1:8765 asterix@10.165.5.26
```

Then open:

```text
http://localhost:8765
```

The Pi-side script serves the live MJPEG preview at port `8765`.

## Run the classifier on the Pi

```bash
cd ~/RDJ-2026
./start_picam_classifier.sh
```

The launcher runs the classifier in the Pi environment and exposes the browser preview on `http://localhost:8765`.

## Recommended Pi shell setup

Add to `~/.bashrc`:

```bash
export START_PICAM_CLASSIFIER="$HOME/RDJ-2026/start_picam_classifier.sh"
start_picam_classifier() {
  "$START_PICAM_CLASSIFIER"
}
```

Then from any new shell:

```bash
start_picam_classifier
```

## Notes

- The camera and model were validated on real Pi frames, not only on a laptop webcam.
- The model is a 3-class classifier (`plastic`, `metal`, `organic`) and the confidence threshold is intentionally conservative.
- The preview path is browser-based and headless, so it works over SSH without a monitor or desktop display.
