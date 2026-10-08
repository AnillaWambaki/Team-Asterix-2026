# Asterix waste classifier

This directory contains the trained three-class waste model and its inference scripts:

- `model.tflite` and `labels.txt` — the model and its `plastic`, `metal`, and `organic` labels
- `classify_picam.py` — Raspberry Pi CSI-camera inference with an optional headless browser preview
- `classify_webcam.py` — desktop USB-webcam inference
- `requirements-picam.txt` — lightweight Raspberry Pi inference dependencies

## Raspberry Pi setup

Copy this directory to `~/RDJ-2026/src/vision/model/asterix`. Install Picamera2 from the OS
packages and the remaining dependencies into the existing virtual environment:

```bash
sudo apt install python3-picamera2
~/asterix-venv/bin/pip install -r ~/RDJ-2026/src/vision/model/asterix/requirements-picam.txt
```

`classify_picam.py` uses Picamera2 when available, then Raspberry Pi's `cam` CLI as a
fallback. The CLI fallback is useful on headless Raspberry Pi OS installations where the
Python environment cannot import the system `libcamera` modules.

## Run a headless camera preview

Run the classifier on the Pi:

```bash
cd ~/RDJ-2026/src/vision/model/asterix
~/asterix-venv/bin/python classify_picam.py --preview --interval 0.2
```

On the computer that should display the video, open an SSH tunnel:

```bash
ssh -N -L 8765:127.0.0.1:8765 asterix@10.165.5.26
```

Open `http://localhost:8765` in a browser while the tunnel and classifier are running.
The camera stream is served only on the Pi's loopback interface; the SSH tunnel carries it
to the local browser without requiring a monitor or GUI on the Pi.

To launch the same command from any Pi shell, add this function to `~/.bashrc`:

```bash
start_picam_classifier() {
  cd "$HOME/RDJ-2026/src/vision/model/asterix" &&
    "$HOME/asterix-venv/bin/python" classify_picam.py --preview --interval 0.2
}
```

Reload the shell configuration with `source ~/.bashrc`, then run `start_picam_classifier`.

## Model limitation

The current model predicts one of three waste classes for every frame. It has no `empty` or
`other` class, so it cannot reliably report that no waste is present; confidence thresholding
does not fully solve that limitation.
