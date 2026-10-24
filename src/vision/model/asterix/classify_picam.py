"""Live waste classifier for the Raspberry Pi camera. Headless by default.

classify_webcam.py does not work on the Pi: on Raspberry Pi OS Bookworm the legacy camera
stack is gone, so the CSI camera is NOT a V4L2 device and cv2.VideoCapture(0) either fails
or silently grabs a USB webcam instead.

So: Picamera2 where available, Raspberry Pi's `cam` command as a continuous CSI-camera fallback,
tflite-runtime for inference (full TensorFlow is a heavy and unnecessary install on a Pi),
and nothing that needs a screen unless asked for.

    python3 classify_picam.py                      # print predictions, headless
    python3 classify_picam.py --save-every 1.0     # also write frames, for a test set
    python3 classify_picam.py --preview            # browser preview through an SSH port forward
    python3 classify_picam.py --once               # one shot, print, exit

Collecting a test set is the point of --save-every: the model's val accuracy is measured on
Kaggle photos that look nothing like what this camera sees, so the only number worth
trusting comes from frames shot through this lens and run through this .tflite.
"""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import shutil
import subprocess
import tempfile
import threading
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
MODEL_PATH = HERE / "model.tflite"
LABELS_PATH = HERE / "labels.txt"
IMG_SIZE = (224, 224)


class PreviewState:
    def __init__(self):
        self.condition = threading.Condition()
        self.jpeg = None
        self.sequence = 0


def start_preview(port):
    state = PreviewState()

    class PreviewHandler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == "/stream":
                self.send_response(200)
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "close")
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                sequence = -1
                try:
                    while True:
                        with state.condition:
                            state.condition.wait_for(
                                lambda: state.sequence != sequence,
                                timeout=10,
                            )
                            if state.sequence == sequence:
                                continue
                            sequence = state.sequence
                            jpeg = state.jpeg
                        if jpeg is None:
                            continue
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                            + str(len(jpeg)).encode("ascii")
                            + b"\r\n\r\n"
                            + jpeg
                            + b"\r\n"
                        )
                except (BrokenPipeError, ConnectionResetError):
                    return
            elif self.path == "/":
                page = (
                    "<!doctype html><html><head><meta name='viewport' "
                    "content='width=device-width,initial-scale=1'><title>Asterix camera</title>"
                    "<style>body{margin:0;background:#111;color:#eee;font:16px sans-serif}"
                    "img{display:block;width:100%;height:auto}</style></head><body>"
                    "<img src='/stream' alt='Waiting for Pi camera'></body></html>"
                ).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(page)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(page)
            else:
                self.send_error(404)

        def log_message(self, _format, *_args):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", port), PreviewHandler)
    server.daemon_threads = True
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    print(
        "[preview] Open http://localhost:%d in the computer browser "
        "through an SSH port forward." % port,
        flush=True,
    )
    return server, state


def encode_preview_jpeg(rgb, status):
    """Status text over the frame, as JPEG bytes. OpenCV if installed, else Pillow."""
    try:
        import cv2
    except ImportError:
        import io
        from PIL import Image, ImageDraw
        image = Image.fromarray(rgb)
        draw = ImageDraw.Draw(image)
        draw.text((13, 13), status, fill=(0, 0, 0))
        draw.text((12, 12), status, fill=(0, 255, 0))
        buffer = io.BytesIO()
        image.save(buffer, format="JPEG", quality=80)
        return buffer.getvalue()

    frame = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    cv2.putText(
        frame,
        status,
        (12, 28),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (0, 255, 0),
        2,
        cv2.LINE_AA,
    )
    ok, encoded = cv2.imencode(
        ".jpg",
        frame,
        [cv2.IMWRITE_JPEG_QUALITY, 80],
    )
    if not ok:
        raise RuntimeError("Could not encode camera frame for browser preview.")
    return encoded.tobytes()


def publish_preview(state, rgb, status):
    jpeg = encode_preview_jpeg(rgb, status)
    with state.condition:
        state.jpeg = jpeg
        state.sequence += 1
        state.condition.notify_all()


def load_interpreter(model_path):
    """tflite-runtime if present, else LiteRT, else full TensorFlow.

    On a Pi you want tflite-runtime: TensorFlow is a ~500 MB install for one Interpreter.
    """
    try:
        from tflite_runtime.interpreter import Interpreter
        return Interpreter(model_path=str(model_path)), "tflite_runtime"
    except ImportError:
        pass
    try:
        from ai_edge_litert.interpreter import Interpreter
        return Interpreter(model_path=str(model_path)), "ai_edge_litert"
    except ImportError:
        pass
    import tensorflow as tf
    return tf.lite.Interpreter(model_path=str(model_path)), "tensorflow"


def open_camera(width=640, height=480):
    """Open Picamera2, Raspberry Pi's cam CLI, or a USB webcam."""
    try:
        from picamera2 import Picamera2
    except ImportError:
        cam_cli = next(
            (path for path in (Path("/usr/local/bin/cam"), Path(shutil.which("cam") or ""))
             if str(path) and path.is_file()),
            None,
        )
        if cam_cli is not None:
            temp_dir = tempfile.TemporaryDirectory(prefix="asterix-picam-")
            capture_dir = Path(temp_dir.name)
            frame_pattern = capture_dir / "frame-#.ppm"
            log_path = capture_dir / "cam.log"
            log_file = log_path.open("w")
            process = subprocess.Popen(
                [
                    str(cam_cli),
                    "-c",
                    "1",
                    "--capture=1000000",
                    "--file=" + str(frame_pattern),
                ],
                stdout=subprocess.DEVNULL,
                stderr=log_file,
            )
            time.sleep(0.25)
            if process.poll() is not None:
                log_file.close()
                details = log_path.read_text(errors="replace")
                temp_dir.cleanup()
                raise RuntimeError(
                    "Pi camera process exited with code %d:\n%s"
                    % (process.returncode, details[-4000:])
                )
            print("[camera] Continuous Raspberry Pi libcamera CLI: %s" % cam_cli)
            return ("libcamera-cli", (process, capture_dir, temp_dir, log_file, log_path))

        import cv2
        cap = cv2.VideoCapture(0)
        if not cap.isOpened():
            raise SystemExit(
                "No Picamera2, Raspberry Pi cam CLI, or USB webcam is available."
            )
        print("[camera] USB webcam via OpenCV (picamera2 not installed)")
        return ("cv2", cap)

    cam = Picamera2()
    # RGB888 out of picamera2 is already RGB, so no BGR->RGB conversion is needed later
    cfg = cam.create_preview_configuration(main={"size": (width, height), "format": "RGB888"})
    cam.configure(cfg)
    cam.start()
    time.sleep(1.0)          # let auto-exposure and white balance settle
    print("[camera] PiCam via picamera2 %dx%d" % (width, height))
    return ("picam", cam)


def grab(cam):
    kind, handle = cam
    if kind == "picam":
        return handle.capture_array()          # RGB
    if kind == "libcamera-cli":
        process, capture_dir, _temp_dir, _log_file, log_path = handle
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            if process.poll() is not None:
                details = log_path.read_text(errors="replace")
                raise RuntimeError(
                    "Pi camera process exited with code %d:\n%s"
                    % (process.returncode, details[-4000:])
                )

            frames = sorted(capture_dir.glob("frame-*.ppm"))
            if frames:
                frame_path = frames[-1]
                size_before = frame_path.stat().st_size
                time.sleep(0.01)
                if frame_path.exists() and frame_path.stat().st_size == size_before:
                    from PIL import Image
                    try:
                        with Image.open(frame_path) as image:
                            rgb = np.asarray(image.convert("RGB"))
                    except OSError:
                        time.sleep(0.01)
                        continue
                    for stale_frame in frames:
                        stale_frame.unlink(missing_ok=True)
                    return rgb

                for stale_frame in frames[:-1]:
                    stale_frame.unlink(missing_ok=True)

            time.sleep(0.01)

        raise TimeoutError("Timed out waiting for a frame from the Pi camera.")
    ok, frame = handle.read()
    if not ok:
        return None
    import cv2
    return cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)


def preprocess(rgb):
    """The model bakes in mobilenet_v2.preprocess_input (x/127.5 - 1), so it wants raw
    0-255 float RGB - do not normalise here."""
    from PIL import Image
    img = Image.fromarray(rgb).resize(IMG_SIZE, Image.BILINEAR)
    return np.expand_dims(np.asarray(img, dtype=np.float32), axis=0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--interval", type=float, default=1.0, help="seconds between predictions")
    ap.add_argument("--threshold", type=float, default=0.60, help="below this, report uncertain")
    ap.add_argument("--save-every", type=float, default=0.0, metavar="SEC",
                    help="also save frames this often, into ./shots (for a real test set)")
    ap.add_argument("--preview", action="store_true",
                    help="serve an MJPEG browser preview (use an SSH port forward)")
    ap.add_argument("--preview-port", type=int, default=8765,
                    help="localhost port for the browser preview (default: 8765)")
    ap.add_argument("--once", action="store_true", help="one prediction, then exit")
    ap.add_argument("--hef", metavar="PATH",
                    help="run the Robotics Dojo YOLO26n detector on the AI HAT+ (Hailo-8L) "
                         "instead of the TFLite classifier")
    ap.add_argument("--conf", type=float, default=0.25,
                    help="detector: minimum detection score (default 0.25)")
    args = ap.parse_args()

    detector = None
    if args.hef:
        import sys
        sys.path.insert(0, str(HERE.parent.parent / "hailo"))
        from hailo_detector import HailoYolo26Detector
        detector = HailoYolo26Detector(args.hef)
        print("[model] %s on the AI HAT (Hailo-8L), classes: %s"
              % (Path(args.hef).name, ", ".join(detector.names)))
    else:
        labels = [l.strip() for l in LABELS_PATH.read_text().splitlines() if l.strip()]
        interpreter, backend = load_interpreter(MODEL_PATH)
        interpreter.allocate_tensors()
        inp = interpreter.get_input_details()
        out = interpreter.get_output_details()
        print("[model] %s via %s, classes: %s" % (MODEL_PATH.name, backend, ", ".join(labels)))

    shots = HERE / "shots"
    if args.save_every:
        shots.mkdir(exist_ok=True)

    cam = open_camera()
    preview_server = None
    preview_state = None
    last_pred, last_save = 0.0, 0.0
    preview_status = "Waiting for prediction"
    dets = []
    try:
        if args.preview:
            preview_server, preview_state = start_preview(args.preview_port)

        while True:
            rgb = grab(cam)
            if rgb is None:
                break
            now = time.time()

            if detector is not None and (args.once or now - last_pred >= args.interval):
                last_pred = now
                t0 = time.perf_counter()
                dets = detector.detect(rgb, conf=args.conf)
                ms = (time.perf_counter() - t0) * 1000
                verdict = detector.names[int(dets[0][5])] if len(dets) else "none"
                found = ", ".join("%s %.0f%%" % (detector.names[int(d[5])], d[4] * 100) for d in dets[:5])
                print("%-9s  %5.1f ms   [%s]" % (verdict, ms, found or "no waste detected"), flush=True)
                preview_status = "%s | %s" % (verdict, found or "no waste detected")
                if args.once:
                    break
            elif detector is None and (args.once or now - last_pred >= args.interval):
                last_pred = now
                t0 = time.perf_counter()
                interpreter.set_tensor(inp[0]["index"], preprocess(rgb))
                interpreter.invoke()
                preds = interpreter.get_tensor(out[0]["index"])[0]
                ms = (time.perf_counter() - t0) * 1000
                i = int(np.argmax(preds))
                conf = float(preds[i])
                ranked = ", ".join("%s %.0f%%" % (labels[j], preds[j] * 100)
                                   for j in np.argsort(preds)[::-1])
                verdict = labels[i] if conf >= args.threshold else "uncertain"
                print("%-9s  %5.1f ms   [%s]" % (verdict, ms, ranked), flush=True)
                preview_status = "%s | %s" % (verdict, ranked)
                if args.once:
                    break

            if args.save_every and now - last_save >= args.save_every:
                last_save = now
                from PIL import Image
                Image.fromarray(rgb).save(shots / ("%d.jpg" % int(now * 1000)))

            if args.preview:
                frame = rgb
                if len(dets):
                    from PIL import Image, ImageDraw
                    image = Image.fromarray(rgb)
                    draw = ImageDraw.Draw(image)
                    for x1, y1, x2, y2, score, cls in dets:
                        draw.rectangle([x1, y1, x2, y2], outline=(0, 255, 0), width=3)
                        draw.text((x1 + 4, max(0, y1 - 14)), "%s %.0f%%" % (detector.names[int(cls)], score * 100),
                                  fill=(0, 255, 0))
                    frame = np.asarray(image)
                publish_preview(preview_state, frame, preview_status)
            elif not args.save_every:
                time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        kind, handle = cam
        if kind == "picam":
            handle.stop()
        elif kind == "libcamera-cli":
            process, _capture_dir, temp_dir, log_file, _log_path = handle
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            log_file.close()
            temp_dir.cleanup()
        else:
            handle.release()
        if detector is not None:
            detector.close()
        if preview_server is not None:
            preview_server.shutdown()
            preview_server.server_close()
        if args.save_every:
            n = len(list(shots.glob("*.jpg")))
            print("[saved] %d frames in %s" % (n, shots))


if __name__ == "__main__":
    main()
