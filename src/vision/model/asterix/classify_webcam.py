"""Live webcam waste classifier: prints plastic/metal/organic to the terminal.

Usage:
    python classify_webcam.py
Press 'q' in the preview window to quit.
"""
import time
from pathlib import Path

import cv2
import numpy as np
import tensorflow as tf

HERE = Path(__file__).resolve().parent
MODEL_PATH = HERE / "model.tflite"
LABELS_PATH = HERE / "labels.txt"
IMG_SIZE = (224, 224)
PRINT_INTERVAL_SEC = 1.0
CONFIDENCE_THRESHOLD = 0.60


def load_labels():
    return [line.strip() for line in LABELS_PATH.read_text().splitlines() if line.strip()]


def preprocess(frame):
    # model.tflite already bakes in mobilenet_v2.preprocess_input (see train.py);
    # feed it raw 0-255 float pixels, not pre-normalized ones.
    img = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    img = cv2.resize(img, IMG_SIZE).astype(np.float32)
    return np.expand_dims(img, axis=0)


def main():
    labels = load_labels()
    interpreter = tf.lite.Interpreter(model_path=str(MODEL_PATH))
    interpreter.allocate_tensors()
    input_details = interpreter.get_input_details()
    output_details = interpreter.get_output_details()

    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        raise SystemExit("Could not open webcam")

    last_print = 0.0
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break

            now = time.time()
            if now - last_print >= PRINT_INTERVAL_SEC:
                last_print = now
                x = preprocess(frame)
                interpreter.set_tensor(input_details[0]["index"], x)
                interpreter.invoke()
                preds = interpreter.get_tensor(output_details[0]["index"])[0]
                idx = int(np.argmax(preds))
                confidence = float(preds[idx])

                if confidence < CONFIDENCE_THRESHOLD:
                    print(f"uncertain ({labels[idx]} {confidence:.0%})")
                else:
                    print(f"{labels[idx]} ({confidence:.0%})")

            cv2.imshow("waste classifier", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
