#!/usr/bin/env python3
"""Publishes what the camera sees to the ROS network.

  /vision/waste_type   std_msgs/String  plastic | metal | organic | none | uncertain
                       backend "hailo": Robotics Dojo YOLO26n detector on the AI HAT+
                       (class of the most confident detection); backend "tflite": the
                       original classifier from model/asterix. Majority-voted.
  /vision/detections   std_msgs/String  JSON list, hailo backend only:
                       [{"class": "metal", "score": 0.91, "box": [x1, y1, x2, y2]}, ...]
  /vision/bin_colour   std_msgs/String  blue | green | red | none  (dominant colour in the
                       lower half of the frame - the deposit section in front)
  /vision/gate_status  std_msgs/String  open | closed | unknown
                       (HSV colour mask of the gate's stop sign - tune the range)

Run on the Pi (needs the camera):
  ros2 run vision vision_publisher.py
Without a camera or model, test the rest of the stack with:
  ros2 topic pub -r 2 /vision/waste_type std_msgs/String "{data: metal}"
"""

import json
import os
import sys
import time
from collections import Counter, deque
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

HERE = Path(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, str(HERE))
sys.path.insert(1, str(HERE.parent / 'hailo'))            # source tree; installed: same dir
import color_mask  # noqa: E402


def find_model_dir():
    for d in (HERE.parent / 'model' / 'asterix',                      # source tree
              HERE.parent.parent / 'share' / 'vision' / 'model' / 'asterix'):  # installed
        if (d / 'model.tflite').exists():
            return d
    return None


class VisionPublisher(Node):
    def __init__(self):
        super().__init__('vision_publisher')
        self.declare_parameter('interval', 0.5)
        self.declare_parameter('threshold', 0.60)
        self.declare_parameter('vote_window', 5)
        self.declare_parameter('classify', True)
        # 'auto' = AI HAT detector if hef_path exists, else the TFLite classifier
        self.declare_parameter('backend', 'auto')
        self.declare_parameter('hef_path', os.path.expanduser('~/hailo/models/rdj_yolo26n_hailo8l.hef'))
        self.declare_parameter('detect_conf', 0.25)
        self.declare_parameter('gate_enabled', True)
        # red stop sign: hue wraps (low > high). UNCALIBRATED - tune on the real gate.
        self.declare_parameter('gate_hsv_low', [170, 120, 70])
        self.declare_parameter('gate_hsv_high', [10, 255, 255])
        self.declare_parameter('gate_closed_fraction', 0.02)
        # Deposit bins (guide: Blue plastic, Green organic, Red metal).
        # UNCALIBRATED - check each colour with the real camera and bins.
        self.declare_parameter('bin_colour_enabled', True)
        self.declare_parameter('bin_blue_hsv_low', [100, 120, 50])
        self.declare_parameter('bin_blue_hsv_high', [130, 255, 255])
        self.declare_parameter('bin_green_hsv_low', [40, 80, 50])
        self.declare_parameter('bin_green_hsv_high', [85, 255, 255])
        self.declare_parameter('bin_red_hsv_low', [170, 120, 70])     # red wraps: low H > high H
        self.declare_parameter('bin_red_hsv_high', [10, 255, 255])
        self.declare_parameter('bin_min_fraction', 0.15)  # of the lower half of the frame

        self.waste_pub = self.create_publisher(String, '/vision/waste_type', 10)
        self.det_pub = self.create_publisher(String, '/vision/detections', 10)
        self.gate_pub = self.create_publisher(String, '/vision/gate_status', 10)
        self.bin_pub = self.create_publisher(String, '/vision/bin_colour', 10)
        self.votes = deque(maxlen=self.get_parameter('vote_window').value)

        self.interpreter = None
        self.detector = None
        self.camera_mod = None
        self.cam = None
        model_dir = find_model_dir()
        if model_dir is None:
            self.get_logger().error('model/asterix not found - not publishing waste_type')
        else:
            sys.path.insert(0, str(model_dir))
            import classify_picam as cp
            self.camera_mod = cp
            self.labels = [l.strip() for l in (model_dir / 'labels.txt').read_text().splitlines()
                           if l.strip()]
            self.detector = None
            backend_choice = self.get_parameter('backend').value
            hef = os.path.expanduser(self.get_parameter('hef_path').value)
            if self.get_parameter('classify').value and backend_choice in ('auto', 'hailo') and os.path.exists(hef):
                try:
                    from hailo_detector import HailoYolo26Detector
                    self.detector = HailoYolo26Detector(hef)
                    self.get_logger().info('Robotics Dojo YOLO26n on the AI HAT: %s' % hef)
                except Exception as e:
                    self.get_logger().error('AI HAT detector failed (%s)%s' % (
                        e, '; falling back to the TFLite classifier' if backend_choice == 'auto' else ''))
            elif backend_choice == 'hailo':
                self.get_logger().error('backend=hailo but %s does not exist' % hef)
            if self.detector is None and self.get_parameter('classify').value and backend_choice != 'hailo':
                self.interpreter, backend = cp.load_interpreter(model_dir / 'model.tflite')
                self.interpreter.allocate_tensors()
                self.inp = self.interpreter.get_input_details()
                self.out = self.interpreter.get_output_details()
                self.get_logger().info('classifier loaded via %s: %s' % (backend, self.labels))
            try:
                self.cam = cp.open_camera()
            except (Exception, SystemExit) as e:  # no camera attached / libcamera missing
                self.get_logger().error('camera unavailable (%s); publishing nothing' % e)
        self.create_timer(self.get_parameter('interval').value, self.tick)

    def classify(self, rgb):
        import numpy as np
        cp = self.camera_mod
        self.interpreter.set_tensor(self.inp[0]['index'], cp.preprocess(rgb))
        self.interpreter.invoke()
        preds = self.interpreter.get_tensor(self.out[0]['index'])[0]
        i = int(np.argmax(preds))
        return self.labels[i] if float(preds[i]) >= self.get_parameter('threshold').value \
            else 'uncertain'

    def tick(self):
        if self.cam is None:
            return
        rgb = self.camera_mod.grab(self.cam)
        if rgb is None:
            self.get_logger().warn('no camera frame')
            return
        if self.detector is not None:
            dets = self.detector.detect(rgb, conf=self.get_parameter('detect_conf').value)
            names = self.detector.names
            self.det_pub.publish(String(data=json.dumps([
                {'class': names[int(d[5])], 'score': round(float(d[4]), 3),
                 'box': [round(float(v), 1) for v in d[:4]]} for d in dets])))
            self.votes.append(names[int(dets[0][5])] if len(dets) else 'none')
            label, n = Counter(self.votes).most_common(1)[0]
            self.waste_pub.publish(String(data=label if n > len(self.votes) // 2 else 'uncertain'))
        elif self.interpreter is not None:
            self.votes.append(self.classify(rgb))
            label, n = Counter(self.votes).most_common(1)[0]
            # publish a label only once most of the window agrees
            self.waste_pub.publish(String(data=label if n > len(self.votes) // 2 else 'uncertain'))
        if self.get_parameter('gate_enabled').value:
            status = color_mask.gate_status(
                rgb, self.get_parameter('gate_hsv_low').value,
                self.get_parameter('gate_hsv_high').value,
                self.get_parameter('gate_closed_fraction').value)
            self.gate_pub.publish(String(data=status))
        if self.get_parameter('bin_colour_enabled').value:
            g = lambda n: self.get_parameter(n).value  # noqa: E731
            colour = color_mask.dominant_colour(rgb, {
                c: (g('bin_%s_hsv_low' % c), g('bin_%s_hsv_high' % c))
                for c in ('blue', 'green', 'red')}, g('bin_min_fraction'))
            self.bin_pub.publish(String(data=colour))


def main():
    rclpy.init()
    node = VisionPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
