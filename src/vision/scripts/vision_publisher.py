#!/usr/bin/env python3
"""Publishes what the camera sees to the ROS network.

  /vision/waste_type   std_msgs/String  plastic | metal | organic | uncertain
                       (TFLite classifier from model/asterix, majority-voted)
  /vision/gate_status  std_msgs/String  open | closed | unknown
                       (HSV colour mask of the gate's stop sign - tune the range)

Run on the Pi (needs the camera):
  ros2 run vision vision_publisher.py
Without a camera or model, test the rest of the stack with:
  ros2 topic pub -r 2 /vision/waste_type std_msgs/String "{data: metal}"
"""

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
        self.declare_parameter('gate_enabled', True)
        # red stop sign: hue wraps (low > high). UNCALIBRATED - tune on the real gate.
        self.declare_parameter('gate_hsv_low', [170, 120, 70])
        self.declare_parameter('gate_hsv_high', [10, 255, 255])
        self.declare_parameter('gate_closed_fraction', 0.02)

        self.waste_pub = self.create_publisher(String, '/vision/waste_type', 10)
        self.gate_pub = self.create_publisher(String, '/vision/gate_status', 10)
        self.votes = deque(maxlen=self.get_parameter('vote_window').value)

        self.interpreter = None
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
            if self.get_parameter('classify').value:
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
        if self.interpreter is not None:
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
