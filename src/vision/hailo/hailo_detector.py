"""The Robotics Dojo YOLO26n waste detector running on the AI HAT+ (Hailo-8L).

    det = HailoYolo26Detector('~/hailo/models/rdj_yolo26n_hailo8l.hef')
    for x1, y1, x2, y2, score, cls in det.detect(rgb):   # rgb: HxWx3 uint8, any size
        print(det.names[int(cls)], score)
    det.close()

The device is opened once and kept open, so each detect() is one inference (~23 ms).
"""

import contextlib
import glob
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import yolo26_decode as yd  # noqa: E402

NAMES = ('metal', 'organic', 'plastic')        # class order of the Dojo model
DEFAULT_HEF = os.path.expanduser('~/hailo/models/rdj_yolo26n_hailo8l.hef')


def _import_hailo():
    """hailo_platform lives in the project venv; a ROS node may run on system Python."""
    try:
        import hailo_platform  # noqa: F401
    except ImportError:
        for sp in glob.glob(os.path.expanduser('~/RDJ-2026/asterix-venv/lib/python3*/site-packages')):
            if sp not in sys.path:
                sys.path.append(sp)
    import hailo_platform
    return hailo_platform


class HailoYolo26Detector:
    names = NAMES

    def __init__(self, hef_path=DEFAULT_HEF):
        hp = _import_hailo()
        self._stack = contextlib.ExitStack()
        self.hef = hp.HEF(os.path.expanduser(hef_path))
        vdevice = self._stack.enter_context(hp.VDevice())
        cfg = hp.ConfigureParams.create_from_hef(hef=self.hef, interface=hp.HailoStreamInterface.PCIe)
        group = vdevice.configure(self.hef, cfg)[0]
        inp = hp.InputVStreamParams.make(group, format_type=hp.FormatType.UINT8)
        out = hp.OutputVStreamParams.make(group, format_type=hp.FormatType.FLOAT32)
        self._pipe = self._stack.enter_context(hp.InferVStreams(group, inp, out))
        self._stack.enter_context(group.activate(group.create_params()))
        self._input = self.hef.get_input_vstream_infos()[0].name

    def detect(self, rgb, conf=0.25):
        """-> (N, 6) [x1, y1, x2, y2, score, class] in the input image's pixels, best first."""
        lb, scale, pad = yd.letterbox(np.ascontiguousarray(rgb[..., :3]))
        outputs = self._pipe.infer({self._input: lb[None]})
        return yd.to_image(yd.decode(yd.sort_outputs(outputs, len(NAMES)), conf=conf), scale, pad)

    def close(self):
        self._stack.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
