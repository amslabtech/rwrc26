import importlib.util
from pathlib import Path
import sys
import types
import unittest

import cv2
import numpy as np

# The detector module imports ROS packages at the top; the image function needs none of them.
for name in ('rospy', 'placenav_viz_msgs', 'placenav_viz_msgs.msg', 'sensor_msgs', 'sensor_msgs.msg', 'std_msgs', 'std_msgs.msg'):
    sys.modules.setdefault(name, types.ModuleType(name))
sys.modules['placenav_viz_msgs.msg'].LocalizationDiagnostics = object
sys.modules['sensor_msgs.msg'].CompressedImage = object
sys.modules['std_msgs.msg'].String = object
spec = importlib.util.spec_from_file_location(
    'c2_stop_line', Path(__file__).resolve().parents[1] / 'scripts/c2_stop_line.py')
c2 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(c2)


def floor_with_tape(tape_saturation, row=0.85):
    """A warm-lit floor (HSV saturation ~98) with a thin bright tape across the middle."""
    hsv = np.zeros((620, 960, 3), np.uint8)
    hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2] = 25, 98, 105
    y = int(row * 620)
    hsv[y - 2:y + 3, 250:700] = (25, tape_saturation, 150)
    return cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)


class StripeRowTest(unittest.TestCase):
    def test_warm_lit_tape_is_found_with_the_default_limit(self):
        image = floor_with_tape(64)  # measured on the dkan night bags (12/02): tape 60-68, floor ~98
        self.assertAlmostEqual(c2.stripe_row(image, 0.89, 0.13), 0.85, delta=0.02)
        self.assertIsNone(c2.stripe_row(image, 0.89, 0.13, max_saturation=60))  # the former fixed limit

    def test_coloured_markings_stay_rejected(self):
        self.assertIsNone(c2.stripe_row(floor_with_tape(150), 0.89, 0.13))  # e.g. yellow tactile paving

    def test_plain_floor_has_no_line(self):
        self.assertIsNone(c2.stripe_row(floor_with_tape(98), 0.89, 0.13))


if __name__ == '__main__':
    unittest.main()
