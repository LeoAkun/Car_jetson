import importlib.util
from pathlib import Path
import unittest

import numpy as np

from traffic_light_detector.detector import Observation


SCRIPT = Path(__file__).parents[1] / "scripts" / "annotate_validation_set.py"
SPEC = importlib.util.spec_from_file_location("annotate_validation_set", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class AnnotateValidationSetTest(unittest.TestCase):
    def test_draw_detection_preserves_shape_and_changes_pixels(self):
        frame = np.zeros((720, 1280, 3), dtype=np.uint8)
        output = MODULE.draw_observation(
            frame, Observation("RED", 0.91, (100, 100, 220, 260))
        )
        self.assertEqual(output.shape, frame.shape)
        self.assertGreater(int(output.sum()), 0)

    def test_draw_unknown_preserves_shape_and_changes_pixels(self):
        frame = np.zeros((1080, 1920, 3), dtype=np.uint8)
        output = MODULE.draw_observation(
            frame,
            Observation("UNKNOWN", 0.0, None),
            [
                Observation("RED", 0.8, (100, 100, 150, 180)),
                Observation("GREEN", 0.9, (300, 100, 350, 180)),
            ],
        )
        self.assertEqual(output.shape, frame.shape)
        self.assertGreater(int(output.sum()), 0)

    def test_percentile(self):
        self.assertEqual(MODULE.percentile([1, 2, 3, 4, 5], 0.95), 5)


if __name__ == "__main__":
    unittest.main()
