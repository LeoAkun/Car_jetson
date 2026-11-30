import unittest

import numpy as np

from traffic_light_detector.detector import Detector, DetectorConfig


class Runner:
    model_version = "test"

    def __init__(self, output):
        self.output = output

    def infer(self, _pixels):
        return self.output


class DetectorTest(unittest.TestCase):
    def test_red_green_and_unknown(self):
        for class_id, state in ((0, "RED"), (1, "GREEN")):
            output = np.zeros((1, 300, 6), dtype=np.float32)
            output[0, 0] = [100, 100, 200, 200, 0.9, class_id]
            result = Detector(Runner(output)).detect(np.zeros((480, 640, 3), np.uint8))
            self.assertEqual(result.state, state)
            self.assertEqual(len(result.bbox), 4)

    def test_no_detection_is_unknown(self):
        output = np.zeros((1, 300, 6), dtype=np.float32)
        result = Detector(Runner(output), DetectorConfig(0.5)).detect(
            np.zeros((480, 640, 3), np.uint8)
        )
        self.assertEqual(result.to_dict(), {"state": "UNKNOWN", "confidence": 0.0, "bbox": []})


if __name__ == "__main__":
    unittest.main()
