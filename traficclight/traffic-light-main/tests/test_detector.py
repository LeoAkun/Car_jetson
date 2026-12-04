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
        for class_id, state in ((0, "RED"), (2, "GREEN")):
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

    def test_conflicting_red_and_green_is_unknown(self):
        output = np.zeros((1, 300, 6), dtype=np.float32)
        output[0, 0] = [100, 100, 200, 200, 0.95, 0]
        output[0, 1] = [300, 100, 400, 200, 0.90, 2]
        result = Detector(Runner(output)).detect(
            np.zeros((480, 640, 3), np.uint8)
        )
        self.assertEqual(
            result.to_dict(),
            {"state": "UNKNOWN", "confidence": 0.0, "bbox": []},
        )
        result, candidates = Detector(Runner(output)).detect_with_candidates(
            np.zeros((480, 640, 3), np.uint8)
        )
        self.assertEqual(result.state, "UNKNOWN")
        self.assertEqual([item.state for item in candidates], ["RED", "GREEN"])

    def test_multiple_same_color_uses_highest_confidence(self):
        output = np.zeros((1, 300, 6), dtype=np.float32)
        output[0, 0] = [100, 100, 200, 200, 0.80, 0]
        output[0, 1] = [300, 100, 400, 200, 0.95, 0]
        result = Detector(Runner(output)).detect(
            np.zeros((480, 640, 3), np.uint8)
        )
        self.assertEqual(result.state, "RED")
        self.assertAlmostEqual(result.confidence, 0.95)

    def test_unsupported_s2tld_classes_are_unknown(self):
        for class_id in (1, 3, 4):
            output = np.zeros((1, 300, 6), dtype=np.float32)
            output[0, 0] = [100, 100, 200, 200, 0.9, class_id]
            result = Detector(Runner(output)).detect(
                np.zeros((480, 640, 3), np.uint8)
            )
            self.assertEqual(
                result.to_dict(),
                {"state": "UNKNOWN", "confidence": 0.0, "bbox": []},
            )

    def test_invalid_high_confidence_box_is_unknown(self):
        output = np.zeros((1, 300, 6), dtype=np.float32)
        output[0, 0] = [200, 100, 100, 200, 0.9, 0]
        result = Detector(Runner(output)).detect(
            np.zeros((480, 640, 3), np.uint8)
        )
        self.assertEqual(result.state, "UNKNOWN")

    def test_below_threshold_is_unknown(self):
        output = np.zeros((1, 300, 6), dtype=np.float32)
        output[0, 0] = [100, 100, 200, 200, 0.49, 2]
        result = Detector(Runner(output), DetectorConfig(0.5)).detect(
            np.zeros((480, 640, 3), np.uint8)
        )
        self.assertEqual(result.state, "UNKNOWN")

    def test_invalid_frame_and_roi_are_rejected(self):
        output = np.zeros((1, 300, 6), dtype=np.float32)
        detector = Detector(Runner(output))
        with self.assertRaises(ValueError):
            detector.detect(np.zeros((480, 640), np.uint8))
        with self.assertRaises(ValueError):
            detector.detect(np.zeros((480, 640, 3), np.uint8), (0.5, 0, 0.4, 1))


if __name__ == "__main__":
    unittest.main()
