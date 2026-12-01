import importlib.util
from pathlib import Path
import unittest


SCRIPT = Path(__file__).parents[1] / "scripts" / "verify_detector_mvp.py"
SPEC = importlib.util.spec_from_file_location("verify_detector_mvp", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class VerifyDetectorMvpTest(unittest.TestCase):
    def test_red_result(self):
        result = {"state": "RED", "confidence": 0.9, "bbox": [1, 2, 3, 4]}
        self.assertIsNone(MODULE.validate_result("RED", result, 0.5))

    def test_wrong_state(self):
        result = {"state": "GREEN", "confidence": 0.9, "bbox": [1, 2, 3, 4]}
        self.assertIn("expected RED", MODULE.validate_result("RED", result, 0.5))

    def test_unknown_contract(self):
        result = {"state": "UNKNOWN", "confidence": 0.0, "bbox": []}
        self.assertIsNone(MODULE.validate_result("UNKNOWN", result, 0.5))


if __name__ == "__main__":
    unittest.main()
