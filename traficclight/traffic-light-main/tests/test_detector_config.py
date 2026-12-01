import json
from pathlib import Path
import tempfile
import unittest

from traffic_light_detector.config import load_config, sha256_file, verify_engine


class DetectorConfigTest(unittest.TestCase):
    def make_config(self, directory: Path, engine: Path):
        path = directory / "config.json"
        path.write_text(
            json.dumps(
                {
                    "engine_path": str(engine),
                    "engine_sha256": sha256_file(engine),
                    "class_mapping": {"0": "RED", "1": "GREEN"},
                    "confidence_threshold": 0.5,
                    "roi": [0, 0, 1, 1],
                    "input_name": "images",
                    "output_name": "output0",
                    "input_shape": [1, 3, 640, 640],
                    "output_shape": [1, 300, 6],
                }
            ),
            encoding="utf-8",
        )
        return path

    def test_load_and_verify(self):
        with tempfile.TemporaryDirectory() as name:
            directory = Path(name)
            engine = directory / "model.engine"
            engine.write_bytes(b"test engine")
            config = load_config(self.make_config(directory, engine))
            verify_engine(config)
            self.assertEqual(config.class_mapping, {0: "RED", 1: "GREEN"})

    def test_reject_reversed_mapping(self):
        with tempfile.TemporaryDirectory() as name:
            directory = Path(name)
            engine = directory / "model.engine"
            engine.write_bytes(b"test engine")
            path = self.make_config(directory, engine)
            payload = json.loads(path.read_text(encoding="utf-8"))
            payload["class_mapping"] = {"0": "GREEN", "1": "RED"}
            path.write_text(json.dumps(payload), encoding="utf-8")
            with self.assertRaises(ValueError):
                load_config(path)

    def test_reject_engine_hash_mismatch(self):
        with tempfile.TemporaryDirectory() as name:
            directory = Path(name)
            engine = directory / "model.engine"
            engine.write_bytes(b"test engine")
            config = load_config(self.make_config(directory, engine))
            engine.write_bytes(b"changed")
            with self.assertRaises(RuntimeError):
                verify_engine(config)


if __name__ == "__main__":
    unittest.main()
