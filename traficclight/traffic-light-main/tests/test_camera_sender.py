import tempfile
import unittest
from pathlib import Path

from traffic_light_stream.camera_sender import load_camera_sender_config


class CameraSenderConfigTests(unittest.TestCase):
    def write_config(self, content: str) -> Path:
        temporary = tempfile.NamedTemporaryFile(
            mode="w", suffix=".yaml", encoding="utf-8", delete=False
        )
        self.addCleanup(Path(temporary.name).unlink, missing_ok=True)
        with temporary:
            temporary.write(content)
        return Path(temporary.name)

    def test_loads_navigation_startup_settings(self):
        path = self.write_config(
            """
traffic_light:
  camera_device: /dev/front_traffic_camera
  detector_host: 192.168.1.150
  video_port: 5000
  result_port: 12345
  jpeg_quality: 85
  width: 1920
  height: 1080
  fps: 30
"""
        )

        self.assertEqual(
            load_camera_sender_config(path),
            {
                "device": "/dev/front_traffic_camera",
                "host": "192.168.1.150",
                "port": 5000,
                "quality": 85,
                "width": 1920,
                "height": 1080,
                "fps": 30.0,
            },
        )

    def test_rejects_invalid_shared_result_port(self):
        path = self.write_config(
            """
traffic_light:
  result_port: 70000
"""
        )

        with self.assertRaisesRegex(ValueError, "result_port"):
            load_camera_sender_config(path)

    def test_requires_traffic_light_mapping(self):
        path = self.write_config("camera_device: /dev/video0\n")

        with self.assertRaisesRegex(ValueError, "traffic_light mapping"):
            load_camera_sender_config(path)


if __name__ == "__main__":
    unittest.main()
