import socket
import threading
import unittest

import cv2
import numpy as np

from traffic_light_detector import Observation
from traffic_light_stream.detector_service import (
    UNKNOWN_RESULT,
    decode_jpeg,
    process_connection,
    process_jpeg,
    serve_video,
)
from traffic_light_stream.video_protocol import encode_frame


class FakeDetector:
    def __init__(self, state="GREEN"):
        self.state = state
        self.frames = []

    def detect(self, frame, _roi):
        self.frames.append(frame.copy())
        return Observation(self.state, 0.9, (1, 2, 3, 4))


def jpeg_bytes(color=(0, 0, 255)):
    frame = np.zeros((24, 32, 3), dtype=np.uint8)
    frame[:] = color
    ok, encoded = cv2.imencode(".jpg", frame)
    if not ok:
        raise RuntimeError("test JPEG encoding failed")
    return encoded.tobytes()


class DetectorServiceTest(unittest.TestCase):
    def test_decode_jpeg_returns_bgr_frame(self):
        frame = decode_jpeg(jpeg_bytes((10, 20, 230)))
        self.assertEqual(frame.shape, (24, 32, 3))
        self.assertGreater(int(frame[0, 0, 2]), int(frame[0, 0, 0]))

    def test_bad_jpeg_is_unknown_without_calling_detector(self):
        detector = FakeDetector()
        self.assertEqual(
            process_jpeg(b"not-a-jpeg", detector, (0, 0, 1, 1)),
            UNKNOWN_RESULT,
        )
        self.assertEqual(detector.frames, [])

    def test_split_and_joined_frames_call_detector_once_each(self):
        server_side, sender_side = socket.socketpair()
        detector = FakeDetector("RED")
        results = []
        errors = []

        def target():
            try:
                count = process_connection(
                    server_side,
                    detector,
                    (0, 0, 1, 1),
                    results.append,
                )
                self.assertEqual(count, 2)
            except BaseException as error:
                errors.append(error)
            finally:
                server_side.close()

        thread = threading.Thread(target=target)
        thread.start()
        wire = encode_frame(jpeg_bytes()) + encode_frame(jpeg_bytes((0, 255, 0)))
        sender_side.sendall(wire[:3])
        sender_side.sendall(wire[3:17])
        sender_side.sendall(wire[17:])
        sender_side.close()
        thread.join(2)

        self.assertFalse(thread.is_alive())
        self.assertEqual(errors, [])
        self.assertEqual(len(detector.frames), 2)
        self.assertEqual([item["state"] for item in results], ["RED", "RED"])

    def test_truncated_connection_is_rejected(self):
        server_side, sender_side = socket.socketpair()
        sender_side.sendall(encode_frame(jpeg_bytes())[:-5])
        sender_side.close()
        with self.assertRaisesRegex(ValueError, "truncated JPEG frame"):
            process_connection(
                server_side,
                FakeDetector(),
                (0, 0, 1, 1),
                lambda _result: None,
            )
        server_side.close()

    def test_service_accepts_a_second_sender_without_result_client(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.bind(("127.0.0.1", 0))
        server.listen(1)
        port = server.getsockname()[1]
        detector = FakeDetector()
        results = []
        errors = []

        def target():
            try:
                self.assertEqual(
                    serve_video(
                        server,
                        detector,
                        (0, 0, 1, 1),
                        1.0,
                        results.append,
                        max_frames=2,
                    ),
                    2,
                )
            except BaseException as error:
                errors.append(error)
            finally:
                server.close()

        thread = threading.Thread(target=target)
        thread.start()
        for _ in range(2):
            with socket.create_connection(("127.0.0.1", port), timeout=1) as client:
                client.sendall(encode_frame(jpeg_bytes()))
        thread.join(2)

        self.assertFalse(thread.is_alive())
        self.assertEqual(errors, [])
        self.assertEqual(len(results), 2)
        self.assertEqual(len(detector.frames), 2)


if __name__ == "__main__":
    unittest.main()
