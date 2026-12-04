import socket
import threading
import time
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
from traffic_light_stream.result_protocol import ResultParser
from traffic_light_stream.result_server import ResultServer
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
        server.settimeout(0.2)
        port = server.getsockname()[1]
        detector = FakeDetector()
        results = []
        errors = []
        stop_event = threading.Event()
        results_ready = threading.Event()

        def publish(result):
            results.append(result)
            if len(detector.frames) == 2 and result["state"] == "UNKNOWN":
                results_ready.set()

        def target():
            try:
                serve_video(
                    server,
                    detector,
                    (0, 0, 1, 1),
                    1.0,
                    publish,
                    stop_event,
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
        self.assertTrue(results_ready.wait(2))
        stop_event.set()
        thread.join(2)

        self.assertFalse(thread.is_alive())
        self.assertEqual(errors, [])
        self.assertEqual(len(detector.frames), 2)
        self.assertEqual(
            [item["state"] for item in results],
            ["GREEN", "UNKNOWN", "GREEN", "UNKNOWN"],
        )

    def test_video_inference_is_published_as_ndjson(self):
        video_server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        video_server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        video_server.bind(("127.0.0.1", 0))
        video_server.listen(1)
        video_server.settimeout(0.2)
        video_port = video_server.getsockname()[1]

        result_server = ResultServer("127.0.0.1", 0, send_timeout=1.0, log=lambda _: None)
        result_server.start()
        result_port = result_server.address[1]
        stop_event = threading.Event()
        errors = []

        def publish(result):
            result_server.publish(result)

        def target():
            try:
                serve_video(
                    video_server,
                    FakeDetector("RED"),
                    (0, 0, 1, 1),
                    1.0,
                    publish,
                    stop_event,
                )
            except BaseException as error:
                errors.append(error)

        thread = threading.Thread(target=target)
        thread.start()
        try:
            with socket.create_connection(("127.0.0.1", result_port), timeout=1) as result_client:
                self.assertTrue(result_server.wait_for_client(1))
                with socket.create_connection(("127.0.0.1", video_port), timeout=1) as video_client:
                    video_client.sendall(encode_frame(jpeg_bytes()))
                    parser = ResultParser()
                    deadline = time.monotonic() + 2
                    received = []
                    while not received and time.monotonic() < deadline:
                        received.extend(parser.feed(result_client.recv(4096)))
                    self.assertEqual(len(received), 1)
                    self.assertEqual(received[0]["state"], "RED")
                    self.assertEqual(received[0]["confidence"], 0.9)
                    self.assertEqual(received[0]["bbox"], [1, 2, 3, 4])
        finally:
            stop_event.set()
            thread.join(2)
            result_server.stop()
            video_server.close()

        self.assertFalse(thread.is_alive())
        self.assertEqual(errors, [])


if __name__ == "__main__":
    unittest.main()
