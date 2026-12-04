"""Run the traffic-light detector and bridge-facing result service."""

import argparse
import json
import signal
import socket
import threading
from pathlib import Path
from typing import Callable

import cv2
import numpy as np

from traffic_light_detector import Detector, DetectorConfig, load_config, verify_engine
from traffic_light_detector.engine import TensorRTRunner

from .result_server import ResultServer
from .video_protocol import FrameParser


UNKNOWN_RESULT = {"state": "UNKNOWN", "confidence": 0.0, "bbox": []}
PublishResult = Callable[[dict], None]


def positive_float(value: str) -> float:
    parsed = float(value)
    if parsed <= 0:
        raise argparse.ArgumentTypeError("must be greater than zero")
    return parsed


def port_number(value: str) -> int:
    parsed = int(value)
    if not 1 <= parsed <= 65535:
        raise argparse.ArgumentTypeError("must be in the range 1..65535")
    return parsed


def listener(host: str, port: int):
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((host, port))
        server.listen(1)
        server.settimeout(0.5)
    except BaseException:
        server.close()
        raise
    return server


def build_detector(config_path: Path, engine_override: Path | None = None):
    """Validate the frozen MVP contract and construct one TensorRT context."""

    runtime = load_config(config_path, engine_override)
    verify_engine(runtime)
    detector = Detector(
        TensorRTRunner(runtime.engine_path, runtime.engine_sha256),
        DetectorConfig(
            confidence_threshold=runtime.confidence_threshold,
            class_mapping=runtime.class_mapping,
        ),
    )
    return detector, runtime


def decode_jpeg(jpeg: bytes):
    """Decode one JPEG as BGR, returning ``None`` for malformed input."""

    if not jpeg:
        return None
    try:
        frame = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
    except cv2.error:
        return None
    if frame is None or frame.size == 0:
        return None
    return frame


def process_jpeg(jpeg: bytes, detector, roi) -> dict:
    frame = decode_jpeg(jpeg)
    if frame is None:
        return dict(UNKNOWN_RESULT)
    return detector.detect(frame, roi).to_dict()


def print_result(result: dict) -> None:
    print(json.dumps(result, ensure_ascii=False, separators=(",", ":")), flush=True)


def process_connection(
    connection: socket.socket,
    detector,
    roi,
    publish_result: PublishResult = print_result,
    stop_event: threading.Event | None = None,
) -> int:
    """Process one video connection and return its completed frame count."""

    parser = FrameParser()
    processed = 0
    while stop_event is None or not stop_event.is_set():
        data = connection.recv(65536)
        if not data:
            parser.finish()
            break
        for jpeg in parser.feed(data):
            result = process_jpeg(jpeg, detector, roi)
            publish_result(result)
            processed += 1
    return processed


def serve_video(
    server: socket.socket,
    detector,
    roi,
    read_timeout: float,
    publish_result: PublishResult = print_result,
    stop_event: threading.Event | None = None,
) -> int:
    """Accept sequential camera connections until shutdown is requested."""

    stop_event = stop_event or threading.Event()
    total_frames = 0
    while not stop_event.is_set():
        try:
            connection, address = server.accept()
        except socket.timeout:
            continue
        except OSError:
            if stop_event.is_set():
                break
            raise
        peer = f"{address[0]}:{address[1]}"
        print(f"video sender connected: {peer}", flush=True)
        connection.settimeout(read_timeout)
        try:
            with connection:
                total_frames += process_connection(
                    connection,
                    detector,
                    roi,
                    publish_result,
                    stop_event,
                )
        except (socket.timeout, OSError, ValueError) as error:
            print(f"video connection rejected: peer={peer} error={error}", flush=True)
        else:
            print(f"video sender disconnected: {peer}", flush=True)
        finally:
            if not stop_event.is_set():
                # Never leave the bridge holding a previous RED/GREEN after the
                # camera stream has disappeared.
                publish_result(dict(UNKNOWN_RESULT))

    return total_frames


def run(
    config_path: Path,
    engine_override: Path | None,
    host: str,
    video_port: int,
    read_timeout: float,
    result_host: str | None = None,
    result_port: int = 12345,
    result_send_timeout: float = 2.0,
    stop_event: threading.Event | None = None,
) -> int:
    stop_event = stop_event or threading.Event()
    detector, runtime = build_detector(config_path, engine_override)
    print(
        "detector ready: "
        f"engine={runtime.engine_path} confidence={runtime.confidence_threshold} "
        f"roi={runtime.roi}",
        flush=True,
    )

    video_server = listener(host, video_port)
    result_server = ResultServer(
        result_host or host,
        result_port,
        send_timeout=result_send_timeout,
    )
    try:
        result_server.start()
        print(f"video listener ready: {host}:{video_port}", flush=True)

        def publish_result(result: dict) -> None:
            print_result(result)
            result_server.publish(result)

        return serve_video(
            video_server,
            detector,
            runtime.roi,
            read_timeout,
            publish_result=publish_result,
            stop_event=stop_event,
        )
    finally:
        result_server.stop()
        video_server.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument(
        "--engine",
        type=Path,
        help="override only the engine path; its configured SHA-256 remains mandatory",
    )
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--video-port", type=port_number, default=5000)
    parser.add_argument(
        "--result-host",
        help="result listener address; defaults to --host",
    )
    parser.add_argument("--result-port", type=port_number, default=12345)
    parser.add_argument("--read-timeout", type=positive_float, default=10.0)
    parser.add_argument(
        "--result-send-timeout",
        type=positive_float,
        default=2.0,
    )
    args = parser.parse_args()

    stop_event = threading.Event()

    def request_shutdown(signum, _frame):
        print(f"shutdown requested: signal={signum}", flush=True)
        stop_event.set()

    previous_handlers = {}
    for signum in (signal.SIGINT, signal.SIGTERM):
        previous_handlers[signum] = signal.signal(signum, request_shutdown)

    try:
        run(
            config_path=args.config,
            engine_override=args.engine,
            host=args.host,
            video_port=args.video_port,
            read_timeout=args.read_timeout,
            result_host=args.result_host,
            result_port=args.result_port,
            result_send_timeout=args.result_send_timeout,
            stop_event=stop_event,
        )
    except KeyboardInterrupt:
        stop_event.set()
    finally:
        for signum, previous_handler in previous_handlers.items():
            signal.signal(signum, previous_handler)
        print("detector service stopped", flush=True)


if __name__ == "__main__":
    main()
