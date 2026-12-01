"""Receive length-prefixed JPEG frames and run traffic-light inference."""

import argparse
import json
import socket
from pathlib import Path
from typing import Callable

import cv2
import numpy as np

from traffic_light_detector import Detector, DetectorConfig, load_config, verify_engine
from traffic_light_detector.engine import TensorRTRunner

from .video_protocol import FrameParser


UNKNOWN_RESULT = {"state": "UNKNOWN", "confidence": 0.0, "bbox": []}
PublishResult = Callable[[dict], None]


def positive_float(value: str) -> float:
    parsed = float(value)
    if parsed <= 0:
        raise argparse.ArgumentTypeError("must be greater than zero")
    return parsed


def non_negative_int(value: str) -> int:
    parsed = int(value)
    if parsed < 0:
        raise argparse.ArgumentTypeError("must not be negative")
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
    max_frames: int = 0,
) -> int:
    """Process one video connection and return its completed frame count."""

    parser = FrameParser()
    processed = 0
    while not max_frames or processed < max_frames:
        data = connection.recv(65536)
        if not data:
            parser.finish()
            break
        for jpeg in parser.feed(data):
            result = process_jpeg(jpeg, detector, roi)
            publish_result(result)
            processed += 1
            if max_frames and processed >= max_frames:
                break
    return processed


def serve_video(
    server: socket.socket,
    detector,
    roi,
    read_timeout: float,
    publish_result: PublishResult = print_result,
    max_frames: int = 0,
) -> int:
    """Accept sequential camera connections until stopped or max_frames is met."""

    total_frames = 0
    while not max_frames or total_frames < max_frames:
        connection, address = server.accept()
        peer = f"{address[0]}:{address[1]}"
        print(f"video sender connected: {peer}", flush=True)
        connection.settimeout(read_timeout)
        try:
            with connection:
                remaining = max_frames - total_frames if max_frames else 0
                total_frames += process_connection(
                    connection,
                    detector,
                    roi,
                    publish_result,
                    remaining,
                )
        except (socket.timeout, OSError, ValueError) as error:
            publish_result(dict(UNKNOWN_RESULT))
            print(f"video connection rejected: peer={peer} error={error}", flush=True)
        else:
            print(f"video sender disconnected: {peer}", flush=True)

    return total_frames


def run(
    config_path: Path,
    engine_override: Path | None,
    host: str,
    video_port: int,
    read_timeout: float,
    max_frames: int = 0,
) -> int:
    detector, runtime = build_detector(config_path, engine_override)
    print(
        "detector ready: "
        f"engine={runtime.engine_path} confidence={runtime.confidence_threshold} "
        f"roi={runtime.roi}",
        flush=True,
    )

    server = listener(host, video_port)
    try:
        print(f"video listener ready: {host}:{video_port}", flush=True)
        return serve_video(
            server,
            detector,
            runtime.roi,
            read_timeout,
            max_frames=max_frames,
        )
    finally:
        server.close()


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
    parser.add_argument("--read-timeout", type=positive_float, default=10.0)
    parser.add_argument(
        "--max-frames",
        type=non_negative_int,
        default=0,
        help="stop after this many complete frames; 0 runs until interrupted",
    )
    args = parser.parse_args()
    try:
        completed = run(
            args.config,
            args.engine,
            args.host,
            args.video_port,
            args.read_timeout,
            args.max_frames,
        )
        if args.max_frames:
            print(f"completed requested frame count: {completed}", flush=True)
    except KeyboardInterrupt:
        print("detector service stopped", flush=True)


if __name__ == "__main__":
    main()
