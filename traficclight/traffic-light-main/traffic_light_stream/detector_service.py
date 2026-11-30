"""Receive JPEG frames, run detection and publish newline-delimited results."""

import argparse
import socket
from pathlib import Path

import cv2
import numpy as np

from traffic_light_detector import Detector, DetectorConfig
from traffic_light_detector.engine import TensorRTRunner

from .result_protocol import encode_result
from .video_protocol import FrameParser


def listener(host: str, port: int):
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.bind((host, port))
    server.listen(1)
    return server


def run(engine: Path, host: str, video_port: int, result_port: int, roi, confidence: float):
    video_server = listener(host, video_port)
    result_server = listener(host, result_port)
    result_connection, _ = result_server.accept()
    video_connection, _ = video_server.accept()

    detector = Detector(
        TensorRTRunner(engine), DetectorConfig(confidence_threshold=confidence)
    )
    parser = FrameParser()
    while True:
        data = video_connection.recv(65536)
        if not data:
            return
        for jpeg in parser.feed(data):
            frame = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
            observation = detector.detect(frame, roi)
            print(observation.state, observation.confidence, observation.bbox)
            result_connection.sendall(encode_result(observation.to_dict()))


def parse_roi(value: str):
    return tuple(float(part) for part in value.split(","))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--engine", type=Path, required=True)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--video-port", type=int, default=5000)
    parser.add_argument("--result-port", type=int, default=12345)
    parser.add_argument("--roi", type=parse_roi, default=(0.0, 0.0, 1.0, 1.0))
    parser.add_argument("--confidence", type=float, default=0.5)
    args = parser.parse_args()
    run(
        args.engine,
        args.host,
        args.video_port,
        args.result_port,
        args.roi,
        args.confidence,
    )


if __name__ == "__main__":
    main()
