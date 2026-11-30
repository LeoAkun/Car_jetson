"""Read the front camera and send JPEG frames to the detector service."""

import argparse
import socket

import cv2

from .video_protocol import encode_frame


def run(device: str, host: str, port: int, quality: int):
    camera = cv2.VideoCapture(device)
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
    connection = socket.create_connection((host, port))
    while True:
        ok, frame = camera.read()
        if not ok:
            raise RuntimeError("camera read failed")
        ok, encoded = cv2.imencode(
            ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, quality]
        )
        if not ok:
            raise RuntimeError("JPEG encoding failed")
        connection.sendall(encode_frame(encoded.tobytes()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="/dev/front_traffic_camera")
    parser.add_argument("--host", default="192.168.1.150")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--quality", type=int, default=85)
    args = parser.parse_args()
    run(args.device, args.host, args.port, args.quality)


if __name__ == "__main__":
    main()
