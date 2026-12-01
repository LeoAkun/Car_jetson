"""Read the front camera and send JPEG frames to the detector service."""

import argparse
import socket
import time

import cv2

from .video_protocol import encode_frame


def positive_int(value: str) -> int:
    parsed = int(value)
    if parsed <= 0:
        raise argparse.ArgumentTypeError("must be greater than zero")
    return parsed


def non_negative_int(value: str) -> int:
    parsed = int(value)
    if parsed < 0:
        raise argparse.ArgumentTypeError("must not be negative")
    return parsed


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


def jpeg_quality(value: str) -> int:
    parsed = int(value)
    if not 1 <= parsed <= 100:
        raise argparse.ArgumentTypeError("must be in the range 1..100")
    return parsed


def fourcc_text(value: float) -> str:
    integer = int(value)
    return "".join(chr((integer >> (8 * index)) & 0xFF) for index in range(4))


def open_camera(device: str, width: int, height: int, fps: float):
    camera = cv2.VideoCapture(device, cv2.CAP_V4L2)
    if not camera.isOpened():
        camera.release()
        raise RuntimeError(f"cannot open camera: {device}")

    camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    camera.set(cv2.CAP_PROP_FPS, fps)
    camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    actual_width = int(camera.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_height = int(camera.get(cv2.CAP_PROP_FRAME_HEIGHT))
    actual_fps = camera.get(cv2.CAP_PROP_FPS)
    actual_fourcc = fourcc_text(camera.get(cv2.CAP_PROP_FOURCC))
    print(
        "camera opened: "
        f"device={device} format={actual_fourcc} "
        f"size={actual_width}x{actual_height} fps={actual_fps:.2f}",
        flush=True,
    )
    return camera


def run(
    device: str,
    host: str,
    port: int,
    quality: int,
    width: int = 1920,
    height: int = 1080,
    fps: float = 30.0,
    connect_timeout: float = 5.0,
    retry_interval: float = 2.0,
    max_frames: int = 0,
):
    total_frames = 0

    try:
        while True:
            camera = None
            connection = None
            try:
                print(f"connecting to detector: {host}:{port}", flush=True)
                connection = socket.create_connection(
                    (host, port), timeout=connect_timeout
                )
                connection.settimeout(connect_timeout)
                connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                print(f"connected to detector: {host}:{port}", flush=True)

                camera = open_camera(device, width, height, fps)
                interval_started = time.monotonic()
                interval_frames = 0
                interval_bytes = 0

                while True:
                    ok, frame = camera.read()
                    if not ok or frame is None:
                        raise RuntimeError("camera read failed")

                    ok, encoded = cv2.imencode(
                        ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, quality]
                    )
                    if not ok:
                        raise RuntimeError("JPEG encoding failed")

                    jpeg = encoded.tobytes()
                    connection.sendall(encode_frame(jpeg))
                    total_frames += 1
                    interval_frames += 1
                    interval_bytes += len(jpeg) + 4

                    now = time.monotonic()
                    elapsed = now - interval_started
                    if elapsed >= 5.0:
                        print(
                            "streaming: "
                            f"frames={total_frames} "
                            f"fps={interval_frames / elapsed:.2f} "
                            f"wire_mbps={interval_bytes * 8 / elapsed / 1_000_000:.2f} "
                            f"last_jpeg_bytes={len(jpeg)}",
                            flush=True,
                        )
                        interval_started = now
                        interval_frames = 0
                        interval_bytes = 0

                    if max_frames and total_frames >= max_frames:
                        print(
                            f"completed requested frame count: {total_frames}",
                            flush=True,
                        )
                        return
            except (OSError, RuntimeError, ValueError) as error:
                print(
                    f"stream error: {error}; retrying in {retry_interval:.1f}s",
                    flush=True,
                )
            finally:
                if connection is not None:
                    connection.close()
                if camera is not None:
                    camera.release()

            time.sleep(retry_interval)
    except KeyboardInterrupt:
        print("camera sender stopped", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="/dev/front_traffic_camera")
    parser.add_argument("--host", default="192.168.1.150")
    parser.add_argument("--port", type=port_number, default=5000)
    parser.add_argument("--quality", type=jpeg_quality, default=85)
    parser.add_argument("--width", type=positive_int, default=1920)
    parser.add_argument("--height", type=positive_int, default=1080)
    parser.add_argument("--fps", type=positive_float, default=30.0)
    parser.add_argument("--connect-timeout", type=positive_float, default=5.0)
    parser.add_argument("--retry-interval", type=positive_float, default=2.0)
    parser.add_argument(
        "--max-frames",
        type=non_negative_int,
        default=0,
        help="stop after this many frames; 0 streams until interrupted",
    )
    args = parser.parse_args()
    run(
        args.device,
        args.host,
        args.port,
        args.quality,
        args.width,
        args.height,
        args.fps,
        args.connect_timeout,
        args.retry_interval,
        args.max_frames,
    )


if __name__ == "__main__":
    main()
