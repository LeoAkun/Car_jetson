"""Read the front camera and send JPEG frames to the detector service."""

import argparse
import socket
import time
from pathlib import Path

import cv2
import yaml

from .video_protocol import encode_frame


DEFAULT_SETTINGS = {
    "device": "/dev/front_traffic_camera",
    "host": "192.168.1.150",
    "port": 5000,
    "quality": 85,
    "width": 1920,
    "height": 1080,
    "fps": 30.0,
    "connect_timeout": 5.0,
    "retry_interval": 2.0,
    "max_frames": 0,
}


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


def load_camera_sender_config(path: Path) -> dict:
    """Load the navigation-side ``traffic_light`` YAML section."""

    try:
        document = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as error:
        raise ValueError(f"cannot load camera sender config {path}: {error}") from error

    if not isinstance(document, dict):
        raise ValueError("camera sender config must be a YAML mapping")
    section = document.get("traffic_light")
    if not isinstance(section, dict):
        raise ValueError("camera sender config requires a traffic_light mapping")

    key_map = {
        "camera_device": "device",
        "detector_host": "host",
        "video_port": "port",
        "jpeg_quality": "quality",
        "width": "width",
        "height": "height",
        "fps": "fps",
        "connect_timeout_sec": "connect_timeout",
        "retry_interval_sec": "retry_interval",
    }
    validators = {
        "port": port_number,
        "quality": jpeg_quality,
        "width": positive_int,
        "height": positive_int,
        "fps": positive_float,
        "connect_timeout": positive_float,
        "retry_interval": positive_float,
    }
    settings = {}
    for yaml_key, setting_key in key_map.items():
        if yaml_key not in section:
            continue
        value = section[yaml_key]
        if setting_key in validators:
            try:
                value = validators[setting_key](str(value))
            except (TypeError, ValueError, argparse.ArgumentTypeError) as error:
                raise ValueError(f"invalid traffic_light.{yaml_key}: {error}") from error
        elif not isinstance(value, str) or not value.strip():
            raise ValueError(f"traffic_light.{yaml_key} must be a non-empty string")
        settings[setting_key] = value

    # result_port belongs to the bridge but is kept in the shared startup config.
    if "result_port" in section:
        try:
            port_number(str(section["result_port"]))
        except (TypeError, ValueError, argparse.ArgumentTypeError) as error:
            raise ValueError(f"invalid traffic_light.result_port: {error}") from error

    return settings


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
    parser.add_argument(
        "--config",
        type=Path,
        help="YAML file containing the navigation-side traffic_light mapping",
    )
    parser.add_argument("--device")
    parser.add_argument("--host")
    parser.add_argument("--port", type=port_number)
    parser.add_argument("--quality", type=jpeg_quality)
    parser.add_argument("--width", type=positive_int)
    parser.add_argument("--height", type=positive_int)
    parser.add_argument("--fps", type=positive_float)
    parser.add_argument("--connect-timeout", type=positive_float)
    parser.add_argument("--retry-interval", type=positive_float)
    parser.add_argument(
        "--max-frames",
        type=non_negative_int,
        help="stop after this many frames; 0 streams until interrupted",
    )
    args = parser.parse_args()

    settings = dict(DEFAULT_SETTINGS)
    if args.config is not None:
        try:
            settings.update(load_camera_sender_config(args.config))
        except ValueError as error:
            parser.error(str(error))
    for name in DEFAULT_SETTINGS:
        value = getattr(args, name)
        if value is not None:
            settings[name] = value

    run(
        settings["device"],
        settings["host"],
        settings["port"],
        settings["quality"],
        settings["width"],
        settings["height"],
        settings["fps"],
        settings["connect_timeout"],
        settings["retry_interval"],
        settings["max_frames"],
    )


if __name__ == "__main__":
    main()
