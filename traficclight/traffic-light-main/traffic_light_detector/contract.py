"""TensorRT engine container helpers."""

import json
from pathlib import Path


INPUT_SHAPE = (1, 3, 640, 640)
OUTPUT_SHAPE = (1, 300, 6)


def read_engine(engine_path: Path) -> bytes:
    """Return the serialized TensorRT engine, stripping an Ultralytics header."""

    container = Path(engine_path).read_bytes()
    header_size = int.from_bytes(container[:4], "little")
    try:
        json.loads(container[4:4 + header_size])
    except (UnicodeDecodeError, json.JSONDecodeError):
        return container
    return container[4 + header_size:]
